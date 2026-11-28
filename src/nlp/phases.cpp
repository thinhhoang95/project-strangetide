#include "strangetide/nlp/phases.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"
#include "strangetide/guidance.hpp"
#include "strangetide/nlp/initial_guess.hpp"

namespace strangetide::nlp {

std::string_view to_string(PhaseKind kind) {
    switch (kind) {
        case PhaseKind::Climb: return "climb";
        case PhaseKind::Cruise: return "cruise";
        case PhaseKind::Hold: return "hold";
        case PhaseKind::Descent: return "descent";
        case PhaseKind::Transit: return "transit";
        case PhaseKind::Config: return "config";
    }
    return "?";
}

int ArrivalSpec::find(const std::string& id) const {
    for (std::size_t i = 0; i < phases.size(); ++i) {
        if (phases[i].id == id) return static_cast<int>(i);
    }
    return -1;
}

int ArrivalSpec::total_intervals() const {
    int n = 0;
    for (const PhaseSpec& p : phases) n += p.intervals();
    return n;
}

std::vector<double> uniform_mesh(int intervals) {
    std::vector<double> t(static_cast<std::size_t>(intervals) + 1);
    for (int i = 0; i <= intervals; ++i) t[static_cast<std::size_t>(i)] = static_cast<double>(i) / intervals;
    return t;
}

void set_mesh(PhaseSpec& phase, std::vector<double> tau) { phase.tau = std::move(tau); }

Surrogates surrogates_for(const Problem& problem, const ArrivalSpec& spec, const SurrogateOptions& options,
                          Diagnostics& diags) {
    double dur = 0;
    for (const PhaseSpec& p : spec.phases) dur += p.duration_guess;
    SurrogateOptions o = options;
    if (std::isnan(o.t_fit_lo)) o.t_fit_lo = spec.t0;
    if (std::isnan(o.t_fit_hi)) o.t_fit_hi = spec.t0 + std::max(dur, 1.0);
    return build_surrogates(problem, spec.x0[kS] - 5 * units::nm, spec.gate_station + 5 * units::nm, spec.t0 - 900.0,
                            spec.t0 + 1.5 * dur + 1800.0, o, diags);
}

bool is_procedure_leg(const PlanLeg& leg) {
    return leg.source.rfind("STAR", 0) == 0 || leg.source.rfind("APPTR", 0) == 0 || leg.source.rfind("FINAL", 0) == 0 ||
           leg.source.rfind("SID", 0) == 0;
}

void persist_speed_limits(std::vector<GuidanceState::SpeedCap>& caps, const PlanLeg& leg, int leg_index,
                          const ProfileParams& prof) {
    if (leg.clears_speed_limits) caps.clear();
    if (!((prof.persist_procedure_speed_limits && is_procedure_leg(leg)) || prof.persist_all_speed_limits ||
          leg.speed_persists)) {
        return;
    }
    for (const SpeedWindow* w : speed_windows(leg)) {
        if (!w->has_upper() && !w->has_mach_upper()) continue;
        const GuidanceState::SpeedCap cap{w->has_upper() ? w->upper : w->mach_upper,
                                          w->has_upper() ? w->basis : airdata::SpeedBasis::Mach, leg_index,
                                          w->has_upper() ? w->mach_upper : kInf};
        auto dominates = [](const GuidanceState::SpeedCap& a, const GuidanceState::SpeedCap& b) {
            return a.basis == b.basis && a.value <= b.value && a.mach <= b.mach;
        };
        if (std::any_of(caps.begin(), caps.end(), [&](const auto& e) { return dominates(e, cap); })) continue;
        caps.erase(std::remove_if(caps.begin(), caps.end(), [&](const auto& e) { return dominates(cap, e); }), caps.end());
        caps.push_back(cap);
    }
}

namespace {

std::string step_label(const ConfigStep& step, const AircraftModel& ac) { return describe(ConfigSequence{step}, ac); }

std::string config_name(const AircraftModel& ac, double flap, double gear) {
    const auto k = static_cast<std::size_t>(std::lround(flap));
    std::string s = k == 0 ? std::string("clean") : describe(ConfigSequence{ConfigStep{ConfigStep::Kind::Flap,
                                                                                        static_cast<int>(k)}},
                                                             ac);
    if (gear > 0.5) s += "+GEAR";
    return s;
}

// A placard as a CAS (or Mach) cap valid over a flap range (the tighter calibration).
std::optional<SpeedCapSpec> placard_cap(const AircraftModel& ac, const std::string& id, const SpeedPlacard& p,
                                        double flap_a, double flap_b) {
    if (!p.active()) return std::nullopt;
    SpeedCapSpec c;
    c.id = id;
    switch (p.basis) {
        case airdata::SpeedBasis::Mach:
            c.mach = true;
            c.value = p.value;
            break;
        case airdata::SpeedBasis::IAS:
            c.value = std::min(ac.cas_from_ias(p.value, flap_a), ac.cas_from_ias(p.value, flap_b));
            break;
        case airdata::SpeedBasis::CAS: c.value = p.value; break;
        default: return std::nullopt;  // EAS/TAS placards: checked in replay only
    }
    return c;
}

// Elapsed time at which a trajectory reaches station s (first time at or after
// t_from; linear between samples).
double time_at_station(const Trajectory& tr, double s, double t_from) {
    const auto& v = tr.samples;
    for (std::size_t i = 1; i < v.size(); ++i) {
        if (v[i].t < t_from || v[i].station < s) continue;
        const TrajectorySample& a = v[i - 1];
        const TrajectorySample& b = v[i];
        const double ds = b.station - a.station;
        return ds > 1e-9 ? a.t + (b.t - a.t) * std::clamp((s - a.station) / ds, 0.0, 1.0) : b.t;
    }
    return kNaN;
}

struct Item {
    enum class Type { Fix, HoldEntry, HoldExit, Toc, Tod, ClimbSpeedRelease, Capture, Transit };
    Type type = Type::Fix;
    double t = 0;
    double s = 0;
    std::string label;
    int leg = -1;
    // Transit
    double flap_a = 0, flap_b = 0, gear_a = 0, gear_b = 0, duration = 0;
    bool pinned = false;  // already in progress at t_start (must not be shifted)
    double end_alt = 0;   // ClimbSpeedRelease (QNH) or Toc (Hp)
};

}  // namespace

std::optional<ArrivalSpec> derive_arrival_spec(const Problem& P, const ProfileParams& prof, const Trajectory& native,
                                               const SpecOptions& opt, Diagnostics& diags) {
    const AircraftModel& ac = P.aircraft;
    const auto& legs = P.route.plan().legs;
    const char* where = "nlp.spec";
    if (native.samples.size() < 2 || !native.reached_gate()) {
        diags.error("nlp.spec.native", "the native trajectory must reach the gate and carry samples", where);
        return std::nullopt;
    }
    ArrivalSpec spec;
    spec.gate_leg = P.gate.leg_index >= 0 ? P.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* gc = P.route.crossing_for_leg(spec.gate_leg);
    spec.gate_station = gc ? gc->station : P.route.length();
    spec.time_cost = P.time_cost;
    spec.zero_fuel_mass = P.initial.zero_fuel_mass;
    spec.mass_min_end = P.initial.zero_fuel_mass + P.reserve.final_reserve + P.reserve.burn_gate_to_landing;
    spec.mass_max_end = P.gate.landing ? ac.mlw + P.reserve.burn_gate_to_landing : kInf;

    // Start.
    double t_start = opt.start_time;
    if (!std::isnan(t_start) && (!std::isfinite(t_start) || t_start < native.t_start - 1e-6)) {
        diags.error("nlp.spec.unsupported_start",
                    "start_time must be finite and at or after the native trajectory start", where);
        return std::nullopt;
    }
    if (std::isnan(t_start)) {
        t_start = 0;
        for (const EventRecord& e : native.events) {
            if (e.kind == "mode" && e.detail.rfind("CRUISE", 0) == 0) {
                t_start = e.t;
                // Cruise capture fires inside the simulator's capture band while
                // the aircraft is still climbing; advance to where it has
                // settled onto the cruise level (without passing TOD, a mode
                // change or a restricted crossing).
                double t_cap_end = native.t_end;
                for (const EventRecord& e2 : native.events) {
                    if (e2.t > e.t + 1e-6 && (e2.kind == "mode" || e2.kind == "phase")) {
                        t_cap_end = std::min(t_cap_end, e2.t);
                    }
                }
                for (const CrossingRecord& c : native.crossings) {
                    if (c.t <= e.t + 1e-6) continue;
                    const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
                    const bool restricted = c.leg_index == spec.gate_leg || c.kind == CrossingKind::HoldPassage ||
                                            !altitude_windows(leg).empty() || !speed_windows(leg).empty() ||
                                            leg.rta.has_value() || leg.clears_speed_limits;
                    if (restricted) t_cap_end = std::min(t_cap_end, c.t);
                }
                for (const TrajectorySample& s : native.samples) {
                    if (s.t < e.t - 1e-9) continue;
                    if (s.t >= t_cap_end - 1.0) break;
                    if (std::abs(s.pressure_altitude - prof.cruise_pressure_altitude) <= 10.0 * units::ft &&
                        std::abs(s.gamma_deg) <= 0.25) {
                        t_start = s.t;
                        break;
                    }
                }
                break;
            }
        }
    }
    double t_gate = native.t_end;
    for (const CrossingRecord& c : native.crossings) {
        if (c.leg_index == spec.gate_leg && c.kind != CrossingKind::HoldPassage) t_gate = c.t;
    }
    if (t_start >= t_gate - opt.min_steady) {
        diags.error("nlp.spec.unsupported_start",
                    "start_time lies at or too close to the gate (less than min_steady remaining)", where);
        return std::nullopt;
    }
    const TrajectorySample s0 = sample_at(native, t_start);
    if (s0.station >= spec.gate_station - 1.0) {
        diags.error("nlp.spec.unsupported_start", "initial station is already at or past the gate", where);
        return std::nullopt;
    }
    // Retracting flaps or gear after the NLP start is not modelled.
    {
        double prev_flap = s0.flap, prev_gear = s0.gear;
        for (const TrajectorySample& s : native.samples) {
            if (s.t <= t_start + 1e-9) continue;
            if (s.flap < prev_flap - 1e-3 || s.gear < prev_gear - 1e-3) {
                diags.error("nlp.spec.unsupported_start",
                            "flap or gear retraction after the NLP start is not modelled", where);
                return std::nullopt;
            }
            prev_flap = std::max(prev_flap, s.flap);
            prev_gear = std::max(prev_gear, s.gear);
        }
    }
    spec.t0 = t_start;
    spec.x0 = {s0.station, s0.h_ell, s0.tas, s0.mass};
    spec.flap0 = s0.flap;
    spec.gear0 = s0.gear;
    if (t_start > 0) spec.start_label = "T+" + std::to_string(static_cast<long>(std::lround(t_start)));

    // ---- boundary items ----
    std::vector<Item> items;
    bool tod_before_start = false;
    double t_tod = kInf;
    for (const EventRecord& e : native.events) {
        if (e.kind == "phase" && e.detail.rfind("top of descent", 0) == 0) {
            if (e.t <= t_start + 1e-6) {
                tod_before_start = true;
            } else {
                items.push_back({Item::Type::Tod, e.t, e.station, "TOD"});
            }
            t_tod = e.t;
            break;
        }
    }
    // Last hold passage per hold leg (its exit). Only holds flown for their
    // compiled number of laps (HM/HF) are modelled: a timed (EFC) or HA hold
    // leaves at a lap the flight decides (the simulator jumps along the unrolled
    // circuits), a discrete choice this fixed phase sequence cannot make.
    std::map<int, const CrossingRecord*> hold_exit;
    for (const CrossingRecord& c : native.crossings) {
        if (c.kind != CrossingKind::HoldPassage || c.t <= t_start + 1e-6) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (leg.hold && leg.hold->exit != HoldSpec::Exit::Laps) {
            diags.error("nlp.spec.hold_exit",
                        "hold at " + leg.fix_ident + ": timed (EFC) and HA holds are not modelled by the NLP (the exit "
                        "lap is decided in flight); start the NLP after the hold or fly it natively",
                        leg.id);
            return std::nullopt;
        }
        hold_exit[c.leg_index] = &c;
    }
    auto route_station = [&](const CrossingRecord& c) {
        double best = c.station, err = kInf;
        for (const RouteCrossing& rc : P.route.crossings()) {
            if (rc.leg_index != c.leg_index || rc.kind != c.kind) continue;
            if (std::abs(rc.station - c.station) < err) {
                err = std::abs(rc.station - c.station);
                best = rc.station;
            }
        }
        return best;
    };
    // The hold after a crossing is the next route crossing's leg (a merged IF
    // can sit in between), as the simulator enters it.
    auto hold_follows = [&](const CrossingRecord& c) {
        const auto& cr = P.route.crossings();
        std::size_t best = cr.size();
        double err = kInf;
        for (std::size_t j = 0; j < cr.size(); ++j) {
            if (cr[j].leg_index != c.leg_index || cr[j].kind != c.kind) continue;
            if (std::abs(cr[j].station - c.station) < err) {
                err = std::abs(cr[j].station - c.station);
                best = j;
            }
        }
        if (best + 1 >= cr.size()) return false;
        const RouteCrossing& nx = cr[best + 1];
        return nx.kind == CrossingKind::HoldPassage && legs[static_cast<std::size_t>(nx.leg_index)].hold.has_value();
    };
    for (const CrossingRecord& c : native.crossings) {
        if (c.t <= t_start + 1e-6 || c.leg_index == spec.gate_leg) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (c.kind == CrossingKind::HoldPassage) {
            if (hold_exit[c.leg_index] == &c) {
                items.push_back({Item::Type::HoldExit, c.t, route_station(c), leg.fix_ident + "/exit", c.leg_index});
            }
            continue;
        }
        const bool has_alt_win = !altitude_windows(leg).empty() && !has_altitude_termination(leg.type);
        const bool restricted = has_alt_win || !speed_windows(leg).empty() || leg.rta.has_value();
        const bool hold_next = hold_follows(c);
        if (hold_next) {
            items.push_back({Item::Type::HoldEntry, c.t, route_station(c), leg.fix_ident, c.leg_index});
        } else if (restricted || leg.clears_speed_limits) {
            items.push_back({Item::Type::Fix, c.t, route_station(c), leg.fix_ident, c.leg_index});
        }
    }
    // Detect a start inside a holding pattern (or right at its entry fix) and
    // whether the initial segment climbs before cruise / TOD / gate.
    std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.t < b.t; });
    bool holding = false;
    for (const Item& it : items) {
        if (it.type == Item::Type::HoldEntry) break;
        if (it.type == Item::Type::HoldExit) {
            holding = true;
            break;
        }
    }
    {
        const RouteSegment& seg0 = P.route.segments()[static_cast<std::size_t>(P.route.segment_at(s0.station))];
        const bool on_hold_seg = (seg0.role == "hold" || seg0.role == "hold-entry") && s0.station < spec.gate_station - 1.0;
        if (!holding && on_hold_seg && seg0.leg_index == spec.gate_leg) holding = true;
        if (holding && seg0.leg_index >= 0) {
            const PlanLeg& hleg = legs[static_cast<std::size_t>(seg0.leg_index)];
            if (hleg.hold && hleg.hold->exit != HoldSpec::Exit::Laps) {
                diags.error("nlp.spec.hold_exit",
                            "hold at " + hleg.fix_ident +
                                ": timed (EFC) and HA holds are not modelled by the NLP (the exit lap is decided in flight)",
                            hleg.id);
                return std::nullopt;
            }
        }
    }
    const bool climbing_start =
        !tod_before_start && !holding &&
        (s0.mode == VerticalMode::Climb ||
         s0.pressure_altitude < prof.cruise_pressure_altitude - 50.0 * units::ft ||
         (s0.pressure_altitude < prof.cruise_pressure_altitude - 15.0 * units::ft && s0.gamma_deg > 0.3));
    if (!tod_before_start && !holding && !climbing_start &&
        s0.pressure_altitude > prof.cruise_pressure_altitude + 100.0 * units::ft) {
        diags.error("nlp.spec.unsupported_start",
                    "start altitude lies above cruise pressure altitude before TOD", where);
        return std::nullopt;
    }
    // Fixed-path turn feasibility check: the NLP constrains cross-track error to
    // zero, so every route arc must be flyable within commanded bank at the
    // initial state (if already on an arc) and at minimum operating speed along
    // any climb/cruise/hold arc ahead (where altitude cannot drop below the start
    // or cruise level and flaps stay at s0.flap). Routes whose shrunk transition
    // turns rely on lateral corridor width fail fast here instead of burning Ipopt.
    {
        NativeStage ns0;
        native_stage(P, t_start, spec.x0, NlpU{s0.gamma_deg * units::deg, 0.5, 0.0}, s0.flap, s0.gear, ns0);
        if (std::abs(ns0.curvature) > 1e-9 && std::abs(ns0.ctx.bank) > ac.bank_max_cmd + 0.05 * units::deg) {
            std::ostringstream msg;
            msg << "initial state on a route turn requires " << (std::abs(ns0.ctx.bank) / units::deg)
                << " deg bank on the fixed centerline (exceeds commanded limit " << (ac.bank_max_cmd / units::deg)
                << " deg)";
            diags.error("nlp.spec.unsupported_start", msg.str(), where);
            return std::nullopt;
        }
        const double t_before_desc = std::min(t_tod, t_gate);
        const double flap0_min_ratio = ac.aero_at(s0.flap).min_speed_ratio;
        for (const RouteSegment& seg : P.route.segments()) {
            if (seg.kind != SegmentKind::Arc) continue;
            const double a = std::max(seg.s_start, s0.station);
            const double b = std::min(seg.s_end, spec.gate_station);
            if (b - a <= 10.0) continue;
            const double t_mid = time_at_station(native, 0.5 * (a + b), t_start);
            if (!std::isfinite(t_mid) || t_mid >= t_before_desc - 1e-3) continue;
            double min_req_bank = 0.0;
            // Sweep across the entire arc azimuth range (a ~180 deg turn's peak
            // tailwind can occur near the entry or exit rather than the midpoint).
            for (int q = 0; q <= 8; ++q) {
                const double frac = 0.05 + 0.90 * (static_cast<double>(q) / 8.0);
                const double s = a + frac * (b - a);
                const double t_s = time_at_station(native, s, t_start);
                if (!std::isfinite(t_s)) continue;
                const TrajectorySample sx = sample_at(native, t_s);
                const double h_lo = climbing_start ? std::min(sx.h_ell, s0.h_ell) : sx.h_ell;
                const PathPoint pp = P.route.point_at(s);
                if (std::abs(pp.curvature) <= 1e-9) continue;
                const double lat = pp.position.lat_deg * units::deg;
                const double lon = pp.position.lon_deg * units::deg;
                WeatherSample ws;
                P.weather->sample(P.epoch_unix + t_s, lat, lon, h_lo, ws);
                const double m_lo = std::min(sx.mass, spec.x0[kM]);
                const double vmin_eas = flap0_min_ratio * ac.stall_eas(m_lo, s0.flap, 1.0) + opt.placard_backoff;
                const double vmin_tas = airdata::tas_from_eas(vmin_eas, ws.ambient.rho);
                const double az = pp.azimuth_deg * units::deg;
                const double wa = ws.wind[0] * std::sin(az) + ws.wind[1] * std::cos(az);
                const double wc = ws.wind[0] * std::cos(az) - ws.wind[1] * std::sin(az);
                const double sd = std::clamp(-wc / std::max(vmin_tas, 1.0), -0.9, 0.9);
                const double cd = std::max(std::sqrt(std::max(1.0 - sd * sd, 1e-6)), 0.3);
                const double gs = vmin_tas * cd + wa;
                if (gs <= 1.0) continue;
                const double M_rad = geo::meridian_radius(lat), N_rad = geo::normal_radius(lat);
                const double Rd = 1.0 / (std::cos(az) * std::cos(az) / M_rad + std::sin(az) * std::sin(az) / N_rad);
                const double sdot = gs * Rd / (Rd + h_lo);
                const double h_msl = h_lo - ws.geoid_undulation;
                const double gr = phys::r0_geopotential / (phys::r0_geopotential + h_msl);
                const double g_lo = P.model.gravity_varies_with_height ? phys::g0 * gr * gr : phys::g0;
                const double bank = std::atan(std::abs(pp.curvature) * sdot * gs / (g_lo * cd));
                min_req_bank = std::max(min_req_bank, bank);
            }
            const double bank_limit = ac.bank_max_cmd - opt.bank_backoff;
            if (min_req_bank > bank_limit) {
                const std::string leg_id =
                    seg.leg_index >= 0 && seg.leg_index < static_cast<int>(legs.size())
                        ? legs[static_cast<std::size_t>(seg.leg_index)].id
                        : std::string("route");
                std::ostringstream msg;
                msg << "fixed-path turn on " << leg_id << " requires at least " << (min_req_bank / units::deg)
                    << " deg bank even at minimum operating speed (exceeds NLP bank limit "
                    << (bank_limit / units::deg) << " deg; native flight uses lateral corridor width)";
                diags.error("nlp.spec.unsupported_start", msg.str(), leg_id);
                return std::nullopt;
            }
        }
    }
    // Climb boundaries:
    //  - TOC (level-off at prof.cruise_pressure_altitude) when the flight settles
    //    into cruise before TOD and before the gate; omitted on short hops (TOD
    //    before cruise capture) and climb-only flights (gate reached in climb);
    //  - ascending 10,000 ft QNH speed-limit release when starting below the
    //    limit altitude and climbing above it.
    if (climbing_start) {
        const double t_before_desc = std::min(t_tod, t_gate);
        double t_toc = kNaN;
        double s_toc = 0.0;
        for (const TrajectorySample& s : native.samples) {
            if (s.t <= t_start + opt.min_steady) continue;
            if (s.t >= t_before_desc - std::max(opt.min_steady, 5.0)) break;
            if (s.mode == VerticalMode::Cruise &&
                std::abs(s.pressure_altitude - prof.cruise_pressure_altitude) <= 15.0 * units::ft &&
                std::abs(s.gamma_deg) <= 0.5) {
                t_toc = s.t;
                s_toc = s.station;
                break;
            }
        }
        if (std::isfinite(t_toc)) {
            // Keep TOC cleanly separated from any coincident fix boundary.
            for (const Item& other : items) {
                if (std::abs(other.t - t_toc) < opt.min_steady + 0.5) {
                    const double cand = other.t + opt.min_steady + 0.5;
                    if (cand < t_before_desc - opt.min_steady) {
                        t_toc = cand;
                        s_toc = sample_at(native, t_toc).station;
                    }
                }
            }
            if (t_toc > t_start + opt.min_steady && t_toc < t_before_desc - opt.min_steady) {
                Item toc;
                toc.type = Item::Type::Toc;
                toc.t = t_toc;
                toc.s = s_toc;
                toc.label = "TOC";
                toc.end_alt = prof.cruise_pressure_altitude;
                items.push_back(std::move(toc));
            } else {
                t_toc = kNaN;
            }
        }
        if (prof.speed_limit_ias > 0 && s0.qnh_altitude < prof.speed_limit_altitude) {
            const double t_clb_end = std::isfinite(t_toc) ? t_toc : t_before_desc;
            double max_qnh = s0.qnh_altitude;
            for (const TrajectorySample& s : native.samples) {
                if (s.t > t_clb_end) break;
                if (s.t >= t_start) max_qnh = std::max(max_qnh, s.qnh_altitude);
            }
            // Buffer the ascending release slightly above speed_limit_altitude so
            // surrogate/native barometric differences never trip envelope.speed_limit
            // during post-10,000 ft acceleration in replay.
            const double h_rel = prof.speed_limit_altitude + opt.window_altitude_inset;
            if (max_qnh > prof.speed_limit_altitude + 200.0 * units::ft) {
                for (std::size_t i = 1; i < native.samples.size(); ++i) {
                    const TrajectorySample& a = native.samples[i - 1];
                    const TrajectorySample& b = native.samples[i];
                    if (b.t <= t_start) continue;
                    if (a.t >= t_clb_end) break;
                    if (a.qnh_altitude <= h_rel && b.qnh_altitude > h_rel) {
                        const double f = (h_rel - a.qnh_altitude) / (b.qnh_altitude - a.qnh_altitude);
                        double t_rel = std::max(a.t + f * (b.t - a.t), t_start + opt.min_steady);
                        for (const Item& other : items) {
                            if (std::abs(other.t - t_rel) < opt.min_steady + 0.5) {
                                if (t_rel < other.t && other.t - opt.min_steady - 0.5 > t_start + opt.min_steady) {
                                    t_rel = other.t - opt.min_steady - 0.5;
                                } else if (other.t + opt.min_steady + 0.5 < t_clb_end - opt.min_steady) {
                                    t_rel = other.t + opt.min_steady + 0.5;
                                }
                            }
                        }
                        bool clash = false;
                        for (const Item& other : items) {
                            if (std::abs(other.t - t_rel) < 1e-3) clash = true;
                        }
                        if (!clash && t_rel > t_start + 1e-6 && t_rel < t_clb_end - opt.min_steady) {
                            Item rel;
                            rel.type = Item::Type::ClimbSpeedRelease;
                            rel.t = t_rel;
                            rel.s = sample_at(native, t_rel).station;
                            rel.label = std::to_string(static_cast<long>(std::lround(prof.speed_limit_altitude / units::ft))) +
                                        "ft";
                            rel.end_alt = h_rel;
                            items.push_back(std::move(rel));
                        }
                        break;
                    }
                }
            }
        }
    }
    // Speed-limit capture (descending through the limit altitude, QNH).
    if (prof.speed_limit_ias > 0) {
        for (std::size_t i = 1; i < native.samples.size(); ++i) {
            const TrajectorySample& a = native.samples[i - 1];
            const TrajectorySample& b = native.samples[i];
            if (b.t <= t_start || (std::isfinite(t_tod) && b.t < t_tod)) continue;
            if (a.qnh_altitude >= prof.speed_limit_altitude && b.qnh_altitude < prof.speed_limit_altitude) {
                const double f = (a.qnh_altitude - prof.speed_limit_altitude) / (a.qnh_altitude - b.qnh_altitude);
                const double t = a.t + f * (b.t - a.t);
                if (t > t_start + 1e-6) {
                    items.push_back({Item::Type::Capture, t, a.station + f * (b.station - a.station),
                                     std::to_string(static_cast<long>(std::lround(prof.speed_limit_altitude / units::ft))) +
                                         "ft"});
                }
                break;
            }
        }
    }
    // Configuration steps: each a sequence of single-detent transits, only when
    // the gate requires configuration, the native trajectory configured, or a
    // flap/gear transit is already in progress at t_start.
    {
        bool has_native_config = false;
        for (const EventRecord& e : native.events) {
            if (e.kind == "config" && e.t >= t_start - 1e-9) {
                has_native_config = true;
                break;
            }
        }
        const double flap_frac = s0.flap - std::floor(s0.flap + 1e-9);
        const bool flap_in_transit = flap_frac > 1e-4 && flap_frac < 1.0 - 1e-4;
        const bool gear_in_transit = s0.gear > 1e-4 && s0.gear < 1.0 - 1e-4;
        const ConfigSequence* seq =
            (configuration_required(P) || has_native_config || flap_in_transit || gear_in_transit) &&
                    prof.config_sequence >= 0 && prof.config_sequence < static_cast<int>(P.config_sequences.size())
                ? &P.config_sequences[static_cast<std::size_t>(prof.config_sequence)]
                : nullptr;
        std::vector<Item> transits;
        double flap = s0.flap, gear = s0.gear;
        double pinned_end = t_start;
        // Complete any flap and/or gear transit already in progress at t_start
        // immediately at its physical rate (no pause or backward detent jump).
        if (flap_in_transit || gear_in_transit) {
            const int k_next = flap_in_transit ? static_cast<int>(std::floor(s0.flap + 1e-9)) + 1
                                               : static_cast<int>(std::lround(s0.flap));
            if (flap_in_transit && (k_next < 0 || k_next >= ac.detent_count())) {
                diags.error("nlp.spec.unsupported_start", "in-progress flap detent out of range", where);
                return std::nullopt;
            }
            const double dt_flap =
                flap_in_transit ? (static_cast<double>(k_next) - s0.flap) * ac.flaps[static_cast<std::size_t>(k_next)].extend_time
                                : 0.0;
            const double dt_gear = gear_in_transit ? (1.0 - s0.gear) * ac.gear_extend_time : 0.0;
            const std::string fl_lbl =
                flap_in_transit ? step_label(ConfigStep{ConfigStep::Kind::Flap, k_next}, ac) : std::string();
            auto push_pinned = [&](double t0p, double dur, const std::string& lbl, double fa, double fb, double ga, double gb) {
                Item it;
                it.type = Item::Type::Transit;
                it.t = t0p;
                it.label = lbl;
                it.flap_a = fa;
                it.flap_b = fb;
                it.gear_a = ga;
                it.gear_b = gb;
                it.duration = dur;
                it.pinned = true;
                transits.push_back(std::move(it));
            };
            if (flap_in_transit && gear_in_transit && std::abs(dt_flap - dt_gear) > 1e-3) {
                if (dt_flap < dt_gear) {
                    const double g_mid = std::clamp(s0.gear + dt_flap / ac.gear_extend_time, s0.gear, 1.0);
                    push_pinned(t_start, dt_flap, fl_lbl + "+GEAR", s0.flap, static_cast<double>(k_next), s0.gear, g_mid);
                    push_pinned(t_start + dt_flap, dt_gear - dt_flap, "GEAR", static_cast<double>(k_next),
                                static_cast<double>(k_next), g_mid, 1.0);
                } else {
                    const double f_mid = std::clamp(
                        s0.flap + dt_gear / ac.flaps[static_cast<std::size_t>(k_next)].extend_time, s0.flap,
                        static_cast<double>(k_next));
                    push_pinned(t_start, dt_gear, "GEAR+" + fl_lbl, s0.flap, f_mid, s0.gear, 1.0);
                    push_pinned(t_start + dt_gear, dt_flap - dt_gear, fl_lbl, f_mid, static_cast<double>(k_next), 1.0, 1.0);
                }
            } else {
                const double dt = std::max(dt_flap, dt_gear);
                const double f_end = flap_in_transit ? static_cast<double>(k_next) : s0.flap;
                const double g_end = gear_in_transit ? 1.0 : s0.gear;
                const std::string lbl = flap_in_transit && gear_in_transit ? fl_lbl + "+GEAR"
                                        : flap_in_transit                  ? fl_lbl
                                                                           : std::string("GEAR");
                push_pinned(t_start, dt, lbl, s0.flap, f_end, s0.gear, g_end);
            }
            if (flap_in_transit) flap = static_cast<double>(k_next);
            if (gear_in_transit) gear = 1.0;
            pinned_end = t_start + std::max(dt_flap, dt_gear);
        }
        if (seq) {
            for (const ConfigStep& step : *seq) {
                if (step.kind != ConfigStep::Kind::Flap && step.kind != ConfigStep::Kind::GearDown) continue;
                const std::string label = step_label(step, ac);
                std::string sel = step.kind == ConfigStep::Kind::GearDown
                                      ? std::string("gear down selected")
                                      : "flap " + ac.flaps[static_cast<std::size_t>(step.detent)].name + " selected";
                double t_sel = kNaN;
                for (const EventRecord& e : native.events) {
                    if (e.kind == "config" && e.detail == sel && e.t >= t_start - 1e-9) {
                        t_sel = e.t;
                        break;
                    }
                }
                if (step.kind == ConfigStep::Kind::Flap) {
                    if (step.detent <= flap + 1e-9) continue;  // already out at the start
                    const int k0 = static_cast<int>(std::lround(std::floor(flap + 1e-9)));
                    for (int k = k0 + 1; k <= step.detent; ++k) {
                        Item it;
                        it.type = Item::Type::Transit;
                        it.t = t_sel;
                        it.label = label + (step.detent - k0 > 1 ? "#" + std::to_string(k - k0) : std::string());
                        it.flap_a = k - 1;
                        it.flap_b = k;
                        it.gear_a = it.gear_b = gear;
                        it.duration = ac.flaps[static_cast<std::size_t>(k)].extend_time;
                        transits.push_back(it);
                    }
                    flap = step.detent;
                } else {
                    if (gear >= 1.0 - 1e-9) continue;
                    Item it;
                    it.type = Item::Type::Transit;
                    it.t = t_sel;
                    it.label = label;
                    it.flap_a = it.flap_b = flap;
                    it.gear_a = gear;
                    it.gear_b = 1.0;
                    it.duration = ac.gear_extend_time * (1.0 - gear);
                    transits.push_back(it);
                    gear = 1.0;
                }
            }
        }
        // Sequential schedule: each transit starts at its native selection (or the
        // previous arrival plus the shortest steady phase), never with a fix
        // inside it, and the whole sequence ends the final stabilized phase
        // (min_final) before the gate. The fixes are in time order first, so one
        // forward pass moves a transit past every fix it would straddle.
        std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.t < b.t; });
        auto straddles = [](const Item& it, const Item& other) {
            return other.t > it.t - 1e-6 && other.t < it.t + it.duration + 1e-6;
        };
        for (const Item& it : transits) {
            if (!it.pinned) continue;
            for (const Item& other : items) {
                if (other.t > it.t + 1e-6 && other.t < it.t + it.duration - 1e-6) {
                    diags.error("nlp.spec.transits",
                                "phase boundary " + other.label + " lies inside an in-progress configuration transit",
                                where);
                    return std::nullopt;
                }
            }
        }
        double tail = 0;
        for (const Item& it : transits) {
            if (!it.pinned) tail += it.duration + opt.min_steady;
        }
        double prev_end = t_start;
        for (Item& it : transits) {
            if (it.pinned) {
                prev_end = it.t + it.duration;
                continue;
            }
            if (std::isnan(it.t)) it.t = t_gate - opt.min_final - tail;
            it.t = std::max(it.t, prev_end + (prev_end > t_start ? opt.min_steady : 0.0));
            for (const Item& other : items) {
                if (straddles(it, other)) it.t = other.t + opt.min_steady;
            }
            prev_end = it.t + it.duration;
            tail -= it.duration + opt.min_steady;
        }
        // Compress backwards if the sequence overruns the final phase; a transit
        // moved onto a fix goes before it.
        double limit = t_gate - opt.min_final;
        for (std::size_t i = transits.size(); i-- > 0;) {
            Item& it = transits[i];
            if (it.pinned) continue;
            if (it.t + it.duration > limit) it.t = limit - it.duration;
            for (std::size_t j = items.size(); j-- > 0;) {
                if (straddles(it, items[j])) it.t = items[j].t - it.duration - opt.min_steady;
            }
            limit = it.t - opt.min_steady;
        }
        const double unpinned_floor = pinned_end > t_start ? pinned_end + opt.min_steady : t_start;
        bool transits_fit = pinned_end <= t_gate - opt.min_steady + 1e-6;
        for (const Item& it : transits) {
            if (!it.pinned && it.t < unpinned_floor - 1e-6) transits_fit = false;
        }
        if (!transits.empty() && !transits_fit) {
            diags.error("nlp.spec.transits",
                        "the configuration sequence does not fit between the start, the fixes and the gate "
                        "(with the final stabilized phase)",
                        where);
            return std::nullopt;
        }
        for (Item& it : transits) {
            it.s = sample_at(native, it.t).station;
            items.push_back(it);
        }
    }
    std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.t < b.t; });

    // Weather slope kinks along the arrival (mesh nodes where a descent crosses one).
    std::vector<double> kinks;
    if (opt.kink_node_offset > 0) {
        std::vector<double> stations;
        for (int q = 0; q <= 4; ++q) stations.push_back(s0.station + (spec.gate_station - s0.station) * q / 4.0);
        kinks = weather_kink_heights(P, stations, {t_start, 0.5 * (t_start + t_gate)}, SurrogateOptions{});
    }

    // ---- phases ----
    enum class Mode { Climb, Cruise, Descent };
    Mode mode = tod_before_start ? Mode::Descent : climbing_start ? Mode::Climb : Mode::Cruise;
    double flap = s0.flap, gear = s0.gear;
    bool below_limit = prof.speed_limit_ias > 0 && s0.qnh_altitude < prof.speed_limit_altitude;
    // Persisting procedure caps, in their published basis (as the simulator keeps
    // them): a maximum speed stays in force after its fix until a fix clears it;
    // within one basis the tighter cap wins, a CAS/Mach pair stays a pair.
    std::vector<GuidanceState::SpeedCap> persist;
    auto persist_at = [&](const PlanLeg& leg, int leg_index) { persist_speed_limits(persist, leg, leg_index, prof); };
    std::string from = spec.start_label;
    double t_from = t_start, s_from = s0.station;
    std::set<std::string> used_ids;

    auto add_windows = [&](PhaseSpec& ph, const PlanLeg& leg, const std::string& prefix, double t_cross) {
        const TrajectorySample sx = sample_at(native, t_cross);
        const double p_cross = atmosphere::isa_pressure(sx.pressure_altitude);
        const double flap_x = ph.config.flap_b;
        int n = 0;
        for (const AltitudeWindow* w : altitude_windows(leg)) {
            if (prefix.empty() && has_altitude_termination(leg.type)) break;
            WindowSpec ws;
            ws.kind = WindowSpec::Kind::Altitude;
            ws.id = prefix.empty() ? "alt." + leg.id + (n ? "#" + std::to_string(n + 1) : std::string()) : prefix;
            ++n;
            const double tol = std::max(1.0 * units::ft, w->tolerance);
            // The altitude inset guards against 1 s crossing-time drift during a
            // descent (~25 ft/s). A level cruise or hold has dh/dt = 0, and an
            // inset on a restriction equal to the cruise level (e.g. FL150B at
            // FL150) would directly contradict the level equality.
            const bool level_phase = ph.kind == PhaseKind::Cruise || ph.kind == PhaseKind::Hold;
            const double inset = level_phase ? 0.0 : opt.window_altitude_inset;
            ws.lower = w->has_lower() ? w->lower - tol + inset : -kInf;
            ws.upper = w->has_upper() ? w->upper + tol - inset : kInf;
            // In Climb (gamma >= 0) on the first phase, if the aircraft is already
            // level at a climb ceiling within the inset, do not push the upper
            // bound below the fixed initial altitude.
            if (ph.kind == PhaseKind::Climb && spec.phases.empty() && w->has_upper()) {
                double h0 = s0.pressure_altitude;
                switch (w->datum) {
                    case AltitudeDatum::PressureAltitude: h0 = s0.pressure_altitude; break;
                    case AltitudeDatum::Qnh:
                        h0 = std::abs(w->altimeter_setting - P.qnh) < 1e-6
                                 ? s0.qnh_altitude
                                 : atmosphere::baro_altitude(atmosphere::isa_pressure(s0.pressure_altitude),
                                                             w->altimeter_setting);
                        break;
                    case AltitudeDatum::Msl: h0 = s0.h_msl; break;
                    case AltitudeDatum::Ellipsoidal: h0 = s0.h_ell; break;
                }
                if (h0 > ws.upper && h0 <= w->upper + tol) ws.upper = w->upper + tol;
            }
            if (ws.lower > ws.upper) ws.lower = ws.upper = 0.5 * (ws.lower + ws.upper);
            ws.met_lower = w->has_lower() ? w->lower - tol : -kInf;
            ws.met_upper = w->has_upper() ? w->upper + tol : kInf;
            ws.soft = P.soft.altitude;
            ws.datum = w->datum;
            ws.setting = w->altimeter_setting;
            ws.published = w->published;
            ph.end_windows.push_back(ws);
        }
        n = 0;
        for (const SpeedWindow* w : speed_windows(leg)) {
            const std::string id = "speed." + leg.id + (n ? "#" + std::to_string(n + 1) : std::string());
            ++n;
            // The bounds per basis (IAS as CAS with the crossing's calibration).
            struct Box {
                double lo = -kInf, hi = kInf;
                double met_lo = -kInf, met_hi = kInf;
                bool any = false;
            } cas, mach;
            auto put = [&](const SpeedBound& b, bool upper) {
                double v = b.value;
                bool is_mach = false;
                switch (b.basis) {
                    case airdata::SpeedBasis::Mach: is_mach = true; break;
                    case airdata::SpeedBasis::IAS: v = ac.cas_from_ias(v, flap_x); break;
                    case airdata::SpeedBasis::CAS: break;
                    default:
                        diags.warning("nlp.spec.speed_basis", "speed window basis not modelled in the NLP (replay checks it)",
                                      id);
                        return;
                }
                const double tol = w->tolerance_for(b.basis);
                const double met_tol = std::max(is_mach ? 1e-4 : 0.05 * units::kt, tol);
                Box& box = is_mach ? mach : cas;
                if (upper) {
                    box.hi = std::min(box.hi, v + tol);
                    box.met_hi = std::min(box.met_hi, v + met_tol);
                } else {
                    box.lo = std::max(box.lo, v - tol);
                    box.met_lo = std::max(box.met_lo, v - met_tol);
                }
                box.any = true;
            };
            // Upper bounds in both bases of a CAS/Mach pair: exact, since the cap in
            // force at any altitude is the tighter of the two. A lower bound uses the
            // branch in force at the native crossing pressure.
            if (w->has_upper()) put({w->upper, w->basis}, true);
            if (w->has_mach_upper()) put({w->mach_upper, airdata::SpeedBasis::Mach}, true);
            if (const auto lo = w->lower_at(p_cross)) put(*lo, false);
            for (const bool is_mach : {false, true}) {
                const Box& box = is_mach ? mach : cas;
                if (!box.any) continue;
                WindowSpec ws;
                ws.kind = WindowSpec::Kind::Speed;
                ws.id = id;
                ws.published = w->published;
                ws.mach = is_mach;
                const double in = is_mach ? opt.window_mach_inset : opt.window_speed_inset;
                ws.lower = box.lo > -1e100 ? box.lo + in : -kInf;
                ws.upper = box.hi < 1e100 ? box.hi - in : kInf;
                // An AT (or narrow) window: the insets would cross, so it collapses
                // to its centre (as altitude windows do).
                if (ws.lower > ws.upper) ws.lower = ws.upper = 0.5 * (box.lo + box.hi);
                ws.met_lower = box.met_lo;
                ws.met_upper = box.met_hi;
                ws.soft = P.soft.speed;
                ph.end_windows.push_back(ws);
            }
        }
        if (leg.rta && prefix.empty()) {
            const TimeWindow& w = *leg.rta;
            WindowSpec ws;
            ws.kind = WindowSpec::Kind::Time;
            ws.id = "rta." + leg.id;
            const double met_tol = std::max(0.05, w.tolerance);
            ws.lower = w.has_earliest() ? w.earliest_met() : -kInf;
            ws.upper = w.has_latest() ? w.latest_met() : kInf;
            ws.met_lower = w.has_earliest() ? w.earliest - met_tol : -kInf;
            ws.met_upper = w.has_latest() ? w.latest + met_tol : kInf;
            ws.soft = P.soft.time;
            const double inset = opt.window_time_inset;
            if (ws.upper - ws.lower > 2 * inset) {
                if (w.has_earliest()) ws.lower += inset;
                if (w.has_latest()) ws.upper -= inset;
            }
            ws.published = w.published;
            ph.end_windows.push_back(ws);
        }
    };

    // Crossings behind or coincident with a mid-route start:
    //  - strictly behind (< s0 - 1 m): persisting speed limits only;
    //  - coincident with start ([s0 - 1 m, s0 + 1 m] and not emitted as a future
    //    phase boundary): replay evaluates them at/immediately after t0, so apply
    //    their persisting speed limits now and record any soft windows in
    //    spec.start_windows so NLP shortfalls match replay.
    {
        auto in_future_items = [&](const RouteCrossing& rc) {
            if (rc.leg_index == spec.gate_leg && rc.kind != CrossingKind::HoldPassage) return true;
            for (const Item& it : items) {
                if (it.type != Item::Type::Fix && it.type != Item::Type::HoldEntry && it.type != Item::Type::HoldExit) {
                    continue;
                }
                const bool item_is_hold_exit = it.type == Item::Type::HoldExit;
                const bool rc_is_hold = rc.kind == CrossingKind::HoldPassage;
                if (item_is_hold_exit == rc_is_hold && it.leg == rc.leg_index && std::abs(it.s - rc.station) < 1.0) {
                    return true;
                }
            }
            return false;
        };
        for (const RouteCrossing& rc : P.route.crossings()) {
            if (rc.station > s0.station + 1.0) break;
            if (rc.station < s0.station - 1.0) {
                if (rc.kind != CrossingKind::HoldPassage) {
                    persist_at(legs[static_cast<std::size_t>(rc.leg_index)], rc.leg_index);
                }
                continue;
            }
            if (in_future_items(rc)) continue;
            const PlanLeg& leg = legs[static_cast<std::size_t>(rc.leg_index)];
            if (rc.kind != CrossingKind::HoldPassage) persist_at(leg, rc.leg_index);
            if (rc.kind == CrossingKind::HoldPassage && rc.hold_lap < rc.hold_laps) continue;
            PhaseSpec tmp;
            tmp.kind = PhaseKind::Cruise;  // zero altitude inset at the fixed start
            tmp.config.flap_b = s0.flap;
            add_windows(tmp, leg, "", t_start);
            for (WindowSpec& ws : tmp.end_windows) {
                if (ws.soft) spec.start_windows.push_back(std::move(ws));
            }
        }
    }

    auto make_phase = [&](PhaseKind kind, const std::string& to, double t_to, double s_to) {
        PhaseSpec ph;
        ph.kind = kind;
        ph.from = from;
        ph.to = to;
        double fa = flap, fb = flap, ga = gear, gb = gear;
        ph.config = make_phase_config(ac, fa, fb, ga, gb);
        ph.config_name = config_name(ac, flap, gear);
        ph.t_begin_guess = t_from;
        ph.duration_guess = std::max(t_to - t_from, opt.min_steady);
        ph.s_begin_guess = s_from;
        ph.s_end_guess = s_to;
        return ph;
    };

    auto finish_phase = [&](PhaseSpec& ph) {
        const double fa = ph.config.flap_a, fb = ph.config.flap_b, ga = ph.config.gear_a, gb = ph.config.gear_b;
        const double fmax = std::max(fa, fb);
        // Identity.
        std::string base;
        switch (ph.kind) {
            case PhaseKind::Transit: base = "transit[" + ph.to + "]"; break;
            case PhaseKind::Config: base = "config " + ph.config_name + "[" + ph.from + ">" + ph.to + "]"; break;
            default: base = std::string(to_string(ph.kind)) + "[" + ph.from + ">" + ph.to + "]"; break;
        }
        ph.id = base;
        for (int k = 2; used_ids.count(ph.id); ++k) ph.id = base + "#" + std::to_string(k);
        used_ids.insert(ph.id);
        // Bounds.
        if (ph.kind == PhaseKind::Climb) {
            ph.gamma_min = 0.0;
            ph.gamma_max = 12.0 * units::deg;
            ph.level = false;
            ph.level_hp = kNaN;
            ph.ceiling = true;
        } else if (ph.kind == PhaseKind::Cruise || ph.kind == PhaseKind::Hold) {
            ph.gamma_min = -3 * units::deg;
            ph.gamma_max = 3 * units::deg;
            ph.level = true;
            ph.level_hp = ph.kind == PhaseKind::Cruise ? prof.cruise_pressure_altitude : kNaN;
            ph.ceiling = true;
        } else {
            ph.gamma_min = -7 * units::deg;
            ph.gamma_max = 0.0;
        }
        // (A gate with the speedbrake retracted: none on the gate phase's last
        // interval, see ArrivalNlp.)
        ph.speedbrake = (ph.kind == PhaseKind::Descent || ph.kind == PhaseKind::Config || ph.kind == PhaseKind::Transit) &&
                        fmax <= ac.speedbrake_max_flap_detent + 1e-9;
        ph.buffet = fmax < 1e-9;
        ph.buffet_reserve = ph.kind == PhaseKind::Cruise;
        for (const RouteSegment& seg : P.route.segments()) {
            const double lo = std::min(ph.s_begin_guess, ph.s_end_guess) - 5 * units::nm;
            const double hi = std::max(ph.s_begin_guess, ph.s_end_guess) + 5 * units::nm;
            if (seg.kind == SegmentKind::Arc && seg.s_end > lo && seg.s_start < hi) ph.max_bank = ac.bank_max_cmd - opt.bank_backoff;
        }
        ph.min_speed_backoff = opt.placard_backoff;
        // Caps.
        auto cap = [&](std::optional<SpeedCapSpec> c) {
            if (!c) return;
            c->backoff = c->mach ? opt.mach_backoff : opt.placard_backoff;
            c->value -= c->backoff;
            ph.caps.push_back(*c);
        };
        cap(placard_cap(ac, "vmo", ac.vmo, fa, fb));
        cap(placard_cap(ac, "mmo", ac.mmo, fa, fb));
        if (fmax > 1e-9) cap(placard_cap(ac, "vfe", ac.vfe_for_position(fmax), fa, fb));
        if (std::max(ga, gb) > 1e-9) cap(placard_cap(ac, "vle", ac.vle, fa, fb));
        if (gb > ga) cap(placard_cap(ac, "vlo_extend", ac.vlo_extend, fa, fb));
        if (below_limit && prof.speed_limit_ias > 0) {
            // The limit IAS as CAS (the tighter calibration over the phase), floored
            // at every node by Vmin clean + 10 kt (speed_limit_floor).
            SpeedCapSpec c;
            c.id = "speed_limit";
            c.backoff = opt.placard_backoff;
            c.value = std::min(ac.cas_from_ias(prof.speed_limit_ias, fa), ac.cas_from_ias(prof.speed_limit_ias, fb)) -
                      c.backoff;
            c.speed_limit_floor = true;
            ph.caps.push_back(c);
        }
        {
            // Persisting caps, converted for this phase's configuration (an IAS
            // cap's CAS changes with the flap calibration); one constraint name
            // per cap ("#n" for a leg's further caps).
            std::map<int, int> count;
            for (const GuidanceState::SpeedCap& pc : persist) {
                const PlanLeg& l = legs[static_cast<std::size_t>(pc.leg_index)];
                const int k = ++count[pc.leg_index];
                const std::string base_id = "procedure.speed_persistence." + l.id;
                const std::string id = base_id + (k > 1 ? "#" + std::to_string(k) : std::string());
                auto add_persist_cap = [&](std::optional<SpeedCapSpec> c) {
                    if (!c) return;
                    c->backoff = c->mach ? opt.mach_backoff : opt.placard_backoff;
                    c->value -= c->backoff;
                    if (P.soft.speed) {
                        c->soft = true;
                        c->soft_id = base_id;
                        c->tolerance = c->mach ? 1e-4 : 0.05 * units::kt;
                    }
                    ph.caps.push_back(*c);
                };
                add_persist_cap(placard_cap(ac, pc.basis == airdata::SpeedBasis::Mach ? id + " [Mach]" : id,
                                            SpeedPlacard{pc.value, pc.basis}, fa, fb));
                if (pc.basis != airdata::SpeedBasis::Mach && pc.mach < 1e100) {
                    add_persist_cap(
                        placard_cap(ac, id + " [Mach]", SpeedPlacard{pc.mach, airdata::SpeedBasis::Mach}, fa, fb));
                }
            }
        }
        if (ph.kind == PhaseKind::Hold) {
            double lim = kInf;
            const double slo = std::min(ph.s_begin_guess, ph.s_end_guess);
            const double shi = std::max(ph.s_begin_guess, ph.s_end_guess);
            for (const RouteSegment& seg : P.route.segments()) {
                if (seg.s_end > slo + 1.0 && seg.s_start < shi - 1.0 && seg.speed_limit_ias < lim) {
                    lim = seg.speed_limit_ias;
                }
            }
            if (!(lim < 1e100)) {
                const int seg = P.route.segment_at(0.5 * (ph.s_begin_guess + ph.s_end_guess));
                lim = P.route.segments()[static_cast<std::size_t>(seg)].speed_limit_ias;
            }
            if (lim < 1e100) {
                SpeedCapSpec c;
                c.id = "hold_speed";
                c.backoff = opt.placard_backoff;
                c.value = std::min(ac.cas_from_ias(lim, fa), ac.cas_from_ias(lim, fb)) - c.backoff;
                ph.caps.push_back(c);
            }
        }
        if (ph.kind == PhaseKind::Climb && prof.climb_cas > 0) {
            SpeedCapSpec c;
            c.id = "climb_cas";
            c.mach = false;
            c.value = prof.climb_cas;
            ph.caps.push_back(std::move(c));
        }
        if (ph.kind == PhaseKind::Climb && prof.climb_mach > 0) {
            SpeedCapSpec c;
            c.id = "climb_mach";
            c.mach = true;
            c.value = prof.climb_mach;
            ph.caps.push_back(std::move(c));
        }
        if (ph.kind == PhaseKind::Cruise && opt.cruise_mach_hi > 0) {
            SpeedCapSpec c;
            c.id = "cruise_mach";
            c.mach = true;
            c.value = opt.cruise_mach_hi;
            ph.caps.push_back(std::move(c));
        }
        if (ph.kind == PhaseKind::Cruise && opt.cruise_mach_lo > 0) {
            SpeedCapSpec c;
            c.id = "cruise_mach_min";
            c.mach = true;
            c.lower = true;
            c.value = opt.cruise_mach_lo;
            ph.caps.push_back(std::move(c));
        }
        // Duration bounds and mesh.
        double dt = opt.descent_dt;
        int nmin = opt.min_descent;
        switch (ph.kind) {
            case PhaseKind::Climb:
                dt = below_limit ? std::min(opt.climb_dt, 15.0) : opt.climb_dt;
                nmin = opt.min_climb;
                break;
            case PhaseKind::Cruise: dt = opt.cruise_dt; nmin = opt.min_cruise; break;
            case PhaseKind::Hold: dt = opt.hold_dt; nmin = opt.min_hold; break;
            case PhaseKind::Descent: break;
            case PhaseKind::Config: dt = opt.config_dt; nmin = opt.min_config; break;
            case PhaseKind::Transit: break;
        }
        int n = ph.kind == PhaseKind::Transit ? opt.transit_intervals
                                              : std::max(nmin, static_cast<int>(std::ceil(ph.duration_guess / dt)));
        ph.tau = uniform_mesh(n);
        if (ph.kind != PhaseKind::Transit) {
            // Mesh nodes where the dynamics change abruptly, at their native times:
            //  - arcs inside the phase: nodes at the arc ends and arc_intervals (or
            //    more, arc_dt apart) intervals across each, so every transcription resolves the turn's
            //    banked load and drag (a fly-by arc lasts tens of seconds, a cruise
            //    interval 100 s);
            //  - weather slope kinks crossed (a wind layer boundary steps the shear
            //    term of dV/dt): a node at the crossing and kink_node_offset either
            //    side, so the step falls on (or near) an interval boundary.
            std::vector<double> extra;
            const double t0p = ph.t_begin_guess, T = ph.duration_guess;
            auto add_time = [&](double t) {
                if (std::isfinite(t) && T > 0) extra.push_back(std::clamp((t - t0p) / T, 0.0, 1.0));
            };
            const double lo = std::min(ph.s_begin_guess, ph.s_end_guess), hi = std::max(ph.s_begin_guess, ph.s_end_guess);
            if (opt.arc_intervals > 0) {
                for (const RouteSegment& seg : P.route.segments()) {
                    if (seg.kind != SegmentKind::Arc || seg.s_end <= lo || seg.s_start >= hi) continue;
                    const double ta = time_at_station(native, std::max(seg.s_start, lo), t0p);
                    const double tb = time_at_station(native, std::min(seg.s_end, hi), t0p);
                    if (!(tb > ta)) continue;
                    // At least arc_intervals, and no longer than arc_dt: the bank follows
                    // the ground speed, which changes with the wind along a long turn.
                    const int m = std::max(opt.arc_intervals, static_cast<int>(std::ceil((tb - ta) / opt.arc_dt)));
                    for (int i = 0; i <= m; ++i) add_time(ta + (tb - ta) * i / m);
                }
            }
            if (!ph.level && opt.kink_node_offset > 0) {
                for (std::size_t i = 1; i < native.samples.size(); ++i) {
                    const TrajectorySample& a = native.samples[i - 1];
                    const TrajectorySample& b = native.samples[i];
                    if (b.t <= t0p || a.t >= t0p + T) continue;
                    for (const double k : kinks) {
                        if ((a.h_ell - k) * (b.h_ell - k) > 0 || a.h_ell == b.h_ell) continue;
                        const double tc = a.t + (b.t - a.t) * (k - a.h_ell) / (b.h_ell - a.h_ell);
                        for (const double d : {-opt.kink_node_offset, 0.0, opt.kink_node_offset}) add_time(tc + d);
                    }
                }
            }
            if (!extra.empty()) {
                std::vector<double> all = ph.tau;
                all.insert(all.end(), extra.begin(), extra.end());
                std::sort(all.begin(), all.end());
                std::vector<double> tau{0.0};
                const double gap = 0.2 / std::max(1, n * 4);
                for (double v : all) {
                    if (v - tau.back() > gap) tau.push_back(v);
                }
                tau.back() = 1.0;
                ph.tau = std::move(tau);
            }
        }
        ph.max_interval = ph.kind == PhaseKind::Transit ? kInf : opt.max_interval_factor * dt;
        if (ph.kind == PhaseKind::Transit) {
            ph.duration_lb = ph.duration_ub = ph.duration_guess;
        } else {
            // The stabilized phase before the gate (final configuration) has a
            // minimum duration when preceded by a transit; a gate inside a transit
            // would miss the configuration by any timing difference.
            const bool has_prior_transit = std::any_of(
                spec.phases.begin(), spec.phases.end(), [](const PhaseSpec& p) { return p.kind == PhaseKind::Transit; });
            ph.duration_lb = ph.gate && (ph.kind == PhaseKind::Config)
                                 ? (has_prior_transit ? opt.min_final : std::min(opt.min_final, ph.duration_guess))
                                 : opt.min_steady;
            ph.duration_ub = 3.0 * ph.duration_guess + 900.0;
            ph.duration_guess = std::max(ph.duration_guess, ph.duration_lb);
        }
        ph.leg_index = P.route.segments()[static_cast<std::size_t>(P.route.segment_at(std::max(0.0, ph.s_end_guess - 1.0)))]
                           .leg_index;
        spec.phases.push_back(std::move(ph));
    };

    auto steady_kind = [&]() {
        if (holding) return PhaseKind::Hold;
        if (mode == Mode::Climb) return PhaseKind::Climb;
        if (mode == Mode::Cruise) return PhaseKind::Cruise;
        return flap > 1e-9 || gear > 1e-9 ? PhaseKind::Config : PhaseKind::Descent;
    };

    for (const Item& it : items) {
        if (it.t >= t_gate - 1e-9) continue;
        if (it.t < t_from - 1e-6) {
            // Never a phase running backwards in time (or along the route).
            diags.error("nlp.spec.order", "phase boundary " + it.label + " lies before the previous one (" + from + ")",
                        where);
            return std::nullopt;
        }
        if (it.type == Item::Type::Tod && holding) {
            // TOD inside a hold: stay level in the hold and begin descending at its exit.
            mode = Mode::Descent;
            continue;
        }
        if (it.type == Item::Type::Transit) {
            if (it.t > t_from + 1e-6) {
                PhaseSpec ph = make_phase(steady_kind(), it.label, it.t, it.s);
                finish_phase(ph);
            } else if (!spec.phases.empty()) {
                // No steady time before this transit: extend nothing (the previous phase
                // ends where this transit starts).
            }
            from = it.label;
            t_from = it.t;
            s_from = it.s;
            PhaseSpec tr = make_phase(PhaseKind::Transit, it.label, it.t + it.duration,
                                      sample_at(native, it.t + it.duration).station);
            tr.config = make_phase_config(ac, it.flap_a, it.flap_b, it.gear_a, it.gear_b);
            tr.config_name = config_name(ac, it.flap_b, it.gear_b);
            tr.duration_guess = it.duration;
            finish_phase(tr);
            flap = it.flap_b;
            gear = it.gear_b;
            t_from = it.t + it.duration;
            s_from = tr.s_end_guess;
            from = it.label;
            mode = Mode::Descent;
            continue;
        }
        PhaseSpec ph = make_phase(steady_kind(), it.label, it.t, it.s);
        switch (it.type) {
            case Item::Type::Fix:
            case Item::Type::HoldEntry: {
                ph.end = PhaseSpec::End::Station;
                ph.end_station = it.s;
                ph.end_leg = it.leg;
                add_windows(ph, legs[static_cast<std::size_t>(it.leg)], "", it.t);
                break;
            }
            case Item::Type::HoldExit:
                ph.end = PhaseSpec::End::Station;
                ph.end_station = it.s;
                ph.end_leg = it.leg;
                // The hold leg's own restrictions apply at its exit passage (the
                // simulator evaluates none at the intermediate passages).
                add_windows(ph, legs[static_cast<std::size_t>(it.leg)], "", it.t);
                break;
            case Item::Type::Toc:
                ph.end = PhaseSpec::End::PressureAltitude;
                ph.end_altitude = it.end_alt;
                ph.end_setting = phys::p0;
                break;
            case Item::Type::Tod: break;
            case Item::Type::ClimbSpeedRelease:
                ph.end = PhaseSpec::End::BaroAltitude;
                ph.end_altitude = it.end_alt;
                ph.end_setting = P.qnh;
                break;
            case Item::Type::Capture:
                ph.end = PhaseSpec::End::BaroAltitude;
                ph.end_altitude = prof.speed_limit_altitude;
                ph.end_setting = P.qnh;
                break;
            case Item::Type::Transit: break;
        }
        finish_phase(ph);
        from = it.label;
        t_from = it.t;
        s_from = it.s;
        switch (it.type) {
            case Item::Type::Fix:
            case Item::Type::HoldEntry: {
                const PlanLeg& leg = legs[static_cast<std::size_t>(it.leg)];
                persist_at(leg, it.leg);
                if (it.type == Item::Type::HoldEntry) holding = true;
                break;
            }
            case Item::Type::HoldExit: holding = false; break;
            case Item::Type::Toc: mode = Mode::Cruise; break;
            case Item::Type::Tod: mode = Mode::Descent; break;
            case Item::Type::ClimbSpeedRelease: below_limit = false; break;
            case Item::Type::Capture: below_limit = true; break;
            case Item::Type::Transit: break;
        }
    }
    // Last phase: to the gate.
    {
        const std::string gate_label = legs[static_cast<std::size_t>(spec.gate_leg)].fix_ident;
        PhaseSpec ph = make_phase(steady_kind(), gate_label, t_gate, spec.gate_station);
        ph.end = PhaseSpec::End::Station;
        ph.end_station = spec.gate_station;
        ph.end_leg = spec.gate_leg;
        ph.gate = true;
        const PlanLeg& gleg = legs[static_cast<std::size_t>(spec.gate_leg)];
        add_windows(ph, gleg, "", t_gate);
        if (P.gate.altitude) {
            PlanLeg tmp;
            tmp.altitude = *P.gate.altitude;
            tmp.id = gleg.id;
            add_windows(ph, tmp, "gate.altitude", t_gate);
        }
        if (P.gate.speed) {
            PlanLeg tmp;
            tmp.speed = *P.gate.speed;
            tmp.id = "gate";
            const std::size_t before = ph.end_windows.size();
            add_windows(ph, tmp, "", t_gate);
            for (std::size_t i = before; i < ph.end_windows.size(); ++i) ph.end_windows[i].id = "gate.speed";
        }
        finish_phase(ph);
    }

    // Drop the lower cruise Mach bound on any cruise phase that cannot hold it
    // throughout: below the schedule's crossover altitude, where an upper cap
    // in the phase is tighter, next to a hold, on (or immediately after) a turn
    // arc whose bank limit cannot be held at cruise_mach_lo in the local wind,
    // or adjacent to a fix whose speed window forces a slower speed (the upper
    // bound stays).
    std::vector<bool> bank_limited(spec.phases.size(), false);
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        const PhaseSpec& ph = spec.phases[k];
        if (ph.kind != PhaseKind::Cruise || !(ph.max_bank < 1e100) || !(opt.cruise_mach_lo > 0)) continue;
        const double slo = std::min(ph.s_begin_guess, ph.s_end_guess);
        const double shi = std::max(ph.s_begin_guess, ph.s_end_guess);
        for (const RouteSegment& seg : P.route.segments()) {
            if (seg.kind != SegmentKind::Arc || seg.s_end <= slo || seg.s_start >= shi) continue;
            const double a = std::max(seg.s_start, slo), b = std::min(seg.s_end, shi);
            for (int q = 0; q <= 4; ++q) {
                const double s = a + (b - a) * (q / 4.0);
                const double t = time_at_station(native, s, ph.t_begin_guess);
                const TrajectorySample sx = sample_at(native, std::isfinite(t) ? t : ph.t_begin_guess);
                const PathPoint pp = P.route.point_at(s);
                WeatherSample ws;
                P.weather->sample(P.epoch_unix + sx.t, pp.position.lat_deg * units::deg,
                                  pp.position.lon_deg * units::deg, sx.h_ell, ws);
                const double v_lo = opt.cruise_mach_lo * std::sqrt(phys::kappa * phys::R_air * ws.ambient.T);
                const double az = pp.azimuth_deg * units::deg;
                const double wa = ws.wind[0] * std::sin(az) + ws.wind[1] * std::cos(az);
                const double wc = ws.wind[0] * std::cos(az) - ws.wind[1] * std::sin(az);
                const double sd = std::clamp(-wc / std::max(v_lo, 1.0), -0.9, 0.9);
                const double cd = std::sqrt(std::max(1.0 - sd * sd, 1e-6));
                const double gs = v_lo * cd + wa;
                const double h_msl = sx.h_ell - ws.geoid_undulation;
                const double gr = phys::r0_geopotential / (phys::r0_geopotential + h_msl);
                const double g_loc = P.model.gravity_varies_with_height ? phys::g0 * gr * gr : phys::g0;
                const double bank = std::atan(std::abs(pp.curvature) * gs * gs / (g_loc * cd));
                if (bank > ph.max_bank - 1.0 * units::deg) {
                    bank_limited[k] = true;
                    break;
                }
            }
            if (bank_limited[k]) break;
        }
    }
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        PhaseSpec& ph = spec.phases[k];
        if (ph.kind != PhaseKind::Cruise) continue;
        bool drop_min = (k + 1 < spec.phases.size() && spec.phases[k + 1].kind == PhaseKind::Hold) ||
                        (k > 0 && spec.phases[k - 1].kind == PhaseKind::Hold) || bank_limited[k] ||
                        (k > 0 && bank_limited[k - 1]);
        if (!drop_min && opt.cruise_mach_lo > 0 && !std::isnan(ph.level_hp)) {
            const double p_cruise = atmosphere::isa_pressure(ph.level_hp);
            const double cas_lo = airdata::cas_from_mach(opt.cruise_mach_lo, p_cruise);
            const double sched_cas = std::max(prof.climb_cas, prof.descent_cas);
            if (sched_cas > 0 && cas_lo > sched_cas + 1e-6) drop_min = true;
            for (const SpeedCapSpec& c : ph.caps) {
                if (c.lower) continue;
                if (c.id == "cruise_mach" && c.value >= opt.cruise_mach_lo - 1e-6) continue;
                if (c.mach ? c.value < opt.cruise_mach_lo + 1e-6 : c.value < cas_lo + 1e-6) drop_min = true;
            }
            auto window_tighter = [&](const PhaseSpec& q) {
                for (const WindowSpec& w : q.end_windows) {
                    if (w.kind != WindowSpec::Kind::Speed || !(w.upper < 1e100)) continue;
                    if (w.mach ? w.upper < opt.cruise_mach_lo + 1e-6 : w.upper < cas_lo + 1e-6) return true;
                }
                return false;
            };
            if (window_tighter(ph) || (k > 0 && window_tighter(spec.phases[k - 1]))) drop_min = true;
        }
        if (!drop_min) continue;
        ph.caps.erase(std::remove_if(ph.caps.begin(), ph.caps.end(),
                                     [](const SpeedCapSpec& c) { return c.id == "cruise_mach_min"; }),
                      ph.caps.end());
    }
    // Drop climb schedule caps on a climb phase if they conflict with an already-
    // captured cruise pullout, a fix lower speed window, or the successor cruise's
    // minimum Mach.
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        PhaseSpec& ph = spec.phases[k];
        if (ph.kind != PhaseKind::Climb) continue;
        bool drop_cas = k == 0 && s0.mode == VerticalMode::Cruise;
        bool drop_mach = k == 0 && s0.mode == VerticalMode::Cruise;
        auto check_lower_win = [&](const PhaseSpec& q) {
            for (const WindowSpec& w : q.end_windows) {
                if (w.kind != WindowSpec::Kind::Speed || !(w.lower > -1e100)) continue;
                if (w.mach && prof.climb_mach > 0 && w.lower > prof.climb_mach - 1e-6) drop_mach = true;
                if (!w.mach && prof.climb_cas > 0 && w.lower > prof.climb_cas - 1e-6) drop_cas = true;
            }
        };
        check_lower_win(ph);
        if (k > 0) check_lower_win(spec.phases[k - 1]);
        if (k + 1 < spec.phases.size() && spec.phases[k + 1].kind == PhaseKind::Cruise) {
            for (const SpeedCapSpec& c : spec.phases[k + 1].caps) {
                if (c.id == "cruise_mach_min" && prof.climb_mach > 0 && c.value > prof.climb_mach - 1e-6) {
                    drop_mach = true;
                }
            }
        }
        if (drop_cas || drop_mach) {
            ph.caps.erase(std::remove_if(ph.caps.begin(), ph.caps.end(), [&](const SpeedCapSpec& c) {
                              return (drop_cas && c.id == "climb_cas") || (drop_mach && c.id == "climb_mach");
                          }),
                          ph.caps.end());
        }
    }

    // Anchors: the next fixed-station boundary at or after each phase's end.
    {
        std::string label = spec.phases.back().to;
        double station = spec.gate_station;
        for (std::size_t i = spec.phases.size(); i-- > 0;) {
            PhaseSpec& ph = spec.phases[i];
            if (ph.end == PhaseSpec::End::Station) {
                label = ph.to;
                station = ph.end_station;
            }
            ph.anchor_label = label;
            ph.anchor_station = station;
        }
    }
    std::ostringstream os;
    os << spec.phases.size() << " phases, " << spec.total_intervals() << " intervals, start t=" << t_start
       << " s at station " << s0.station / units::nm << " NM";
    spec.note = os.str();
    return spec;
}

}  // namespace strangetide::nlp
