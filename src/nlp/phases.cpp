#include "strangetide/nlp/phases.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

#include "strangetide/atmosphere.hpp"
#include "strangetide/guidance.hpp"
#include "strangetide/nlp/initial_guess.hpp"

namespace strangetide::nlp {

std::string_view to_string(PhaseKind kind) {
    switch (kind) {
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
    return build_surrogates(problem, spec.x0[kS] - 5 * units::nm, spec.gate_station + 5 * units::nm, spec.t0 - 900.0,
                            spec.t0 + 1.5 * dur + 1800.0, options, diags);
}

namespace {

bool is_procedure(const PlanLeg& leg) {
    return leg.source.rfind("STAR", 0) == 0 || leg.source.rfind("APPTR", 0) == 0 || leg.source.rfind("FINAL", 0) == 0 ||
           leg.source.rfind("SID", 0) == 0;
}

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

struct Item {
    enum class Type { Fix, HoldEntry, HoldExit, Tod, Capture, Transit };
    Type type = Type::Fix;
    double t = 0;
    double s = 0;
    std::string label;
    int leg = -1;
    // Transit
    double flap_a = 0, flap_b = 0, gear_a = 0, gear_b = 0, duration = 0;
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
    if (std::isnan(t_start)) {
        t_start = 0;
        for (const EventRecord& e : native.events) {
            if (e.kind == "mode" && e.detail.rfind("CRUISE", 0) == 0) {
                t_start = e.t;
                break;
            }
        }
    }
    const TrajectorySample s0 = sample_at(native, t_start);
    spec.t0 = t_start;
    spec.x0 = {s0.station, s0.h_ell, s0.tas, s0.mass};
    spec.flap0 = s0.flap;
    spec.gear0 = s0.gear;
    if (t_start > 0) spec.start_label = "T+" + std::to_string(static_cast<long>(std::lround(t_start)));

    double t_gate = native.t_end;
    for (const CrossingRecord& c : native.crossings) {
        if (c.leg_index == spec.gate_leg && c.kind != CrossingKind::HoldPassage) t_gate = c.t;
    }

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
    // Last hold passage per hold leg (its exit).
    std::map<int, const CrossingRecord*> hold_exit;
    for (const CrossingRecord& c : native.crossings) {
        if (c.kind == CrossingKind::HoldPassage && c.t > t_start + 1e-6) hold_exit[c.leg_index] = &c;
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
    for (const CrossingRecord& c : native.crossings) {
        if (c.t <= t_start + 1e-6 || c.leg_index == spec.gate_leg) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (c.kind == CrossingKind::HoldPassage) {
            if (hold_exit[c.leg_index] == &c) {
                items.push_back({Item::Type::HoldExit, c.t, route_station(c), leg.fix_ident + "/exit", c.leg_index});
            }
            continue;
        }
        const bool restricted = !altitude_windows(leg).empty() || !speed_windows(leg).empty() || leg.rta.has_value();
        const bool hold_next = static_cast<std::size_t>(c.leg_index) + 1 < legs.size() &&
                               legs[static_cast<std::size_t>(c.leg_index) + 1].hold.has_value();
        if (hold_next) {
            items.push_back({Item::Type::HoldEntry, c.t, route_station(c), leg.fix_ident, c.leg_index});
        } else if (restricted || leg.clears_speed_limits) {
            items.push_back({Item::Type::Fix, c.t, route_station(c), leg.fix_ident, c.leg_index});
        }
    }
    // Speed-limit capture (descending through the limit altitude, QNH).
    if (prof.speed_limit_ias > 0) {
        for (std::size_t i = 1; i < native.samples.size(); ++i) {
            const TrajectorySample& a = native.samples[i - 1];
            const TrajectorySample& b = native.samples[i];
            if (b.t <= t_start || b.t < t_tod) continue;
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
    // Configuration steps: each a sequence of single-detent transits.
    {
        const ConfigSequence* seq = prof.config_sequence >= 0 &&
                                            prof.config_sequence < static_cast<int>(P.config_sequences.size())
                                        ? &P.config_sequences[static_cast<std::size_t>(prof.config_sequence)]
                                        : nullptr;
        std::vector<Item> transits;
        double flap = s0.flap, gear = s0.gear;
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
        // previous arrival plus the shortest steady phase), never inside a fix
        // window, and the whole sequence ends before the gate.
        double tail = 0;
        for (const Item& it : transits) tail += it.duration + opt.min_steady;
        double prev_end = t_start;
        for (Item& it : transits) {
            if (std::isnan(it.t)) it.t = t_gate - tail;
            it.t = std::max(it.t, prev_end + (prev_end > t_start ? opt.min_steady : 0.0));
            for (const Item& other : items) {
                if (other.t > it.t - 1e-6 && other.t < it.t + it.duration + 1e-6) it.t = other.t + opt.min_steady;
            }
            prev_end = it.t + it.duration;
            tail -= it.duration + opt.min_steady;
        }
        // Compress backwards if the sequence overruns the gate.
        double limit = t_gate - opt.min_steady;
        for (std::size_t i = transits.size(); i-- > 0;) {
            Item& it = transits[i];
            if (it.t + it.duration > limit) it.t = limit - it.duration;
            limit = it.t - opt.min_steady;
        }
        for (Item& it : transits) {
            it.s = sample_at(native, it.t).station;
            items.push_back(it);
        }
    }
    std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.t < b.t; });

    // ---- phases ----
    enum class Mode { Cruise, Descent };
    Mode mode = tod_before_start ? Mode::Descent : Mode::Cruise;
    bool holding = false;
    double flap = s0.flap, gear = s0.gear;
    bool below_limit = prof.speed_limit_ias > 0 && s0.qnh_altitude < prof.speed_limit_altitude;
    std::vector<SpeedCapSpec> persist;  // persisting procedure caps
    // Caps of crossings behind the start still apply (simulator: "crossings behind a
    // mid-route start still apply their persisting limits").
    std::string from = spec.start_label;
    double t_from = t_start, s_from = s0.station;
    std::set<std::string> used_ids;

    auto add_windows = [&](PhaseSpec& ph, const PlanLeg& leg, const std::string& prefix, double t_cross) {
        const TrajectorySample sx = sample_at(native, t_cross);
        const double p_cross = atmosphere::isa_pressure(sx.pressure_altitude);
        const double flap_x = ph.config.flap_b;
        int n = 0;
        for (const AltitudeWindow* w : altitude_windows(leg)) {
            WindowSpec ws;
            ws.kind = WindowSpec::Kind::Altitude;
            ws.id = prefix.empty() ? "alt." + leg.id + (n ? "#" + std::to_string(n + 1) : std::string()) : prefix;
            ++n;
            const double tol = std::max(1.0 * units::ft, w->tolerance);
            const double inset = opt.window_altitude_inset;
            ws.lower = w->has_lower() ? w->lower - tol + inset : -kInf;
            ws.upper = w->has_upper() ? w->upper + tol - inset : kInf;
            if (ws.lower > ws.upper) ws.lower = ws.upper = 0.5 * (ws.lower + ws.upper);
            ws.datum = w->datum;
            ws.setting = w->altimeter_setting;
            ws.published = w->published;
            ph.end_windows.push_back(ws);
        }
        n = 0;
        for (const SpeedWindow* w : speed_windows(leg)) {
            const std::string id = "speed." + leg.id + (n ? "#" + std::to_string(n + 1) : std::string());
            ++n;
            auto emit = [&](const std::optional<SpeedBound>& b, bool upper) {
                if (!b) return;
                WindowSpec ws;
                ws.kind = WindowSpec::Kind::Speed;
                ws.id = id;
                ws.published = w->published;
                double v = b->value;
                switch (b->basis) {
                    case airdata::SpeedBasis::Mach: ws.mach = true; break;
                    case airdata::SpeedBasis::IAS: v = ac.cas_from_ias(v, flap_x); break;
                    case airdata::SpeedBasis::CAS: break;
                    default:
                        diags.warning("nlp.spec.speed_basis", "speed window basis not modelled in the NLP (replay checks it)",
                                      id);
                        return;
                }
                const double tol = w->tolerance_for(b->basis);
                const double in = ws.mach ? opt.window_mach_inset : opt.window_speed_inset;
                if (upper) ws.upper = v + tol - in; else ws.lower = v - tol + in;
                ph.end_windows.push_back(ws);
            };
            emit(w->lower_at(p_cross), false);
            emit(w->upper_at(p_cross), true);
        }
        if (leg.rta && prefix.empty()) {
            const TimeWindow& w = *leg.rta;
            WindowSpec ws;
            ws.kind = WindowSpec::Kind::Time;
            ws.id = "rta." + leg.id;
            ws.lower = w.has_earliest() ? w.earliest_met() : -kInf;
            ws.upper = w.has_latest() ? w.latest_met() : kInf;
            const double inset = opt.window_time_inset;
            if (ws.upper - ws.lower > 2 * inset) {
                if (w.has_earliest()) ws.lower += inset;
                if (w.has_latest()) ws.upper -= inset;
            }
            ws.published = w.published;
            ph.end_windows.push_back(ws);
        }
    };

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
        if (ph.kind == PhaseKind::Cruise || ph.kind == PhaseKind::Hold) {
            ph.gamma_min = -3 * units::deg;
            ph.gamma_max = 3 * units::deg;
            ph.level = true;
            ph.level_hp = ph.kind == PhaseKind::Cruise ? prof.cruise_pressure_altitude : kNaN;
            ph.ceiling = true;
        } else {
            ph.gamma_min = -7 * units::deg;
            ph.gamma_max = 0.0;
        }
        ph.speedbrake = (ph.kind == PhaseKind::Descent || ph.kind == PhaseKind::Config || ph.kind == PhaseKind::Transit) &&
                        fmax <= ac.speedbrake_max_flap_detent + 1e-9;
        ph.buffet = fmax < 1e-9;
        ph.buffet_reserve = ph.kind == PhaseKind::Cruise;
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
            // max(limit IAS, Vmin clean + 10 kt) at the phase's first state (CAS).
            const TrajectorySample sx = sample_at(native, ph.t_begin_guess);
            const NlpX xs = {sx.station, sx.h_ell, sx.tas, sx.mass};
            StageContext ctx;
            const StateVector X = full_state(P, sx.t, xs, sx.gamma_deg * units::deg, sx.thrust, fa, 0.0, ga);
            prepare_stage(sx.t, X, P.epoch_unix, ac, *P.weather, P.model, ctx);
            SpeedCapSpec c;
            c.id = "speed_limit";
            c.backoff = opt.placard_backoff;
            c.value = effective_speed_limit_cas(ctx, ac, prof) - c.backoff;
            ph.caps.push_back(c);
        }
        for (SpeedCapSpec c : persist) {
            c.backoff = c.mach ? opt.mach_backoff : opt.placard_backoff;
            c.value -= c.backoff;
            ph.caps.push_back(c);
        }
        if (ph.kind == PhaseKind::Hold) {
            const int seg = P.route.segment_at(0.5 * (ph.s_begin_guess + ph.s_end_guess));
            const double lim = P.route.segments()[static_cast<std::size_t>(seg)].speed_limit_ias;
            if (lim < 1e100) {
                SpeedCapSpec c;
                c.id = "hold_speed";
                c.backoff = opt.placard_backoff;
                c.value = std::min(ac.cas_from_ias(lim, fa), ac.cas_from_ias(lim, fb)) - c.backoff;
                ph.caps.push_back(c);
            }
        }
        if (ph.kind == PhaseKind::Cruise && opt.cruise_mach_hi > 0) {
            ph.caps.push_back({"cruise_mach", true, false, opt.cruise_mach_hi});
            ph.caps.push_back({"cruise_mach_min", true, true, opt.cruise_mach_lo});
        }
        // Duration bounds and mesh.
        double dt = opt.descent_dt;
        int nmin = opt.min_descent;
        switch (ph.kind) {
            case PhaseKind::Cruise: dt = opt.cruise_dt; nmin = opt.min_cruise; break;
            case PhaseKind::Hold: dt = opt.hold_dt; nmin = opt.min_hold; break;
            case PhaseKind::Descent: break;
            case PhaseKind::Config: dt = opt.config_dt; nmin = opt.min_config; break;
            case PhaseKind::Transit: break;
        }
        int n = ph.kind == PhaseKind::Transit ? opt.transit_intervals
                                              : std::max(nmin, static_cast<int>(std::ceil(ph.duration_guess / dt)));
        ph.tau = uniform_mesh(n);
        if (ph.kind == PhaseKind::Transit) {
            ph.duration_lb = ph.duration_ub = ph.duration_guess;
        } else {
            // The stabilized phase before the gate (final configuration) has a
            // minimum duration; a gate inside a transit would miss the
            // configuration by any timing difference.
            ph.duration_lb = ph.gate && (ph.kind == PhaseKind::Config) ? opt.min_final : opt.min_steady;
            ph.duration_ub = 3.0 * ph.duration_guess + 900.0;
            ph.duration_guess = std::max(ph.duration_guess, ph.duration_lb);
        }
        ph.leg_index = P.route.segments()[static_cast<std::size_t>(P.route.segment_at(std::max(0.0, ph.s_end_guess - 1.0)))]
                           .leg_index;
        spec.phases.push_back(std::move(ph));
    };

    auto steady_kind = [&]() {
        if (holding) return PhaseKind::Hold;
        if (mode == Mode::Cruise) return PhaseKind::Cruise;
        return flap > 1e-9 || gear > 1e-9 ? PhaseKind::Config : PhaseKind::Descent;
    };

    for (const Item& it : items) {
        if (it.t >= t_gate - 1e-9) continue;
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
                break;
            case Item::Type::Tod: break;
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
                if (leg.clears_speed_limits) persist.clear();
                if ((prof.persist_procedure_speed_limits && is_procedure(leg)) || prof.persist_all_speed_limits ||
                    leg.speed_persists) {
                    for (const SpeedWindow* w : speed_windows(leg)) {
                        if (w->has_upper()) {
                            std::optional<SpeedCapSpec> c = placard_cap(ac, "procedure.speed_persistence." + leg.id,
                                                                        SpeedPlacard{w->upper, w->basis}, flap, flap);
                            if (c) persist.push_back(*c);
                        }
                        if (w->has_mach_upper()) {
                            persist.push_back({"procedure.speed_persistence." + leg.id + " [Mach]", true, false,
                                               w->mach_upper});
                        }
                    }
                }
                if (it.type == Item::Type::HoldEntry) holding = true;
                break;
            }
            case Item::Type::HoldExit: holding = false; break;
            case Item::Type::Tod: mode = Mode::Descent; break;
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

    // A cruise phase next to a hold decelerates to (or accelerates from) the
    // holding speed: its lower cruise Mach bound is dropped (the upper stays).
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        PhaseSpec& ph = spec.phases[k];
        if (ph.kind != PhaseKind::Cruise) continue;
        const bool next_hold = k + 1 < spec.phases.size() && spec.phases[k + 1].kind == PhaseKind::Hold;
        const bool prev_hold = k > 0 && spec.phases[k - 1].kind == PhaseKind::Hold;
        if (!next_hold && !prev_hold) continue;
        ph.caps.erase(std::remove_if(ph.caps.begin(), ph.caps.end(),
                                     [](const SpeedCapSpec& c) { return c.id == "cruise_mach_min"; }),
                      ph.caps.end());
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
