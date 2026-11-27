#include "strangetide/optimizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <sstream>

#include "strangetide/atmosphere.hpp"

namespace strangetide {

std::string_view to_string(OptimizationOutcome outcome) {
    switch (outcome) {
        case OptimizationOutcome::VerifiedFeasible: return "verified_feasible";
        case OptimizationOutcome::InvalidInput: return "invalid_input";
        case OptimizationOutcome::DemonstrablyUnreachable: return "demonstrably_unreachable";
        case OptimizationOutcome::SearchExhausted: return "search_exhausted";
    }
    return "?";
}

double earliest_arrival_bound(double distance, double gs_max) { return distance / gs_max; }

std::optional<double> ground_speed_bound(const Problem& P, std::string* reason) {
    auto skip = [&](const char* why) -> std::optional<double> {
        if (reason) *reason = why;
        return std::nullopt;
    };
    const auto* col = dynamic_cast<const ColumnWeather*>(P.weather.get());
    if (!col) return skip("the weather model admits no certified wind bound; set OptimizerSettings::ground_speed_bound");
    if (col->has_linear_field()) {
        return skip("the column has an unbounded linear wind field; set OptimizerSettings::ground_speed_bound");
    }
    const AircraftModel& ac = P.aircraft;

    // Largest CAS the VMO placard admits in any configuration (an IAS placard
    // through every detent's calibration; linear interpolation between detents
    // stays below the larger end). Slack covers the margin tolerance.
    double vmo_cas = kInf;
    if (ac.vmo.basis == airdata::SpeedBasis::CAS) {
        vmo_cas = ac.vmo.value;
    } else if (ac.vmo.basis == airdata::SpeedBasis::IAS) {
        vmo_cas = ac.cas_from_ias(ac.vmo.value, 0.0);
        for (int d = 1; d < ac.detent_count(); ++d) vmo_cas = std::max(vmo_cas, ac.cas_from_ias(ac.vmo.value, d));
    }
    if (vmo_cas < kInf) vmo_cas += 1.0 * units::kt;
    const double mmo = ac.mmo.basis == airdata::SpeedBasis::Mach ? ac.mmo.value + 1e-3 : kInf;
    if (!(vmo_cas < kInf) && !(mmo < kInf)) return skip("no VMO/MMO placard in a supported basis");

    // TAS bound per 100 m band from the band's lowest pressure (top) and highest
    // temperature (an end: temperature is piecewise linear with no interior
    // maximum below 20 km). TAS at fixed CAS or Mach grows as p falls and T rises.
    const atmosphere::AtmosphereColumn& column = col->column();
    const double p_ceiling = atmosphere::isa_pressure(ac.max_operating_pressure_altitude + 500.0 * units::ft);
    double tas_max = 0;
    const double dz = 100.0;
    for (double z = -1000.0;; z += dz) {
        const atmosphere::Ambient lo = column.at_geometric(z);
        if (lo.p < p_ceiling) break;
        const atmosphere::Ambient hi = column.at_geometric(z + dz);
        const double T = std::max(lo.T, hi.T);
        const double a = atmosphere::ambient_from_pT(hi.p, T).a;
        const double tas_vmo = vmo_cas < kInf ? airdata::tas_from_cas(vmo_cas, hi.p, T) : kInf;
        const double tas_mmo = mmo < kInf ? mmo * a : kInf;
        tas_max = std::max(tas_max, std::min(tas_vmo, tas_mmo));
        if (z > 30000.0) break;
    }
    // The wind is a convex combination of adjacent knots (constant outside).
    double wind_max = 0;
    for (const WindLayer& l : col->profile()) wind_max = std::max(wind_max, std::hypot(l.east, l.north));
    return tas_max + wind_max;
}

double distance_lower_bound(const CompiledRoute& route, double s_from, double s_to, double offset) {
    double d = s_to - s_from;
    for (const RouteSegment& seg : route.segments()) {
        const double lo = std::max(seg.s_start, s_from);
        const double hi = std::min(seg.s_end, s_to);
        if (hi <= lo) continue;
        const double k = std::abs(seg.curvature());
        if (k <= 0) continue;
        d -= (hi - lo) * std::min(offset * k, 1.0);  // swept angle x inside offset (capped at the radius)
    }
    return std::max(0.0, d);
}

std::optional<UnreachableProof> prove_rta_unreachable(const Problem& P, double gs_max) {
    if (!(gs_max > 0)) return std::nullopt;
    const PathProjection p0 = P.route.nearest(P.initial.position);
    const double s0 = p0.station;
    const auto& legs = P.route.plan().legs;
    const int gate_leg = P.gate.leg_index >= 0 ? P.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* gc = P.route.crossing_for_leg(gate_leg);
    const double s_gate = gc ? gc->station : P.route.length();
    // Any feasible path stays inside its corridor; the start may be further out.
    double offset = std::abs(p0.cross_track);
    for (const RouteSegment& seg : P.route.segments()) offset = std::max(offset, seg.corridor_half_width);
    offset += 100.0;

    std::set<int> seen;
    for (const RouteCrossing& c : P.route.crossings()) {  // in station order: the first is the earliest passage
        if (c.station > s_gate + 1.0) break;              // beyond the gate the run has ended
        if (!seen.insert(c.leg_index).second) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (!leg.rta || !leg.rta->has_latest()) continue;
        const double dist = distance_lower_bound(P.route, s0, c.station, offset);
        if (dist <= 0) continue;
        const double t_min = earliest_arrival_bound(dist, gs_max);
        if (t_min > leg.rta->latest) {
            std::ostringstream os;
            os.setf(std::ios::fixed);
            os.precision(2);
            os << "RTA at " << c.fix_ident << " is unreachable: at least " << dist / units::nm
               << " NM must be flown (centreline " << (c.station - s0) / units::nm << " NM less "
               << offset / units::nm << " NM corridor on every turn) at no more than " << gs_max / units::kt
               << " kt ground speed, which needs " << t_min << " s, but the window closes at " << leg.rta->latest
               << " s";
            return UnreachableProof{"rta." + leg.id, os.str()};
        }
    }
    return std::nullopt;
}

double estimate_tod_station(const Problem& P, const ProfileParams& params) {
    const auto& legs = P.route.plan().legs;
    const int gate_leg = P.gate.leg_index >= 0 ? P.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* gc = P.route.crossing_for_leg(gate_leg);
    const double s_gate = gc ? gc->station : P.route.length();
    double gate_alt = 3000 * units::ft;
    if (P.gate.altitude && P.gate.altitude->has_lower()) gate_alt = P.gate.altitude->lower;

    // Backward distance needed to get from cruise down to `h` at station `s`:
    // idle descent at about 3 NM per 1000 ft, scaled by the along-track wind at
    // mid-descent altitude on the local course.
    auto needed_tod = [&](double s, double h, double extra) {
        const double dh_ft = std::max(0.0, (params.cruise_pressure_altitude - h) / units::ft);
        double dist = (dh_ft / 1000.0 * 3.0) * units::nm + extra;
        const PathPoint pp = P.route.point_at(std::max(0.0, s - 1.0));
        WeatherSample smp;
        const double z_mid = atmosphere::geometric_from_geopotential(0.5 * (params.cruise_pressure_altitude + h));
        P.weather->sample(P.epoch_unix, pp.position.lat_deg * units::deg, pp.position.lon_deg * units::deg, z_mid,
                          smp);
        const double az = pp.azimuth_deg * units::deg;
        const double w_along = smp.wind[0] * std::sin(az) + smp.wind[1] * std::cos(az);
        const double v_avg = 140.0;  // m/s, representative descent TAS
        dist *= std::max(0.5, (v_avg + w_along) / v_avg);
        return s - dist;
    };
    // The gate plus a deceleration allowance ...
    double tod = needed_tod(s_gate, gate_alt, 12.0 * units::nm);
    // ... and every "at or below" restriction before it (the most restrictive wins).
    for (const RouteCrossing& c : P.route.crossings()) {
        if (c.station >= s_gate) break;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        for (const AltitudeWindow* w : altitude_windows(leg)) {
            if (!w->has_upper() || w->upper >= params.cruise_pressure_altitude) continue;
            tod = std::min(tod, needed_tod(c.station, w->upper, 4.0 * units::nm));
        }
    }
    return tod;
}

double pressure_altitude_of(const Problem& P, double value, AltitudeDatum datum, double setting) {
    switch (datum) {
        case AltitudeDatum::PressureAltitude: return value;
        case AltitudeDatum::Qnh: return atmosphere::pressure_altitude(atmosphere::pressure_at_baro_altitude(value, setting));
        case AltitudeDatum::Msl:
        case AltitudeDatum::Ellipsoidal: break;
    }
    if (!P.weather) return value;
    const double lat = P.initial.position.lat_deg * units::deg, lon = P.initial.position.lon_deg * units::deg;
    WeatherSample s;
    P.weather->sample(P.epoch_unix, lat, lon, 0.0, s);
    const double h_ell = datum == AltitudeDatum::Msl ? value + s.geoid_undulation : value;
    P.weather->sample(P.epoch_unix, lat, lon, h_ell, s);
    return atmosphere::pressure_altitude(s.ambient.p);
}

bool descent_required(const Problem& P, const ProfileParams& params) {
    if (!P.gate.altitude || !P.gate.altitude->has_upper()) return false;
    const AltitudeWindow& w = *P.gate.altitude;
    return pressure_altitude_of(P, w.upper, w.datum, w.altimeter_setting) <
           params.cruise_pressure_altitude - 300 * units::ft;
}

bool configuration_required(const Problem& P) { return P.gate.min_flap_detent > 0 || P.gate.gear_down; }

namespace {

double gate_station_of(const Problem& P) {
    const auto& legs = P.route.plan().legs;
    const int gate_leg = P.gate.leg_index >= 0 ? P.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* gc = P.route.crossing_for_leg(gate_leg);
    return gc ? gc->station : P.route.length();
}

}  // namespace

VerticalPlan plan_vertical_profile(const Problem& P, const ProfileParams& params, bool auto_cruise,
                                   double decel_distance, double tod_early) {
    VerticalPlan v;
    const double s0 = P.route.nearest(P.initial.position).station;
    const double s_gate = gate_station_of(P);
    const double dist_nm = std::max(0.0, s_gate - s0) / units::nm;
    const double h0 = pressure_altitude_of(P, P.initial.altitude, P.initial.altitude_datum,
                                           P.initial.altitude_datum == AltitudeDatum::Qnh ? P.qnh : phys::p0);
    std::ostringstream note;
    v.cruise_pressure_altitude = params.cruise_pressure_altitude;
    // The initial vertical speed tells the phase: climbing (> +300 fpm) climbs to
    // the planned level; level or descending stays at (or descends from) the
    // initial level.
    const double vs = P.initial.vertical_speed.value_or(0.0);
    const bool climbing = vs > 300 * units::fpm;
    const bool descending = vs < -300 * units::fpm;
    if (auto_cruise && !climbing) {
        v.cruise_pressure_altitude = h0;
        note << (descending ? "descending start: no climb, " : "level start: ") << "cruise at the initial level "
             << std::lround(h0 / units::ft) << " ft";
    } else if (auto_cruise) {
        const double ceiling = P.aircraft.max_operating_pressure_altitude - 2000 * units::ft;
        double h = std::min(35000 * units::ft, ceiling);
        ProfileParams probe = params;
        probe.cruise_pressure_altitude = h;
        if (descent_required(P, probe)) {
            const AltitudeWindow& w = *P.gate.altitude;
            const double h_end = pressure_altitude_of(P, w.upper, w.datum, w.altimeter_setting);
            // (h - h0) 2.5 NM/kft + (h - h_end) 3 NM/kft <= distance - 15 NM (deceleration and margins)
            const double h_fit_ft = ((dist_nm - 15.0) * 1000.0 + 2.5 * h0 / units::ft + 3.0 * h_end / units::ft) / 5.5;
            h = std::min(h, h_fit_ft * units::ft);
        }
        h = std::floor(h / (1000 * units::ft)) * 1000 * units::ft;
        if (h < h0 + 500 * units::ft) {
            h = h0;  // no room (or no need) to climb: stay at the initial level
            note << "cruise at the initial level " << std::lround(h0 / units::ft) << " ft";
        } else {
            note << "cruise level FL" << std::lround(h / units::ft / 100.0);
        }
        v.cruise_pressure_altitude = h;
    }
    ProfileParams p = params;
    p.cruise_pressure_altitude = v.cruise_pressure_altitude;
    v.descent = descent_required(P, p);
    if (v.descent) {
        // A start past the estimated top of descent descends at once; an earlier
        // one (even if descending) levels off and waits for the path, as VNAV does.
        v.tod_station = std::max(s0, estimate_tod_station(P, p) - tod_early);
        if (v.tod_station <= s0 + 1.0) {
            note << (note.tellp() > 0 ? "; " : "") << "descent from the start";
        } else {
            note << (note.tellp() > 0 ? "; " : "") << "TOD " << (s_gate - v.tod_station) / units::nm
                 << " NM before the end";
        }
    } else {
        note << (note.tellp() > 0 ? "; " : "") << "no descent before the end";
    }
    if (configuration_required(P)) {
        v.decel_station = std::max(s0, s_gate - decel_distance);
    }
    v.note = note.str();
    return v;
}

namespace {

using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

struct Eval {
    ProfileParams params;
    Trajectory traj;
};

bool satisfied_except(const Trajectory& t, bool skip_altitude, bool skip_time) {
    if (!t.reached_gate()) return false;
    for (const MarginRecord& m : t.margins) {
        if (skip_altitude && m.kind == "altitude") continue;
        if (skip_time && m.kind == "time") continue;
        if (!m.satisfied()) return false;
    }
    return true;
}

bool inner_ok(const Trajectory& t) { return satisfied_except(t, true, true); }
bool descent_ok(const Trajectory& t) { return satisfied_except(t, false, true); }
bool rta_ok(const Trajectory& t) {
    for (const MarginRecord& m : t.margins) {
        if (m.kind == "time" && !m.satisfied()) return false;
    }
    return true;
}

double rta_margin(const Trajectory& t) {
    double worst = kInf;
    for (const MarginRecord& m : t.margins) {
        if (m.kind == "time" && m.evaluated) worst = std::min(worst, m.margin);
    }
    return worst;
}

double closeness(const Trajectory& t) {
    const MarginRecord* w = t.worst_margin();
    if (!t.reached_gate()) return -1e9;
    return w ? w->margin + w->tolerance : 0.0;
}

// Signed residual of one RTA window at the leg's first crossing: > 0 late, < 0 early, 0 inside.
std::optional<double> rta_residual(const Trajectory& t, int leg_index, const TimeWindow& w) {
    for (const CrossingRecord& c : t.crossings) {
        if (c.leg_index != leg_index) continue;
        if (w.has_latest() && c.t > w.latest) return c.t - w.latest;
        if (w.has_earliest() && c.t < w.earliest) return c.t - w.earliest;
        return 0.0;
    }
    return std::nullopt;
}

bool same_crossing_sequence(const Trajectory& a, const Trajectory& b) {
    if (a.crossings.size() != b.crossings.size()) return false;
    for (std::size_t i = 0; i < a.crossings.size(); ++i) {
        if (a.crossings[i].leg_index != b.crossings[i].leg_index || a.crossings[i].kind != b.crossings[i].kind) {
            return false;
        }
    }
    return true;
}

std::vector<double> linspace(double a, double b, int n) {
    std::vector<double> v;
    if (n <= 1 || b - a < 1.0) {
        v.push_back(a);
        return v;
    }
    for (int i = 0; i < n; ++i) v.push_back(a + (b - a) * i / static_cast<double>(n - 1));
    return v;
}

class Search {
public:
    Search(const Problem& P, const OptimizerSettings& S, OptimizationResult& R, Clock::time_point start)
        : P_(P), S_(S), R_(R), start_(start) {
        const auto& legs = P_.route.plan().legs;
        const int gate_leg = P_.gate.leg_index >= 0 ? P_.gate.leg_index : static_cast<int>(legs.size()) - 1;
        const RouteCrossing* gc = P_.route.crossing_for_leg(gate_leg);
        s_gate_ = gc ? gc->station : P_.route.length();
        s_start_ = P_.route.nearest(P_.initial.position).station;
        search_budget_ = S_.time_budget * std::clamp(1.0 - S_.verification_reserve, 0.05, 1.0);
    }

    // The search phase stops early enough to leave the verification reserve.
    bool out_of_time() const { return seconds_since(start_) > search_budget_; }
    double remaining() const { return std::max(0.0, S_.time_budget - seconds_since(start_)); }

    Trajectory run(const ProfileParams& p) {
        ++R_.rollouts;
        SimSettings s = S_.rollout;
        s.max_wall_time = std::min(s.max_wall_time, std::max(0.5, remaining()));
        return simulate(P_, p, s);
    }

    // Latest feasible value of `field` above a feasible evaluation, below `hi`
    // (an infeasible sample): bisection inside a bracket the sampling established.
    Eval bisect_latest(Eval lo_eval, double ProfileParams::*field, double hi, bool (*ok)(const Trajectory&)) {
        double lo = lo_eval.params.*field;
        ProfileParams p = lo_eval.params;
        while (hi - lo > S_.station_tolerance && !out_of_time()) {
            const double mid = 0.5 * (lo + hi);
            p.*field = mid;
            Trajectory t = run(p);
            if (ok(t)) {
                lo = mid;
                lo_eval = Eval{p, std::move(t)};
            } else {
                hi = mid;
            }
        }
        return lo_eval;
    }

    // Latest deceleration onset in [lo, hi] meeting the gate speed/configuration
    // and envelope, assuming one monotone region (used only as a fallback and for
    // local refinement around an already feasible point).
    std::optional<Eval> solve_decel(ProfileParams p, double lo, double hi) {
        p.decel_station = hi;
        Trajectory t_hi = run(p);
        if (inner_ok(t_hi)) return Eval{p, std::move(t_hi)};
        p.decel_station = lo;
        Trajectory t_lo = run(p);
        if (!inner_ok(t_lo)) {
            note_closest(p, t_lo);
            return std::nullopt;
        }
        return bisect_latest(Eval{p, std::move(t_lo)}, &ProfileParams::decel_station, hi, inner_ok);
    }

    // Golden section on the objective below the latest feasible TOD: with drag
    // management a later TOD can stay feasible by dumping energy, so the latest
    // feasible one is not necessarily the fuel optimum.
    void golden_tod(Eval& best, double tod_floor) {
        const double t_star = best.params.tod_station;
        double a = std::max(tod_floor, t_star - S_.bounds.tod_refine_window);
        double b = t_star;
        if (b - a <= 2.0 * S_.station_tolerance) return;
        const double phi = 0.5 * (std::sqrt(5.0) - 1.0);
        const ProfileParams base = best.params;
        auto eval_at = [&](double tod) {
            ProfileParams q = base;
            q.tod_station = tod;
            Trajectory t = run(q);
            const double J = descent_ok(t) ? t.objective : kInf;
            if (J < best.traj.objective) best = Eval{q, std::move(t)};
            return J;
        };
        double x1 = b - phi * (b - a), x2 = a + phi * (b - a);
        double f1 = eval_at(x1), f2 = eval_at(x2);
        while (b - a > 2.0 * S_.station_tolerance && !out_of_time()) {
            if (f1 <= f2) {
                b = x2;
                x2 = x1;
                f2 = f1;
                x1 = b - phi * (b - a);
                f1 = eval_at(x1);
            } else {
                a = x1;
                x1 = x2;
                f1 = f2;
                x2 = a + phi * (b - a);
                f2 = eval_at(x2);
            }
        }
    }

    // Best schedule (TOD, deceleration onset) for fixed Mach and sequence meeting
    // every constraint except RTA windows.
    std::optional<Eval> solve_descent(ProfileParams p) {
        const DecisionBounds& B = S_.bounds;
        if (!descent_required(P_, p)) return solve_without_descent(p);
        const double decel_hi = s_gate_ - B.decel_min_distance;
        const double decel_lo = std::min(decel_hi, std::max(s_start_, s_gate_ - B.decel_max_distance));
        const double gap = 2 * units::nm;
        const double est = estimate_tod_station(P_, p);
        // The route start is a legal top of descent (short routes, starts already in descent).
        const double tod_lo = std::clamp(est - B.tod_window, s_start_, std::max(s_start_, decel_hi - gap));
        const double tod_hi = std::max(tod_lo, std::min(est + 0.5 * B.tod_window, decel_hi - gap));

        // 1. Joint sampling of the TOD x deceleration domain.
        const std::vector<double> tods = linspace(tod_lo, tod_hi, B.tod_grid);
        const std::vector<double> decels = linspace(decel_lo, decel_hi, B.decel_grid);
        const std::size_t nT = tods.size(), nD = decels.size();
        std::vector<std::optional<Eval>> grid(nT * nD);
        auto at = [&](std::size_t i, std::size_t j) -> std::optional<Eval>& { return grid[i * nD + j]; };
        auto valid = [&](std::size_t i, std::size_t j) { return i == 0 || tods[i] <= decels[j] - gap; };
        std::vector<std::pair<double, std::pair<std::size_t, std::size_t>>> feasible;
        for (std::size_t i = 0; i < nT && !out_of_time(); ++i) {
            for (std::size_t j = 0; j < nD && !out_of_time(); ++j) {
                if (!valid(i, j)) continue;
                ProfileParams q = p;
                q.tod_station = tods[i];
                q.decel_station = decels[j];
                Trajectory t = run(q);
                if (descent_ok(t)) {
                    feasible.push_back({t.objective, {i, j}});
                    at(i, j) = Eval{q, std::move(t)};
                } else {
                    note_closest(q, t);
                }
            }
        }

        std::optional<Eval> best;
        auto consider = [&](Eval e) {
            if (descent_ok(e.traj) && (!best || e.traj.objective < best->traj.objective)) best = std::move(e);
        };

        // 2. Local refinement inside distinct feasible brackets (best grid objective first).
        std::sort(feasible.begin(), feasible.end());
        std::set<std::size_t> refined_columns;
        int brackets = 0;
        for (const auto& [J, ij] : feasible) {
            if (brackets >= std::max(1, B.refine_brackets) || out_of_time()) break;
            auto [i, j] = ij;
            if (!refined_columns.insert(i).second) continue;
            ++brackets;
            // Latest feasible deceleration in this TOD column: walk up the feasible
            // run, then bisect toward the first infeasible sample above it.
            while (j + 1 < nD && at(i, j + 1)) ++j;
            Eval e = *at(i, j);
            if (j + 1 < nD) e = bisect_latest(std::move(e), &ProfileParams::decel_station, decels[j + 1], descent_ok);
            // Latest feasible TOD with that deceleration: next sample up, then bisect.
            std::size_t k = i;
            while (k + 1 < nT && !out_of_time()) {
                ProfileParams q = e.params;
                q.tod_station = tods[k + 1];
                if (q.tod_station > q.decel_station - gap) break;
                Trajectory t = run(q);
                if (!descent_ok(t)) {
                    e = bisect_latest(std::move(e), &ProfileParams::tod_station, tods[k + 1], descent_ok);
                    break;
                }
                e = Eval{q, std::move(t)};
                ++k;
            }
            golden_tod(e, tod_lo);
            // Deceleration onset again at the chosen TOD (local, from a feasible point).
            {
                const double around = 6 * units::nm;
                ProfileParams q = e.params;
                const double r_lo = std::max({decel_lo, q.decel_station - around, q.tod_station + gap});
                const double r_hi = std::min(decel_hi, q.decel_station + around);
                if (r_hi > r_lo) {
                    if (auto refined = solve_decel(q, r_lo, r_hi)) consider(std::move(*refined));
                }
            }
            consider(std::move(e));
        }
        if (best || out_of_time()) return best;

        // 3. No feasible sample: the estimate-centred monotone search as a last attempt.
        p.tod_station = std::clamp(est, tod_lo, tod_hi);
        auto d = solve_decel(p, decel_lo, decel_hi);
        if (!d) {
            p.tod_station = tod_lo;
            d = solve_decel(p, decel_lo, decel_hi);
            if (!d) return std::nullopt;
        }
        Eval e = std::move(*d);
        if (!descent_ok(e.traj)) {
            // Arrival altitude: an earlier TOD arrives lower; bisect if that brackets.
            ProfileParams q = e.params;
            const double hi = q.tod_station;
            q.tod_station = tod_lo;
            Trajectory t = run(q);
            if (!descent_ok(t)) {
                note_closest(q, t);
                return std::nullopt;
            }
            e = bisect_latest(Eval{q, std::move(t)}, &ProfileParams::tod_station, hi, descent_ok);
        }
        golden_tod(e, tod_lo);
        return e;
    }

    // The end lies in climb or cruise: no top of descent; a deceleration onset
    // only when the end needs a configuration (latest feasible, scanned from the end).
    std::optional<Eval> solve_without_descent(ProfileParams p) {
        const DecisionBounds& B = S_.bounds;
        p.tod_station = kInf;
        if (!configuration_required(P_)) {
            p.decel_station = kInf;
            Trajectory t = run(p);
            if (descent_ok(t)) return Eval{p, std::move(t)};
            note_closest(p, t);
            return std::nullopt;
        }
        const double decel_hi = s_gate_ - B.decel_min_distance;
        const double decel_lo = std::min(decel_hi, std::max(s_start_, s_gate_ - B.decel_max_distance));
        const std::vector<double> decels = linspace(decel_lo, decel_hi, std::max(3, B.decel_grid));
        for (std::size_t k = decels.size(); k-- > 0 && !out_of_time();) {
            ProfileParams q = p;
            q.decel_station = decels[k];
            Trajectory t = run(q);
            if (!descent_ok(t)) {
                note_closest(q, t);
                continue;
            }
            Eval e{q, std::move(t)};
            if (k + 1 < decels.size()) e = bisect_latest(std::move(e), &ProfileParams::decel_station, decels[k + 1], descent_ok);
            return e;
        }
        return std::nullopt;
    }

    void note_closest(const ProfileParams& p, const Trajectory& t) {
        const double c = closeness(t);
        if (!closest_ || c > closest_score_) {
            closest_ = Eval{p, t};
            closest_score_ = c;
        }
    }

    std::optional<Eval>& closest() { return closest_; }
    double s_start() const { return s_start_; }
    double s_gate() const { return s_gate_; }

private:
    const Problem& P_;
    const OptimizerSettings& S_;
    OptimizationResult& R_;
    Clock::time_point start_;
    double search_budget_ = 0;
    double s_gate_ = 0, s_start_ = 0;
    std::optional<Eval> closest_;
    double closest_score_ = -kInf;
};

void add_candidate(OptimizationResult& R, const Eval& e, const std::string& note) {
    CandidateSummary c;
    c.params = e.params;
    c.feasible = e.traj.feasible();
    c.objective = e.traj.objective;
    c.rta_time = rta_margin(e.traj);
    c.note = note;
    R.candidates.push_back(std::move(c));
}

}  // namespace

OptimizationResult optimize(const Problem& P, const ProfileParams& baseline, const OptimizerSettings& S) {
    const auto start = Clock::now();
    OptimizationResult R;
    auto finish = [&]() -> OptimizationResult {
        R.wall_time = seconds_since(start);
        return std::move(R);
    };
    auto remaining = [&] { return std::max(0.0, S.time_budget - seconds_since(start)); };

    if (!make_initial_state(P, R.diagnostics)) {
        R.outcome = OptimizationOutcome::InvalidInput;
        R.reason = R.diagnostics.first_error() ? R.diagnostics.first_error()->message : "invalid initial state";
        return finish();
    }
    // Admissible sequences: every candidate eligible for return uses one of them.
    const int n_seq = static_cast<int>(P.config_sequences.size());
    std::vector<int> allowed;
    if (S.bounds.sequences.empty()) {
        for (int i = 0; i < n_seq; ++i) allowed.push_back(i);
    } else {
        for (int q : S.bounds.sequences) {
            if (q >= 0 && q < n_seq && std::find(allowed.begin(), allowed.end(), q) == allowed.end()) {
                allowed.push_back(q);
            }
        }
    }
    if (allowed.empty()) {
        R.diagnostics.error("problem.sequences", "no admissible configuration sequence", "problem");
        R.outcome = OptimizationOutcome::InvalidInput;
        R.reason = "no admissible configuration sequence";
        return finish();
    }
    auto admissible = [&](int q) { return std::find(allowed.begin(), allowed.end(), q) != allowed.end(); };
    R.baseline_admissible = admissible(baseline.config_sequence);
    if (!R.baseline_admissible) {
        R.diagnostics.warning("optimizer.baseline_sequence",
                              "the baseline's configuration sequence is outside the admissible set; it is kept as a "
                              "reference only and cannot be returned",
                              "optimizer");
    }

    // Baseline (always computed: the fallback and the reference objective).
    SimSettings rollout = S.rollout;
    rollout.max_wall_time = std::min(rollout.max_wall_time, std::max(0.5, remaining()));
    R.baseline = simulate(P, baseline, rollout);
    ++R.rollouts;
    std::optional<ReplayReport> baseline_replay;
    double replay_cost = 0;  // wall time of one replay, measured on the baseline
    if (R.baseline.feasible()) {
        const auto t0 = Clock::now();
        SimSettings rs = S.rollout;
        rs.max_wall_time = std::max(0.5, remaining());
        baseline_replay = replay(P, baseline, R.baseline, S.replay, &rs);
        ++R.replays;
        replay_cost = seconds_since(t0);
        R.baseline_verified = baseline_replay->accepted;
        if (R.baseline_verified) R.baseline_replay_objective = baseline_replay->replay.objective;
    }

    // Reachability proof (only with a certified ground-speed cap).
    std::optional<double> gs_max;
    if (S.ground_speed_bound > 0) {
        gs_max = S.ground_speed_bound;
    } else {
        std::string why;
        gs_max = ground_speed_bound(P, &why);
        if (!gs_max) R.diagnostics.info("rta.proof_skipped", "no RTA reachability proof: " + why, "optimizer");
    }
    if (gs_max) {
        if (const auto proof = prove_rta_unreachable(P, *gs_max)) {
            if (R.baseline_verified && rta_ok(R.baseline)) {
                // A verified rollout meets the window: the stated bound is wrong.
                R.diagnostics.warning("rta.proof_conflict",
                                      "the reachability proof contradicts the verified baseline and is discarded: " +
                                          proof->message,
                                      proof->constraint_id);
            } else {
                R.outcome = OptimizationOutcome::DemonstrablyUnreachable;
                R.reason = proof->message;
                R.diagnostics.error("rta.unreachable", proof->message, proof->constraint_id);
                R.best = baseline;
                R.trajectory = R.baseline;
                return finish();
            }
        }
    }

    Search search(P, S, R, start);
    std::vector<Eval> evals;
    auto record = [&](std::optional<Eval> e, const std::string& note) {
        if (!e) {
            CandidateSummary c;
            c.note = note + ": no feasible descent found";
            R.candidates.push_back(std::move(c));
            return;
        }
        add_candidate(R, *e, note);
        evals.push_back(std::move(*e));
    };

    // Phase A: Mach grid with an admissible seed sequence.
    const int seq0 = R.baseline_admissible ? baseline.config_sequence : allowed.front();
    const DecisionBounds& B = S.bounds;
    std::vector<double> machs;
    const int n = std::max(1, B.mach_grid);
    for (int i = 0; i < n; ++i) {
        machs.push_back(n == 1 ? 0.5 * (B.mach_min + B.mach_max)
                               : B.mach_min + (B.mach_max - B.mach_min) * i / static_cast<double>(n - 1));
    }
    auto with_mach = [](ProfileParams p, double mach) {
        p.cruise_mach = mach;
        p.climb_mach = std::min(p.climb_mach, mach);
        p.descent_mach = mach;
        return p;
    };
    auto params_for = [&](double mach, int seq) {
        ProfileParams p = with_mach(baseline, mach);
        p.config_sequence = seq;
        return p;
    };
    for (double m : machs) {
        if (search.out_of_time()) break;
        std::ostringstream note;
        note << "M" << m << " seq " << seq0;
        record(search.solve_descent(params_for(m, seq0)), note.str());
    }

    auto best_feasible = [&]() -> const Eval* {
        const Eval* b = nullptr;
        for (const Eval& e : evals) {
            if (e.traj.feasible() && (!b || e.traj.objective < b->traj.objective)) b = &e;
        }
        return b;
    };

    // RTA root search on Mach: bracket the signed crossing-time residual of one
    // window (late at the lower Mach, early at the higher) between candidates
    // that cross the same fixes in the same order, then bisect with the descent
    // stations of the nearer end held fixed.
    if (!best_feasible() && !search.out_of_time()) {
        std::vector<const Eval*> ok;
        for (const Eval& e : evals) {
            if (descent_ok(e.traj)) ok.push_back(&e);
        }
        std::sort(ok.begin(), ok.end(),
                  [](const Eval* a, const Eval* b) { return a->params.cruise_mach < b->params.cruise_mach; });
        const auto& legs = P.route.plan().legs;
        bool done = false;
        for (std::size_t li = 0; li < legs.size() && !done && !search.out_of_time(); ++li) {
            if (!legs[li].rta) continue;
            const int leg = static_cast<int>(li);
            const TimeWindow& w = *legs[li].rta;
            for (std::size_t i = 0; i + 1 < ok.size() && !done && !search.out_of_time(); ++i) {
                const Eval& a = *ok[i];
                const Eval& b = *ok[i + 1];
                const auto ra = rta_residual(a.traj, leg, w), rb = rta_residual(b.traj, leg, w);
                if (!ra || !rb || !(*ra * *rb < 0) || !same_crossing_sequence(a.traj, b.traj)) continue;
                ProfileParams fixed = std::abs(*ra) <= std::abs(*rb) ? a.params : b.params;
                double m_lo = a.params.cruise_mach, m_hi = b.params.cruise_mach;
                double r_lo = *ra;
                std::optional<Eval> hit;
                for (int it = 0; it < 14 && !search.out_of_time(); ++it) {
                    const double m = 0.5 * (m_lo + m_hi);
                    ProfileParams q = with_mach(fixed, m);
                    Trajectory t = search.run(q);
                    const auto r = rta_residual(t, leg, w);
                    if (!r || !same_crossing_sequence(t, a.traj)) break;  // the residual is not continuous here
                    if (*r == 0.0) {
                        hit = Eval{q, std::move(t)};
                        break;
                    }
                    if ((*r > 0) == (r_lo > 0)) {
                        m_lo = m;
                        r_lo = *r;
                    } else {
                        m_hi = m;
                    }
                }
                if (!hit) continue;
                done = true;
                const double m_rta = hit->params.cruise_mach;
                std::ostringstream note;
                note << "RTA root M" << m_rta << " (" << legs[li].id << ")";
                if (hit->traj.feasible()) record(std::move(hit), note.str() + ", stations held");
                record(search.solve_descent(params_for(m_rta, fixed.config_sequence)), note.str());
            }
        }
    }

    // Refinement around the best Mach (unconstrained interior optimum).
    if (const Eval* b = best_feasible(); b && n > 1 && !search.out_of_time()) {
        const double step = (B.mach_max - B.mach_min) / (n - 1);
        const double m0 = b->params.cruise_mach;
        const int seq = b->params.config_sequence;
        for (double m : {m0 - 0.5 * step, m0 + 0.5 * step}) {
            if (m < B.mach_min - 1e-9 || m > B.mach_max + 1e-9 || search.out_of_time()) continue;
            std::ostringstream note;
            note << "refine M" << m;
            record(search.solve_descent(params_for(m, seq)), note.str());
        }
    }

    // Phase B: the other admissible configuration sequences at the best Mach.
    {
        const Eval* b = best_feasible();
        const double m_best = b ? b->params.cruise_mach : baseline.cruise_mach;
        for (int q : allowed) {
            if (q == seq0 || search.out_of_time()) continue;
            std::ostringstream note;
            note << "M" << m_best << " seq " << q;
            record(search.solve_descent(params_for(m_best, q)), note.str());
        }
    }

    // Acceptance by replay, selected on replayed objective. A candidate's replay
    // objective lies within `tie` of its rollout objective (replay fuel and clock
    // tolerances), so candidates whose rollout objective is more than `tie` above
    // the best replayed reference cannot win and are not replayed.
    const bool baseline_usable = R.baseline_verified && R.baseline_admissible;
    const double J_base = baseline_usable ? R.baseline_replay_objective : kInf;
    auto tie_for = [&](const Trajectory& t) {
        const double fuel_tol = std::max(S.replay.fuel_absolute,
                                         S.replay.fuel_fraction * std::max(t.fuel_used, R.baseline.fuel_used));
        return fuel_tol + P.time_cost * S.replay.crossing_time;
    };
    R.tie_tolerance = tie_for(R.baseline);
    std::vector<const Eval*> ranked;
    for (const Eval& e : evals) {
        if (e.traj.feasible() && admissible(e.params.config_sequence)) ranked.push_back(&e);
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const Eval* a, const Eval* b) { return a->traj.objective < b->traj.objective; });
    const Eval* winner = nullptr;
    std::optional<ReplayReport> winner_replay;
    double J_win = kInf;
    for (const Eval* e : ranked) {
        // Replay only what can still matter: beating the verified baseline beyond
        // the tie tolerance needs J < J_base; improving on a verified winner by
        // more than numerical noise needs J < J_win - tie (ranked ascending).
        const double tie = tie_for(e->traj);
        if (e->traj.objective >= J_base || (winner && e->traj.objective >= J_win - tie)) break;
        // Keep time for one replay plus the final rollout once something is verified.
        if ((winner || baseline_usable) && remaining() < 1.2 * replay_cost + 1.0) {
            R.diagnostics.info("optimizer.deadline", "verification stopped at the wall-time budget", "optimizer");
            break;
        }
        SimSettings rs = S.rollout;
        rs.max_wall_time = std::max(0.5, remaining());
        const auto t0 = Clock::now();
        ReplayReport rep = replay(P, e->params, e->traj, S.replay, &rs);
        ++R.replays;
        replay_cost = std::max(replay_cost, seconds_since(t0));
        CandidateSummary c;
        c.params = e->params;
        c.feasible = true;
        c.objective = e->traj.objective;
        c.rta_time = rta_margin(e->traj);
        if (rep.accepted) {
            c.replay_objective = rep.replay.objective;
            c.note = "verified by replay";
            if (rep.replay.objective < J_win) {
                J_win = rep.replay.objective;
                winner = e;
                winner_replay = std::move(rep);
            }
        } else {
            c.note = "rejected by replay: " + rep.reason;
        }
        R.candidates.push_back(std::move(c));
    }

    auto detailed_rollout = [&](const ProfileParams& params) {
        SimSettings detailed = S.rollout;
        detailed.record_samples = true;
        return simulate(P, params, detailed);
    };
    const bool improves = winner && (!baseline_usable || J_win < J_base - tie_for(winner->traj));
    if (improves) {
        R.outcome = OptimizationOutcome::VerifiedFeasible;
        R.best = winner->params;
        R.trajectory = detailed_rollout(winner->params);
        R.replay = std::move(winner_replay);
        R.replay_objective = J_win;
        std::ostringstream os;
        os << "verified candidate: fuel " << winner->traj.fuel_used << " kg, replayed objective " << J_win;
        if (baseline_usable) os << " (verified baseline " << J_base << ")";
        R.reason = os.str();
        return finish();
    }
    if (baseline_usable) {
        R.outcome = OptimizationOutcome::VerifiedFeasible;
        R.best = baseline;
        R.trajectory = detailed_rollout(baseline);
        R.replay = std::move(baseline_replay);
        R.replay_objective = J_base;
        std::ostringstream os;
        os << "no verified improvement beyond the tie tolerance (" << R.tie_tolerance
           << "); returning the verified baseline";
        if (winner) os << " (best candidate replayed at " << J_win << " vs " << J_base << ")";
        R.reason = os.str();
        return finish();
    }

    // Nothing verified: report the closest diagnostic result as unaccepted.
    R.outcome = OptimizationOutcome::SearchExhausted;
    R.reason = search.out_of_time() ? "time budget exhausted without a verified solution"
                                    : "search exhausted without a verified solution";
    const Eval* closest = nullptr;
    double best_score = -kInf;
    for (const Eval& e : evals) {
        const double c = closeness(e.traj);
        if (!closest || c > best_score) {
            closest = &e;
            best_score = c;
        }
    }
    if (search.closest() && (!closest || closeness(search.closest()->traj) > best_score)) {
        R.best = search.closest()->params;
        R.trajectory = search.closest()->traj;
    } else if (closest) {
        R.best = closest->params;
        R.trajectory = closest->traj;
    } else {
        R.best = baseline;
        R.trajectory = R.baseline;
    }
    return finish();
}

}  // namespace strangetide
