#include "strangetide/optimizer.hpp"

#include <algorithm>
#include <chrono>
#include <iterator>
#include <map>
#include <cmath>
#include <set>
#include <sstream>

#include "strangetide/atmosphere.hpp"
#include "strangetide/gridded_weather.hpp"

namespace strangetide {

std::string_view to_string(OptimizationOutcome outcome) {
    switch (outcome) {
        case OptimizationOutcome::VerifiedFeasible: return "verified_feasible";
        case OptimizationOutcome::VerifiedWithSlack: return "verified_with_slack";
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
    const auto* gridded = dynamic_cast<const GriddedWeather*>(P.weather.get());
    if (!col && !gridded) {
        return skip("the weather model admits no certified wind bound; set OptimizerSettings::ground_speed_bound");
    }
    if (col && col->has_linear_field()) {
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

    const double p_ceiling = atmosphere::isa_pressure(ac.max_operating_pressure_altitude + 500.0 * units::ft);
    if (gridded) {
        // Every sample interpolates its nodes convexly: no wind exceeds the largest
        // node wind. TAS at fixed CAS or Mach grows as p falls and T rises, so the
        // ceiling pressure with the warmest temperature any sample from 1000 m
        // below MSL up can return (node temperatures and the standard-lapse
        // extrapolation below each column's lowest level, as the column bound
        // below starts at -1000 m) bounds it.
        const double T = gridded->max_temperature_above(-1000.0);
        const double a = atmosphere::ambient_from_pT(p_ceiling, T).a;
        const double tas_vmo = vmo_cas < kInf ? airdata::tas_from_cas(vmo_cas, p_ceiling, T) : kInf;
        const double tas_mmo = mmo < kInf ? mmo * a : kInf;
        return std::min(tas_vmo, tas_mmo) + gridded->max_wind_speed();
    }
    // TAS bound per 100 m band from the band's lowest pressure (top) and highest
    // temperature (an end: temperature is piecewise linear with no interior
    // maximum below 20 km). TAS at fixed CAS or Mach grows as p falls and T rises.
    const atmosphere::AtmosphereColumn& column = col->column();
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

    // Hold laps an early exit skips (timed or HA exits jump from any lap passage
    // to the exit passage): the station interval between the first and the last
    // passage is excluded from the bound as a whole.
    const auto& cr = P.route.crossings();
    std::vector<std::pair<double, double>> skipped;
    for (std::size_t li = 0; li < legs.size(); ++li) {
        if (!legs[li].hold || legs[li].hold->exit == HoldSpec::Exit::Laps) continue;
        double first = kInf, last = -kInf;
        for (const RouteCrossing& c : cr) {
            if (c.leg_index == static_cast<int>(li) && c.kind == CrossingKind::HoldPassage) {
                first = std::min(first, c.station);
                last = std::max(last, c.station);
            }
        }
        if (last > first) skipped.push_back({first, last});
    }
    std::sort(skipped.begin(), skipped.end());
    // Lower bound on the distance from `from` to `to`: the flown intervals only,
    // each with the corridor allowance on curves, less the corner of every kinked
    // joint (station advances there without distance flown).
    auto bound = [&](double from, double to) {
        double total = 0, a = from;
        std::vector<std::pair<double, double>> parts;
        for (const auto& [lo, hi] : skipped) {
            if (hi <= a || lo >= to) continue;
            if (lo > a) parts.push_back({a, lo});
            a = std::max(a, hi);
        }
        if (to > a) parts.push_back({a, to});
        const auto& segs = P.route.segments();
        for (const auto& [x, y] : parts) {
            total += distance_lower_bound(P.route, x, y, offset);
            for (std::size_t i = 1; i < segs.size(); ++i) {
                const double st = segs[i].s_start;
                if (st <= x || st >= y) continue;
                const double turn = std::abs(geo::wrap180(P.route.point_at(st + 0.01).azimuth_deg -
                                                          P.route.point_at(st - 0.01).azimuth_deg)) * units::deg;
                total -= offset * turn;
            }
        }
        return total;
    };

    std::set<int> seen;
    for (const RouteCrossing& c : cr) {  // in station order: the first is the earliest passage
        if (c.station > s_gate + 1.0) break;  // beyond the gate the run has ended
        if (!seen.insert(c.leg_index).second) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (!leg.rta || !leg.rta->has_latest()) continue;
        const double dist = bound(s0, c.station);
        if (dist <= 0) continue;
        const double t_min = P.initial.elapsed + earliest_arrival_bound(dist, gs_max);
        // The margin check's own tolerance: max(0.05 s, the window's).
        if (t_min > leg.rta->latest + std::max(0.05, leg.rta->tolerance)) {
            std::ostringstream os;
            os.setf(std::ios::fixed);
            os.precision(2);
            os << "RTA at " << c.fix_ident << " is unreachable: at least " << dist / units::nm
               << " NM must be flown (centreline " << (c.station - s0) / units::nm << " NM less "
               << offset / units::nm << " NM corridor on every turn) at no more than " << gs_max / units::kt
               << " kt ground speed, which needs " << t_min << " s, but the window closes at " << leg.rta->latest_met()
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
    // The end's target level (pressure altitude): the lowest of the gate window's
    // and the end fix's lower bounds, or their upper bounds when they have none.
    double gate_alt = params.cruise_pressure_altitude;
    {
        std::vector<const AltitudeWindow*> ws;
        if (P.gate.altitude) ws.push_back(&*P.gate.altitude);
        if (gate_leg >= 0 && gate_leg < static_cast<int>(legs.size())) {
            for (const AltitudeWindow* w : altitude_windows(legs[static_cast<std::size_t>(gate_leg)])) ws.push_back(w);
        }
        for (const AltitudeWindow* w : ws) {
            const double h = w->has_lower() ? w->lower : w->has_upper() ? w->upper : kInf;
            if (h < 1e100) gate_alt = std::min(gate_alt, pressure_altitude_of(P, h, w->datum, w->altimeter_setting));
        }
    }
    const double s0 = P.route.nearest(P.initial.position).station;

    // Backward distance needed to get from cruise down to `h` at station `s`:
    // idle descent at about 3 NM per 1000 ft, scaled by the along-track wind at
    // mid-descent altitude on the local course.
    // Back along the route from `s` by `dist` of descent: level holds (HM/HF and
    // timed exits are flown level) add station without descent, so they are
    // stepped over; before the route start the distance continues linearly.
    auto back_off = [&](double s, double dist) {
        const auto& segs = P.route.segments();
        double pos = s, left = dist;
        for (int k = P.route.segment_at(std::max(0.0, s - 1e-6)); k >= 0 && left > 0; --k) {
            const RouteSegment& sg = segs[static_cast<std::size_t>(k)];
            const double hi = std::min(sg.s_end, pos), lo = sg.s_start;
            if (hi <= lo) continue;
            const bool level_hold = (sg.role == "hold" || sg.role == "hold-entry") && sg.leg_index >= 0 &&
                                    legs[static_cast<std::size_t>(sg.leg_index)].hold &&
                                    legs[static_cast<std::size_t>(sg.leg_index)].hold->exit != HoldSpec::Exit::Altitude;
            if (level_hold) {
                pos = lo;
                continue;
            }
            const double take = std::min(left, hi - lo);
            pos = hi - take;
            left -= take;
        }
        return pos - left;
    };
    auto needed_tod = [&](double s, double h, double extra) {
        const double dh_ft = std::max(0.0, (params.cruise_pressure_altitude - h) / units::ft);
        double dist = (dh_ft / 1000.0 * 3.0) * units::nm + extra;
        const PathPoint pp = P.route.point_at(std::max(0.0, s - 1.0));
        WeatherSample smp;
        const double z_mid = atmosphere::geometric_from_geopotential(0.5 * (params.cruise_pressure_altitude + h));
        P.weather->sample(P.epoch_unix + P.initial.elapsed, pp.position.lat_deg * units::deg,
                          pp.position.lon_deg * units::deg, z_mid, smp);
        const double az = pp.azimuth_deg * units::deg;
        const double w_along = smp.wind[0] * std::sin(az) + smp.wind[1] * std::cos(az);
        const double v_avg = 140.0;  // m/s, representative descent TAS
        dist *= std::max(0.5, (v_avg + w_along) / v_avg);
        return back_off(s, dist);
    };
    // The gate plus a deceleration allowance ...
    double tod = needed_tod(s_gate, gate_alt, 12.0 * units::nm);
    // ... and every "at or below" restriction before it (the most restrictive wins).
    // Restrictions behind a mid-route start no longer constrain the descent.
    for (const RouteCrossing& c : P.route.crossings()) {
        if (c.station >= s_gate) break;
        if (c.station <= s0) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        for (const AltitudeWindow* w : altitude_windows(leg)) {
            if (!w->has_upper()) continue;
            const double h = pressure_altitude_of(P, w->upper, w->datum, w->altimeter_setting);
            if (h >= params.cruise_pressure_altitude) continue;
            tod = std::min(tod, needed_tod(c.station, h, 4.0 * units::nm));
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
    const double t0 = P.epoch_unix + P.initial.elapsed;
    P.weather->sample(t0, lat, lon, 0.0, s);
    const double h_ell = datum == AltitudeDatum::Msl ? value + s.geoid_undulation : value;
    P.weather->sample(t0, lat, lon, h_ell, s);
    return atmosphere::pressure_altitude(s.ambient.p);
}

bool descent_required(const Problem& P, const ProfileParams& params) {
    // The end's altitude conditions: the gate window and the end fix's own
    // restrictions. Any upper bound below the cruise level needs a descent (a
    // ceiling just under cruise too: the cruise hold would otherwise sit above it).
    std::vector<const AltitudeWindow*> ws;
    if (P.gate.altitude) ws.push_back(&*P.gate.altitude);
    const auto& legs = P.route.plan().legs;
    const int g = P.gate.leg_index >= 0 ? P.gate.leg_index : static_cast<int>(legs.size()) - 1;
    if (g >= 0 && g < static_cast<int>(legs.size())) {
        for (const AltitudeWindow* w : altitude_windows(legs[static_cast<std::size_t>(g)])) ws.push_back(w);
    }
    for (const AltitudeWindow* w : ws) {
        if (w->has_upper() && pressure_altitude_of(P, w->upper, w->datum, w->altimeter_setting) <
                                  params.cruise_pressure_altitude - 1.0) {
            return true;
        }
    }
    return false;
}

bool configuration_required(const Problem& P) { return P.gate.min_flap_detent > 0 || P.gate.gear_down; }

namespace {

// Path mode: the end, or an "at or below" window below the cruise level after the
// top of climb (still to climb at 3.5 NM per 1000 ft) and, while still climbing,
// below the start altitude, needs a descent - the vertical path builder's own
// test. (Speed mode keeps descent_required.)
bool path_descent_required(const Problem& P, const ProfileParams& p) {
    if (descent_required(P, p)) return true;
    const auto& legs = P.route.plan().legs;
    const int g = P.gate.leg_index >= 0 ? P.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* gc = P.route.crossing_for_leg(g);
    const double s_end = gc ? gc->station : P.route.length();
    const double s0 = P.route.nearest(P.initial.position).station;
    const double h0 = pressure_altitude_of(P, P.initial.altitude, P.initial.altitude_datum,
                                           P.initial.altitude_datum == AltitudeDatum::Qnh ? P.qnh : phys::p0);
    const double to_climb = p.cruise_pressure_altitude - h0;
    const double s_toc = to_climb > 200 * units::ft ? s0 + to_climb / (1000 * units::ft) * 3.5 * units::nm : s0;
    for (const RouteCrossing& c : P.route.crossings()) {
        if (c.station <= s0 + 1.0 || c.station >= s_end - 1.0 || c.station < s_toc) continue;
        if (c.kind == CrossingKind::HoldPassage) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (leg.hold) continue;
        for (const AltitudeWindow* w : altitude_windows(leg)) {
            if (!w->has_upper()) continue;
            const double upper = pressure_altitude_of(P, w->upper, w->datum, w->altimeter_setting);
            if (to_climb > 1.0 * units::ft && upper > h0 - 50.0 * units::ft) continue;  // a climb constraint
            if (upper < p.cruise_pressure_altitude - 1.0 * units::ft) return true;
        }
    }
    return false;
}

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
// Every RTA window met in full (no slack, even when RTAs are soft).
bool rta_ok(const Trajectory& t) {
    for (const MarginRecord& m : t.margins) {
        if (m.kind == "time" && m.id.rfind("rta.", 0) == 0 && !m.met()) return false;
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

// Signed residual of one RTA window at the crossing that owns it (the leg's last
// crossing: for a hold, its exit passage, where the margin is evaluated):
// > 0 late, < 0 early, 0 inside (tolerance included).
std::optional<double> rta_residual(const Trajectory& t, int leg_index, const TimeWindow& w) {
    const CrossingRecord* own = nullptr;
    for (const CrossingRecord& c : t.crossings) {
        if (c.leg_index == leg_index) own = &c;
    }
    if (!own) return std::nullopt;
    const double tol = std::max(0.05, w.tolerance);  // the margin check's own tolerance
    if (w.has_latest() && own->t > w.latest + tol) return own->t - (w.latest + tol);
    if (w.has_earliest() && own->t < w.earliest - tol) return own->t - (w.earliest - tol);
    return 0.0;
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

// The local window of a warm-started search (OptimizerSettings::warm_start).
struct WarmDomain {
    double mach = 0;
    int sequence = -1;
    double tod = kInf, decel = kInf;  // speed mode centres (kInf: none)
    double cas = 0;                   // path mode centre
    WarmStart w;
};

class Search {
public:
    Search(const Problem& P, const OptimizerSettings& S, OptimizationResult& R, Clock::time_point start,
           const WarmDomain* warm = nullptr)
        : P_(P), S_(S), R_(R), start_(start), warm_(warm), cache_(P, S.rollout) {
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

    // Rollouts share prefixes: schedules differing only in TOD/deceleration
    // resume from a snapshot before their first decision station (identical
    // results), and exact repeats are returned from the cache.
    Trajectory run(const ProfileParams& p) {
        ++R_.rollouts;
        return cache_.simulate(p, std::max(0.05, remaining()));
    }
    const RolloutCache::Stats& cache_stats() const { return cache_.stats(); }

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
        double decel_hi = s_gate_ - B.decel_min_distance;
        double decel_lo = std::min(decel_hi, std::max(s_start_, s_gate_ - B.decel_max_distance));
        const double gap = 2 * units::nm;
        const double est = estimate_tod_station(P_, p);
        // The route start is a legal top of descent (short routes, starts already in descent).
        double tod_lo = std::clamp(est - B.tod_window, s_start_, std::max(s_start_, decel_hi - gap));
        double tod_hi = std::max(tod_lo, std::min(est + 0.5 * B.tod_window, decel_hi - gap));
        int n_tod = B.tod_grid, n_decel = B.decel_grid;
        if (warm_ && warm_->tod < 1e100 && warm_->decel < 1e100) {
            // Warm start: a small window around the previous (remapped) schedule.
            const double dc = std::clamp(warm_->decel, decel_lo, decel_hi);
            decel_lo = std::max(decel_lo, dc - warm_->w.decel_half_width);
            decel_hi = std::min(decel_hi, dc + warm_->w.decel_half_width);
            const double tc = std::clamp(warm_->tod, s_start_, std::max(s_start_, decel_hi - gap));
            tod_lo = std::clamp(tc - warm_->w.tod_half_width, s_start_, std::max(s_start_, decel_hi - gap));
            tod_hi = std::max(tod_lo, std::min(tc + warm_->w.tod_half_width, decel_hi - gap));
            n_tod = 3;
            n_decel = 3;
        }

        // 1. Joint sampling of the TOD x deceleration domain.
        const std::vector<double> tods = linspace(tod_lo, tod_hi, n_tod);
        const std::vector<double> decels = linspace(decel_lo, decel_hi, n_decel);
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
                    if (t.feasible()) keep_feasible(Eval{q, t});  // every constraint, RTAs included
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
            // Every flown point stays a candidate: refinement only adds, it never
            // replaces a better sample (with soft constraints "feasible" does not mean
            // better, so the objective decides).
            consider(*at(i, j));
            // Latest feasible deceleration in this TOD column: walk up the feasible
            // run, then bisect toward the first infeasible sample above it.
            while (j + 1 < nD && at(i, j + 1)) {
                ++j;
                consider(*at(i, j));
            }
            Eval e = *at(i, j);
            if (j + 1 < nD) e = bisect_latest(std::move(e), &ProfileParams::decel_station, decels[j + 1], descent_ok);
            consider(e);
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
                consider(e);
                ++k;
            }
            consider(e);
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

    // Path mode: the TOD and the deceleration point come from the vertical path.
    // For fixed Mach and sequence the descent CAS is the decision: a grid over
    // its bounds, then golden section on the objective between the neighbours of
    // the best sample. Every flown point is a candidate.
    std::optional<Eval> solve_path(ProfileParams p) {
        const DecisionBounds& B = S_.bounds;
        std::optional<Eval> best;
        auto eval_cas = [&](double cas) {
            ProfileParams q = p;
            q.descent_cas = cas;
            Trajectory t = run(q);
            if (!descent_ok(t)) {
                note_closest(q, t);
                return kInf;
            }
            const double J = t.objective;
            if (t.feasible()) keep_feasible(Eval{q, t});
            if (!best || J < best->traj.objective) best = Eval{q, std::move(t)};
            return J;
        };
        if (!path_descent_required(P_, p)) {  // no descent: the descent schedule plays no part
            eval_cas(p.descent_cas);
            return best;
        }
        std::vector<double> grid = linspace(B.descent_cas_min, B.descent_cas_max, std::max(1, B.descent_cas_grid));
        if (warm_) {  // warm start: the previous descent CAS and its neighbours
            const double c = std::clamp(warm_->cas, B.descent_cas_min, B.descent_cas_max);
            const double h = warm_->w.descent_cas_half_width;
            grid = {std::max(B.descent_cas_min, c - h), c, std::min(B.descent_cas_max, c + h)};
            grid.erase(std::unique(grid.begin(), grid.end()), grid.end());
        }
        std::vector<double> J(grid.size(), kInf);
        for (std::size_t i = 0; i < grid.size() && !out_of_time(); ++i) J[i] = eval_cas(grid[i]);
        const auto it = std::min_element(J.begin(), J.end());
        if (it == J.end() || *it >= kInf) {
            // No grid point works: the schedule's own descent speed as a last attempt.
            if (!out_of_time()) eval_cas(p.descent_cas);
            return best;
        }
        const auto i = static_cast<std::size_t>(it - J.begin());
        double a = grid[i > 0 ? i - 1 : i], b = grid[i + 1 < grid.size() ? i + 1 : i];
        if (b - a > 2.0 * B.descent_cas_tolerance) {
            const double phi = 0.5 * (std::sqrt(5.0) - 1.0);
            double x1 = b - phi * (b - a), x2 = a + phi * (b - a);
            double f1 = eval_cas(x1), f2 = eval_cas(x2);
            while (b - a > 2.0 * B.descent_cas_tolerance && !out_of_time()) {
                if (f1 <= f2) {
                    b = x2;
                    x2 = x1;
                    f2 = f1;
                    x1 = b - phi * (b - a);
                    f1 = eval_cas(x1);
                } else {
                    a = x1;
                    x1 = x2;
                    f1 = f2;
                    x2 = a + phi * (b - a);
                    f2 = eval_cas(x2);
                }
            }
        }
        return best;
    }

    // The end lies in climb or cruise: no top of descent; a deceleration onset
    // only when the end needs a configuration (latest feasible, scanned from the end).
    std::optional<Eval> solve_without_descent(ProfileParams p) {
        // An explicit TOD in the schedule stays a candidate next to "no descent".
        const double given_tod = p.tod_station;
        std::optional<Eval> best = solve_without_descent_at(p, kInf);
        if (given_tod < 1e100 && !out_of_time()) {
            if (auto e = solve_without_descent_at(p, given_tod);
                e && (!best || e->traj.objective < best->traj.objective)) {
                best = std::move(e);
            }
        }
        return best;
    }

    std::optional<Eval> solve_without_descent_at(ProfileParams p, double tod) {
        const DecisionBounds& B = S_.bounds;
        p.tod_station = tod;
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
    // Fully feasible grid points, kept as flown (best few by objective): a
    // refinement that trades RTA compliance for fuel cannot lose them.
    const std::vector<Eval>& feasible_grid() const { return feasible_grid_; }
    void keep_feasible(Eval e) {
        feasible_grid_.push_back(std::move(e));
        std::sort(feasible_grid_.begin(), feasible_grid_.end(),
                  [](const Eval& a, const Eval& b) { return a.traj.objective < b.traj.objective; });
        if (feasible_grid_.size() > 6) feasible_grid_.pop_back();
    }
    double s_start() const { return s_start_; }
    double s_gate() const { return s_gate_; }

private:
    const Problem& P_;
    const OptimizerSettings& S_;
    OptimizationResult& R_;
    Clock::time_point start_;
    const WarmDomain* warm_ = nullptr;
    double search_budget_ = 0;
    double s_gate_ = 0, s_start_ = 0;
    std::optional<Eval> closest_;
    std::vector<Eval> feasible_grid_;
    RolloutCache cache_;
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

namespace {
OptimizationResult optimize_once(const Problem& P, const ProfileParams& baseline, const OptimizerSettings& S,
                                 const WarmDomain* warm);

// Hard pass, then (with soft constraints) the relaxed pass.
OptimizationResult optimize_passes(const Problem& P, const ProfileParams& baseline, const OptimizerSettings& S,
                                   const WarmDomain* warm) {
    if (!P.soft.any()) return optimize_once(P, baseline, S, warm);
    const auto start = Clock::now();
    // Pass 1: every constraint hard. When the plan can be met, the answer
    // carries exactly zero slack (as an NLP with penalized slacks drives s = 0).
    Problem strict = P;
    strict.soft = SoftConstraintPolicy{};
    OptimizerSettings s1 = S;
    s1.time_budget = 0.5 * S.time_budget;
    OptimizationResult r1 = optimize_once(strict, baseline, s1, warm);
    if (r1.outcome == OptimizationOutcome::VerifiedFeasible || r1.outcome == OptimizationOutcome::InvalidInput) {
        r1.wall_time = seconds_since(start);
        return r1;
    }
    // Pass 2: the declared soft constraints may be missed, each miss penalized
    // in the objective and reported; hard constraints stay hard.
    OptimizerSettings s2 = S;
    s2.time_budget = S.time_budget - seconds_since(start);  // one absolute deadline for both passes
    if (s2.time_budget <= 0.05) {
        r1.diagnostics.info("optimizer.deadline", "no time left to relax the soft constraints", "optimizer");
        r1.wall_time = seconds_since(start);
        return r1;
    }
    OptimizationResult r2 = optimize_once(P, baseline, s2, warm);
    r2.rollouts += r1.rollouts;
    r2.replays += r1.replays;
    r2.cache.exact_hits += r1.cache.exact_hits;
    r2.cache.prefix_hits += r1.cache.prefix_hits;
    r2.cache.misses += r1.cache.misses;
    r2.cache.skipped_time += r1.cache.skipped_time;
    r2.cache.flown_time += r1.cache.flown_time;
    r2.diagnostics.info("optimizer.relaxed",
                        "no verified schedule meets every constraint (" + std::string(to_string(r1.outcome)) +
                            ": " + r1.reason + "); soft constraints relaxed",
                        "optimizer");
    // Slack and UNABLE messages come from the verified (replayed) trajectory.
    const Trajectory& verified = r2.replay ? r2.replay->replay : r2.trajectory;
    if (r2.outcome == OptimizationOutcome::VerifiedFeasible && !(verified.all_met() && r2.trajectory.all_met())) {
        r2.outcome = OptimizationOutcome::VerifiedWithSlack;
        r2.unable = verified.unable;
        std::ostringstream os;
        os << r2.reason << "; UNABLE:";
        for (const std::string& u : r2.unable) os << " [" << u << "]";
        r2.reason = os.str();
    }
    r2.wall_time = seconds_since(start);
    return r2;
}

void add_counts(OptimizationResult& into, const OptimizationResult& from) {
    into.rollouts += from.rollouts;
    into.replays += from.replays;
    into.cache.exact_hits += from.cache.exact_hits;
    into.cache.prefix_hits += from.cache.prefix_hits;
    into.cache.misses += from.cache.misses;
    into.cache.skipped_time += from.cache.skipped_time;
    into.cache.flown_time += from.cache.flown_time;
}

bool complete(const OptimizationResult& r) {
    const Trajectory& v = r.replay ? r.replay->replay : r.trajectory;
    return r.outcome == OptimizationOutcome::VerifiedFeasible && v.all_met() && r.trajectory.all_met();
}

}  // namespace

OptimizationResult optimize(const Problem& P, const ProfileParams& baseline, const OptimizerSettings& S) {
    if (!S.warm_start) return optimize_passes(P, baseline, S, nullptr);
    const auto start = Clock::now();
    WarmDomain wd;
    wd.w = *S.warm_start;
    const ProfileParams& wp = wd.w.params;
    wd.mach = std::clamp(wp.cruise_mach, S.bounds.mach_min, S.bounds.mach_max);
    wd.sequence = wp.config_sequence;
    wd.cas = wp.descent_cas;
    if (wp.descent_mode == DescentMode::Speed) {
        wd.tod = wp.tod_station;
        wd.decel = wp.decel_station;
    }
    // 1. Local search around the previous solution (half the budget when a cold
    //    fallback may follow).
    OptimizerSettings local = S;
    if (wd.w.cold_fallback) local.time_budget = 0.5 * S.time_budget;
    OptimizationResult warm = optimize_passes(P, baseline, local, &wd);
    warm.warm_rollouts = warm.rollouts;
    warm.warm_start = "local";
    const bool final_outcome = warm.outcome == OptimizationOutcome::InvalidInput ||
                               warm.outcome == OptimizationOutcome::DemonstrablyUnreachable;
    if (complete(warm) || final_outcome || !wd.w.cold_fallback) {
        warm.diagnostics.info("optimizer.warm_start",
                              "local search around the previous solution: " + std::string(to_string(warm.outcome)) +
                                  " in " + std::to_string(warm.rollouts) + " rollouts",
                              "optimizer");
        warm.wall_time = seconds_since(start);
        return warm;
    }
    // 2. Nothing complete in the window: the cold search on the remaining budget.
    OptimizerSettings cold = S;
    cold.warm_start.reset();
    cold.time_budget = S.time_budget - seconds_since(start);
    if (cold.time_budget <= 0.05) {
        warm.diagnostics.info("optimizer.deadline", "no time left for the cold search after the warm start", "optimizer");
        warm.wall_time = seconds_since(start);
        return warm;
    }
    OptimizationResult r = optimize_passes(P, baseline, cold, nullptr);
    // Keep the warm result when the cold search does no better.
    auto rank = [](const OptimizationResult& x) {
        if (complete(x)) return 0;
        if (x.outcome == OptimizationOutcome::VerifiedFeasible || x.outcome == OptimizationOutcome::VerifiedWithSlack) {
            return 1;
        }
        return 2;
    };
    const bool keep_warm = rank(warm) < rank(r) ||
                           (rank(warm) == rank(r) && rank(warm) < 2 && warm.replay_objective <= r.replay_objective);
    OptimizationResult out = keep_warm ? std::move(warm) : std::move(r);
    const OptimizationResult& other = keep_warm ? r : warm;
    const int local_rollouts = keep_warm ? out.warm_rollouts : other.warm_rollouts;
    const std::string local_outcome(to_string(keep_warm ? out.outcome : other.outcome));
    add_counts(out, other);
    out.warm_rollouts = local_rollouts;
    out.warm_start = "cold fallback";
    out.diagnostics.info("optimizer.warm_start",
                         "the local search around the previous solution gave " + local_outcome + " (" +
                             std::to_string(local_rollouts) + " rollouts); the cold search ran" +
                             (keep_warm ? " and did no better" : ""),
                         "optimizer");
    out.wall_time = seconds_since(start);
    return out;
}

namespace {

OptimizationResult optimize_once(const Problem& P, const ProfileParams& baseline, const OptimizerSettings& S,
                                 const WarmDomain* warm) {
    const auto start = Clock::now();
    OptimizationResult R;
    auto finish = [&]() -> OptimizationResult {
        R.wall_time = seconds_since(start);
        if (R.best.descent_mode == DescentMode::Path) {
            // Path mode: report the TOD and deceleration onset the path produced.
            R.best.tod_station = kInf;
            R.best.decel_station = kInf;
            for (const EventRecord& e : R.trajectory.events) {
                if (e.kind != "phase") continue;
                if (e.detail.rfind("top of descent", 0) == 0 && R.best.tod_station >= 1e100) R.best.tod_station = e.station;
                if (e.detail.rfind("deceleration onset", 0) == 0 && R.best.decel_station >= 1e100) {
                    R.best.decel_station = e.station;
                }
            }
        }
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
    // Admissible: an allowed sequence, and speeds inside the decision bounds (a
    // remapped schedule from a run with other bounds is a reference only).
    const bool path_baseline = baseline.descent_mode == DescentMode::Path;
    const bool in_bounds = baseline.cruise_mach >= S.bounds.mach_min - 1e-9 && baseline.cruise_mach <= S.bounds.mach_max + 1e-9 &&
                           (!path_baseline || (baseline.descent_cas >= S.bounds.descent_cas_min - 1e-6 &&
                                               baseline.descent_cas <= S.bounds.descent_cas_max + 1e-6));
    R.baseline_admissible = admissible(baseline.config_sequence) && in_bounds;
    if (!R.baseline_admissible) {
        R.diagnostics.warning("optimizer.baseline_sequence",
                              "the baseline's configuration sequence or speeds lie outside the admissible set; it is "
                              "kept as a reference only and cannot be returned",
                              "optimizer");
    }

    // Baseline (always computed: the fallback and the reference objective).
    SimSettings rollout = S.rollout;
    rollout.max_wall_time = std::min(rollout.max_wall_time, std::max(0.05, remaining()));
    R.baseline = simulate(P, baseline, rollout);
    ++R.rollouts;
    std::optional<ReplayReport> baseline_replay;
    double replay_cost = 0;  // wall time of one replay, measured on the baseline
    if (R.baseline.feasible()) {
        const auto t0 = Clock::now();
        SimSettings rs = S.rollout;
        rs.max_wall_time = std::max(0.05, remaining());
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
            } else if (P.soft.time) {
                // A soft RTA: provably missed, so it will carry slack (UNABLE RTA).
                R.diagnostics.warning("rta.unreachable", proof->message + " (soft: flown with the least lateness)",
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

    Search search(P, S, R, start, warm);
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
    // Path mode searches the descent speed instead of the TOD / deceleration stations.
    const bool path_mode = (warm ? warm->w.params : baseline).descent_mode == DescentMode::Path;
    auto solve = [&](const ProfileParams& q) { return path_mode ? search.solve_path(q) : search.solve_descent(q); };

    // Phase A: Mach grid with an admissible seed sequence.
    int seq0 = R.baseline_admissible ? baseline.config_sequence : allowed.front();
    const DecisionBounds& B = S.bounds;
    std::vector<double> machs;
    int n = std::max(1, B.mach_grid);
    bool has_rta = false;
    for (const PlanLeg& leg : P.route.plan().legs) has_rta = has_rta || leg.rta.has_value();
    if (warm) {
        // Warm start: the previous sequence and Mach first (the window's end in the
        // RTA's direction follows only when the previous Mach misses an RTA).
        if (admissible(warm->sequence)) seq0 = warm->sequence;
        machs = {warm->mach};
        n = 1;
    } else {
        for (int i = 0; i < n; ++i) {
            machs.push_back(n == 1 ? 0.5 * (B.mach_min + B.mach_max)
                                   : B.mach_min + (B.mach_max - B.mach_min) * i / static_cast<double>(n - 1));
        }
    }
    auto with_mach = [](ProfileParams p, double mach) {
        p.cruise_mach = mach;
        p.climb_mach = std::min(p.climb_mach, mach);
        p.descent_mach = mach;
        return p;
    };
    // A warm start's own schedule (speeds, levels, mode) is the template.
    const ProfileParams& template_params = warm ? warm->w.params : baseline;
    auto params_for = [&](double mach, int seq) {
        ProfileParams p = with_mach(template_params, mach);
        p.config_sequence = seq;
        return p;
    };
    for (double m : machs) {
        if (search.out_of_time()) break;
        std::ostringstream note;
        note << "M" << m << " seq " << seq0;
        record(solve(params_for(m, seq0)), note.str());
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
    // stations of the nearer end held fixed. With soft RTAs a candidate can be
    // "feasible" and still late or early: search then too.
    const Eval* bf0 = best_feasible();
    if ((!bf0 || !rta_ok(bf0->traj)) && !search.out_of_time()) {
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
                // The bracket must hold for one function: both ends re-flown with the
                // same fixed (non-Mach) decisions, crossing the same fixes in order.
                const Trajectory end_lo = search.run(with_mach(fixed, m_lo));
                const Trajectory end_hi = search.run(with_mach(fixed, m_hi));
                const auto rl = rta_residual(end_lo, leg, w), rh = rta_residual(end_hi, leg, w);
                if (!rl || !rh || !(*rl * *rh < 0) || !same_crossing_sequence(end_lo, a.traj) ||
                    !same_crossing_sequence(end_hi, a.traj)) {
                    continue;
                }
                double r_lo = *rl;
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
                record(solve(params_for(m_rta, fixed.config_sequence)), note.str());
            }
        }
    }

    // Path mode: the descent speed is the other RTA lever. From the best schedule
    // meeting everything but the RTAs, bracket one window's residual between the
    // descent CAS bounds (same fixes in the same order) and bisect.
    // Every Mach is a candidate (its lowest-objective schedule), tried in order of
    // the smallest residual; a hit must meet everything else too. If no Mach's
    // descent-CAS range brackets the window, the Mach is bisected with the descent
    // CAS held at the bound that moves the arrival toward it.
    if (path_mode && !search.out_of_time()) {
        const Eval* bf = best_feasible();
        std::vector<const Eval*> per_mach;
        for (const Eval& e : evals) {
            if (!descent_ok(e.traj)) continue;
            const auto same = std::find_if(per_mach.begin(), per_mach.end(), [&](const Eval* o) {
                return o->params.cruise_mach == e.params.cruise_mach &&
                       o->params.config_sequence == e.params.config_sequence;
            });
            if (same == per_mach.end()) {
                per_mach.push_back(&e);
            } else if (e.traj.objective < (*same)->traj.objective) {
                *same = &e;
            }
        }
        const auto& legs = P.route.plan().legs;
        bool done = per_mach.empty() || (bf && rta_ok(bf->traj));
        // record() may reallocate `evals`: once `done`, nothing below reads per_mach / ends again.
        auto record_hit = [&](Eval hit, const std::string& what, const std::string& leg_id) {
            done = true;
            std::ostringstream note;
            note << "RTA root " << what << " (" << leg_id << ")";
            if (hit.traj.feasible()) search.keep_feasible(hit);
            record(std::move(hit), note.str());
        };
        // Bisect one decision between two schedules whose residuals have opposite signs.
        auto bisect = [&](ProfileParams lo, double ProfileParams::*field, double a, double b, double r_a, int leg,
                          const TimeWindow& w, const Trajectory& ref) -> std::optional<Eval> {
            for (int it = 0; it < 14 && !search.out_of_time(); ++it) {
                ProfileParams q = lo;
                q.*field = 0.5 * (a + b);
                if (field == &ProfileParams::cruise_mach) {  // as with_mach
                    q.descent_mach = q.cruise_mach;
                    q.climb_mach = std::min(baseline.climb_mach, q.cruise_mach);
                }
                Trajectory t = search.run(q);
                const auto r = rta_residual(t, leg, w);
                if (!r || !same_crossing_sequence(t, ref)) return std::nullopt;
                if (*r == 0.0) {
                    if (!descent_ok(t)) return std::nullopt;  // in the window, but something else fails
                    return Eval{q, std::move(t)};
                }
                if ((*r > 0) == (r_a > 0)) {
                    a = q.*field;
                    r_a = *r;
                } else {
                    b = q.*field;
                }
            }
            return std::nullopt;
        };
        for (std::size_t li = 0; li < legs.size() && !done && !search.out_of_time(); ++li) {
            if (!legs[li].rta) continue;
            const int leg = static_cast<int>(li);
            const TimeWindow& w = *legs[li].rta;
            auto residual_size = [&](const Eval* e) {
                const auto r = rta_residual(e->traj, leg, w);
                return r ? std::abs(*r) : kInf;
            };
            std::sort(per_mach.begin(), per_mach.end(),
                      [&](const Eval* a, const Eval* b) { return residual_size(a) < residual_size(b); });
            // 1. The descent CAS at each Mach.
            std::vector<std::pair<const Eval*, std::pair<Trajectory, Trajectory>>> ends;
            for (const Eval* base_e : per_mach) {
                if (done || search.out_of_time()) break;
                ProfileParams lo = base_e->params, hi = base_e->params;
                lo.descent_cas = B.descent_cas_min;
                hi.descent_cas = B.descent_cas_max;
                Trajectory t_lo = search.run(lo), t_hi = search.run(hi);
                const auto rl = rta_residual(t_lo, leg, w), rh = rta_residual(t_hi, leg, w);
                if (rl && rh && *rl * *rh < 0 && same_crossing_sequence(t_lo, t_hi)) {
                    if (auto hit = bisect(lo, &ProfileParams::descent_cas, lo.descent_cas, hi.descent_cas, *rl, leg, w,
                                          t_lo)) {
                        const std::string what =
                            "descent " + std::to_string(std::lround(hit->params.descent_cas / units::kt)) + " kt";
                        record_hit(std::move(*hit), what, legs[li].id);
                    }
                }
                ends.push_back({base_e, {std::move(t_lo), std::move(t_hi)}});
            }
            // 2. The Mach at the descent-CAS bound that helps (all late: fastest; all early: slowest).
            if (done || search.out_of_time() || ends.size() < 2) continue;
            std::sort(ends.begin(), ends.end(), [](const auto& a, const auto& b) {
                return a.first->params.cruise_mach < b.first->params.cruise_mach;
            });
            for (const bool fast : {true, false}) {
                for (std::size_t i = 0; i + 1 < ends.size() && !done && !search.out_of_time(); ++i) {
                    const Trajectory& ta = fast ? ends[i].second.second : ends[i].second.first;
                    const Trajectory& tb = fast ? ends[i + 1].second.second : ends[i + 1].second.first;
                    const auto ra = rta_residual(ta, leg, w), rb = rta_residual(tb, leg, w);
                    if (!ra || !rb || !(*ra * *rb < 0) || !same_crossing_sequence(ta, tb) ||
                        ends[i].first->params.config_sequence != ends[i + 1].first->params.config_sequence) {
                        continue;
                    }
                    ProfileParams lo = ends[i].first->params;
                    lo.descent_cas = fast ? B.descent_cas_max : B.descent_cas_min;
                    if (auto hit = bisect(lo, &ProfileParams::cruise_mach, ends[i].first->params.cruise_mach,
                                          ends[i + 1].first->params.cruise_mach, *ra, leg, w, ta)) {
                        std::ostringstream what;
                        what << "M" << hit->params.cruise_mach << " at descent "
                             << std::lround(hit->params.descent_cas / units::kt) << " kt";
                        record_hit(std::move(*hit), what.str(), legs[li].id);
                    }
                }
            }
        }
    }


    // Warm start, RTA moved beyond the Mach window: the window ends' residuals
    // (same sign) give a secant estimate of the Mach that meets the window. Fly it
    // (with a small overshoot); once a schedule meets the RTA, bisect with its
    // descent decisions held between it and the nearest late (or early) Mach for
    // the least change, then solve the descent at that Mach. Two secant steps at
    // most; otherwise the cold search takes over.
    if (warm && has_rta && !search.out_of_time()) {
        const auto& legs = P.route.plan().legs;
        auto rta_met = [&] {
            for (const Eval& e : evals) {
                if (e.traj.feasible() && rta_ok(e.traj)) return true;
            }
            return false;
        };
        // The window's end in the direction the residual asks for (late: faster),
        // both ends when the previous Mach gave no usable residual.
        if (!rta_met()) {
            int late = 0, early = 0;
            for (const Eval& e : evals) {
                if (!descent_ok(e.traj)) continue;
                for (std::size_t li = 0; li < legs.size(); ++li) {
                    if (!legs[li].rta) continue;
                    if (auto r = rta_residual(e.traj, static_cast<int>(li), *legs[li].rta)) {
                        late += *r > 0;
                        early += *r < 0;
                    }
                }
            }
            const double h = warm->w.mach_half_width;
            std::vector<double> ends;
            if (late > 0 || (late == 0 && early == 0)) ends.push_back(std::min(B.mach_max, warm->mach + h));
            if (early > 0 || (late == 0 && early == 0)) ends.push_back(std::max(B.mach_min, warm->mach - h));
            for (double m : ends) {
                if (std::abs(m - warm->mach) < 1e-6 || search.out_of_time()) continue;
                std::ostringstream note;
                note << "warm window M" << m;
                record(solve(params_for(m, seq0)), note.str());
            }
        }
        for (int step = 0; step < 2 && !search.out_of_time(); ++step) {
            bool met = false;
            for (const Eval& e : evals) met = met || (e.traj.feasible() && rta_ok(e.traj));
            if (met) break;
            // The first RTA window with two residuals of one sign at distinct Machs.
            std::optional<double> m_new;
            for (std::size_t li = 0; li < legs.size() && !m_new; ++li) {
                if (!legs[li].rta) continue;
                std::vector<std::pair<double, double>> pts;  // (Mach, residual)
                for (const Eval& e : evals) {
                    if (!descent_ok(e.traj)) continue;
                    if (auto r = rta_residual(e.traj, static_cast<int>(li), *legs[li].rta)) {
                        pts.push_back({e.params.cruise_mach, *r});
                    }
                }
                if (pts.size() < 2) continue;
                std::sort(pts.begin(), pts.end(), [](const auto& a, const auto& b) { return std::abs(a.second) < std::abs(b.second); });
                const auto [m1, r1] = pts[0];
                std::optional<std::pair<double, double>> other;
                for (std::size_t k = 1; k < pts.size(); ++k) {
                    if (std::abs(pts[k].first - m1) > 1e-6) {
                        other = pts[k];
                        break;
                    }
                }
                if (!other || r1 == 0.0 || (r1 > 0) != (other->second > 0) || r1 == other->second) continue;
                const double secant = m1 - r1 * (other->first - m1) / (other->second - r1);
                const double m = std::clamp(m1 + 1.15 * (secant - m1), B.mach_min, B.mach_max);
                if (std::abs(m - m1) > 1e-4) m_new = m;
            }
            if (!m_new) break;
            std::ostringstream note;
            note << "warm RTA secant M" << *m_new;
            record(solve(params_for(*m_new, seq0)), note.str());
        }
        // Least Mach change that meets the RTA: bisect between the meeting schedule
        // and the nearest Mach that does not (descent decisions held), then solve.
        const Eval* in = nullptr;
        for (const Eval& e : evals) {
            if (e.traj.feasible() && rta_ok(e.traj) && (!in || std::abs(e.params.cruise_mach - warm->mach) <
                                                                   std::abs(in->params.cruise_mach - warm->mach))) {
                in = &e;
            }
        }
        const Eval* out = nullptr;
        if (in) {
            for (const Eval& e : evals) {
                if (!descent_ok(e.traj) || rta_ok(e.traj)) continue;
                const bool between = (e.params.cruise_mach - in->params.cruise_mach) * (warm->mach - in->params.cruise_mach) >= 0;
                if (between && (!out || std::abs(e.params.cruise_mach - in->params.cruise_mach) <
                                             std::abs(out->params.cruise_mach - in->params.cruise_mach))) {
                    out = &e;
                }
            }
        }
        if (in && out && std::abs(in->params.cruise_mach - out->params.cruise_mach) > 5e-4) {
            const ProfileParams fixed = in->params;
            double m_in = in->params.cruise_mach, m_out = out->params.cruise_mach;
            std::optional<Eval> hit;
            for (int it = 0; it < 8 && std::abs(m_in - m_out) > 5e-4 && !search.out_of_time(); ++it) {
                const double m = 0.5 * (m_in + m_out);
                ProfileParams q = with_mach(fixed, m);
                Trajectory t = search.run(q);
                if (t.feasible() && rta_ok(t)) {
                    m_in = m;
                    hit = Eval{q, std::move(t)};
                } else {
                    m_out = m;
                }
            }
            if (hit) {
                std::ostringstream note;
                note << "warm RTA least change M" << m_in;
                const int seq = hit->params.config_sequence;
                record(std::move(hit), note.str() + ", descent held");
                record(solve(params_for(m_in, seq)), note.str());
            }
        }
    }

    // Refinement around the best Mach (unconstrained interior optimum). A warm
    // start with RTAs leaves the Mach to the RTA logic above.
    if (const Eval* b = best_feasible(); b && n > 1 && !warm && !search.out_of_time()) {
        const double step = (B.mach_max - B.mach_min) / (n - 1);
        const double m0 = b->params.cruise_mach;
        const int seq = b->params.config_sequence;
        for (double m : {m0 - 0.5 * step, m0 + 0.5 * step}) {
            if (m < B.mach_min - 1e-9 || m > B.mach_max + 1e-9 || search.out_of_time()) continue;
            std::ostringstream note;
            note << "refine M" << m;
            record(solve(params_for(m, seq)), note.str());
        }
    }
    // Warm start without RTAs: the full half-width either side, then further steps
    // of it while the objective keeps improving (the optimum may have moved).
    if (warm && !has_rta && !search.out_of_time()) {
        const double h = warm->w.mach_half_width;
        for (int dir : {-1, 1}) {
            const Eval* b = best_feasible();
            if (!b || h <= 0) break;
            const int seq = b->params.config_sequence;
            double m = b->params.cruise_mach;
            double J_prev = b->traj.objective;
            for (int k = 0; k < 4 && !search.out_of_time(); ++k) {
                m += dir * h;
                if (m < B.mach_min - 1e-9 || m > B.mach_max + 1e-9) break;
                std::ostringstream note;
                note << "warm step M" << m;
                const std::size_t before = evals.size();
                record(solve(params_for(m, seq)), note.str());
                if (evals.size() == before || !evals.back().traj.feasible() || evals.back().traj.objective >= J_prev) break;
                J_prev = evals.back().traj.objective;
            }
        }
    }

    // Phase B: the other admissible configuration sequences at the best Mach.
    {
        const Eval* b = best_feasible();
        const double m_best = b ? b->params.cruise_mach : baseline.cruise_mach;
        for (int q : allowed) {
            if (q == seq0 || warm || search.out_of_time()) continue;  // a warm start keeps its sequence
            std::ostringstream note;
            note << "M" << m_best << " seq " << q;
            record(solve(params_for(m_best, q)), note.str());
        }
    }

    R.cache = search.cache_stats();

    // Acceptance by replay, selected on replayed objective, with schedules that
    // meet every constraint (class 0) ranked ahead of schedules carrying slack on
    // soft constraints (class 1). Within a class, a candidate's replayed objective
    // is at least its rollout objective less `tie` (replay fuel and clock
    // tolerances) when it carries no slack, so it cannot beat the incumbent once
    // its rollout objective reaches it; slack penalties are not bounded that way,
    // so candidates with slack are never pruned on objective.
    const bool baseline_usable = R.baseline_verified && R.baseline_admissible;
    const double J_base = baseline_usable ? R.baseline_replay_objective : kInf;
    const int base_class = baseline_usable && !baseline_replay->replay.all_met() ? 1 : 0;
    auto tie_for = [&](const Trajectory& t) {
        const double fuel_tol = std::max(S.replay.fuel_absolute,
                                         S.replay.fuel_fraction * std::max(t.fuel_used, R.baseline.fuel_used));
        return fuel_tol + P.time_cost * S.replay.crossing_time;
    };
    auto cls = [](const Trajectory& t) { return t.all_met() ? 0 : 1; };
    R.tie_tolerance = tie_for(R.baseline);
    for (const Eval& g : search.feasible_grid()) evals.push_back(g);  // fully feasible grid points, kept as flown
    std::vector<const Eval*> ranked;
    for (const Eval& e : evals) {
        if (e.traj.feasible() && admissible(e.params.config_sequence)) ranked.push_back(&e);
    }
    std::sort(ranked.begin(), ranked.end(), [&](const Eval* a, const Eval* b) {
        if (cls(a->traj) != cls(b->traj)) return cls(a->traj) < cls(b->traj);
        return a->traj.objective < b->traj.objective;
    });
    const Eval* winner = nullptr;
    std::optional<ReplayReport> winner_replay;
    double J_win = kInf;
    int win_class = 2;
    for (const Eval* e : ranked) {
        const int c_class = cls(e->traj);
        const bool slack = c_class == 1;
        if (winner && c_class > win_class) break;  // a slack schedule never displaces a full one
        if (!slack && c_class >= base_class && e->traj.objective >= J_base) break;
        if (!slack && winner && c_class == win_class && e->traj.objective - tie_for(e->traj) >= J_win) break;
        // Keep time for one replay plus the final rollout once something is verified.
        if ((winner || baseline_usable) && remaining() < 1.2 * replay_cost + 0.2) {
            R.diagnostics.info("optimizer.deadline", "verification stopped at the wall-time budget", "optimizer");
            break;
        }
        if (remaining() <= 0.0) break;
        SimSettings rs = S.rollout;
        rs.max_wall_time = remaining();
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
            const int r_class = cls(rep.replay);
            if (!winner || r_class < win_class || (r_class == win_class && rep.replay.objective < J_win)) {
                J_win = rep.replay.objective;
                win_class = r_class;
                winner = e;
                winner_replay = std::move(rep);
            }
        } else {
            c.note = "rejected by replay: " + rep.reason;
        }
        R.candidates.push_back(std::move(c));
    }

    // Output rollout with samples, within the remaining budget; if it cannot
    // finish, the verified rollout itself is returned (without dense samples).
    auto detailed_rollout = [&](const Eval& e) {
        SimSettings detailed = S.rollout;
        detailed.record_samples = true;
        detailed.max_wall_time = std::max(0.05, remaining());
        Trajectory t = simulate(P, e.params, detailed);
        if (t.status == RunStatus::TimeLimit && e.traj.reached_gate()) {
            R.diagnostics.info("optimizer.deadline", "no time left for the detailed output rollout; returning the "
                                                     "verified search rollout", "optimizer");
            return e.traj;
        }
        return t;
    };
    const bool improves = winner && (!baseline_usable || win_class < base_class ||
                                     (win_class == base_class && J_win < J_base - tie_for(winner->traj)));
    if (improves) {
        R.outcome = OptimizationOutcome::VerifiedFeasible;
        R.best = winner->params;
        R.trajectory = detailed_rollout(*winner);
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
        R.trajectory = detailed_rollout(Eval{baseline, R.baseline});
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

}  // namespace

// --- Re-planning after a route change ---

namespace {
bool holding_segment(const RouteSegment& seg) { return seg.role == "hold" || seg.role == "hold-entry"; }
}  // namespace

double distance_to_gate(const Problem& P, double station) {
    const double s_gate = gate_station_of(P);
    double d = 0;
    if (!P.route.segments().empty() && station < P.route.segments().front().s_start) {
        d += P.route.segments().front().s_start - station;  // before the start (an estimate off the route)
    }
    for (const RouteSegment& seg : P.route.segments()) {
        if (holding_segment(seg)) continue;
        const double lo = std::max(seg.s_start, station), hi = std::min(seg.s_end, s_gate);
        if (hi > lo) d += hi - lo;
    }
    return d;
}

double station_at_distance_to_gate(const Problem& P, double distance) {
    const double s_gate = gate_station_of(P);
    const auto& segs = P.route.segments();
    double left = std::max(0.0, distance);
    for (std::size_t k = segs.size(); k-- > 0;) {
        const RouteSegment& seg = segs[k];
        const double hi = std::min(seg.s_end, s_gate);
        const double len = hi - seg.s_start;
        if (len <= 0 || holding_segment(seg)) continue;
        if (left <= len) return hi - left;
        left -= len;
    }
    return segs.empty() ? 0.0 : segs.front().s_start;
}

ProfileParams remap_schedule(const ProfileParams& previous, const Problem& from, const Problem& to, std::string* note) {
    ProfileParams q = previous;
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);
    const double nm = units::nm;
    if (previous.descent_mode == DescentMode::Path) {
        q.tod_station = kInf;
        q.decel_station = kInf;
        os << "path mode: the TOD and deceleration come from the vertical path";
    } else {
        const double s0 = to.route.nearest(to.initial.position).station;
        if (previous.tod_station < 1e100) {
            // Keep the previous solution's offset from the energy estimate, in
            // distance to the gate: the estimate carries any change of the descent
            // requirement (a skipped restriction, a hold altitude).
            const double est_from = estimate_tod_station(from, previous);
            const double est_to = estimate_tod_station(to, previous);
            const double d_prev = distance_to_gate(from, previous.tod_station);
            const double offset = d_prev - distance_to_gate(from, est_from);
            q.tod_station = std::max(s0, station_at_distance_to_gate(to, distance_to_gate(to, est_to) + offset));
            os << "TOD " << d_prev / nm << " NM before the gate (" << offset / nm << " NM from the estimate) -> "
               << distance_to_gate(to, q.tod_station) / nm << " NM";
        }
        if (previous.decel_station < 1e100) {
            const double d = distance_to_gate(from, previous.decel_station);
            q.decel_station = std::max(s0, station_at_distance_to_gate(to, d));
            os << (previous.tod_station < 1e100 ? "; " : "") << "deceleration " << d / nm << " NM before the gate";
        }
        // The new problem may add or remove the descent or the configuration.
        if (!descent_required(to, q)) {
            if (q.tod_station < 1e100) os << "; no descent needed now";
            q.tod_station = kInf;
        } else if (!(q.tod_station < 1e100)) {
            q.tod_station = std::max(s0, estimate_tod_station(to, q));
            os << "; descent added: TOD at the estimate";
        }
        if (!configuration_required(to)) {
            q.decel_station = kInf;
        } else if (!(q.decel_station < 1e100)) {
            q.decel_station = std::max(s0, station_at_distance_to_gate(to, 30 * units::nm));
            os << "; configuration added: deceleration 30 NM before the gate";
        }
    }
    if (note) *note = os.str();
    return q;
}

std::optional<Problem> restart_problem(const Problem& to, const Trajectory& previous, double t_restart,
                                       Diagnostics& diags) {
    const std::string where = "restart";
    if (previous.samples.empty()) {
        diags.error("restart.samples", "the previous trajectory has no samples (record them: SimSettings::record_samples)",
                    where);
        return std::nullopt;
    }
    const auto it = std::upper_bound(previous.samples.begin(), previous.samples.end(), t_restart,
                                     [](double t, const TrajectorySample& s) { return t < s.t; });
    if (it == previous.samples.begin()) {
        diags.error("restart.time", "the restart time lies before the previous trajectory's first sample", where);
        return std::nullopt;
    }
    if (t_restart > previous.t_end + 1e-6) {
        diags.error("restart.time", "the restart time lies after the previous trajectory's end", where);
        return std::nullopt;
    }
    const TrajectorySample& s = *std::prev(it);
    Problem P = to;
    InitialState& in = P.initial;
    in.position = geo::LatLon{s.lat_deg, s.lon_deg};
    in.altitude = s.h_ell;
    in.altitude_datum = AltitudeDatum::Ellipsoidal;
    in.speed = s.tas;
    in.speed_basis = airdata::SpeedBasis::TAS;
    in.heading_deg = s.heading_deg;
    in.flight_path_angle = s.gamma_deg * units::deg;
    in.vertical_speed.reset();
    in.bank = s.bank_deg * units::deg;
    in.fuel = s.mass - in.zero_fuel_mass;
    if (!(in.fuel > 0)) {
        diags.error("restart.mass", "the previous trajectory's mass at the restart is not above the zero-fuel mass", where);
        return std::nullopt;
    }
    const auto flap = static_cast<int>(std::lround(s.flap));
    if (std::abs(s.flap - flap) > 1e-3) {
        diags.warning("restart.transit", "flaps in transit at the restart: set to detent " + std::to_string(flap), where);
    }
    in.flap_detent = flap;
    if (s.gear > 1e-3 && s.gear < 1.0 - 1e-3) {
        diags.warning("restart.transit", "gear in transit at the restart: set " + std::string(s.gear >= 0.5 ? "down" : "up"),
                      where);
    }
    in.gear_down = s.gear >= 0.5;
    in.speedbrake = s.speedbrake;
    in.thrust = s.thrust;
    in.elapsed = s.t;
    // Discrete state the sample alone does not carry: past the top of descent,
    // and where along the route (the lap of a hold).
    in.descending = false;
    for (const EventRecord& e : previous.events) {
        if (e.t <= s.t + 1e-9 && e.kind == "phase" && e.detail.rfind("top of descent", 0) == 0) in.descending = true;
    }
    in.station_hint = s.station;
    const PathProjection pr = P.route.nearest(in.position);
    if (std::abs(pr.cross_track) > units::nm) {
        std::ostringstream os;
        os << "the restart point lies " << std::abs(pr.cross_track) / units::nm << " NM off the new route";
        diags.warning("restart.off_route", os.str(), where);
    }
    Diagnostics check;
    if (!make_initial_state(P, check)) {
        diags.append(check);
        return std::nullopt;
    }
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);
    os << "restart at t = " << s.t << " s, " << pr.station / units::nm << " NM along the new route, "
       << s.pressure_altitude / units::ft << " ft pressure altitude, mass " << s.mass << " kg";
    diags.info("restart.state", os.str(), where);
    return P;
}

namespace {
// The soft-constraint penalty of one missed margin, as Engine::finish computes it.
double soft_penalty(const MarginRecord& m, const SoftConstraintPolicy& sp) {
    double s = m.slack();
    if (m.id.rfind("rta.", 0) == 0) return sp.w_time * (s * s + sp.a_time * s);
    if (m.kind == "altitude") return sp.w_altitude * (s * s + sp.a_altitude * s);
    if (m.unit == "Mach") s *= 600.0;
    return sp.w_speed * (s * s + sp.a_speed * s);
}
// UNABLE text per missed soft margin: Engine::finish appends one entry per such
// margin, in margin order.
std::map<std::string, std::string> unable_by_id(const Trajectory& t) {
    std::map<std::string, std::string> out;
    std::size_t k = 0;
    for (const MarginRecord& m : t.margins) {
        if (!m.soft || m.met()) continue;
        if (k < t.unable.size()) out[m.id] = t.unable[k];
        ++k;
    }
    return out;
}
}  // namespace

Trajectory splice_trajectory(const Trajectory& prefix, const Trajectory& suffix, double t_split, double time_cost,
                             const SoftConstraintPolicy& soft) {
    Trajectory out = suffix;
    const double eps = 1e-9;
    // Fuel burnt before the split: the suffix's samples count from its own start.
    const double fuel_before = prefix.mass_start - suffix.mass_start;
    out.samples.clear();
    for (const TrajectorySample& s : prefix.samples) {
        if (s.t < t_split - eps) out.samples.push_back(s);
    }
    for (TrajectorySample s : suffix.samples) {
        s.fuel_used += fuel_before;
        out.samples.push_back(s);
    }
    out.crossings.clear();
    for (const CrossingRecord& c : prefix.crossings) {
        if (c.t < t_split - eps) out.crossings.push_back(c);
    }
    for (const CrossingRecord& c : suffix.crossings) {
        if (c.t >= t_split - eps) out.crossings.push_back(c);
    }
    out.events.clear();
    for (const EventRecord& e : prefix.events) {
        if (e.t < t_split - eps) out.events.push_back(e);
    }
    out.events.insert(out.events.end(), suffix.events.begin(), suffix.events.end());
    // Margins: only each run's minimum is known. A prefix minimum before the split
    // belongs to the flown part. One after it that is met is met before it too and
    // is left to the suffix; a violated one may have been violated in the flown part
    // as well, so it is kept, conservatively, with a warning.
    for (const MarginRecord& m : prefix.margins) {
        if (!m.evaluated) continue;
        if (m.t >= t_split - eps) {
            if (m.met()) continue;
            out.diagnostics.warning("splice.prefix_margin",
                                    m.id + ": the previous trajectory's worst value lies after the split; kept, since "
                                           "it may also have been violated before the split",
                                    m.leg_id);
        }
        auto same = std::find_if(out.margins.begin(), out.margins.end(), [&](const MarginRecord& o) { return o.id == m.id; });
        if (same == out.margins.end()) {
            out.margins.push_back(m);
        } else if (!same->evaluated || m.margin < same->margin) {
            *same = m;
        }
    }
    // Soft-constraint penalty and UNABLE list over the whole flight.
    const auto alerts_suffix = unable_by_id(suffix), alerts_prefix = unable_by_id(prefix);
    out.penalty = 0;
    out.unable.clear();
    for (const MarginRecord& m : out.margins) {
        if (!m.soft || m.met()) continue;
        out.penalty += soft_penalty(m, soft);
        if (auto it = alerts_suffix.find(m.id); it != alerts_suffix.end()) {
            out.unable.push_back(it->second);
        } else if (auto jt = alerts_prefix.find(m.id); jt != alerts_prefix.end()) {
            out.unable.push_back(jt->second);
        } else {
            out.unable.push_back("UNABLE " + m.leg_id + ": " + m.id);
        }
    }
    // The paths built before the split, then the suffix's.
    out.vertical_paths.clear();
    for (const VerticalPath& vp : prefix.vertical_paths) {
        if (vp.built_t < t_split - eps) out.vertical_paths.push_back(vp);
    }
    out.vertical_paths.insert(out.vertical_paths.end(), suffix.vertical_paths.begin(), suffix.vertical_paths.end());
    out.t_start = prefix.t_start;
    out.mass_start = prefix.mass_start;
    out.fuel_used = out.mass_start - out.mass_end;
    out.objective = out.fuel_used + time_cost * (out.t_end - out.t_start) + out.penalty;
    // Work counters: the computation of both runs.
    out.steps += prefix.steps;
    out.rhs_evaluations += prefix.rhs_evaluations;
    out.event_localizations += prefix.event_localizations;
    out.wall_time += prefix.wall_time;
    return out;
}

}  // namespace strangetide
