#include "strangetide/vnav.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "strangetide/atmosphere.hpp"
#include "strangetide/guidance.hpp"

namespace strangetide {

std::string_view to_string(VerticalPath::Kind kind) {
    switch (kind) {
        case VerticalPath::Kind::Cruise: return "cruise";
        case VerticalPath::Kind::Idle: return "idle";
        case VerticalPath::Kind::Geometric: return "geometric";
        case VerticalPath::Kind::Deceleration: return "decel";
        case VerticalPath::Kind::Level: return "level";
        case VerticalPath::Kind::Final: return "final";
    }
    return "?";
}

double required_air_gamma(double path_angle, double tas, double wind_along, double wind_up) {
    // Fixed point on gamma: V_g,along depends on cos(gamma), a contraction for any
    // physical path angle.
    const double t = std::tan(path_angle);
    const double v = std::max(tas, 1.0);
    double gamma = path_angle;
    for (int i = 0; i < 50; ++i) {
        const double vg = v * std::cos(gamma) + wind_along;
        const double next = std::asin(std::clamp((vg * t - wind_up) / v, -1.0, 1.0));
        const bool done = std::abs(next - gamma) < 1e-15;
        gamma = next;
        if (done) break;
    }
    return gamma;
}

// ---------------------------------------------------------------------------
// Queries

namespace {

// i such that points[i-1].station <= s < points[i].station (1 <= i <= n-1), for
// points.front().station <= s < points.back().station.
std::size_t interval_of(const std::vector<VerticalPath::Point>& p, double s) {
    const auto it =
        std::upper_bound(p.begin(), p.end(), s, [](double v, const VerticalPath::Point& q) { return v < q.station; });
    return std::clamp<std::size_t>(static_cast<std::size_t>(it - p.begin()), 1, p.size() - 1);
}

}  // namespace

double VerticalPath::altitude_at(double s) const {
    if (points.empty()) return cruise_altitude;
    if (s <= points.front().station) return points.front().altitude;
    if (s >= points.back().station) return points.back().altitude;
    const std::size_t i = interval_of(points, s);
    const Point& a = points[i - 1];
    const Point& b = points[i];
    const double f = (s - a.station) / std::max(b.station - a.station, 1e-9);
    return a.altitude + f * (b.altitude - a.altitude);
}

double VerticalPath::gradient_at(double s) const {
    if (points.size() < 2 || s < points.front().station || s >= points.back().station) return 0.0;
    const std::size_t i = interval_of(points, s);
    const Point& a = points[i - 1];
    const Point& b = points[i];
    return (b.altitude - a.altitude) / std::max(b.station - a.station, 1e-9);
}

double VerticalPath::cas_at(double s) const {
    if (points.empty()) return kInf;
    if (s <= points.front().station) return points.front().cas;
    if (s >= points.back().station) return points.back().cas;
    const std::size_t i = interval_of(points, s);
    const Point& a = points[i - 1];
    const Point& b = points[i];
    const double f = (s - a.station) / std::max(b.station - a.station, 1e-9);
    return a.cas + f * (b.cas - a.cas);
}

VerticalPath::Kind VerticalPath::kind_at(double s) const {
    if (points.size() < 2 || s < points.front().station) return Kind::Cruise;
    if (s >= points.back().station) return points.back().kind;
    return points[interval_of(points, s)].kind;
}

bool VerticalPath::idle_at(double s) const {
    if (points.size() < 2 || s < points.front().station) return false;
    if (s >= points.back().station) return points.back().idle;
    return points[interval_of(points, s)].idle;
}

double VerticalPath::next_pin_after(double s) const {
    double best = end_station;
    for (const Constraint& c : constraints) {
        if (c.pinned && c.station > s && c.station < best) best = c.station;
    }
    return best;
}

// ---------------------------------------------------------------------------
// Builder

namespace {

constexpr double kStep = 1.0 * units::nm;    // backward integration step
constexpr double kInset = 50.0 * units::ft;  // a pinned one-sided bound is flown this far inside
constexpr double kStabilization = 15.0;      // s at the approach speed before the end

struct Window {
    int leg_index = -1;
    std::string fix;
    double station = 0;
    double lower = -kInf, upper = kInf;  // pressure altitude
    bool at = false;                     // an AT restriction: lower == upper
    std::string published;
};

struct Node {
    double s = 0;  // station
    double z = 0;  // ellipsoidal height
    double H = 0;  // pressure altitude
    double V = 0;  // TAS
    double cas = 0;
    double e = 0;    // idle specific-energy rate per ground metre at this node (J/kg/m, < 0)
    double psi = 0;  // along-track ground speed
    VerticalPath::Kind kind = VerticalPath::Kind::Idle;  // of the interval from here to the next node downstream
    bool approach = false;  // inside the approach deceleration (between the decel point and the end)
    bool fixed = false;     // the interval to the next node downstream has a fixed shape (level, final angle)
    bool idle = false;      // that interval is flown at idle thrust
    int window = -1;        // restriction at this station
};

class Builder {
public:
    explicit Builder(const PathBuildContext& c)
        : c_(c), ac_(*c.aircraft), route_(*c.route), wx_(*c.weather), prof_(*c.profile) {}

    VerticalPath build(const std::string& reason);

private:
    const PathBuildContext& c_;
    const AircraftModel& ac_;
    const CompiledRoute& route_;
    const WeatherModel& wx_;
    const ProfileParams& prof_;
    std::vector<Window> windows_;
    std::vector<std::pair<double, double>> level_spans_;  // holds
    struct Final {
        double s0, s1, angle;
    };
    std::vector<Final> finals_;
    double s_stab_ = kInf;  // start of the stabilization stretch before the end
    double flap_final_ = 0, gear_final_ = 0;
    std::vector<Node> nodes_;   // backward: nodes_[0] is the end
    std::vector<bool> pinned_;  // per window: the path was laid through it
    std::vector<std::string> notes_;
    bool level_only_ = false;
    double ramp_s0_ = kInf, ramp_v0_ = 0;  // TOD ramp: from ramp_v0_ (CAS) at station ramp_s0_

    double t_at(double s) const { return c_.t + std::max(0.0, s - c_.station) / std::max(c_.ground_speed, 100.0); }

    // The route point at station s, memoized: a step evaluates many states at one station.
    mutable double point_station_ = kNaN;
    mutable PathPoint point_;
    const PathPoint& point(double s) const {
        const double c = std::clamp(s, 0.0, route_.length());
        if (!(c == point_station_)) {
            point_ = route_.point_at(c);
            point_station_ = c;
        }
        return point_;
    }

    StageContext stage(double s, double z, double tas, double gamma, double flap, double gear) const {
        const PathPoint& pp = point(s);
        StateVector x{};
        x[kLat] = pp.position.lat_deg * units::deg;
        x[kLon] = pp.position.lon_deg * units::deg;
        x[kH] = z;
        x[kTas] = tas;
        x[kGamma] = gamma;
        x[kPsi] = pp.azimuth_deg * units::deg;
        x[kMass] = c_.mass;
        x[kFlap] = flap;
        x[kGear] = gear;
        StageContext ctx;
        prepare_stage(t_at(s), x, c_.epoch_unix, ac_, wx_, c_.model, ctx);
        return ctx;
    }

    // Along-track ground speed with the aircraft crabbed onto the path.
    static double along_ground_speed(const StageContext& ctx) {
        const double az = ctx.psi;
        const double we = ctx.wx.wind[0], wn = ctx.wx.wind[1];
        const double w_along = we * std::sin(az) + wn * std::cos(az);
        const double w_cross = we * std::cos(az) - wn * std::sin(az);
        const double vh = ctx.V * std::cos(ctx.gamma);
        return std::max(30.0, std::sqrt(std::max(1.0, vh * vh - w_cross * w_cross)) + w_along);
    }

    // Specific energy rate at idle per ground metre: (T_idle - D) / m * V / V_g.
    double energy_rate(const StageContext& ctx, double psi) const {
        const double drag = aero_forces(ctx, ac_, std::cos(ctx.gamma)).drag;
        return (ctx.thrust_idle - drag) / ctx.mass * ctx.V / psi;
    }

    // Ellipsoidal height of pressure altitude H at station s (Newton on the column).
    double height_of(double s, double H, double z_guess) const {
        const PathPoint& pp = point(s);
        const double lat = pp.position.lat_deg * units::deg, lon = pp.position.lon_deg * units::deg;
        double z = z_guess;
        WeatherSample w;
        for (int i = 0; i < 8; ++i) {
            wx_.sample(c_.epoch_unix + t_at(s), lat, lon, z, w);
            const double h = atmosphere::pressure_altitude(w.ambient.p);
            const double dz = (H - h) * w.ambient.T / atmosphere::isa_temperature(h);
            z += dz;
            if (std::abs(dz) < 0.005) break;
        }
        return z;
    }

    // Height of a level step (constant pressure altitude H) at station s: the
    // previous height unless the isobaric surface tilts there (a horizontal pressure
    // gradient), then Newton on the column.
    double level_height(double s, double H, double z) const {
        const PathPoint& pp = point(s);
        WeatherSample w;
        wx_.sample(c_.epoch_unix + t_at(s), pp.position.lat_deg * units::deg, pp.position.lon_deg * units::deg, z, w);
        if (std::abs(atmosphere::pressure_altitude(w.ambient.p) - H) < 0.01) return z;
        return height_of(s, H, z);
    }

    // A restriction value in its own datum, as a pressure altitude at the fix.
    double pressure_altitude_of(const AltitudeWindow& w, double value, double s) const {
        switch (w.datum) {
            case AltitudeDatum::PressureAltitude: return value;
            case AltitudeDatum::Qnh:
                return atmosphere::pressure_altitude(atmosphere::pressure_at_baro_altitude(value, w.altimeter_setting));
            case AltitudeDatum::Msl:
            case AltitudeDatum::Ellipsoidal: break;
        }
        const PathPoint& pp = point(s);
        const double lat = pp.position.lat_deg * units::deg, lon = pp.position.lon_deg * units::deg;
        WeatherSample smp;
        wx_.sample(c_.epoch_unix + t_at(s), lat, lon, 0.0, smp);
        const double h_ell = w.datum == AltitudeDatum::Msl ? value + smp.geoid_undulation : value;
        wx_.sample(c_.epoch_unix + t_at(s), lat, lon, h_ell, smp);
        return atmosphere::pressure_altitude(smp.ambient.p);
    }

    // Configuration out at CAS `cas` during the approach deceleration: the steps of
    // the sequence, in order, whose permission speed has been reached - counted
    // only once the actuator has arrived (the speed lost during its travel at the
    // planned rate), so the planned drag never leads the real one.
    std::pair<double, double> config_at(const StageContext& ctx, double cas) const {
        double flap = 0, gear = 0;
        if (!c_.sequence) return {flap, gear};
        const double slack = prof_.placard_margin - 1.0 * units::kt;
        for (const ConfigStep& st : *c_.sequence) {
            const SpeedPlacard* placard = nullptr;
            double travel = 0;
            if (st.kind == ConfigStep::Kind::Flap) {
                if (st.detent < 0 || st.detent >= ac_.detent_count()) continue;
                placard = &ac_.flaps[static_cast<std::size_t>(st.detent)].vfe;
                for (int d = static_cast<int>(flap) + 1; d <= st.detent; ++d) {
                    travel += ac_.flaps[static_cast<std::size_t>(d)].extend_time;
                }
            } else if (st.kind == ConfigStep::Kind::GearDown) {
                placard = &ac_.vlo_extend;
                travel = ac_.gear_extend_time;
            } else {
                continue;  // speedbrake steps are not predicted
            }
            if (placard->active()) {
                StageContext cc = ctx;
                cc.flap = flap;
                // The planned rate is a TAS rate: the CAS lost is that times CAS/TAS.
                const double arrived = to_cas(cc, ac_, placard->value, placard->basis) - slack -
                                       c_.decel_rate * travel * ctx.air.cas / std::max(ctx.V, 30.0);
                if (cas > arrived + 1e-9) break;
            }
            if (st.kind == ConfigStep::Kind::Flap)
                flap = std::max(flap, static_cast<double>(st.detent));
            else
                gear = 1.0;
        }
        return {flap, gear};
    }

    // The clean descent speed target at a predicted state. With a TOD ramp (the
    // deceleration from a faster cruise speed planned into the top of the
    // descent), its schedule term is at least that ramp.
    double sched(const StageContext& ctx, double s) const {
        if (!(ramp_v0_ > 0)) return c_.speed_schedule(ctx, s, -1.0);
        const double desc = std::min(prof_.descent_cas, airdata::cas_from_mach(prof_.descent_mach, ctx.air.p));
        const double cas_rate = c_.decel_rate * ctx.air.cas / std::max(ctx.V, 30.0);
        const double ramp = ramp_v0_ - cas_rate * std::max(0.0, s - ramp_s0_) / along_ground_speed(ctx);
        return c_.speed_schedule(ctx, s, std::max(desc, ramp));
    }

    bool in_level(double a, double b) const {
        const double mid = 0.5 * (a + b);
        if (mid > s_stab_) return true;
        for (const auto& [lo, hi] : level_spans_) {
            if (mid > lo && mid < hi) return true;
        }
        return false;
    }

    const Final* final_on(double a, double b) const {
        const double mid = 0.5 * (a + b);
        for (const Final& f : finals_) {
            if (mid > f.s0 && mid < f.s1) return &f;
        }
        return nullptr;
    }

    // Fill speed, CAS, energy rate and along-track speed of `m` (altitude given),
    // the interval from `m` to the downstream node `n`, at the planned
    // deceleration rate (the approach phase ends where the ramp meets the clean
    // schedule: the deceleration point).
    void speed_at(const Node& n, Node& m, bool hold_speed) const {
        const double ds = n.s - m.s;
        const double gamma = -std::atan2(std::max(0.0, m.H - n.H), std::max(ds, 1.0));
        double V2 = n.V;
        m.approach = n.approach;
        if (!hold_speed) {
            const double ramp = n.V + c_.decel_rate * ds / std::max(n.psi, 30.0);
            const StageContext probe = stage(m.s, m.z, ramp, gamma, 0.0, 0.0);
            const double v_sched = airdata::tas_from_cas(sched(probe, m.s), probe.air.p, probe.air.T);
            V2 = std::min(ramp, v_sched);
            if (n.approach && ramp >= v_sched) m.approach = false;
        }
        m.V = V2;
        StageContext ctx = stage(m.s, m.z, V2, gamma, 0.0, 0.0);
        if (m.approach) {
            // The configuration out at this CAS (CAS does not depend on it).
            const auto cfg = config_at(ctx, ctx.air.cas);
            if (cfg.first > 0 || cfg.second > 0) ctx = stage(m.s, m.z, V2, gamma, cfg.first, cfg.second);
        }
        m.cas = ctx.air.cas;
        m.psi = along_ground_speed(ctx);
        m.e = energy_rate(ctx, m.psi);
    }

    // One backward step of the idle (or deceleration) descent from `n` to s2.
    Node idle_step(const Node& n, double s2) const {
        const double ds = n.s - s2;
        const double E1 = phys::g0 * n.z + 0.5 * n.V * n.V;
        Node m;
        m.s = s2;
        m.approach = n.approach;
        m.window = -1;
        // Predictor: all of the idle energy into height.
        m.z = level_only_ ? n.z : n.z - n.e * ds / phys::g0;
        m.H = n.H;
        double e2 = n.e;
        for (int it = 0; it < 3; ++it) {
            const double e_avg = 0.5 * (n.e + e2);
            const double E2 = E1 - e_avg * ds;  // e < 0: more energy upstream
            // Planned speed: the schedule, or the deceleration ramp toward it.
            const double ramp = n.V + c_.decel_rate * ds / std::max(n.psi, 30.0);
            const StageContext probe = stage(s2, m.z, ramp, -0.05, 0.0, 0.0);
            const double v_sched = airdata::tas_from_cas(sched(probe, s2), probe.air.p, probe.air.T);
            double V2 = std::min(ramp, v_sched);
            bool approach = n.approach && ramp < v_sched;
            double z2 = (E2 - 0.5 * V2 * V2) / phys::g0;
            if (level_only_ || z2 < n.z) {
                // Descending cannot supply the planned deceleration: level, the
                // speed takes the energy (and never above the planned speed).
                z2 = n.z;
                V2 = std::min(V2, std::sqrt(std::max(n.V * n.V, 2.0 * (E2 - phys::g0 * n.z))));
                approach = n.approach && V2 < v_sched - 1e-6;
            }
            m.z = z2;
            m.V = V2;
            m.approach = approach;
            const double gamma = -std::atan2(std::max(0.0, m.z - n.z), ds);
            StageContext ctx = stage(s2, m.z, V2, gamma, 0.0, 0.0);
            if (m.approach) {
                const auto cfg = config_at(ctx, ctx.air.cas);
                if (cfg.first > 0 || cfg.second > 0) ctx = stage(s2, m.z, V2, gamma, cfg.first, cfg.second);
            }
            m.H = ctx.air.pressure_altitude;
            m.cas = ctx.air.cas;
            m.psi = along_ground_speed(ctx);
            m.e = energy_rate(ctx, m.psi);
            e2 = m.e;
            m.kind = m.approach || V2 < v_sched - 0.05 ? VerticalPath::Kind::Deceleration : VerticalPath::Kind::Idle;
        }
        m.idle = true;
        return m;
    }

    // A fixed-shape step: level (holds, stabilization) or a published final angle.
    Node fixed_step(const Node& n, double s2, const Final* fin, bool stabilization) const {
        Node m;
        m.s = s2;
        m.fixed = true;
        m.kind = fin ? VerticalPath::Kind::Final : VerticalPath::Kind::Level;
        m.H = fin ? n.H + std::tan(fin->angle) * (n.s - s2) : n.H;
        m.z = fin ? height_of(s2, m.H, n.z + (m.H - n.H)) : level_height(s2, m.H, n.z);
        speed_at(n, m, stabilization);
        return m;
    }

    // Interval shape of node i (to node i-1): fixed level/final, or free.
    double fixed_rise(std::size_t i, bool finals_free) const {
        const Node& m = nodes_[i];
        const Node& n = nodes_[i - 1];
        if (!m.fixed) return kNaN;
        if (m.kind == VerticalPath::Kind::Final) {
            if (finals_free) return kNaN;
            const Final* f = final_on(m.s, n.s);
            return f ? std::tan(f->angle) * (n.s - m.s) : 0.0;
        }
        return 0.0;
    }

    // Re-lay nodes (ip, k] so node k is at pressure altitude Hk: the free intervals
    // share one constant angle (a geometric segment); fixed ones keep their shape.
    void relay(std::size_t ip, std::size_t k, double Hk) {
        bool finals_free = false;
        double fixed_dh = 0, free_len = 0;
        auto measure = [&] {
            fixed_dh = 0;
            free_len = 0;
            for (std::size_t i = ip + 1; i <= k; ++i) {
                const double r = fixed_rise(i, finals_free);
                if (std::isnan(r))
                    free_len += nodes_[i - 1].s - nodes_[i].s;
                else
                    fixed_dh += r;
            }
        };
        measure();
        if (free_len < 1.0) {
            finals_free = true;  // a restriction overrides a published angle it cannot meet
            measure();
        }
        double rise = 0;  // pressure altitude per metre, going backward
        if (free_len >= 1.0) rise = (Hk - nodes_[ip].H - fixed_dh) / free_len;
        if (rise < 0) {
            std::ostringstream os;
            os << "the path would have to climb to meet " << windows_[static_cast<std::size_t>(nodes_[k].window)].fix
               << " (" << windows_[static_cast<std::size_t>(nodes_[k].window)].published << "); flown level instead";
            notes_.push_back(os.str());
            rise = 0;
        }
        for (std::size_t i = ip + 1; i <= k; ++i) {
            Node& m = nodes_[i];
            const Node& n = nodes_[i - 1];
            const double r = fixed_rise(i, finals_free);
            const double ds = n.s - m.s;
            m.H = n.H + (std::isnan(r) ? rise * ds : r);
            m.z = height_of(m.s, m.H, m.z);
            if (std::isnan(r)) {
                m.kind = VerticalPath::Kind::Geometric;
                m.fixed = false;
            }
            speed_at(n, m, m.s > s_stab_ - 1e-6 && n.s > s_stab_ - 1e-6);
            // Idle thrust where the line loses energy faster than idle does (drag
            // required); otherwise the autothrust holds the speed on it.
            const double e_line = (phys::g0 * (n.z - m.z) + 0.5 * (n.V * n.V - m.V * m.V)) / std::max(ds, 1e-6);
            m.idle = !m.fixed && e_line <= 0.5 * (m.e + n.e);
        }
    }

    // The window's target when the idle path misses it.
    double pin_value(const Window& w, double H) const {
        if (w.at) return w.lower;
        double lo = w.lower, hi = w.upper;
        if (lo > -1e100 && hi < 1e100 && hi - lo < 2 * kInset) return 0.5 * (lo + hi);
        if (lo > -1e100) lo += kInset;
        if (hi < 1e100) hi -= kInset;
        return std::clamp(H, lo, hi);
    }

    bool meets(const Window& w, double H) const {
        if (w.at) return std::abs(H - w.lower) <= 1.0;
        double lo = w.lower, hi = w.upper;
        if (lo > -1e100 && hi < 1e100 && hi - lo < 2 * kInset) return H >= lo - 1.0 && H <= hi + 1.0;
        return (lo < -1e100 || H >= lo + kInset - 1.0) && (hi > 1e100 || H <= hi - kInset + 1.0);
    }

    void collect();
    void finish(VerticalPath& vp, double H_cruise);
};

void Builder::collect() {
    const auto& legs = route_.plan().legs;
    // Restrictions strictly between the build station and the end (hold laps and
    // hold legs excluded: a hold flies its own altitude).
    for (const RouteCrossing& cr : route_.crossings()) {
        if (cr.station <= c_.station + 1.0 || cr.station >= c_.end_station - 1.0) continue;
        if (cr.kind == CrossingKind::HoldPassage) continue;
        const PlanLeg& leg = legs[static_cast<std::size_t>(cr.leg_index)];
        if (leg.hold) continue;
        Window w;
        w.leg_index = cr.leg_index;
        w.fix = cr.fix_ident;
        w.station = cr.station;
        bool any = false;
        // Nominal bounds, and the effective ones with each window's own tolerance.
        double lo_eff = -kInf, hi_eff = kInf;
        for (const AltitudeWindow* aw : altitude_windows(leg)) {
            any = true;
            if (aw->has_lower()) {
                const double v = pressure_altitude_of(*aw, aw->lower, cr.station);
                w.lower = std::max(w.lower, v);
                lo_eff = std::max(lo_eff, v - aw->tolerance);
            }
            if (aw->has_upper()) {
                const double v = pressure_altitude_of(*aw, aw->upper, cr.station);
                w.upper = std::min(w.upper, v);
                hi_eff = std::min(hi_eff, v + aw->tolerance);
            }
            w.published += (w.published.empty() ? "" : "; ") + aw->published;
            if (aw->form() == ConstraintForm::At) w.at = true;
        }
        if (!any) continue;
        if (w.lower > w.upper + 1.0) {
            if (!(lo_eff <= hi_eff + 1.0)) {
                notes_.push_back("contradictory windows at " + w.fix + " (" + w.published + ")");
                continue;
            }
            // Tolerant windows whose nominal bounds cross but whose effective
            // intervals overlap (a procedure join): flown at the middle of the overlap.
            w.lower = w.upper = 0.5 * (lo_eff + hi_eff);
            w.at = true;
        }
        w.at = w.at && std::abs(w.upper - w.lower) < 1.0;
        windows_.push_back(std::move(w));
    }
    pinned_.assign(windows_.size(), false);
    // Holds are level; published final angles fix their legs.
    for (const RouteSegment& seg : route_.segments()) {
        if (seg.s_end <= c_.station || seg.s_start >= c_.end_station) continue;
        if ((seg.role == "hold" || seg.role == "hold-entry") && seg.leg_index >= 0 &&
            legs[static_cast<std::size_t>(seg.leg_index)].hold) {
            if (!level_spans_.empty() && std::abs(level_spans_.back().second - seg.s_start) < 1.0) {
                level_spans_.back().second = seg.s_end;
            } else {
                level_spans_.push_back({seg.s_start, seg.s_end});
            }
        }
    }
    for (std::size_t i = 1; i < legs.size(); ++i) {
        if (!legs[i].vertical_angle || !(*legs[i].vertical_angle > 0)) continue;
        const RouteCrossing* cr = route_.crossing_for_leg(static_cast<int>(i));
        if (!cr) continue;
        double s0 = cr->station;
        for (const RouteSegment& seg : route_.segments()) {
            if (seg.leg_index == static_cast<int>(i)) s0 = std::min(s0, seg.s_start);
        }
        finals_.push_back({s0, std::min(cr->station, c_.end_station), *legs[i].vertical_angle});
    }
}

VerticalPath Builder::build(const std::string& reason) {
    VerticalPath vp;
    vp.reason = reason;
    vp.cruise_altitude = c_.cruise_altitude;
    vp.built_t = c_.t;
    vp.built_station = c_.station;
    vp.built_mass = c_.mass;
    vp.end_station = c_.end_station;
    const double H_cr = c_.cruise_altitude;
    const double s0 = c_.station;
    const double s_end = c_.end_station;
    if (s_end <= s0 + 10.0) return vp;

    // The end: its windows in pressure altitude.
    double L = -kInf, U = kInf;
    for (const AltitudeWindow& w : c_.end_windows) {
        if (w.has_lower()) L = std::max(L, pressure_altitude_of(w, w.lower, s_end));
        if (w.has_upper()) U = std::min(U, pressure_altitude_of(w, w.upper, s_end));
    }
    collect();
    // An "at or below" window below the cruise level after the top of climb also
    // needs the descent, even when the end itself has no upper bound: the path never
    // climbs, so it then ends level at the lowest such pin. Still climbing, a window
    // at or above the present altitude is a climb constraint (the climb levels under it).
    const bool climbing = c_.present_altitude < H_cr - 1.0 * units::ft;
    double ceiling = kInf;
    for (const Window& w : windows_) {
        if (climbing && w.upper > c_.present_altitude - kInset) continue;
        if (w.station >= c_.top_of_climb && w.upper < H_cr - 1.0 * units::ft) {
            ceiling = std::min(ceiling, pin_value(w, w.upper));
        }
    }
    const bool end_descends = U < H_cr - 1.0 * units::ft;
    const bool descend = end_descends || ceiling < H_cr - 1.0 * units::ft;
    if (!descend && !c_.configure) return vp;
    level_only_ = !descend;
    double H_end = H_cr;
    if (end_descends) {
        H_end = L > -1e100 ? 0.5 * (L + U) : U - kInset;
        if (L > -1e100 && L == U) H_end = L;
    } else if (descend) {
        H_end = ceiling;
        if (L > H_end) {
            notes_.push_back("the end's lower bound lies above an earlier ceiling; the path ends at the ceiling");
        }
    }
    H_end = std::min(H_end, H_cr);
    vp.end_altitude = H_end;

    // Final configuration (for the approach speed) and the stabilization stretch.
    if (c_.sequence) {
        for (const ConfigStep& st : *c_.sequence) {
            if (st.kind == ConfigStep::Kind::Flap) flap_final_ = std::max(flap_final_, static_cast<double>(st.detent));
            if (st.kind == ConfigStep::Kind::GearDown) gear_final_ = 1.0;
        }
    }

    // Two passes when the cruise speed at the TOD is above the descent speed: the
    // second plans that deceleration into the top of the descent (a shallower start
    // and an earlier TOD), as an FMS predicts it.
    const std::vector<std::string> collect_notes = notes_;
    double tod = kInf;
    for (int pass = 0; pass < 2; ++pass) {
        nodes_.clear();
        notes_ = collect_notes;
        pinned_.assign(windows_.size(), false);
        // End node.
        Node end;
        end.s = s_end;
        end.H = H_end;
        end.z = height_of(s_end, H_end, H_end);
        end.approach = c_.configure;
        {
            StageContext ctx =
                stage(s_end, end.z, 80.0, 0.0, c_.configure ? flap_final_ : 0.0, c_.configure ? gear_final_ : 0.0);
            double v_cas = 0;
            if (c_.configure) {
                v_cas = to_cas(ctx, ac_, prof_.approach_ias, airdata::SpeedBasis::IAS);
                for (const SpeedWindow& w : c_.end_speeds) {
                    if (const auto up = w.upper_at(ctx.air.p))
                        v_cas = std::min(v_cas, to_cas(ctx, ac_, up->value, up->basis) - 3.0 * units::kt);
                }
                v_cas = std::max(v_cas, min_operating_cas(ctx, ac_) + 3.0 * units::kt);
            } else {
                v_cas = sched(ctx, s_end);
            }
            const double tas = airdata::tas_from_cas(v_cas, ctx.air.p, ctx.air.T);
            ctx = stage(s_end, end.z, tas, 0.0, c_.configure ? flap_final_ : 0.0, c_.configure ? gear_final_ : 0.0);
            end.V = tas;
            end.cas = ctx.air.cas;
            end.psi = along_ground_speed(ctx);
            end.e = energy_rate(ctx, end.psi);
        }
        nodes_.push_back(end);
        s_stab_ = c_.configure ? std::max(s0, s_end - kStabilization * end.psi) : kInf;

        // Breakpoints: restrictions, span ends, stabilization, the build station.
        std::vector<double> breaks = {s0};
        if (s_stab_ < 1e100) breaks.push_back(s_stab_);
        for (const Window& w : windows_) breaks.push_back(w.station);
        for (const auto& [a, b] : level_spans_) {
            breaks.push_back(a);
            breaks.push_back(b);
        }
        for (const Final& f : finals_) {
            breaks.push_back(f.s0);
            breaks.push_back(f.s1);
        }
        std::sort(breaks.begin(), breaks.end());

        std::size_t ip = 0;  // last pinned node
        tod = kInf;
        auto window_at = [&](double s) {
            for (std::size_t j = 0; j < windows_.size(); ++j) {
                if (std::abs(windows_[j].station - s) < 1e-6) return static_cast<int>(j);
            }
            return -1;
        };
        for (int round = 0; round < 64; ++round) {
            tod = kInf;
            for (int guard = 0; guard < 100000; ++guard) {
                const Node n = nodes_.back();
                if (n.s <= s0 + 1e-6) break;
                // Level-only (a configuration but no descent): stop once the deceleration point is
                // behind.
                if (level_only_ && !n.approach) break;
                double s2 = std::max(s0, n.s - kStep);
                const auto it = std::lower_bound(breaks.begin(), breaks.end(), n.s - 1e-6);
                if (it != breaks.begin() && *(it - 1) > s2) s2 = *(it - 1);
                Node m;
                const Final* fin = final_on(s2, n.s);
                const bool stab = 0.5 * (s2 + n.s) > s_stab_;
                if (fin || in_level(s2, n.s)) {
                    m = fixed_step(n, s2, fin, stab);
                } else {
                    m = idle_step(n, s2);
                }
                m.window = window_at(s2);
                nodes_.push_back(m);
                // Top of descent: the path reaches the cruise level.
                if (!level_only_ && m.H >= H_cr - 1e-6) {
                    const double f = (H_cr - n.H) / std::max(m.H - n.H, 1e-9);
                    Node& t = nodes_.back();
                    t.s = n.s - f * (n.s - s2);
                    t.H = H_cr;
                    t.z = height_of(t.s, H_cr, t.z);
                    t.V = n.V + f * (m.V - n.V);
                    t.cas = n.cas + f * (m.cas - n.cas);
                    t.window = -1;
                    tod = t.s;
                    break;
                }
                if (m.window >= 0 && !level_only_) {
                    const Window& w = windows_[static_cast<std::size_t>(m.window)];
                    if (!meets(w, m.H)) {
                        std::size_t k = nodes_.size() - 1;
                        double Hk = std::min(pin_value(w, m.H), H_cr);
                        for (int attempt = 0; attempt < 64; ++attempt) {
                            relay(ip, k, Hk);
                            // A restriction in between that the new line misses takes the pin
                            // first (the most downstream one).
                            std::size_t q = 0;
                            for (std::size_t i = ip + 1; i < k; ++i) {
                                const int wi = nodes_[i].window;
                                if (wi >= 0 && !meets(windows_[static_cast<std::size_t>(wi)], nodes_[i].H)) {
                                    q = i;
                                    break;
                                }
                            }
                            if (q == 0) break;
                            k = q;
                            Hk = std::min(pin_value(windows_[static_cast<std::size_t>(nodes_[q].window)], nodes_[q].H),
                                          H_cr);
                            nodes_.resize(k + 1);
                        }
                        nodes_.resize(k + 1);
                        ip = k;
                        pinned_[static_cast<std::size_t>(nodes_[k].window)] = true;
                        if (nodes_[k].H >= H_cr - 1e-6) {
                            tod = nodes_[k].s;
                            break;
                        }
                    }
                }
            }
            // An "at or below" window below the cruise level between the top of climb and
            // this TOD is a descent constraint as well (the path never climbs): the path is
            // level at its pin from where it descends through that value back to the fix,
            // and the march goes on from the fix to a new, earlier TOD.
            if (level_only_ || tod >= 1e100) break;
            int jb = -1;
            for (std::size_t j = 0; j < windows_.size(); ++j) {
                const Window& w = windows_[j];
                if (w.station < c_.top_of_climb || w.station >= tod - 1.0 || !(w.upper < H_cr - 1.0 * units::ft))
                    continue;
                if (jb < 0 || w.station > windows_[static_cast<std::size_t>(jb)].station) jb = static_cast<int>(j);
            }
            if (jb < 0) break;
            const Window& wc = windows_[static_cast<std::size_t>(jb)];
            double Hc = pin_value(wc, std::min(wc.upper, H_cr));
            // Below the end's own altitude the path would have to climb after this fix:
            // it is flown level at the end altitude from the fix instead (never
            // extrapolated past the end).
            const bool below_end = Hc <= nodes_.front().H + 1e-6;
            if (below_end) {
                if (Hc < nodes_.front().H - 1.0) {
                    notes_.push_back("the path would have to climb after " + wc.fix + " (" + wc.published +
                                     ") to meet the end; flown level at the end altitude instead");
                }
                Hc = nodes_.front().H;
            }
            std::size_t i = 1;
            while (i < nodes_.size() && nodes_[i].H < Hc - 1e-6) ++i;
            if (i >= nodes_.size()) break;
            if (below_end) {
                nodes_.resize(1);
            } else {
                const Node a = nodes_[i - 1];
                Node x = nodes_[i];
                const double f = (Hc - a.H) / std::max(x.H - a.H, 1e-9);
                x.s = a.s - f * (a.s - x.s);
                x.H = Hc;
                x.z = height_of(x.s, Hc, a.z + f * (x.z - a.z));
                x.window = -1;
                speed_at(a, x, false);
                nodes_.resize(i);
                nodes_.push_back(x);
            }
            while (nodes_.back().s > wc.station + 1e-6) {
                const Node n = nodes_.back();
                double s2 = std::max(wc.station, n.s - kStep);
                const auto it = std::lower_bound(breaks.begin(), breaks.end(), n.s - 1e-6);
                if (it != breaks.begin() && *(it - 1) > s2) s2 = *(it - 1);
                Node m;
                m.s = s2;
                m.H = Hc;
                m.z = level_height(s2, Hc, n.z);
                m.fixed = true;
                m.kind = VerticalPath::Kind::Level;
                speed_at(n, m, false);
                m.window = window_at(s2);
                if (m.window >= 0 && m.window != jb && !meets(windows_[static_cast<std::size_t>(m.window)], Hc)) {
                    notes_.push_back("level at the pin of " + wc.fix + " misses " +
                                     windows_[static_cast<std::size_t>(m.window)].fix + " (" +
                                     windows_[static_cast<std::size_t>(m.window)].published + ")");
                }
                nodes_.push_back(m);
            }
            pinned_[static_cast<std::size_t>(jb)] = true;
            ip = nodes_.size() - 1;
        }
        // The cruise speed reaching the TOD: if above the path's speed there, plan its
        // deceleration from this TOD on and lay the path again.
        if (pass > 0 || level_only_ || !(tod < 1e100) || !c_.cruise_speed) break;
        {
            const Node& t = nodes_.back();
            const StageContext ctx = stage(t.s, t.z, t.V, 0.0, 0.0, 0.0);
            const double v_cr = c_.cruise_speed(ctx, t.s);
            if (!(v_cr > t.cas + 1.0 * units::kt)) break;
            ramp_s0_ = t.s;
            ramp_v0_ = v_cr;
        }
    }
    vp.tod_station = level_only_ ? kInf : (tod < 1e100 ? tod : nodes_.back().s);
    finish(vp, H_cr);
    return vp;
}

void Builder::finish(VerticalPath& vp, double H_cr) {
    // Forward order.
    std::vector<Node> fwd(nodes_.rbegin(), nodes_.rend());
    vp.points.resize(fwd.size());
    for (std::size_t i = 0; i < fwd.size(); ++i) {
        VerticalPath::Point& p = vp.points[i];
        p.station = fwd[i].s;
        p.altitude = fwd[i].H;
        p.cas = fwd[i].cas;
        // The interval ending at point i is stored on the upstream node i - 1.
        p.kind = i == 0 ? (vp.tod_station < 1e100 && std::abs(fwd[0].H - H_cr) < 1.0 ? VerticalPath::Kind::Cruise
                                                                                     : fwd[0].kind)
                        : fwd[i - 1].kind;
        p.idle = i == 0 ? false : fwd[i - 1].idle;
    }
    if (vp.points.size() == 1) vp.points.clear();
    // Deceleration point: where the approach phase begins (forward).
    vp.decel_station = kInf;
    if (c_.configure && !fwd.empty()) {
        vp.decel_station = fwd.front().approach ? fwd.front().s : kInf;
        for (std::size_t i = 1; i < fwd.size() && vp.decel_station >= 1e100; ++i) {
            if (!fwd[i - 1].approach && fwd[i].approach) vp.decel_station = fwd[i - 1].s;
        }
    }
    // Segments: runs of one kind; a straight kind (geometric, level, final) also
    // splits where its angle changes (each pinned restriction starts a new line).
    double seg_gradient = 0;
    for (std::size_t i = 1; i < vp.points.size(); ++i) {
        const VerticalPath::Point& a = vp.points[i - 1];
        const VerticalPath::Point& b = vp.points[i];
        const double gradient = (b.altitude - a.altitude) / std::max(b.station - a.station, 1e-6);
        const bool straight = b.kind == VerticalPath::Kind::Geometric || b.kind == VerticalPath::Kind::Level ||
                              b.kind == VerticalPath::Kind::Final;
        if (vp.segments.empty() || vp.segments.back().kind != b.kind ||
            (straight && std::abs(gradient - seg_gradient) > 1e-5)) {
            seg_gradient = gradient;
            VerticalPath::Segment sg;
            sg.kind = b.kind;
            sg.s_start = a.station;
            sg.h_start = a.altitude;
            sg.cas_start = a.cas;
            vp.segments.push_back(sg);
        }
        VerticalPath::Segment& sg = vp.segments.back();
        sg.s_end = b.station;
        sg.h_end = b.altitude;
        sg.cas_end = b.cas;
    }
    for (VerticalPath::Segment& sg : vp.segments) {
        const double len = std::max(sg.s_end - sg.s_start, 1e-6);
        sg.angle = std::atan2(sg.h_start - sg.h_end, len);
        const double mid = 0.5 * (sg.s_start + sg.s_end);
        const double h_mid = 0.5 * (sg.h_start + sg.h_end);
        const PathPoint pp = route_.point_at(std::clamp(mid, 0.0, route_.length()));
        WeatherSample w;
        wx_.sample(c_.epoch_unix + t_at(mid), pp.position.lat_deg * units::deg, pp.position.lon_deg * units::deg,
                   height_of(mid, h_mid, h_mid), w);
        sg.geometric_angle = std::atan(std::tan(sg.angle) * w.ambient.T / atmosphere::isa_temperature(h_mid));
    }
    // Restrictions along the descent.
    for (std::size_t j = 0; j < windows_.size(); ++j) {
        const Window& w = windows_[j];
        if (vp.points.empty() || w.station < vp.points.front().station) continue;
        VerticalPath::Constraint k;
        k.leg_index = w.leg_index;
        k.fix = w.fix;
        k.station = w.station;
        k.lower = w.lower;
        k.upper = w.upper;
        k.path_altitude = vp.altitude_at(w.station);
        k.published = w.published;
        k.pinned = pinned_[j];
        if (!(k.path_altitude >= w.lower - 1.0 && k.path_altitude <= w.upper + 1.0)) {
            std::ostringstream os;
            os << "the path misses " << w.fix << " (" << w.published << ") by "
               << std::lround(std::max(w.lower - k.path_altitude, k.path_altitude - w.upper) / units::ft) << " ft";
            notes_.push_back(os.str());
        }
        vp.constraints.push_back(std::move(k));
    }
    // Markers.
    auto marker = [&](const char* kind, double s, const std::string& detail) {
        vp.markers.push_back({kind, s, vp.altitude_at(s), vp.cas_at(s), detail});
    };
    if (vp.tod_station < 1e100 && !vp.points.empty()) {
        marker("T/D", vp.tod_station, vp.tod_station <= c_.station + 1.0 ? "at or behind the build point" : "");
    }
    bool in_decel = false;
    for (std::size_t i = 1; i < vp.points.size(); ++i) {
        const VerticalPath::Point& b = vp.points[i];
        const bool decel = b.kind == VerticalPath::Kind::Deceleration && b.station <= vp.decel_station;
        if (decel && !in_decel) marker("SPD", vp.points[i - 1].station, "deceleration");
        if (!decel && in_decel) {
            std::ostringstream os;
            os << "at " << std::lround(vp.points[i - 1].cas / units::kt) << " kt";
            marker("SPD", vp.points[i - 1].station, os.str());
        }
        in_decel = decel;
    }
    if (vp.decel_station < 1e100) marker("DECEL", vp.decel_station, "approach deceleration");
    if (!vp.points.empty()) marker("E/D", vp.points.back().station, "end of descent");
    std::stable_sort(
        vp.markers.begin(), vp.markers.end(),
        [](const VerticalPath::Marker& a, const VerticalPath::Marker& b) { return a.station < b.station; });
    vp.notes = notes_;
}

}  // namespace

VerticalPath build_vertical_path(const PathBuildContext& context, const std::string& reason) {
    Builder b(context);
    return b.build(reason);
}

}  // namespace strangetide
