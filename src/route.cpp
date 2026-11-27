#include "strangetide/route.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>

#include "strangetide/units.hpp"

namespace strangetide {

namespace {

double sgn(double x) { return x < 0 ? -1.0 : 1.0; }

using V2 = std::array<double, 2>;  // (east, north)
V2 dir(double az) { return {std::sin(az), std::cos(az)}; }
V2 right_normal(double az) { return {std::cos(az), -std::sin(az)}; }
V2 add(V2 a, V2 b) { return {a[0] + b[0], a[1] + b[1]}; }
V2 sub(V2 a, V2 b) { return {a[0] - b[0], a[1] - b[1]}; }
V2 mul(double k, V2 a) { return {k * a[0], k * a[1]}; }
double cross2(V2 a, V2 b) { return a[0] * b[1] - a[1] * b[0]; }
double dot2(V2 a, V2 b) { return a[0] * b[0] + a[1] * b[1]; }

double sweep_between(double theta0, double theta1, double sigma) {
    return sigma > 0 ? geo::wrap360(theta1 - theta0) : -geo::wrap360(theta0 - theta1);
}

std::string describe(const PlanLeg& leg, int index) {
    std::ostringstream os;
    os << "leg " << index << " (" << to_string(leg.type) << " " << leg.fix_ident;
    if (!leg.id.empty()) os << ", " << leg.id;
    os << ")";
    return os.str();
}

// A base leg between consecutive fixes before transitions are applied.
struct BaseLeg {
    int leg_index = -1;
    bool arc = false;
    geo::GeodesicPath path;  // TF
    geo::LatLon center;      // RF
    double radius = 0, theta0 = 0, sweep = 0;
    double length = 0;
    double entry_az = 0, exit_az = 0;  // deg
    double trim_start = 0, trim_end = 0;
    double corridor = 1852;
};

enum class TxKind { None, FlyBy, FlyOver };

struct Transition {
    TxKind kind = TxKind::None;
    std::vector<RouteSegment> segments;  // stations assigned later
    double crossing_offset = 0;          // from the start of the transition segments
};

RouteSegment make_arc(geo::LatLon center, double radius, double theta0, double sweep, int leg, const char* role,
                      double corridor) {
    RouteSegment s;
    s.kind = SegmentKind::Arc;
    s.center = center;
    s.radius = radius;
    s.theta0_deg = theta0;
    s.sweep_deg = sweep;
    s.leg_index = leg;
    s.role = role;
    s.corridor_half_width = corridor;
    s.s_end = radius * std::abs(sweep) * units::deg;  // provisional length
    return s;
}

RouteSegment make_geodesic(const geo::GeodesicPath& path, double off0, double off1, int leg, const char* role,
                           double corridor) {
    RouteSegment s;
    s.kind = SegmentKind::Geodesic;
    s.path = path;
    s.offset0 = off0;
    s.offset1 = off1;
    s.leg_index = leg;
    s.role = role;
    s.corridor_half_width = corridor;
    s.s_end = off1 - off0;  // provisional length
    return s;
}

}  // namespace

double RouteSegment::curvature() const { return kind == SegmentKind::Arc ? sgn(sweep_deg) / radius : 0.0; }

int CompiledRoute::segment_at(double station) const {
    const auto it = std::lower_bound(segments_.begin(), segments_.end(), station,
                                     [](const RouteSegment& s, double v) { return s.s_end < v; });
    if (it == segments_.end()) return static_cast<int>(segments_.size()) - 1;
    return static_cast<int>(it - segments_.begin());
}

PathPoint CompiledRoute::point_at(double station) const {
    const RouteSegment& s = segments_[static_cast<std::size_t>(segment_at(station))];
    const double local = station - s.s_start;
    PathPoint pp;
    if (s.kind == SegmentKind::Geodesic) {
        pp.position = s.path.position(s.offset0 + local, &pp.azimuth_deg);
        pp.curvature = 0.0;
    } else {
        const double sigma = sgn(s.sweep_deg);
        const double theta = s.theta0_deg + sigma * (local / s.radius) / units::deg;
        const geo::DirectResult d = geo::direct(s.center, theta, s.radius);
        pp.position = d.point;
        pp.azimuth_deg = d.azi2_deg + 90.0 * sigma;
        pp.curvature = sigma / s.radius;
    }
    return pp;
}

PathProjection CompiledRoute::project(geo::LatLon p, int hint, double station_guess) const {
    const int n = static_cast<int>(segments_.size());
    int seg = std::clamp(hint, 0, n - 1);
    bool moved_forward = false;
    PathProjection out;
    for (int iter = 0; iter < n + 2; ++iter) {
        const RouteSegment& s = segments_[static_cast<std::size_t>(seg)];
        double local = 0, cross = 0, az = 0;
        if (s.kind == SegmentKind::Geodesic) {
            double along = 0;
            const bool warm = std::isfinite(station_guess) && station_guess >= s.s_start - 5000.0 &&
                              station_guess <= s.s_end + 5000.0;
            const double guess = warm ? s.offset0 + (station_guess - s.s_start) : 0.5 * (s.offset0 + s.offset1);
            s.path.project(p, along, cross, guess);
            local = along - s.offset0;
            (void)s.path.position(along, &az);
        } else {
            const double sigma = sgn(s.sweep_deg);
            const geo::InverseResult inv = geo::inverse(s.center, p);
            const double span = std::abs(s.sweep_deg);
            double delta = geo::wrap360(sigma * (inv.azi1_deg - s.theta0_deg));
            if (delta > span + 0.5 * (360.0 - span)) delta -= 360.0;
            local = s.radius * delta * units::deg;
            cross = sigma > 0 ? s.radius - inv.distance : inv.distance - s.radius;
            az = inv.azi2_deg + 90.0 * sigma;
        }
        out.segment = seg;
        out.station = s.s_start + local;
        out.cross_track = cross;
        out.azimuth = geo::wrap_pi(az * units::deg);
        out.curvature = s.curvature();
        if (local > s.length() && seg + 1 < n) {
            ++seg;
            moved_forward = true;
            continue;
        }
        if (local < 0.0 && seg > 0 && !moved_forward) {
            --seg;
            continue;
        }
        break;
    }
    return out;
}

const RouteCrossing* CompiledRoute::crossing_for_leg(int leg_index) const {
    for (const auto& c : crossings_) {
        if (c.leg_index == leg_index) return &c;
    }
    return nullptr;
}

std::optional<CompiledRoute> compile_plan(const FlightPlan& plan, const CompileOptions& opt, Diagnostics& diags) {
    const auto& legs = plan.legs;
    if (legs.size() < 2) {
        diags.error("plan.too_short", "a plan needs an initial fix and at least one leg", plan.id);
        return std::nullopt;
    }
    if (legs[0].type != LegType::IF && legs[0].type != LegType::TF) {
        diags.error("plan.unsupported_leg",
                    "first leg must be an initial fix (IF); found " + std::string(to_string(legs[0].type)),
                    legs[0].id);
        return std::nullopt;
    }

    // Resolve the active fix sequence; merge coincident IF joins, reject everything unsupported.
    std::vector<int> active = {0};
    for (int i = 1; i < static_cast<int>(legs.size()); ++i) {
        const PlanLeg& leg = legs[static_cast<std::size_t>(i)];
        if (std::abs(leg.fix.lat_deg) > 89.0) {
            diags.error("plan.polar", "polar operation (|lat| > 89 deg) is unsupported by the lat/lon state frame",
                        leg.id);
            return std::nullopt;
        }
        if (leg.type == LegType::IF) {
            const PlanLeg& prev = legs[static_cast<std::size_t>(active.back())];
            if (geo::inverse(prev.fix, leg.fix).distance < 20.0) continue;  // join point of two procedures
            diags.error("plan.discontinuity",
                        "unresolved discontinuity: " + describe(leg, i) + " does not start at " + prev.fix_ident,
                        leg.id);
            return std::nullopt;
        }
        if (leg.type != LegType::TF && leg.type != LegType::RF) {
            diags.error("plan.unsupported_leg",
                        describe(leg, i) + " uses path terminator " + std::string(to_string(leg.type)) +
                            ", which this release does not support (supported: IF, TF, RF)",
                        leg.id);
            return std::nullopt;
        }
        active.push_back(i);
    }

    const double default_radius =
        opt.design_ground_speed * opt.design_ground_speed / (phys::g0 * std::tan(opt.design_bank));
    auto radius_for = [&](const PlanLeg& fix_leg) {
        const double v = fix_leg.design_ground_speed.value_or(opt.design_ground_speed);
        return v * v / (phys::g0 * std::tan(opt.design_bank));
    };

    // Base legs.
    std::vector<BaseLeg> base;
    for (std::size_t k = 1; k < active.size(); ++k) {
        const PlanLeg& from = legs[static_cast<std::size_t>(active[k - 1])];
        const PlanLeg& to = legs[static_cast<std::size_t>(active[k])];
        BaseLeg b;
        b.leg_index = active[k];
        b.corridor = to.corridor_half_width;
        if (to.type == LegType::TF) {
            b.path = geo::GeodesicPath::between(from.fix, to.fix);
            b.length = b.path.length();
            if (b.length < 50.0) {
                diags.error("plan.degenerate_leg", describe(to, active[k]) + " is shorter than 50 m", to.id);
                return std::nullopt;
            }
            b.entry_az = b.path.start_azimuth_deg();
            b.exit_az = b.path.end_azimuth_deg();
        } else {  // RF
            if (!to.arc_center) {
                diags.error("plan.rf_center", describe(to, active[k]) + " has no arc centre", to.id);
                return std::nullopt;
            }
            if (to.turn == TurnDirection::None) {
                diags.error("plan.rf_direction", describe(to, active[k]) + " has no turn direction", to.id);
                return std::nullopt;
            }
            const double sigma = to.turn == TurnDirection::Right ? 1.0 : -1.0;
            const geo::InverseResult r0 = geo::inverse(*to.arc_center, from.fix);
            const geo::InverseResult r1 = geo::inverse(*to.arc_center, to.fix);
            const double tol = std::max(50.0, opt.rf_radius_tolerance * r1.distance);
            if (std::abs(r0.distance - r1.distance) > tol) {
                std::ostringstream os;
                os << describe(to, active[k]) << ": start and end fixes are " << r0.distance << " m and "
                   << r1.distance << " m from the arc centre";
                diags.error("plan.rf_radius", os.str(), to.id);
                return std::nullopt;
            }
            b.arc = true;
            b.center = *to.arc_center;
            b.radius = r1.distance;
            b.theta0 = r0.azi1_deg;
            b.sweep = sweep_between(r0.azi1_deg, r1.azi1_deg, sigma);
            b.length = b.radius * std::abs(b.sweep) * units::deg;
            b.entry_az = r0.azi2_deg + 90.0 * sigma;
            b.exit_az = r1.azi2_deg + 90.0 * sigma;
        }
        base.push_back(std::move(b));
    }

    // Transitions at each intermediate fix.
    std::vector<Transition> tx(base.size());
    for (std::size_t k = 0; k + 1 < base.size(); ++k) {
        BaseLeg& in = base[k];
        BaseLeg& out = base[k + 1];
        const PlanLeg& fix_leg = legs[static_cast<std::size_t>(in.leg_index)];
        const double delta = geo::wrap180(out.entry_az - in.exit_az);
        const double corridor = std::max(in.corridor, out.corridor);
        if (in.arc || out.arc) {
            if (std::abs(delta) > opt.rf_tangent_tolerance_deg) {
                std::ostringstream os;
                os << "RF join at " << fix_leg.fix_ident << " is not tangent (course change " << delta << " deg)";
                diags.error("plan.rf_tangent", os.str(), fix_leg.id);
                return std::nullopt;
            }
            continue;
        }
        if (std::abs(delta) < opt.min_turn_deg) continue;
        const double sigma = sgn(delta);
        const double turn = std::abs(delta);
        Transition& t = tx[k];
        const double radius = radius_for(fix_leg);
        if (!fix_leg.fly_over) {
            if (turn > opt.max_flyby_turn_deg) {
                std::ostringstream os;
                os << "fly-by turn of " << turn << " deg at " << fix_leg.fix_ident << " exceeds "
                   << opt.max_flyby_turn_deg << " deg";
                diags.error("plan.flyby_turn", os.str(), fix_leg.id);
                return std::nullopt;
            }
            const double d = radius * std::tan(0.5 * turn * units::deg);
            in.trim_end = d;
            out.trim_start = d;
            double a1 = 0;
            const geo::LatLon t1 = in.path.position(in.length - d, &a1);
            const geo::LatLon center = geo::direct(t1, a1 + 90.0 * sigma, radius).point;
            const geo::LatLon t2 = out.path.position(d);
            const double th0 = geo::inverse(center, t1).azi1_deg;
            const double th1 = geo::inverse(center, t2).azi1_deg;
            const double sweep = sweep_between(th0, th1, sigma);
            t.kind = TxKind::FlyBy;
            t.segments.push_back(make_arc(center, radius, th0, sweep, out.leg_index, "fly-by", corridor));
            t.crossing_offset = 0.5 * radius * std::abs(sweep) * units::deg;
        } else {
            // Overfly the fix, turn through (turn + intercept), fly the intercept
            // geodesic, then turn back by the intercept angle onto the course.
            // If the nominal intercept angle would overshoot the course (negative
            // intercept length), reduce it until the two arcs join directly.
            const geo::LocalTangentPlane ltp(fix_leg.fix);
            const double a_in = in.exit_az * units::deg;
            const double a_out = out.entry_az * units::deg;
            auto nsig = [&](double az) { return mul(sigma, right_normal(az)); };
            const V2 c1 = mul(radius, nsig(a_in));
            const V2 d_out = dir(a_out);
            struct Geometry {
                double a_int, tdist, lambda;
                V2 e1;
            };
            auto geometry = [&](double b) {
                Geometry g{};
                g.a_int = a_out + sigma * b;
                g.e1 = sub(c1, mul(radius, nsig(g.a_int)));
                const V2 kvec = sub(add(mul(-radius, nsig(a_out)), mul(radius, nsig(g.a_int))), g.e1);
                const V2 d_int = dir(g.a_int);
                g.tdist = -cross2(d_int, kvec) / cross2(d_int, d_out);
                g.lambda = dot2(d_int, add(mul(g.tdist, d_out), kvec));
                return g;
            };
            double beta = opt.flyover_intercept;
            Geometry geo_tx = geometry(beta);
            if (geo_tx.lambda < 0.0) {
                double lo = 1e-4, hi = beta;  // lambda(lo) > 0 > lambda(hi)
                for (int it = 0; it < 60; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    if (geometry(mid).lambda > 0.0) lo = mid; else hi = mid;
                }
                beta = lo;
                geo_tx = geometry(beta);
            }
            const double a_int = geo_tx.a_int;
            const V2 e1 = geo_tx.e1;
            const double tdist = geo_tx.tdist;
            const double lambda = geo_tx.lambda;
            if (!(tdist > 0.0) || lambda < -1.0) {
                diags.error("plan.flyover_geometry", "fly-over transition at " + fix_leg.fix_ident + " is infeasible",
                            fix_leg.id);
                return std::nullopt;
            }
            out.trim_start = tdist;
            const V2 c2 = sub(mul(tdist, d_out), mul(radius, nsig(a_out)));
            const V2 s2 = add(c2, mul(radius, nsig(a_int)));
            const geo::LatLon c1_ll = ltp.reverse(c1[0], c1[1]);
            const geo::LatLon e1_ll = ltp.reverse(e1[0], e1[1]);
            const geo::LatLon c2_ll = ltp.reverse(c2[0], c2[1]);
            const geo::LatLon s2_ll = ltp.reverse(s2[0], s2[1]);
            t.kind = TxKind::FlyOver;
            const double th1 = geo::inverse(c1_ll, fix_leg.fix).azi1_deg;
            t.segments.push_back(
                make_arc(c1_ll, radius, th1, sigma * (turn + beta / units::deg), out.leg_index, "fly-over", corridor));
            if (lambda > 1.0) {
                const geo::GeodesicPath icpt = geo::GeodesicPath::between(e1_ll, s2_ll);
                t.segments.push_back(make_geodesic(icpt, 0.0, icpt.length(), out.leg_index, "intercept", corridor));
            }
            const double th2 = geo::inverse(c2_ll, s2_ll).azi1_deg;
            t.segments.push_back(
                make_arc(c2_ll, radius, th2, -sigma * beta / units::deg, out.leg_index, "fly-over", corridor));
            t.crossing_offset = 0.0;
        }
    }

    // Check that transitions fit inside each TF leg.
    for (const BaseLeg& b : base) {
        if (!b.arc && b.trim_start + b.trim_end > b.length - 10.0) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(b.leg_index)];
            std::ostringstream os;
            os << describe(leg, b.leg_index) << " is " << b.length << " m long but its transitions need "
               << b.trim_start + b.trim_end << " m";
            diags.error("plan.transition_fit", os.str(), leg.id);
            return std::nullopt;
        }
    }

    // Assemble segments with stations and crossing events.
    CompiledRoute route;
    route.plan_ = plan;
    route.radius_ = default_radius;
    double s = 0.0;
    auto push = [&](RouteSegment seg) {
        const double len = seg.s_end;  // provisional length
        seg.s_start = s;
        seg.s_end = s + len;
        s = seg.s_end;
        route.segments_.push_back(std::move(seg));
    };
    route.crossings_.push_back({0, legs[0].fix_ident, legs[0].id, 0.0, CrossingKind::FixPassage});
    for (std::size_t k = 0; k < base.size(); ++k) {
        const BaseLeg& b = base[k];
        if (b.arc) {
            push(make_arc(b.center, b.radius, b.theta0, b.sweep, b.leg_index, "rf", b.corridor));
        } else {
            push(make_geodesic(b.path, b.trim_start, b.length - b.trim_end, b.leg_index, "leg", b.corridor));
        }
        const PlanLeg& leg = legs[static_cast<std::size_t>(b.leg_index)];
        RouteCrossing c{b.leg_index, leg.fix_ident, leg.id, s, CrossingKind::FixPassage};
        if (k + 1 == base.size()) {
            c.kind = CrossingKind::RouteEnd;
        } else if (tx[k].kind == TxKind::FlyBy) {
            c.kind = CrossingKind::FlyByBisector;
            c.station = s + tx[k].crossing_offset;
        }
        for (RouteSegment& seg : tx[k].segments) push(std::move(seg));
        route.crossings_.push_back(std::move(c));
    }
    return route;
}

}  // namespace strangetide
