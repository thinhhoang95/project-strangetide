#include "strangetide/route.hpp"

#include <algorithm>
#include <array>
#include <map>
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

// ---------------------------------------------------------------------------
// Dubins paths and holding patterns in a local east/north plane. Headings here
// are math angles (counter-clockwise from east): h = pi/2 - azimuth.

struct Piece {
    char kind = 'S';     // 'L', 'R' (amount in rad) or 'S' (amount in m)
    double amount = 0;
};

constexpr double kTwoPi = 2.0 * units::pi;

double mod2pi(double a) {
    a = std::fmod(a, kTwoPi);
    return a < 0 ? a + kTwoPi : a;
}

V2 turn_center(V2 p, double h, char kind, double r) {
    const double s = kind == 'L' ? 1.0 : -1.0;
    return add(p, mul(r, V2{-s * std::sin(h), s * std::cos(h)}));
}

void advance(V2& p, double& h, const Piece& pc, double r) {
    if (pc.kind == 'S') {
        p = add(p, mul(pc.amount, V2{std::cos(h), std::sin(h)}));
        return;
    }
    const double s = pc.kind == 'L' ? 1.0 : -1.0;
    const V2 c = turn_center(p, h, pc.kind, r);
    h += s * pc.amount;
    p = add(c, mul(r, V2{s * std::sin(h), -s * std::cos(h)}));
}

struct DubinsPath {
    bool ok = false;
    std::array<Piece, 3> pieces{};
    double length = kInf;
};

// Shortest of the six Dubins words from pose (p0, h0) to pose (p1, h1); each
// candidate is checked by integrating it, so only geometrically exact paths are kept.
DubinsPath dubins(V2 p0, double h0, V2 p1, double h1, double r) {
    const V2 dp = sub(p1, p0);
    const double d = std::hypot(dp[0], dp[1]) / r;
    const double th = mod2pi(std::atan2(dp[1], dp[0]));
    const double a = mod2pi(h0 - th), b = mod2pi(h1 - th);
    const double sa = std::sin(a), sb = std::sin(b), ca = std::cos(a), cb = std::cos(b), cab = std::cos(a - b);
    std::vector<std::array<Piece, 3>> cand;
    auto add_word = [&](char k1, double t, char k2, double p, char k3, double q) {
        if (!std::isfinite(t) || !std::isfinite(p) || !std::isfinite(q)) return;
        cand.push_back({Piece{k1, t}, Piece{k2, k2 == 'S' ? p * r : p}, Piece{k3, q}});
    };
    if (double psq = 2 + d * d - 2 * cab + 2 * d * (sa - sb); psq >= 0) {  // LSL
        const double t1 = std::atan2(cb - ca, d + sa - sb);
        add_word('L', mod2pi(t1 - a), 'S', std::sqrt(psq), 'L', mod2pi(b - t1));
    }
    if (double psq = 2 + d * d - 2 * cab + 2 * d * (sb - sa); psq >= 0) {  // RSR
        const double t1 = std::atan2(ca - cb, d - sa + sb);
        add_word('R', mod2pi(a - t1), 'S', std::sqrt(psq), 'R', mod2pi(t1 - b));
    }
    if (double psq = -2 + d * d + 2 * cab + 2 * d * (sa + sb); psq >= 0) {  // LSR
        const double p = std::sqrt(psq);
        const double t2 = std::atan2(-ca - cb, d + sa + sb) - std::atan2(-2.0, p);
        add_word('L', mod2pi(t2 - a), 'S', p, 'R', mod2pi(t2 - b));
    }
    if (double psq = -2 + d * d + 2 * cab - 2 * d * (sa + sb); psq >= 0) {  // RSL
        const double p = std::sqrt(psq);
        const double t2 = std::atan2(ca + cb, d - sa - sb) - std::atan2(2.0, p);
        add_word('R', mod2pi(a - t2), 'S', p, 'L', mod2pi(b - t2));
    }
    if (double tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8; std::abs(tmp) <= 1) {  // RLR
        const double p = mod2pi(kTwoPi - std::acos(tmp));
        const double t = mod2pi(a - std::atan2(ca - cb, d - sa + sb) + p / 2);
        add_word('R', t, 'L', p, 'R', mod2pi(a - b - t + p));
    }
    if (double tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8; std::abs(tmp) <= 1) {  // LRL
        const double p = mod2pi(kTwoPi - std::acos(tmp));
        const double t = mod2pi(-a - std::atan2(ca - cb, d + sa - sb) + p / 2);
        add_word('L', t, 'R', p, 'L', mod2pi(b - a - t + p));
    }
    DubinsPath best;
    for (const auto& w : cand) {
        V2 p = p0;
        double h = h0;
        double len = 0;
        for (const Piece& pc : w) {
            advance(p, h, pc, r);
            len += pc.kind == 'S' ? pc.amount : pc.amount * r;
        }
        const double pos_err = std::hypot(p[0] - p1[0], p[1] - p1[1]);
        const double head_err = std::abs(std::remainder(h - h1, kTwoPi));
        if (pos_err < 1e-6 * r + 1e-6 && head_err < 1e-7 && len < best.length) {
            best.ok = true;
            best.pieces = w;
            best.length = len;
        }
    }
    return best;
}

// Emit one piece as a route segment and advance the pose.
void emit_piece(const geo::LocalTangentPlane& ltp, V2& p, double& h, const Piece& pc, double r, int leg,
                const char* role, double corridor, double speed_limit, std::vector<RouteSegment>& out) {
    if (pc.amount <= (pc.kind == 'S' ? 1.0 : 1e-6)) return;
    const geo::LatLon p_ll = ltp.reverse(p[0], p[1]);
    if (pc.kind == 'S') {
        V2 q = p;
        double hq = h;
        advance(q, hq, pc, r);
        const geo::GeodesicPath g = geo::GeodesicPath::between(p_ll, ltp.reverse(q[0], q[1]));
        out.push_back(make_geodesic(g, 0.0, g.length(), leg, role, corridor));
    } else {
        const geo::LatLon c_ll = ltp.reverse(turn_center(p, h, pc.kind, r)[0], turn_center(p, h, pc.kind, r)[1]);
        const double theta0 = geo::inverse(c_ll, p_ll).azi1_deg;
        const double sweep = (pc.kind == 'R' ? 1.0 : -1.0) * pc.amount / units::deg;
        out.push_back(make_arc(c_ll, r, theta0, sweep, leg, role, corridor));
    }
    out.back().speed_limit_ias = speed_limit;
    advance(p, h, pc, r);
}

struct HoldBuild {
    std::vector<RouteSegment> segments;
    std::vector<double> passage_offsets;  // along-path offset of each fix passage from the hold start
    int laps = 0;
};

// Entry (Dubins from the arrival heading to the start of the outbound leg) plus
// `laps` racetrack circuits ending at the fix on the inbound course.
std::optional<HoldBuild> build_hold(const PlanLeg& hold_leg, int hold_leg_index, double arrival_az_deg,
                                    const CompileOptions& opt, double corridor, Diagnostics& diags) {
    const HoldSpec& h = *hold_leg.hold;
    double alt_ft = 10000.0;
    if (hold_leg.altitude) {
        alt_ft = (hold_leg.altitude->has_lower() ? hold_leg.altitude->lower : hold_leg.altitude->upper) / units::ft;
    }
    const double icao_kt = alt_ft <= 14000.0 ? 230.0 : alt_ft <= 20000.0 ? 240.0 : 265.0;
    const double ias = h.speed_limit.value_or(icao_kt * units::kt);
    const double tas = ias * (1.0 + 0.02 * std::max(0.0, alt_ft) / 1000.0);
    const double gs = tas + 30.0 * units::kt;
    const double r = gs * gs / (phys::g0 * std::tan(opt.design_bank));
    const double leg_len = h.leg_distance.value_or(h.leg_time.value_or(alt_ft <= 14000.0 ? 60.0 : 90.0) * tas);
    const int laps = h.exit == HoldSpec::Exit::Laps ? h.laps : std::max(h.laps, h.max_laps);
    const char turn = h.turn == TurnDirection::Left ? 'L' : 'R';
    const double sigma = turn == 'R' ? 1.0 : -1.0;

    const geo::LocalTangentPlane ltp(hold_leg.fix);
    const double h_in = units::pi / 2 - h.inbound_course_deg * units::deg;  // math heading of the inbound leg
    const V2 n = mul(sigma, V2{std::sin(h_in), -std::cos(h_in)});           // toward the holding side
    const V2 outbound_start = mul(2.0 * r, n);
    const double h_arrival = units::pi / 2 - arrival_az_deg * units::deg;
    const DubinsPath entry = dubins(V2{0, 0}, h_arrival, outbound_start, h_in + units::pi, r);
    if (!entry.ok) {
        diags.error("plan.hold_entry", "no hold entry path found at " + hold_leg.fix_ident, hold_leg.id);
        return std::nullopt;
    }
    HoldBuild hb;
    hb.laps = laps;
    V2 p{0, 0};
    double hd = h_arrival;
    double offset = 0;
    auto emit = [&](const Piece& pc, const char* role) {
        const std::size_t before = hb.segments.size();
        emit_piece(ltp, p, hd, pc, r, hold_leg_index, role, corridor, ias, hb.segments);
        for (std::size_t i = before; i < hb.segments.size(); ++i) offset += hb.segments[i].s_end;  // provisional length
    };
    for (const Piece& pc : entry.pieces) emit(pc, "hold-entry");
    for (int lap = 1; lap <= laps; ++lap) {
        emit(Piece{'S', leg_len}, "hold");
        emit(Piece{turn, units::pi}, "hold");
        emit(Piece{'S', leg_len}, "hold");
        hb.passage_offsets.push_back(offset);
        if (lap < laps) emit(Piece{turn, units::pi}, "hold");
    }
    return hb;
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
    bool moved_backward = false;
    PathProjection out;
    for (int iter = 0; iter < n + 2; ++iter) {
        const RouteSegment& s = segments_[static_cast<std::size_t>(seg)];
        double local = 0, cross = 0, az = 0;
        if (s.kind == SegmentKind::Geodesic) {
            double along = 0;
            const bool warm = std::isfinite(station_guess) && station_guess >= s.s_start - 5000.0 &&
                              station_guess <= s.s_end + 5000.0;
            const double guess = warm ? s.offset0 + (station_guess - s.s_start) : 0.5 * (s.offset0 + s.offset1);
            s.path.project(p, along, cross, guess, &az);
            local = along - s.offset0;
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
            moved_backward = true;
            continue;
        }
        // In the wedge of a kinked joint a point lies beyond the end plane of one
        // segment and before the start plane of the next: hold the joint station
        // so station stays continuous and monotone across the joint.
        if (moved_forward && local < 0.0) out.station = s.s_start;
        if (moved_backward && local > s.length()) out.station = s.s_end;
        break;
    }
    return out;
}

PathProjection CompiledRoute::nearest(geo::LatLon p) const {
    // Each finite segment on its own: the foot point clamped to the segment, and
    // the distance to exactly that point; the closest wins. Station, distance and
    // point always agree (no extension beyond the route's ends).
    PathProjection best;
    double best_d = kInf;
    for (int k = 0; k < static_cast<int>(segments_.size()); ++k) {
        const RouteSegment& s = segments_[static_cast<std::size_t>(k)];
        double local = 0, cross = 0;
        if (s.kind == SegmentKind::Geodesic) {
            double along = 0;
            s.path.project(p, along, cross, 0.5 * (s.offset0 + s.offset1));
            local = along - s.offset0;
        } else {
            const double sigma = sgn(s.sweep_deg);
            const geo::InverseResult inv = geo::inverse(s.center, p);
            const double span = std::abs(s.sweep_deg);
            double delta = geo::wrap360(sigma * (inv.azi1_deg - s.theta0_deg));
            if (delta > span + 0.5 * (360.0 - span)) delta -= 360.0;
            local = s.radius * delta * units::deg;
            cross = sigma > 0 ? s.radius - inv.distance : inv.distance - s.radius;
        }
        const double clamped = std::clamp(local, 0.0, s.length());
        const PathPoint at = point_at(s.s_start + clamped);
        const double d = geo::inverse(p, at.position).distance;
        if (d < best_d - 1e-6) {
            best_d = d;
            best.segment = k;
            best.station = s.s_start + clamped;
            best.azimuth = geo::wrap_pi(at.azimuth_deg * units::deg);
            best.curvature = s.curvature();
            best.cross_track = clamped == local ? cross : std::copysign(d, cross == 0 ? 1.0 : cross);
        }
    }
    return best;
}

std::optional<FlightPlan> truncate_plan_at(const CompiledRoute& route, geo::LatLon point, const std::string& ident,
                                           Diagnostics& diags, double* off_track) {
    const PathProjection pr = route.nearest(point);
    if (off_track) *off_track = std::abs(pr.cross_track);
    const RouteSegment& seg = route.segments()[static_cast<std::size_t>(pr.segment)];
    const FlightPlan& plan = route.plan();
    // A point at a fix (within 50 m along the route of its crossing) ends there,
    // keeping the fix and every restriction attached to it.
    for (const RouteCrossing& c : route.crossings()) {
        if (c.kind == CrossingKind::HoldPassage) continue;
        if (std::abs(c.station - pr.station) <= 50.0) {
            return truncate_plan_after(plan, c.leg_index);
        }
    }
    if (seg.role == "leg" || seg.role == "rf") {
        FlightPlan out = truncate_plan_after(plan, seg.leg_index);
        PlanLeg& end = out.legs.back();
        end.fix = route.point_at(pr.station).position;
        end.fix_ident = ident;
        end.id = "END " + ident;
        end.altitude.reset();
        end.speed.reset();
        end.rta.reset();
        end.extra_altitudes.clear();
        end.extra_speeds.clear();
        end.fly_over = false;
        end.hold.reset();
        if (end.type != LegType::RF) {
            end.type = LegType::TF;
            end.arc_radius.reset();
        }
        return out;
    }
    // Transition or hold: snap to the fix of the crossing inside this segment
    // (a fly-by bisector or hold passage), else to the previous leg's fix.
    int leg = -1;
    for (const RouteCrossing& c : route.crossings()) {
        if (c.station >= seg.s_start - 1.0 && c.station <= seg.s_end + 1.0) {
            leg = c.kind == CrossingKind::HoldPassage ? c.leg_index - 1 : c.leg_index;
            break;
        }
    }
    if (leg < 0) leg = std::max(0, seg.leg_index - 1);
    {
        const RouteCrossing* fc = route.crossing_for_leg(leg);
        std::ostringstream os;
        os << "end point lies on a " << seg.role << " segment; the route ends at "
           << plan.legs[static_cast<std::size_t>(leg)].fix_ident;
        if (fc) os << ", " << std::abs(fc->station - pr.station) / units::nm << " NM along the route from the requested point";
        diags.warning("plan.end_snapped", os.str(), ident);
    }
    return truncate_plan_after(plan, leg);
}

FlightPlan truncate_plan_after(const FlightPlan& plan, int leg_index) {
    FlightPlan out = plan;
    const auto n = static_cast<std::size_t>(std::clamp(leg_index + 1, 1, static_cast<int>(plan.legs.size())));
    out.legs.resize(n);
    return out;
}

const RouteCrossing* CompiledRoute::crossing_for_leg(int leg_index) const {
    // The last crossing of the leg: for a hold, its final (exit) fix passage.
    for (auto it = crossings_.rbegin(); it != crossings_.rend(); ++it) {
        if (it->leg_index == leg_index) return &*it;
    }
    return nullptr;
}

std::optional<CompiledRoute> compile_plan(const FlightPlan& plan, const CompileOptions& opt, Diagnostics& diags) {
    // Work on a copy: coincident procedure joins merge their restrictions into it.
    FlightPlan work = plan;
    auto& legs = work.legs;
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

    // Resolve the active fix sequence; merge coincident IF joins, attach holds to
    // their fix, reject everything unsupported.
    std::vector<int> active = {0};
    std::map<std::size_t, int> holds;  // active position of the hold fix -> hold leg index
    for (int i = 1; i < static_cast<int>(legs.size()); ++i) {
        const PlanLeg& leg = legs[static_cast<std::size_t>(i)];
        if (std::abs(leg.fix.lat_deg) > 89.0) {
            diags.error("plan.polar", "polar operation (|lat| > 89 deg) is unsupported by the lat/lon state frame",
                        leg.id);
            return std::nullopt;
        }
        if (leg.type == LegType::IF) {
            const PlanLeg& prev = legs[static_cast<std::size_t>(active.back())];
            if (geo::inverse(prev.fix, leg.fix).distance < 20.0) {  // join point of two procedures
                if (!merge_restrictions(legs[static_cast<std::size_t>(active.back())], leg, diags)) return std::nullopt;
                continue;
            }
            diags.error("plan.discontinuity",
                        "unresolved discontinuity: " + describe(leg, i) + " does not start at " + prev.fix_ident,
                        leg.id);
            return std::nullopt;
        }
        if ((leg.type == LegType::HM || leg.type == LegType::HA || leg.type == LegType::HF) && leg.hold) {
            const PlanLeg& prev = legs[static_cast<std::size_t>(active.back())];
            if (geo::inverse(prev.fix, leg.fix).distance > 50.0) {
                diags.error("plan.hold_fix",
                            describe(leg, i) + " holds at " + leg.fix_ident + " but the route arrives at " +
                                prev.fix_ident,
                            leg.id);
                return std::nullopt;
            }
            if (holds.count(active.size() - 1)) {
                diags.error("plan.hold_twice", "two holds at the same fix", leg.id);
                return std::nullopt;
            }
            if (!(leg.hold->laps >= 1) || leg.hold->max_laps < 1 ||
                (leg.hold->leg_distance && *leg.hold->leg_distance < 500.0) ||
                (leg.hold->leg_time && *leg.hold->leg_time < 10.0)) {
                diags.error("plan.hold_spec", describe(leg, i) + " has an invalid hold specification", leg.id);
                return std::nullopt;
            }
            holds[active.size() - 1] = i;
            continue;
        }
        if (leg.type != LegType::TF && leg.type != LegType::RF) {
            diags.error("plan.unsupported_leg",
                        describe(leg, i) + " uses path terminator " + std::string(to_string(leg.type)) +
                            ", which this release does not support (supported: IF, TF, RF, and HM/HA/HF holds)",
                        leg.id);
            return std::nullopt;
        }
        active.push_back(i);
    }
    if (holds.count(0)) {
        diags.error("plan.hold_first", "a hold needs an inbound leg to its fix", legs[0].id);
        return std::nullopt;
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
            // Both joins must lie on one circle: the arc starts within half the
            // radial mismatch of the previous fix (checked again at assembly).
            const double tol = std::max(20.0, opt.rf_radius_tolerance * r1.distance);
            if (std::abs(r0.distance - r1.distance) > tol) {
                std::ostringstream os;
                os << describe(to, active[k]) << ": start and end fixes are " << r0.distance << " m and "
                   << r1.distance << " m from the arc centre";
                diags.error("plan.rf_radius", os.str(), to.id);
                return std::nullopt;
            }
            const double r_mean = 0.5 * (r0.distance + r1.distance);
            // A published radius (0.1 NM resolution in this source) must agree.
            if (to.arc_radius && std::abs(*to.arc_radius - r_mean) > std::max(0.06 * units::nm, 0.02 * r_mean)) {
                std::ostringstream os;
                os << describe(to, active[k]) << ": published radius " << *to.arc_radius / units::nm
                   << " NM but the fixes lie " << r_mean / units::nm << " NM from the centre";
                diags.error("plan.rf_radius", os.str(), to.id);
                return std::nullopt;
            }
            b.arc = true;
            b.center = *to.arc_center;
            b.radius = r_mean;
            b.theta0 = r0.azi1_deg;
            b.sweep = sweep_between(r0.azi1_deg, r1.azi1_deg, sigma);
            if (std::abs(b.sweep) < 1.0) {
                diags.error("plan.rf_degenerate", describe(to, active[k]) + " sweeps less than 1 deg", to.id);
                return std::nullopt;
            }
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
        // After a hold the aircraft leaves the fix on the hold's inbound course, overflying it.
        const auto hold_it = holds.find(k + 1);
        const bool hold_here = hold_it != holds.end();
        const double in_az =
            hold_here ? legs[static_cast<std::size_t>(hold_it->second)].hold->inbound_course_deg : in.exit_az;
        const double delta = geo::wrap180(out.entry_az - in_az);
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
        if (!fix_leg.fly_over && !hold_here) {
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
            const double a_in = in_az * units::deg;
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
    route.plan_ = work;  // copy: `legs` (a reference into `work`) is still used below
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
        const auto hold_it = holds.find(k + 1);
        if (k + 1 == base.size() && hold_it == holds.end()) {
            c.kind = CrossingKind::RouteEnd;
        } else if (tx[k].kind == TxKind::FlyBy) {
            c.kind = CrossingKind::FlyByBisector;
            c.station = s + tx[k].crossing_offset;
        }
        route.crossings_.push_back(std::move(c));
        if (hold_it != holds.end()) {
            const PlanLeg& hold_leg = legs[static_cast<std::size_t>(hold_it->second)];
            const auto hb = build_hold(hold_leg, hold_it->second, b.exit_az, opt, b.corridor, diags);
            if (!hb) return std::nullopt;
            const double s_hold = s;
            for (RouteSegment seg : hb->segments) push(std::move(seg));
            for (std::size_t lap = 0; lap < hb->passage_offsets.size(); ++lap) {
                RouteCrossing hc{hold_it->second, hold_leg.fix_ident, hold_leg.id, s_hold + hb->passage_offsets[lap],
                                 CrossingKind::HoldPassage};
                hc.hold_lap = static_cast<int>(lap) + 1;
                hc.hold_laps = hb->laps;
                route.crossings_.push_back(std::move(hc));
            }
        }
        for (RouteSegment& seg : tx[k].segments) push(std::move(seg));
    }
    // Every joint must close: a generated or published geometry that leaves a
    // gap would make the path (and station) discontinuous.
    auto endpoint = [](const RouteSegment& sg, bool at_end) {
        if (sg.kind == SegmentKind::Geodesic) return sg.path.position(at_end ? sg.offset1 : sg.offset0);
        return geo::direct(sg.center, sg.theta0_deg + (at_end ? sg.sweep_deg : 0.0), sg.radius).point;
    };
    for (std::size_t i = 1; i < route.segments_.size(); ++i) {
        const double gap = geo::inverse(endpoint(route.segments_[i - 1], true), endpoint(route.segments_[i], false)).distance;
        if (gap > opt.joint_tolerance) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(route.segments_[i].leg_index)];
            std::ostringstream os;
            os << "path gap of " << gap << " m between '" << route.segments_[i - 1].role << "' and '"
               << route.segments_[i].role << "' segments near " << leg.fix_ident;
            diags.error("plan.geometry_gap", os.str(), leg.id);
            return std::nullopt;
        }
    }
    return route;
}

}  // namespace strangetide
