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
    const char* role = nullptr;  // segment role; default "leg" (geodesic) / "rf" (arc)
    bool dme_arc = false;        // AF: a non-tangent join is flown with a fly-by fillet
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
DubinsPath dubins(V2 p0, double h0, V2 p1, double h1, double r, char first_turn = 0) {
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
        // A published first turn direction (when the path starts with a turn).
        if (first_turn && w[0].amount > 1e-6 && w[0].kind != first_turn) continue;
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

// ---------------------------------------------------------------------------
// Path terminators beyond TF/RF. Every leg resolves, from where the previous
// one ended (a node with a known heading), into base legs: geodesics and
// geodesic-circle arcs, with inner nodes where its own path bends.

geo::LatLon along(geo::LatLon p, double az_deg, double s) { return geo::direct(p, az_deg, s).point; }

// First s in [s_min, s_max] where f changes sign, refined by bisection to 1 cm.
// A sign change with a jump larger than `max_jump` (a wrapped angle) is not a root.
template <typename F>
std::optional<double> first_root(F&& f, double s_max, double step, double s_min = 1.0, double max_jump = kInf) {
    double a = s_min;
    double fa = f(a);
    if (!std::isfinite(fa)) return std::nullopt;
    if (fa == 0.0) return a;
    while (a < s_max) {
        const double b = std::min(a + step, s_max);
        const double fb = f(b);
        if (std::isfinite(fb) && (fb == 0.0 || (fa < 0.0) != (fb < 0.0)) && std::abs(fb - fa) <= max_jump) {
            double lo = a, hi = b, flo = fa;
            for (int it = 0; it < 64 && hi - lo > 0.01; ++it) {
                const double mid = 0.5 * (lo + hi);
                const double fm = f(mid);
                if (fm == 0.0) return mid;
                if ((flo < 0.0) != (fm < 0.0)) {
                    hi = mid;
                } else {
                    lo = mid;
                    flo = fm;
                }
            }
            return 0.5 * (lo + hi);
        }
        a = b;
        fa = fb;
    }
    return std::nullopt;
}

// Root of f near an analytic seed: a bracket around the seed is widened until
// f changes sign (without a wrap jump larger than max_jump), then bisected to 1 cm.
template <typename F>
std::optional<double> refine_root(F&& f, double seed, double s_min, double s_max, double h0,
                                  double max_jump = kInf) {
    if (!std::isfinite(seed) || seed < s_min - 1.0 || seed > s_max + 1.0) return std::nullopt;
    seed = std::clamp(seed, s_min, s_max);
    auto changes = [&](double fa, double fb) {
        return std::isfinite(fa) && std::isfinite(fb) && (fa == 0.0 || fb == 0.0 || (fa < 0.0) != (fb < 0.0)) &&
               std::abs(fb - fa) <= max_jump;
    };
    for (double h = std::max(h0, 0.01); h < 64.0 * std::max(h0, 0.01) + 1.0; h *= 2.0) {
        double a = std::max(s_min, seed - h), b = std::min(s_max, seed + h);
        double fa = f(a), fb = f(b);
        if (!changes(fa, fb)) continue;
        for (int it = 0; it < 80 && b - a > 0.01; ++it) {
            const double m = 0.5 * (a + b);
            const double fm = f(m);
            if (fm == 0.0) return m;
            if (changes(fa, fm)) {
                b = m;
                fb = fm;
            } else if (changes(fm, fb)) {
                a = m;
                fa = fm;
            } else {
                return std::nullopt;
            }
        }
        return 0.5 * (a + b);
    }
    return std::nullopt;
}

// Analytic seeds in the local plane at the origin of a ray (azimuth c, deg):
// where it meets a circle (both roots, ascending) and a line through `point`
// with azimuth `course` (t >= 0 along the line when `forward_only`: a radial).
std::vector<double> plane_circle_roots(geo::LatLon origin, double c, geo::LatLon centre, double radius,
                                       double* closest = nullptr) {
    const geo::LocalTangentPlane ltp(origin);
    const auto n = ltp.forward(centre);
    const double ue = std::sin(c * units::deg), un = std::cos(c * units::deg);
    const double un_dot = ue * n[0] + un * n[1];
    if (closest) *closest = un_dot;
    const double disc = un_dot * un_dot - (n[0] * n[0] + n[1] * n[1]) + radius * radius;
    if (disc < 0.0) return {};
    const double q = std::sqrt(disc);
    return {un_dot - q, un_dot + q};
}

std::optional<double> plane_line_root(geo::LatLon origin, double c, geo::LatLon point, double course,
                                      bool forward_only) {
    const geo::LocalTangentPlane ltp(origin);
    const auto p0 = ltp.forward(point);
    // A second point on the line, so the direction includes the meridian convergence.
    const double span = std::max(1000.0, std::hypot(p0[0], p0[1]));
    const auto p1 = ltp.forward(along(point, course, span));
    const V2 u{std::sin(c * units::deg), std::cos(c * units::deg)};
    V2 w{p1[0] - p0[0], p1[1] - p0[1]};
    const double wl = std::hypot(w[0], w[1]);
    if (wl <= 0.0) return std::nullopt;
    w = mul(1.0 / wl, w);
    // s u = p0 + t w
    const double den = cross2(u, w);
    if (std::abs(den) < 1e-9) return std::nullopt;  // parallel
    const V2 p{p0[0], p0[1]};
    const double s = cross2(p, w) / den;
    const double t = cross2(p, u) / den;
    if (forward_only && t < 0.0) return std::nullopt;
    return s;
}

// A turn of radius r from (p, h_in) to the course h_out in direction sigma
// (+1 right): a geodesic circle starting tangent to h_in.
struct TurnArc {
    geo::LatLon center;
    double radius = 0, theta0 = 0, sweep = 0;
    geo::LatLon end;
    double end_az = 0;
    [[nodiscard]] double length() const { return radius * std::abs(sweep) * units::deg; }
};

TurnArc turn_arc(geo::LatLon p, double h_in, double h_out, double sigma, double r) {
    TurnArc a;
    a.center = geo::direct(p, h_in + 90.0 * sigma, r).point;
    a.radius = r;
    a.theta0 = geo::inverse(a.center, p).azi1_deg;
    a.sweep = sigma * (sigma > 0 ? geo::wrap360(h_out - h_in) : geo::wrap360(h_in - h_out));
    // On the ellipsoid the tangent does not turn exactly with the radial: a few
    // corrections end the turn on h_out (to 1e-9 deg).
    for (int it = 0; it < 4 && std::abs(a.sweep) > 1e-9; ++it) {
        const geo::DirectResult e = geo::direct(a.center, a.theta0 + a.sweep, r);
        const double err = geo::wrap180(h_out - (e.azi2_deg + 90.0 * sigma));
        if (std::abs(err) < 1e-9) break;
        a.sweep += err;
    }
    const geo::DirectResult e = geo::direct(a.center, a.theta0 + a.sweep, r);
    a.end = e.point;
    a.end_az = e.azi2_deg + 90.0 * sigma;
    return a;
}

// Course at the end of a turn (p, h, sigma, r) whose tangent passes through f
// (a direct-to after a turn); nullopt when f lies inside the turn circle.
std::optional<double> tangent_course(geo::LatLon p, double h, double sigma, double r, geo::LatLon f) {
    const geo::LocalTangentPlane ltp(p);
    const auto fe = ltp.forward(f);
    const V2 F{fe[0], fe[1]};
    const V2 C = mul(r * sigma, right_normal(h * units::deg));
    const V2 D = sub(F, C);
    const double d = std::hypot(D[0], D[1]);
    if (d <= r * (1.0 + 1e-9)) return std::nullopt;
    const double phi0 = std::atan2(D[1], D[0]);
    const double half = std::acos(r / d);
    for (double phi : {phi0 + half, phi0 - half}) {
        const V2 T = add(C, mul(r, V2{std::cos(phi), std::sin(phi)}));
        const V2 v = sigma > 0 ? V2{std::sin(phi), -std::cos(phi)} : V2{-std::sin(phi), std::cos(phi)};
        const V2 tf = sub(F, T);
        const double n = std::hypot(tf[0], tf[1]);
        if (dot2(tf, v) > 0.0 && std::abs(cross2(v, tf)) < 1e-6 * std::max(1.0, n)) {
            return geo::wrap360(std::atan2(v[0], v[1]) / units::deg);
        }
    }
    return std::nullopt;
}

// A course line through `point` with azimuth `course` (extending both ways).
struct CourseLine {
    geo::GeodesicPath path;
    double half = 0;  // the point is at `half` along `path`
    static CourseLine through(geo::LatLon point, double course, double range) {
        CourseLine l;
        l.half = range;
        l.path = geo::GeodesicPath::between(along(point, course + 180.0, range), along(point, course, range));
        return l;
    }
    // Signed cross-track (+ right of the course) and along-track from the point.
    void locate(geo::LatLon p, double& along_m, double& cross) const {
        path.project(p, along_m, cross, half);
        along_m -= half;
    }
};

// Fly-by fillet between a straight line arriving at X (the origin of the
// plane, direction u) and a circle (centre c, radius R) left from X in
// direction sigma_a: a turn of radius r tangent to both. t is the distance from
// X back along the line to the fillet start; `consumed` the circle angle (rad)
// from X to the tangency.
struct Fillet {
    double t = 0;
    V2 q{}, t1{}, t2{};
    double sigma_f = 0;
    double turn = 0;      // rad
    double consumed = 0;  // rad
};

std::optional<Fillet> line_circle_fillet(V2 u, V2 c, double R, double sigma_a, double span, double r) {
    const V2 n = V2{u[1], -u[0]};  // right normal of u
    const double phi_x = std::atan2(-c[1], -c[0]);
    std::optional<Fillet> best;
    for (double sigma_f : {1.0, -1.0}) {
        for (double rho : {R + r, R - r}) {
            if (rho <= 0.0) continue;
            const V2 B = sub(mul(sigma_f * r, n), c);
            const double ub = dot2(u, B);
            const double disc = ub * ub - dot2(B, B) + rho * rho;
            if (disc < 0.0) continue;
            for (double t : {ub - std::sqrt(disc), ub + std::sqrt(disc)}) {
                if (t < -1e-6) continue;
                Fillet f;
                f.t = std::max(0.0, t);
                f.sigma_f = sigma_f;
                f.q = add(mul(-t, u), mul(sigma_f * r, n));
                const V2 qc = sub(f.q, c);
                const double dq = std::hypot(qc[0], qc[1]);
                if (dq < 1e-9) continue;
                f.t2 = add(c, mul(R / dq, qc));
                f.t1 = mul(-t, u);
                // travel directions at the tangency: fillet (around q) and circle (around c)
                auto vel = [](V2 p, V2 centre, double s) {
                    const V2 d = sub(p, centre);
                    const double m = std::hypot(d[0], d[1]);
                    return s > 0 ? V2{d[1] / m, -d[0] / m} : V2{-d[1] / m, d[0] / m};
                };
                const V2 vf = vel(f.t2, f.q, sigma_f);
                const V2 va = vel(f.t2, c, sigma_a);
                if (dot2(vf, va) < 0.9999) continue;
                const double phi_t = std::atan2(f.t2[1] - c[1], f.t2[0] - c[0]);
                f.consumed = sigma_a > 0 ? mod2pi(phi_x - phi_t) : mod2pi(phi_t - phi_x);
                if (f.consumed > kTwoPi - 1e-9) f.consumed = 0.0;
                if (f.consumed >= span) continue;
                const double hu = std::atan2(u[0], u[1]);
                const double hv = std::atan2(va[0], va[1]);
                f.turn = sigma_f > 0 ? mod2pi(hv - hu) : mod2pi(hu - hv);
                if (f.turn > units::pi) continue;
                if (!best || f.turn + f.consumed < best->turn + best->consumed) best = f;
            }
        }
    }
    return best;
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
    if (seg.role == "leg" || seg.role == "rf" || seg.role == "arc") {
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
        if (end.type != LegType::RF && end.type != LegType::AF) {
            end.type = LegType::TF;
            end.arc_radius.reset();
            end.path = LegPathSpec{};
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

double CompiledRoute::leg_start_station(int leg_index) const {
    for (const RouteSegment& s : segments_) {
        if (s.leg_index == leg_index) return s.s_start;
    }
    return -1.0;
}

namespace {

// A point where one base leg ends and the next begins.
struct Node {
    PlanLeg carrier;       // position (fix), ident, id, fly-over flag and design speed of the turn here
    int leg = -1;          // plan leg whose base leg ends here
    bool crossing = true;  // the plan leg terminates here (false: an inner node of its own path)
};

std::string fmt1(double v) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);
    os << v;
    return os.str();
}

// Along-course distance from a fly-over fix to where its transition (overfly,
// turn through turn + intercept, intercept, turn back) rejoins the outbound
// course: the trim it takes from the outbound leg. Same geometry as the
// fly-over transition, with the intercept angle reduced if it overshoots.
double flyover_rejoin(double in_az_deg, double out_az_deg, double radius, double beta) {
    const double sigma = geo::wrap180(out_az_deg - in_az_deg) >= 0.0 ? 1.0 : -1.0;
    const double a_in = in_az_deg * units::deg;
    const double a_out = out_az_deg * units::deg;
    auto nsig = [&](double az) { return mul(sigma, right_normal(az)); };
    const V2 c1 = mul(radius, nsig(a_in));
    const V2 d_out = dir(a_out);
    auto geometry = [&](double b, double& lambda) {
        const double a_int = a_out + sigma * b;
        const V2 e1 = sub(c1, mul(radius, nsig(a_int)));
        const V2 kvec = sub(add(mul(-radius, nsig(a_out)), mul(radius, nsig(a_int))), e1);
        const V2 d_int = dir(a_int);
        const double tdist = -cross2(d_int, kvec) / cross2(d_int, d_out);
        lambda = dot2(d_int, add(mul(tdist, d_out), kvec));
        return tdist;
    };
    double lambda = 0;
    double tdist = geometry(beta, lambda);
    if (lambda < 0.0) {
        double lo = 1e-4, hi = beta;
        for (int it = 0; it < 60; ++it) {
            const double mid = 0.5 * (lo + hi);
            geometry(mid, lambda);
            if (lambda > 0.0) lo = mid; else hi = mid;
        }
        tdist = geometry(lo, lambda);
    }
    return std::isfinite(tdist) ? std::max(tdist, 0.0) : 0.0;
}

// Resolves plan legs, in order, into nodes and base legs (see route.hpp).
class Resolver {
public:
    Resolver(std::vector<PlanLeg>& legs, const CompileOptions& opt, Diagnostics& diags)
        : legs_(legs), opt_(opt), diags_(diags), alt_est_(opt.start_altitude_estimate) {}

    std::vector<Node> nodes;
    std::vector<BaseLeg> base;

    double radius_for(const PlanLeg& fix_leg) const {
        const double v = fix_leg.design_ground_speed.value_or(opt_.design_ground_speed);
        return v * v / (phys::g0 * std::tan(opt_.design_bank));
    }

    void start() {
        Node n;
        n.carrier = legs_[0];
        n.leg = 0;
        nodes.push_back(std::move(n));
        if (legs_[0].path.course_deg) start_heading_ = legs_[0].path.course_deg;
        update_altitude(legs_[0], 0.0);
    }

    [[nodiscard]] geo::LatLon here() const { return nodes.back().carrier.fix; }

    // Heading at the current node: the last base leg's exit course, or the
    // initial course of the first fix.
    [[nodiscard]] std::optional<double> heading() const {
        if (!base.empty()) return base.back().exit_az;
        return start_heading_;
    }

    // An IF at another position than the current node after a leg that does
    // not end at a fix (an intercept, a conditional or manual termination):
    // the plan continues direct to it.
    bool join_if(int i) {
        if (!nodes.back().crossing) return false;
        const PlanLeg& prev = legs_[static_cast<std::size_t>(nodes.back().leg)];
        if (ends_at_fix(prev.type)) return false;
        diags_.info("plan.join", describe(legs_[static_cast<std::size_t>(i)], i) + " joined direct from the end of " +
                                     describe(prev, nodes.back().leg),
                    legs_[static_cast<std::size_t>(i)].id);
        return direct(i, legs_[static_cast<std::size_t>(i)].fix);
    }

    bool add(int i) {
        PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        const double s0 = length_so_far();
        bool ok = false;
        switch (leg.type) {
            case LegType::TF: ok = add_tf(i); break;
            case LegType::RF: ok = add_rf(i); break;
            case LegType::CF: ok = add_cf(i); break;
            case LegType::DF: ok = direct(i, leg.fix); break;
            case LegType::CA: case LegType::VA: case LegType::FA: case LegType::FM: case LegType::VM:
                ok = add_conditional(i);
                break;
            case LegType::FC: ok = add_fc(i); break;
            case LegType::FD: case LegType::CD: case LegType::VD: ok = add_dme(i); break;
            case LegType::CR: case LegType::VR: ok = add_radial(i); break;
            case LegType::CI: case LegType::VI: ok = add_intercept(i); break;
            case LegType::AF: ok = add_af(i); break;
            case LegType::PI: ok = add_pi(i); break;
            default:
                diags_.error("plan.unsupported_leg",
                             describe(leg, i) + " uses path terminator " + std::string(to_string(leg.type)) +
                                 ", which the route compiler does not support",
                             leg.id);
                return false;
        }
        if (ok) update_altitude(leg, length_so_far() - s0);
        return ok;
    }

private:
    std::vector<PlanLeg>& legs_;
    const CompileOptions& opt_;
    Diagnostics& diags_;
    std::optional<double> start_heading_;
    double alt_est_ = 0;  // m: running altitude estimate for the first CA/FA/VA placement

    double length_so_far() const {
        double s = 0;
        for (const BaseLeg& b : base) s += b.length;
        return s;
    }

    // Altitude estimate: a climb at the nominal gradient, set by the windows met.
    void update_altitude(const PlanLeg& leg, double length) {
        if (has_altitude_termination(leg.type)) {
            if (const AltitudeWindow* w = termination_window(leg)) alt_est_ = std::max(alt_est_, w->lower);
            return;
        }
        alt_est_ += opt_.climb_gradient_estimate * length;
        if (leg.altitude) {
            const AltitudeWindow& w = *leg.altitude;
            if (w.has_lower() && w.has_upper()) alt_est_ = std::clamp(alt_est_, w.lower, w.upper);
            else if (w.has_lower()) alt_est_ = std::max(alt_est_, w.lower);
            else if (w.has_upper()) alt_est_ = std::min(alt_est_, w.upper);
        }
    }

    PlanLeg carrier(const PlanLeg& owner, geo::LatLon pos, const std::string& ident, bool fly_over) const {
        PlanLeg c = owner;
        c.fix = pos;
        c.fix_ident = ident;
        c.fly_over = fly_over;
        return c;
    }

    void push_node(PlanLeg c, int leg, bool crossing) {
        Node n;
        n.carrier = std::move(c);
        n.leg = leg;
        n.crossing = crossing;
        nodes.push_back(std::move(n));
    }

    // Geodesic base leg from the current node to `to`.
    bool geodesic(geo::LatLon to, int leg, const char* role, double min_length = 1.0) {
        BaseLeg b;
        b.leg_index = leg;
        b.corridor = legs_[static_cast<std::size_t>(leg)].corridor_half_width;
        b.role = role;
        b.path = geo::GeodesicPath::between(here(), to);
        b.length = b.path.length();
        if (b.length < min_length) {
            diags_.error("plan.degenerate_leg",
                         describe(legs_[static_cast<std::size_t>(leg)], leg) + " resolves to a path shorter than " +
                             fmt1(min_length) + " m",
                         legs_[static_cast<std::size_t>(leg)].id);
            return false;
        }
        b.entry_az = b.path.start_azimuth_deg();
        b.exit_az = b.path.end_azimuth_deg();
        base.push_back(std::move(b));
        return true;
    }

    void arc(const TurnArc& a, int leg, const char* role, bool dme = false) {
        BaseLeg b;
        b.leg_index = leg;
        b.corridor = legs_[static_cast<std::size_t>(leg)].corridor_half_width;
        b.role = role;
        b.arc = true;
        b.dme_arc = dme;
        b.center = a.center;
        b.radius = a.radius;
        b.theta0 = a.theta0;
        b.sweep = a.sweep;
        b.length = a.length();
        const double sigma = sgn(a.sweep);
        b.entry_az = geo::direct(a.center, a.theta0, a.radius).azi2_deg + 90.0 * sigma;
        b.exit_az = a.end_az;
        base.push_back(std::move(b));
    }

    // Inner node after an own turn (tangent: no transition).
    void own_turn(const TurnArc& a, int leg) {
        if (std::abs(a.sweep) < 1e-6) return;
        arc(a, leg, "turn");
        push_node(carrier(legs_[static_cast<std::size_t>(leg)], a.end, "", false), leg, false);
    }

    double sigma_for(const PlanLeg& leg, double delta) const {
        if (leg.turn == TurnDirection::Right) return 1.0;
        if (leg.turn == TurnDirection::Left) return -1.0;
        return sgn(delta);
    }

    // Does a leg that starts at the current node turn on its own (an arc from
    // the node) rather than through the generic fly-by transition? After a
    // fly-over or conditional end, for turns beyond the fly-by limit, and for a
    // published turn direction against the shorter way.
    bool turns_itself(const PlanLeg& leg, double h, double c) const {
        const double delta = geo::wrap180(c - h);
        if (std::abs(delta) < opt_.min_turn_deg) return false;
        if (nodes.back().carrier.fly_over) return true;
        if (std::abs(delta) > opt_.max_flyby_turn_deg) return true;
        return leg.turn != TurnDirection::None && std::abs(delta) > 10.0 && (leg.turn == TurnDirection::Right) != (delta > 0);
    }

    // Start flying course c from the current node (own turn when needed).
    void depart(int i, double c) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        const auto h = heading();
        if (h && turns_itself(leg, *h, c)) {
            const double sigma = sigma_for(leg, geo::wrap180(c - *h));
            own_turn(turn_arc(here(), *h, c, sigma, radius_for(nodes.back().carrier)), i);
        }
    }

    std::optional<double> course_of(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!leg.path.course_deg) {
            diags_.error("plan.course", describe(leg, i) + " needs a course or heading", leg.id);
            return std::nullopt;
        }
        return geo::wrap360(*leg.path.course_deg + (is_heading_leg(leg.type) ? leg.path.drift_deg : 0.0));
    }

    std::string name_for(const PlanLeg& leg) const {
        if (!leg.fix_ident.empty() && ends_at_fix(leg.type)) return leg.fix_ident;
        const std::string nav = leg.path.navaid_ident.empty() ? "DME" : leg.path.navaid_ident;
        switch (leg.type) {
            case LegType::CA: case LegType::FA: case LegType::VA: {
                const AltitudeWindow* w = termination_window(leg);
                if (!w) return "(ALT)";
                const long ft = std::lround(w->lower / units::ft);
                return w->datum == AltitudeDatum::PressureAltitude ? "(FL" + std::to_string(ft / 100) + ")"
                                                                   : "(" + std::to_string(ft) + ")";
            }
            case LegType::FM: case LegType::VM: return "(VECTORS)";
            case LegType::FC: return "(" + leg.fix_ident + "+" + fmt1(leg.path.leg_distance.value_or(0) / units::nm) + ")";
            case LegType::FD: case LegType::CD: case LegType::VD:
                return "(" + nav + " D" + fmt1(leg.path.dme_distance.value_or(0) / units::nm) + ")";
            case LegType::CR: case LegType::VR: {
                const double mag = geo::wrap360(leg.path.radial_deg.value_or(0) - leg.path.magnetic_variation_deg);
                return "(" + nav + " R" + std::to_string(std::lround(mag) % 360) + ")";
            }
            default: return "(INTC)";
        }
    }

    // End the leg at `end` (a crossing).
    bool finish(int i, geo::LatLon end, bool fly_over, const char* role = "leg") {
        PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!geodesic(end, i, role)) return false;
        push_node(carrier(leg, end, name_for(leg), fly_over), i, true);
        return true;
    }

    // FA/FC/FD/FM start at their fix: get there first if the route is elsewhere.
    bool to_start_fix(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (geo::inverse(here(), leg.fix).distance <= 0.1 * units::nm) return true;
        if (leg.path.course_deg && leg.type != LegType::PI) {
            // Already past the fix along its course (a departure from the runway
            // over a station on the airport): continue on the course line ahead.
            const CourseLine line = CourseLine::through(leg.fix, *leg.path.course_deg, opt_.max_intercept_range);
            double a = 0, x = 0;
            line.locate(here(), a, x);
            if (a > 0.0) {
                if (std::abs(x) <= 0.1 * units::nm) return true;
                if (intercept_course(i, leg.fix, *leg.path.course_deg, leg.fix_ident, false)) {
                    diags_.info("plan.leg_start", describe(leg, i) + " starts at " + leg.fix_ident +
                                                      ", already passed: its course is intercepted ahead", leg.id);
                    return true;
                }
            }
        }
        diags_.warning("plan.leg_start", describe(leg, i) + " starts at " + leg.fix_ident +
                                             "; the route is joined to it direct", leg.id);
        if (!direct_inner(i, leg.fix)) return false;
        nodes.back().carrier.fly_over = true;  // overfly the start fix, then turn onto the course
        return true;
    }

    // Ray from the current node along course c.
    geo::GeodesicPath ray(double c) const { return geo::GeodesicPath::between(here(), along(here(), c, opt_.max_intercept_range)); }

    // Where the ray (from the current node, azimuth c) first meets a circle, a
    // radial or a course line: the exact plane intersection seeds a bracket
    // refined on the ellipsoid (so grazing chords and courses that pass close to
    // the station are found); a 0.1 NM march remains the fallback.
    std::optional<double> ray_circle(const geo::GeodesicPath& r, geo::LatLon o, double c, geo::LatLon centre,
                                     double radius) const {
        const double s_max = opt_.max_intercept_range;
        auto f = [&](double s) { return geo::inverse(centre, r.position(s)).distance - radius; };
        double closest = 0;
        const std::vector<double> roots = plane_circle_roots(o, c, centre, radius, &closest);
        const double chord = roots.size() == 2 ? roots[1] - roots[0] : 0.0;
        for (double s0 : roots) {
            if (s0 < 1.0) continue;
            if (auto s = refine_root(f, s0, 1.0, s_max, std::clamp(0.25 * chord, 0.5, 20.0))) return s;
        }
        if (closest > 1.0 && closest < s_max && f(closest) <= 0.0) {
            // Touching in the plane's error: the entry lies just before the closest approach.
            for (double h = 1.0; h < 2000.0; h *= 2.0) {
                const double a = std::max(1.0, closest - h);
                if (f(a) > 0.0) {
                    if (auto s = refine_root(f, 0.5 * (a + closest), a, closest, 0.5 * (closest - a))) return s;
                    break;
                }
                if (a <= 1.0) break;
            }
        }
        return first_root(f, s_max, 0.1 * units::nm);
    }

    std::optional<double> ray_radial(const geo::GeodesicPath& r, geo::LatLon o, double c, geo::LatLon station,
                                     double radial) const {
        const double s_max = opt_.max_intercept_range;
        auto f = [&](double s) { return geo::wrap180(geo::inverse(station, r.position(s)).azi1_deg - radial); };
        if (const auto s0 = plane_line_root(o, c, station, radial, true); s0 && *s0 > 1.0 && *s0 < s_max) {
            const double dn = geo::inverse(station, r.position(*s0)).distance;
            if (auto s = refine_root(f, *s0, 1.0, s_max, std::clamp(0.1 * dn, 0.5, 200.0), 90.0)) return s;
        }
        return first_root(f, s_max, 0.1 * units::nm, 1.0, 90.0);
    }

    std::optional<double> ray_line(const geo::GeodesicPath& r, geo::LatLon o, double c, geo::LatLon point,
                                   double course) const {
        const double s_max = opt_.max_intercept_range;
        const CourseLine line = CourseLine::through(point, course, s_max);
        auto f = [&](double s) {
            double a = 0, x = 0;
            line.locate(r.position(s), a, x);
            return x;
        };
        if (const auto s0 = plane_line_root(o, c, point, course, false); s0 && *s0 > 1.0 && *s0 < s_max) {
            if (auto s = refine_root(f, *s0, 1.0, s_max, 20.0)) return s;
        }
        return first_root(f, s_max, 0.25 * units::nm);
    }

    bool unreachable(int i, const std::string& what) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        diags_.error("plan.termination_unreachable",
                     describe(leg, i) + ": the course from " + fmt1(here().lat_deg) + "," + fmt1(here().lon_deg) +
                         " never reaches " + what + " within " + fmt1(opt_.max_intercept_range / units::nm) + " NM",
                     leg.id);
        return false;
    }

    bool add_tf(int i) {
        const PlanLeg& to = legs_[static_cast<std::size_t>(i)];
        BaseLeg b;
        b.leg_index = i;
        b.corridor = to.corridor_half_width;
        b.path = geo::GeodesicPath::between(here(), to.fix);
        b.length = b.path.length();
        if (b.length < 50.0) {
            diags_.error("plan.degenerate_leg", describe(to, i) + " is shorter than 50 m", to.id);
            return false;
        }
        b.entry_az = b.path.start_azimuth_deg();
        b.exit_az = b.path.end_azimuth_deg();
        base.push_back(std::move(b));
        push_node(to, i, true);
        return true;
    }

    bool add_rf(int i) {
        const PlanLeg& to = legs_[static_cast<std::size_t>(i)];
        const geo::LatLon from = here();
        BaseLeg b;
        b.leg_index = i;
        b.corridor = to.corridor_half_width;
        if (!to.arc_center) {
            diags_.error("plan.rf_center", describe(to, i) + " has no arc centre", to.id);
            return false;
        }
        if (to.turn == TurnDirection::None) {
            diags_.error("plan.rf_direction", describe(to, i) + " has no turn direction", to.id);
            return false;
        }
        const double sigma = to.turn == TurnDirection::Right ? 1.0 : -1.0;
        const geo::InverseResult r0 = geo::inverse(*to.arc_center, from);
        const geo::InverseResult r1 = geo::inverse(*to.arc_center, to.fix);
        // Both joins must lie on one circle: the arc starts within half the
        // radial mismatch of the previous fix (checked again at assembly).
        const double tol = std::max(20.0, opt_.rf_radius_tolerance * r1.distance);
        if (std::abs(r0.distance - r1.distance) > tol) {
            std::ostringstream os;
            os << describe(to, i) << ": start and end fixes are " << r0.distance << " m and " << r1.distance
               << " m from the arc centre";
            diags_.error("plan.rf_radius", os.str(), to.id);
            return false;
        }
        const double r_mean = 0.5 * (r0.distance + r1.distance);
        // A published radius (0.1 NM resolution in this source) must agree.
        if (to.arc_radius && std::abs(*to.arc_radius - r_mean) > std::max(0.06 * units::nm, 0.02 * r_mean)) {
            std::ostringstream os;
            os << describe(to, i) << ": published radius " << *to.arc_radius / units::nm << " NM but the fixes lie "
               << r_mean / units::nm << " NM from the centre";
            diags_.error("plan.rf_radius", os.str(), to.id);
            return false;
        }
        b.arc = true;
        b.center = *to.arc_center;
        b.radius = r_mean;
        b.theta0 = r0.azi1_deg;
        b.sweep = sweep_between(r0.azi1_deg, r1.azi1_deg, sigma);
        if (std::abs(b.sweep) < 1.0) {
            diags_.error("plan.rf_degenerate", describe(to, i) + " sweeps less than 1 deg", to.id);
            return false;
        }
        b.length = b.radius * std::abs(b.sweep) * units::deg;
        b.entry_az = r0.azi2_deg + 90.0 * sigma;
        b.exit_az = r1.azi2_deg + 90.0 * sigma;
        base.push_back(std::move(b));
        push_node(to, i, true);
        return true;
    }

    // Direct to a start fix, as an inner node of leg i.
    bool direct_inner(int i, geo::LatLon fix) {
        if (!direct(i, fix)) return false;
        Node& n = nodes.back();
        n.crossing = false;
        n.carrier.fix_ident = legs_[static_cast<std::size_t>(i)].fix_ident;
        return true;
    }

    // Direct to `fix` from the current node: a geodesic (fly-by at the node),
    // or a turn first, then the tangent course to the fix.
    bool direct(int i, geo::LatLon fix) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        const auto h = heading();
        const geo::InverseResult inv = geo::inverse(here(), fix);
        if (inv.distance < 50.0) {
            diags_.error("plan.degenerate_leg", describe(leg, i) + " starts at its own fix", leg.id);
            return false;
        }
        if (h && turns_itself(leg, *h, inv.azi1_deg)) {
            const double r = radius_for(nodes.back().carrier);
            double sigma = sigma_for(leg, geo::wrap180(inv.azi1_deg - *h));
            auto c = tangent_course(here(), *h, sigma, r, fix);
            if (!c && leg.turn == TurnDirection::None) {
                sigma = -sigma;
                c = tangent_course(here(), *h, sigma, r, fix);
            }
            if (c) {
                own_turn(turn_arc(here(), *h, *c, sigma, r), i);
            } else if (arrive_on_course(i, fix, std::nullopt)) {
                diags_.warning("plan.direct_turn", describe(leg, i) +
                                                       ": the fix is inside the turn circle; reached with the shortest "
                                                       "turn-straight-turn path",
                               leg.id);
                return true;
            } else {
                diags_.warning("plan.direct_turn", describe(leg, i) + ": the fix is inside the turn circle; flown direct",
                               leg.id);
            }
        }
        if (!geodesic(fix, i, "leg")) return false;
        push_node(carrier(leg, fix, leg.fix_ident, leg.fly_over), i, true);
        return true;
    }

    // CF: the course line into the fix. A start on the course (within
    // course_alignment_deg) is flown fix to fix; otherwise the route turns to
    // an intercept heading (course +/- intercept angle), intercepts the course
    // and turns onto it (fly-by). An intercept that cannot happen before the
    // fix falls back to a direct-to with a warning.
    bool add_cf(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!leg.path.course_deg) return add_tf(i);
        const double c = *leg.path.course_deg;
        const geo::InverseResult inv = geo::inverse(here(), leg.fix);
        if (inv.distance < 50.0) {
            diags_.error("plan.degenerate_leg", describe(leg, i) + " is shorter than 50 m", leg.id);
            return false;
        }
        if (std::abs(geo::wrap180(inv.azi2_deg - c)) <= opt_.course_alignment_deg) return add_tf(i);
        if (intercept_course(i, leg.fix, c, legs_[static_cast<std::size_t>(i)].fix_ident)) return true;
        if (heading() && arrive_on_course(i, leg.fix, std::optional<double>(c))) {
            diags_.warning("plan.cf_intercept", describe(leg, i) + ": no " + fmt1(opt_.intercept_angle_deg) +
                                                    "-degree intercept fits before " + leg.fix_ident +
                                                    "; joined with a turn-straight-turn path onto the course",
                           leg.id);
            return true;
        }
        diags_.warning("plan.cf_intercept", describe(leg, i) + ": the course cannot be intercepted before " +
                                                leg.fix_ident + "; flown direct to the fix", leg.id);
        return direct(i, leg.fix);
    }

    // The shortest turn-straight-turn (Dubins) path from the current pose to
    // the fix on course c (any course when c is empty), starting with the
    // published turn direction.
    bool arrive_on_course(int i, geo::LatLon fix, std::optional<double> c) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        const auto h = heading();
        if (!h) return false;
        const double r = radius_for(nodes.back().carrier);
        const geo::LocalTangentPlane ltp(here());
        const auto fe = ltp.forward(fix);
        const char first = leg.turn == TurnDirection::Right ? 'R' : leg.turn == TurnDirection::Left ? 'L' : 0;
        DubinsPath dp;
        for (int k = 0; k < (c ? 1 : 36); ++k) {
            const double end = c ? *c : 10.0 * k;
            const DubinsPath cand = dubins(V2{0, 0}, units::pi / 2 - *h * units::deg, V2{fe[0], fe[1]},
                                           units::pi / 2 - end * units::deg, r, first);
            if (cand.ok && cand.length < dp.length) dp = cand;
        }
        if (!dp.ok) return false;
        // Emitted from the plane solution (as holds are), so the pieces chain
        // exactly and the last one ends at the fix.
        V2 p{0, 0};
        double hm = units::pi / 2 - *h * units::deg;
        std::size_t last = 0;
        for (std::size_t k = 0; k < dp.pieces.size(); ++k) {
            if (dp.pieces[k].amount > (dp.pieces[k].kind == 'S' ? 1.0 : 1e-6)) last = k;
        }
        for (std::size_t k = 0; k <= last; ++k) {
            const Piece& pc = dp.pieces[k];
            V2 q = p;
            double hq = hm;
            advance(q, hq, pc, r);
            if (pc.kind == 'S') {
                if (pc.amount > 1.0) {
                    const geo::LatLon ql = k == last ? fix : ltp.reverse(q[0], q[1]);
                    if (!geodesic(ql, i, k == last ? "leg" : "intercept")) return false;
                    push_node(carrier(leg, ql, "", false), i, false);
                }
            } else if (pc.amount > 1e-6) {
                const V2 tc = turn_center(p, hm, pc.kind, r);
                const double sigma = pc.kind == 'R' ? 1.0 : -1.0;
                TurnArc a;
                a.center = ltp.reverse(tc[0], tc[1]);
                a.radius = r;
                a.theta0 = geo::inverse(a.center, here()).azi1_deg;
                a.sweep = sigma * pc.amount / units::deg;
                const geo::DirectResult e = geo::direct(a.center, a.theta0 + a.sweep, r);
                a.end = e.point;
                a.end_az = e.azi2_deg + 90.0 * sigma;
                own_turn(a, i);
            }
            p = q;
            hm = hq;
        }
        Node& end = nodes.back();
        end.crossing = true;
        end.carrier.fix = fix;
        end.carrier.fix_ident = leg.fix_ident;
        end.carrier.fly_over = leg.fly_over;
        return true;
    }

    // Intercept the course line (fix, c) before the fix and fly it to the fix.
    // before_fix false: intercept the line anywhere ahead and end there (an
    // inner node), without flying on to the fix.
    bool intercept_course(int i, geo::LatLon fix, double c, const std::string& fix_ident, bool before_fix = true) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        const CourseLine line = CourseLine::through(fix, c, opt_.max_intercept_range);
        double a0 = 0, x0 = 0;
        line.locate(here(), a0, x0);
        if (before_fix && a0 > -50.0) return false;  // abeam or past the fix
        const double side = x0 > 0 ? 1.0 : -1.0;
        const double h_int = geo::wrap360(c - side * opt_.intercept_angle_deg);
        const double r_fix = radius_for(leg);
        // Optional own turn to the intercept heading, computed before anything is pushed.
        std::optional<TurnArc> t;
        geo::LatLon s = here();
        const auto h = heading();
        if (h && turns_itself(leg, *h, h_int)) {
            t = turn_arc(here(), *h, h_int, sigma_for(leg, geo::wrap180(h_int - *h)), radius_for(nodes.back().carrier));
            s = t->end;
            double a1 = 0, x1 = 0;
            line.locate(s, a1, x1);
            if ((x1 > 0) != (x0 > 0) || std::abs(x1) < 1.0) return false;  // the turn crosses the course
        }
        const geo::GeodesicPath r = geo::GeodesicPath::between(s, along(s, h_int, opt_.max_intercept_range));
        const auto root = ray_line(r, s, h_int, fix, c);
        if (!root) return false;
        const geo::LatLon ip = r.position(*root);
        double ai = 0, xi = 0;
        line.locate(ip, ai, xi);
        const double room = r_fix * std::tan(0.5 * opt_.intercept_angle_deg * units::deg) + 0.05 * units::nm;
        if (before_fix && ai > -room) return false;
        if (t) own_turn(*t, i);
        if (!geodesic(ip, i, "intercept")) return false;
        push_node(carrier(leg, ip, "(INTC)", false), i, false);
        if (!before_fix) return true;
        if (!geodesic(fix, i, "leg")) return false;
        push_node(carrier(leg, fix, fix_ident, leg.fly_over), i, true);
        return true;
    }

    // CA/VA/FA (to an altitude) and FM/VM (manual termination).
    bool add_conditional(int i) {
        PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (starts_at_fix(leg.type) && !to_start_fix(i)) return false;
        const auto c = course_of(i);
        if (!c) return false;
        const double s0 = length_so_far();
        depart(i, *c);
        double length = 0;
        if (has_altitude_termination(leg.type)) {
            const AltitudeWindow* w = termination_window(leg);
            if (!w) {
                diags_.error("plan.termination_altitude",
                             describe(leg, i) + " ends at an altitude but has no lower altitude bound", leg.id);
                return false;
            }
            if (leg.path.resolved_length) {
                length = *leg.path.resolved_length;
            } else {
                const double turned = length_so_far() - s0;
                length = (w->lower - alt_est_) / opt_.climb_gradient_estimate - turned;
            }
            length = std::max(length, opt_.min_conditional_length);
            leg.path.resolved_length = length;  // the compiled plan records the placement used
        } else {
            if (leg.path.manual_length) {
                length = *leg.path.manual_length;
            } else if (leg.path.manual_time) {
                length = *leg.path.manual_time * leg.design_ground_speed.value_or(opt_.design_ground_speed);
            } else {
                length = opt_.manual_termination_distance;
            }
            length = std::max(length, opt_.min_conditional_length);
            diags_.warning("plan.manual_termination",
                           describe(leg, i) + " ends by manual termination (vectors); the route leaves it after " +
                               fmt1(length / units::nm) + " NM",
                           leg.id);
        }
        return finish(i, along(here(), *c, length), true);
    }

    bool add_fc(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!leg.path.leg_distance) {
            diags_.error("plan.fc_distance", describe(leg, i) + " has no distance", leg.id);
            return false;
        }
        if (!to_start_fix(i)) return false;
        const auto c = course_of(i);
        if (!c) return false;
        // After the turn onto the course (which displaces the aircraft from the
        // fix), the rest of the distance is flown on the course itself: the end
        // is the remaining along-track distance ahead, never a point back on the
        // published line (that would kink the leg off its course).
        depart(i, *c);
        const double d = *leg.path.leg_distance;
        const CourseLine line = CourseLine::through(leg.fix, *c, opt_.max_intercept_range);
        double a = 0, x = 0;
        line.locate(here(), a, x);
        if (a > d - opt_.min_conditional_length) {
            diags_.warning("plan.termination_met", describe(leg, i) + ": already " + fmt1(a / units::nm) +
                                                       " NM along the course from " + leg.fix_ident +
                                                       "; the leg ends at once", leg.id);
            return finish(i, along(here(), *c, opt_.min_conditional_length), true);
        }
        if (std::abs(x) <= 1.0) return finish(i, along(leg.fix, *c, d), true);
        return finish(i, along(here(), *c, d - a), true);
    }

    bool add_dme(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!leg.path.navaid || !leg.path.dme_distance) {
            diags_.error("plan.dme", describe(leg, i) + " needs a DME station and distance", leg.id);
            return false;
        }
        if (leg.type == LegType::FD && !to_start_fix(i)) return false;
        const auto c = course_of(i);
        if (!c) return false;
        depart(i, *c);
        const geo::GeodesicPath r = ray(*c);
        const geo::LatLon nav = *leg.path.navaid;
        const double d = *leg.path.dme_distance;
        const auto root = ray_circle(r, here(), *c, nav, d);
        if (!root) {
            // Already beyond the distance on an outbound course (or inside it
            // inbound): the termination is met at once.
            const double d0 = geo::inverse(nav, here()).distance;
            const double d1 = geo::inverse(nav, r.position(0.1 * units::nm)).distance;
            if ((d1 > d0 && d0 >= d) || (d1 < d0 && d0 <= d)) {
                diags_.warning("plan.termination_met", describe(leg, i) + ": already " + fmt1(d0 / units::nm) +
                                                           " NM from " + leg.path.navaid_ident +
                                                           "; the leg ends at once", leg.id);
                return finish(i, along(here(), *c, opt_.min_conditional_length), true);
            }
            return unreachable(i, fmt1(d / units::nm) + " NM from " + leg.path.navaid_ident);
        }
        return finish(i, r.position(*root), true);
    }

    bool add_radial(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!leg.path.navaid || !leg.path.radial_deg) {
            diags_.error("plan.radial", describe(leg, i) + " needs a station and a radial", leg.id);
            return false;
        }
        const auto c = course_of(i);
        if (!c) return false;
        depart(i, *c);
        const geo::GeodesicPath r = ray(*c);
        const geo::LatLon nav = *leg.path.navaid;
        const double radial = *leg.path.radial_deg;
        const auto root = ray_radial(r, here(), *c, nav, radial);
        if (!root) return unreachable(i, "radial " + fmt1(radial) + " (true) of " + leg.path.navaid_ident);
        return finish(i, r.position(*root), true);
    }

    // What a CI/VI/PI intercepts: the next leg's course line or DME/RF circle.
    struct Target {
        bool circle = false;
        geo::LatLon point;  // a point on the course line, or the circle centre
        double course = 0;  // line azimuth at `point`
        double radius = 0;
        bool before_point = false;  // the line ends at `point` (a CF's fix): intercept before it
    };
    std::optional<Target> intercept_target(int i) const {
        auto line_of = [&](std::size_t j) -> std::optional<Target> {
            const PlanLeg& n = legs_[j];
            switch (n.type) {
                case LegType::CF: case LegType::FA: case LegType::FC: case LegType::FD: case LegType::FM:
                    if (!n.path.course_deg) return std::nullopt;
                    return Target{false, n.fix, *n.path.course_deg, 0, n.type == LegType::CF};
                case LegType::AF:
                    if (!n.path.navaid) return std::nullopt;
                    return Target{true, *n.path.navaid, 0, geo::inverse(*n.path.navaid, n.fix).distance};
                case LegType::RF:
                    if (!n.arc_center) return std::nullopt;
                    return Target{true, *n.arc_center, 0, geo::inverse(*n.arc_center, n.fix).distance};
                default: return std::nullopt;
            }
        };
        const std::size_t j = static_cast<std::size_t>(i) + 1;
        if (j >= legs_.size()) return std::nullopt;
        if (legs_[j].type == LegType::IF && j + 1 < legs_.size()) {
            const PlanLeg& n = legs_[j + 1];
            if (n.type == LegType::TF) {
                return Target{false, legs_[j].fix, geo::inverse(legs_[j].fix, n.fix).azi1_deg, 0, true};
            }
            if (auto t = line_of(j + 1)) return t;
            return std::nullopt;
        }
        return line_of(j);
    }

    // Fly course c from the current node to the target (a crossing for leg i).
    bool to_target(int i, double c, const Target& tg, bool retried = false) {
        const geo::GeodesicPath r = ray(c);
        const std::optional<double> root =
            tg.circle ? ray_circle(r, here(), c, tg.point, tg.radius) : ray_line(r, here(), c, tg.point, tg.course);
        if (root && tg.before_point) {
            // The intercept must come before the fix the intercepted course ends
            // at; otherwise end here and let the next leg join its course (an
            // intercept or turn-straight-turn path) instead of flying back to it.
            const CourseLine line = CourseLine::through(tg.point, tg.course, opt_.max_intercept_range);
            double a = 0, x = 0;
            line.locate(r.position(*root), a, x);
            const double turn = std::abs(geo::wrap180(tg.course - c));
            const double room = radius_for(legs_[static_cast<std::size_t>(i)]) * std::tan(0.5 * std::min(turn, 120.0) *
                                                                                           units::deg) +
                                0.05 * units::nm;
            // The early end keeps room for the transition onto this leg at its
            // start (a fly-by, a fly-over rejoin, or the fillet off a DME arc);
            // if even that reaches the intercept, the leg is flown to it as
            // published.
            double keep = opt_.min_conditional_length;
            if (const auto h = heading(); h && std::abs(geo::wrap180(c - *h)) > 1.0) {
                const double start_turn = std::abs(geo::wrap180(c - *h));
                const double r_start = radius_for(nodes.back().carrier);
                const bool after_dme_arc = !base.empty() && base.back().dme_arc;
                const bool start_overfly = !after_dme_arc && (nodes.back().carrier.fly_over || base.empty() ||
                                                              base.back().arc || start_turn > opt_.max_flyby_turn_deg);
                const double trim = start_overfly
                                        ? flyover_rejoin(*h, c, r_start, opt_.flyover_intercept)
                                        : 1.3 * r_start * std::tan(0.5 * std::min(start_turn, 120.0) * units::deg);
                keep = std::max(keep, 1.1 * trim + 0.1 * units::nm);
            }
            if (a > -room && keep < *root - 0.1 * units::nm) {
                const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
                diags_.warning("plan.intercept_past_fix",
                               describe(leg, i) + ": the course meets the next leg's course " +
                                   fmt1((a + room) / units::nm) + " NM too late (at or past its fix); the leg ends "
                                   "here and the next leg joins its course",
                               leg.id);
                return finish(i, along(here(), c, keep), true);
            }
        }
        if (!root && !tg.circle && !retried) {
            // Already past the course (or diverging): turn to an intercept
            // heading toward it instead, as an FMS does for a missed intercept.
            const CourseLine line = CourseLine::through(tg.point, tg.course, opt_.max_intercept_range);
            double a = 0, x = 0;
            line.locate(here(), a, x);
            const double h_int = geo::wrap360(tg.course - (x > 0 ? 1.0 : -1.0) * opt_.intercept_angle_deg);
            const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
            diags_.warning("plan.intercept_heading", describe(leg, i) + ": the published course never intercepts the "
                                                         "next leg; it is intercepted on heading " +
                                                         fmt1(h_int) + " (true)",
                           leg.id);
            depart(i, h_int);
            return to_target(i, h_int, tg, true);
        }
        if (!root) {
            const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
            diags_.error("plan.intercept", describe(leg, i) + ": the course never intercepts the next leg", leg.id);
            return false;
        }
        // The turn onto the intercepted course is anticipated (fly-by) unless it
        // exceeds the fly-by limit.
        const bool steep = !tg.circle && std::abs(geo::wrap180(tg.course - c)) > opt_.max_flyby_turn_deg;
        return finish(i, r.position(*root), steep);
    }

    bool add_intercept(int i) {
        PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        const auto c = course_of(i);
        if (!c) return false;
        const auto tg = intercept_target(i);
        if (!tg) {
            // Nothing to intercept: a manual termination on the course.
            diags_.warning("plan.manual_termination",
                           describe(leg, i) + " has no following leg to intercept; the route leaves it after " +
                               fmt1(leg.path.manual_length.value_or(opt_.manual_termination_distance) / units::nm) +
                               " NM",
                           leg.id);
            depart(i, *c);
            return finish(i, along(here(), *c, leg.path.manual_length.value_or(opt_.manual_termination_distance)),
                          true);
        }
        depart(i, *c);
        return to_target(i, *c, *tg);
    }

    // AF: DME arc around the navaid at the end fix's distance, from the current
    // node (on the arc) to the fix. Non-tangent joins get fly-by fillets.
    bool add_af(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!leg.path.navaid) {
            diags_.error("plan.af_navaid", describe(leg, i) + " has no DME station", leg.id);
            return false;
        }
        if (leg.turn == TurnDirection::None) {
            diags_.error("plan.rf_direction", describe(leg, i) + " has no turn direction", leg.id);
            return false;
        }
        const geo::LatLon nav = *leg.path.navaid;
        const double sigma = leg.turn == TurnDirection::Right ? 1.0 : -1.0;
        const geo::InverseResult r1 = geo::inverse(nav, leg.fix);
        const double radius = r1.distance;
        if (leg.path.dme_distance && std::abs(*leg.path.dme_distance - radius) > opt_.af_radius_tolerance) {
            diags_.error("plan.af_radius", describe(leg, i) + ": published arc radius " +
                                               fmt1(*leg.path.dme_distance / units::nm) + " NM but the fix is " +
                                               fmt1(radius / units::nm) + " NM from " + leg.path.navaid_ident,
                         leg.id);
            return false;
        }
        geo::InverseResult r0 = geo::inverse(nav, here());
        if (std::abs(r0.distance - radius) > opt_.af_radius_tolerance) {
            diags_.error("plan.af_radius", describe(leg, i) + ": the arc starts " + fmt1(r0.distance / units::nm) +
                                               " NM from " + leg.path.navaid_ident + ", not on the " +
                                               fmt1(radius / units::nm) + " NM arc",
                         leg.id);
            return false;
        }
        if (std::abs(r0.distance - radius) > 1.0) {
            // Snap the arc's start fix onto the arc (published coordinates round
            // the fix off the circle); the leg into it ends there instead.
            const geo::LatLon on = geo::direct(nav, r0.azi1_deg, radius).point;
            const double off = std::abs(r0.distance - radius);
            if (off > opt_.joint_tolerance && !base.empty() && (base.back().arc || base.back().length < 2.0 * off)) {
                // The arc start cannot move (it ends a turn): fly the arc at the
                // start's distance and move its end onto that circle instead.
                diags_.warning("plan.af_end", describe(leg, i) + ": the arc is flown " + fmt1(off) +
                                                  " m off the published radius, through its start", leg.id);
                TurnArc a;
                a.center = nav;
                a.radius = r0.distance;
                a.theta0 = r0.azi1_deg;
                a.sweep = sweep_between(r0.azi1_deg, r1.azi1_deg, sigma);
                if (std::abs(a.sweep) < 1.0) {
                    diags_.error("plan.rf_degenerate", describe(leg, i) + " sweeps less than 1 deg", leg.id);
                    return false;
                }
                const geo::DirectResult e = geo::direct(nav, a.theta0 + a.sweep, a.radius);
                a.end = e.point;
                a.end_az = e.azi2_deg + 90.0 * sigma;
                arc(a, i, "arc", true);
                push_node(carrier(leg, a.end, leg.fix_ident, leg.fly_over), i, true);
                return true;
            }
            if (off > opt_.joint_tolerance) {
                diags_.warning("plan.af_start", describe(leg, i) + ": its start is moved " + fmt1(off) +
                                                    " m onto the arc", leg.id);
            }
            nodes.back().carrier.fix = on;
            if (!base.empty() && !base.back().arc) {
                BaseLeg& b = base.back();
                b.path = geo::GeodesicPath::between(b.path.start(), on);
                b.length = b.path.length();
                b.entry_az = b.path.start_azimuth_deg();
                b.exit_az = b.path.end_azimuth_deg();
            }
            r0 = geo::inverse(nav, on);
        }
        TurnArc a;
        a.center = nav;
        a.radius = radius;
        a.theta0 = r0.azi1_deg;
        a.sweep = sweep_between(r0.azi1_deg, r1.azi1_deg, sigma);
        if (std::abs(a.sweep) < 1.0) {
            diags_.error("plan.rf_degenerate", describe(leg, i) + " sweeps less than 1 deg", leg.id);
            return false;
        }
        const geo::DirectResult e = geo::direct(nav, a.theta0 + a.sweep, radius);
        a.end = e.point;
        a.end_az = e.azi2_deg + 90.0 * sigma;
        arc(a, i, "arc", true);
        push_node(carrier(leg, leg.fix, leg.fix_ident, leg.fly_over), i, true);
        return true;
    }

    // PI: from the fix, outbound on the reciprocal of the inbound course, a
    // 45-degree turn onto the procedure-turn course, a 180-degree turn the other
    // way, and the intercept of the inbound course (the next leg). The outbound
    // distance shrinks to stay within the published limit.
    bool add_pi(int i) {
        const PlanLeg& leg = legs_[static_cast<std::size_t>(i)];
        if (!leg.path.course_deg || !leg.path.pt_course_deg) {
            diags_.error("plan.pi", describe(leg, i) + " needs the outbound and procedure-turn courses", leg.id);
            return false;
        }
        if (!to_start_fix(i)) return false;
        const geo::LatLon fix = leg.fix;
        const double c_out = *leg.path.course_deg;
        const double c_pt = *leg.path.pt_course_deg;
        const double c_back = geo::wrap360(c_pt + 180.0);
        // The 180-degree turn goes the published way; the 45-degree turn is the other.
        const double sigma45 = sgn(geo::wrap180(c_pt - c_out));
        const double sigma180 = leg.turn == TurnDirection::Right ? 1.0 : leg.turn == TurnDirection::Left ? -1.0 : -sigma45;
        const double r = radius_for(leg);
        const double d_pt = opt_.pi_leg_time * leg.design_ground_speed.value_or(opt_.design_ground_speed);
        const double limit = leg.path.pt_limit.value_or(10.0 * units::nm);
        Target tg{false, fix, geo::wrap360(c_out + 180.0), 0, true};
        if (const auto t = intercept_target(i); t && !t->circle) tg = *t;
        const CourseLine outbound = CourseLine::through(fix, c_out, opt_.max_intercept_range);
        // Outbound distance: published (from the fix), reduced to keep the far
        // end of the 180-degree turn within the limit.
        double d_out = leg.path.leg_distance.value_or(5.0 * units::nm);
        const auto h = heading();
        const geo::LatLon start = here();
        auto build = [&](double d1, bool push) -> std::optional<double> {
            // Returns the largest distance from the fix (m).
            geo::LatLon p = start;
            double hh = h.value_or(c_out);
            double far = 0;
            auto turn_to = [&](double course, double sigma) {
                if (std::abs(geo::wrap180(course - hh)) < opt_.min_turn_deg) return;
                const TurnArc a = turn_arc(p, hh, course, sigma, r);
                for (int k = 1; k <= 8; ++k) {
                    far = std::max(far, geo::inverse(fix, geo::direct(a.center, a.theta0 + a.sweep * k / 8.0, a.radius).point).distance);
                }
                if (push) own_turn(a, i);
                p = a.end;
                hh = a.end_az;
            };
            auto straight = [&](double len) -> bool {
                const geo::LatLon q = along(p, hh, len);
                far = std::max(far, geo::inverse(fix, q).distance);
                if (push) {
                    if (!geodesic(q, i, "pt")) return false;
                    push_node(carrier(leg, q, "", true), i, false);
                }
                p = q;
                return true;
            };
            // Overfly the fix and turn outbound: the shorter way, except on a
            // course reversal (arriving on the inbound course), which turns toward
            // the manoeuvring side (the 45-degree leg's side) so the turn's
            // displacement lands there: a turn sigma displaces by -sigma relative
            // to the new course, hence -sigma45.
            const double delta = geo::wrap180(c_out - hh);
            turn_to(c_out, std::abs(delta) > 150.0 ? -sigma45 : sgn(delta));
            // Displaced to the unprotected side (an arrival from the manoeuvring
            // side turning the shorter way): rejoin the outbound course with a
            // 45-degree intercept first, stopping short of the line by the
            // second turn's own displacement r (1 - cos 45).
            double a_out = 0, x_out = 0;
            outbound.locate(p, a_out, x_out);
            if (std::abs(x_out) > 30.0 && sgn(x_out) != sigma45) {
                const double side = sgn(x_out);
                const double h_int = geo::wrap360(c_out - side * 45.0);
                turn_to(h_int, -side);
                outbound.locate(p, a_out, x_out);
                const double run = (std::abs(x_out) - r * (1.0 - std::cos(45.0 * units::deg))) /
                                   std::sin(45.0 * units::deg);
                if (run > 1.0 && !straight(run)) return std::nullopt;
                turn_to(c_out, side);
                outbound.locate(p, a_out, x_out);
            }
            // Outbound progress is the along-track distance from the fix, not the
            // turn's lateral displacement.
            if (!straight(std::max(0.2 * units::nm, d1 - std::max(0.0, a_out)))) return std::nullopt;
            turn_to(c_pt, sigma45);
            if (!straight(d_pt)) return std::nullopt;
            turn_to(c_back, sigma180);
            return far;
        };
        for (int it = 0; it < 4; ++it) {
            const auto far = build(d_out, false);
            if (!far) return false;
            if (*far <= limit || d_out <= 0.5 * units::nm) break;
            d_out = std::max(0.5 * units::nm, d_out - (*far - limit) - 0.05 * units::nm);
        }
        const auto far = build(d_out, true);
        if (!far) return false;
        if (*far > limit + 0.05 * units::nm) {
            diags_.warning("plan.pi_limit", describe(leg, i) + ": the procedure turn reaches " +
                                                fmt1(*far / units::nm) + " NM from the fix, beyond the " +
                                                fmt1(limit / units::nm) + " NM limit",
                           leg.id);
        }
        return to_target(i, c_back, tg);
    }
};

// Fly-by fillet at the join of a straight base leg and a DME arc (AF): a turn
// of the fix's transition radius tangent to both, trimming the line and the arc.
bool arc_fillet(BaseLeg& in, BaseLeg& out, bool into_arc, const PlanLeg& fix_leg, double r, double corridor,
                Transition& t, Diagnostics& diags) {
    const geo::LocalTangentPlane ltp(fix_leg.fix);
    BaseLeg& line = into_arc ? in : out;
    BaseLeg& arc = into_arc ? out : in;
    const double sigma_a = sgn(arc.sweep);
    // Leaving the arc is solved in reversed time: the line then arrives at the join.
    const double line_az = into_arc ? line.exit_az : geo::wrap360(line.entry_az + 180.0);
    const V2 u = dir(line_az * units::deg);
    const auto cf = ltp.forward(arc.center);
    const double room = line.length - line.trim_start - line.trim_end - 10.0;
    // The design radius first; a join too short for it is flown tighter (down to
    // a quarter of it), as an aircraft banks harder onto a lead radial.
    std::optional<Fillet> f;
    const double r_design = r;
    for (int k = 0; k < 8; ++k, r *= 0.82) {
        f = line_circle_fillet(u, V2{cf[0], cf[1]}, arc.radius, into_arc ? sigma_a : -sigma_a,
                               std::abs(arc.sweep) * units::deg, r);
        if (f && f->t <= room) break;
        f.reset();
    }
    if (!f) {
        std::ostringstream os;
        os << "no fly-by turn of radius " << 0.25 * r_design / units::nm << " to " << r_design / units::nm
           << " NM fits the DME arc join at " << fix_leg.fix_ident;
        diags.error("plan.af_join", os.str(), fix_leg.id);
        return false;
    }
    if (r < r_design - 1.0) {
        std::ostringstream os;
        os << "DME arc join at " << fix_leg.fix_ident << " flown with a " << r / units::nm << " NM turn (design "
           << r_design / units::nm << " NM does not fit)";
        diags.warning("plan.af_join_radius", os.str(), fix_leg.id);
    }
    const geo::LatLon q = ltp.reverse(f->q[0], f->q[1]);
    const geo::LatLon t1 = ltp.reverse(f->t1[0], f->t1[1]);  // on the line
    const geo::LatLon t2 = ltp.reverse(f->t2[0], f->t2[1]);  // on the arc
    const double consumed = f->consumed / units::deg;
    if (into_arc) {
        line.trim_end = f->t;
        arc.theta0 += sigma_a * consumed;
        arc.sweep -= sigma_a * consumed;
        t.segments.push_back(make_arc(q, r, geo::inverse(q, t1).azi1_deg, f->sigma_f * f->turn / units::deg,
                                      out.leg_index, "fly-by", corridor));
    } else {
        line.trim_start = f->t;
        arc.sweep -= sigma_a * consumed;
        t.segments.push_back(make_arc(q, r, geo::inverse(q, t2).azi1_deg, -f->sigma_f * f->turn / units::deg,
                                      out.leg_index, "fly-by", corridor));
    }
    arc.length = arc.radius * std::abs(arc.sweep) * units::deg;
    t.kind = TxKind::FlyBy;
    t.crossing_offset = 0.5 * r * f->turn;
    return true;
}

}  // namespace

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

    // Resolve every leg, in order, from where the previous one ended: nodes
    // (fixes and resolved terminations) and the base legs between them. Merge
    // coincident IF joins, attach holds to their fix.
    Resolver res(legs, opt, diags);
    res.start();
    std::map<std::size_t, int> holds;  // node index of the hold fix -> hold leg index
    for (int i = 1; i < static_cast<int>(legs.size()); ++i) {
        const PlanLeg& leg = legs[static_cast<std::size_t>(i)];
        if (std::abs(leg.fix.lat_deg) > 89.0 ||
            (leg.path.navaid && std::abs(leg.path.navaid->lat_deg) > 89.0)) {
            diags.error("plan.polar", "polar operation (|lat| > 89 deg) is unsupported by the lat/lon state frame",
                        leg.id);
            return std::nullopt;
        }
        if (leg.type == LegType::IF) {
            Node& last = res.nodes.back();
            if (geo::inverse(last.carrier.fix, leg.fix).distance < 20.0) {  // join point of two procedures
                PlanLeg& into = legs[static_cast<std::size_t>(last.leg)];
                if (!merge_restrictions(into, leg, diags)) return std::nullopt;
                last.carrier.corridor_half_width = into.corridor_half_width;
                last.carrier.design_ground_speed = into.design_ground_speed;
                if (!res.base.empty() && res.base.back().leg_index == last.leg) {
                    res.base.back().corridor = into.corridor_half_width;
                }
                continue;
            }
            if (res.join_if(i)) continue;
            if (diags.has_errors()) return std::nullopt;
            diags.error("plan.discontinuity",
                        "unresolved discontinuity: " + describe(leg, i) + " does not start at " +
                            last.carrier.fix_ident,
                        leg.id);
            return std::nullopt;
        }
        if ((leg.type == LegType::HM || leg.type == LegType::HA || leg.type == LegType::HF) && leg.hold) {
            const PlanLeg& prev = res.nodes.back().carrier;
            const double off = geo::inverse(prev.fix, leg.fix).distance;
            if (off > 50.0 && off <= 0.1 * units::nm) {
                // The route arrives within the merge distance of the hold fix (a
                // short CF/DF merged into the previous fix): hold where it arrives.
                diags.warning("plan.hold_fix_moved", describe(leg, i) + " is held " + fmt1(off) +
                                                         " m from its published fix, where the route arrives",
                              leg.id);
                legs[static_cast<std::size_t>(i)].fix = prev.fix;
            } else if (off > 50.0) {
                diags.error("plan.hold_fix",
                            describe(leg, i) + " holds at " + leg.fix_ident + " but the route arrives at " +
                                prev.fix_ident,
                            leg.id);
                return std::nullopt;
            }
            if (holds.count(res.nodes.size() - 1)) {
                diags.error("plan.hold_twice", "two holds at the same fix", leg.id);
                return std::nullopt;
            }
            if (!(leg.hold->laps >= 1) || leg.hold->max_laps < 1 ||
                (leg.hold->leg_distance && *leg.hold->leg_distance < 500.0) ||
                (leg.hold->leg_time && *leg.hold->leg_time < 10.0)) {
                diags.error("plan.hold_spec", describe(leg, i) + " has an invalid hold specification", leg.id);
                return std::nullopt;
            }
            holds[res.nodes.size() - 1] = i;
            continue;
        }
        // A fix leg to the point the route is already at (a SID's direct-to the
        // departure-end fix): nothing to fly; its restrictions apply there.
        const double merge_below = leg.type == LegType::TF ? 50.0 : 0.1 * units::nm;
        if ((leg.type == LegType::TF || leg.type == LegType::DF || leg.type == LegType::CF) &&
            res.nodes.back().crossing && geo::inverse(res.nodes.back().carrier.fix, leg.fix).distance < merge_below) {
            Node& last = res.nodes.back();
            PlanLeg& into = legs[static_cast<std::size_t>(last.leg)];
            PlanLeg trial = into;
            Diagnostics quiet;
            const bool tf_zero = leg.type == LegType::TF;  // a zero-length TF merges as it always did (IF join rules)
            if (merge_restrictions(trial, leg, quiet) || tf_zero) {
                if (!merge_restrictions(into, leg, diags)) return std::nullopt;
                last.carrier.corridor_half_width = into.corridor_half_width;
                last.carrier.design_ground_speed = into.design_ground_speed;
                last.carrier.fly_over = last.carrier.fly_over || leg.fly_over;
                diags.info("plan.zero_length", describe(leg, i) + " ends where the route already is; merged into " +
                                                   describe(into, last.leg),
                           leg.id);
                continue;
            }
        }
        if (!res.add(i)) return std::nullopt;
    }
    if (holds.count(0) && !legs[0].path.course_deg) {
        // A plan that starts at the hold fix (a hold-in-lieu at an IAF) arrives on
        // the hold's inbound course.
        legs[0].path.course_deg = legs[static_cast<std::size_t>(holds[0])].hold->inbound_course_deg;
        diags.info("plan.hold_first", "the plan starts at the hold fix " + legs[0].fix_ident +
                                          "; it is entered on its inbound course", legs[0].id);
    }
    std::vector<Node>& nodes = res.nodes;
    std::vector<BaseLeg>& base = res.base;

    const double default_radius =
        opt.design_ground_speed * opt.design_ground_speed / (phys::g0 * std::tan(opt.design_bank));
    auto radius_for = [&](const PlanLeg& fix_leg) { return res.radius_for(fix_leg); };

    // Transitions at each intermediate fix (recomputed with tighter turns when a
    // leg is too short for them; see the fit check).
    const std::vector<BaseLeg> base0 = base;
    std::vector<double> radius_scale(base.size() + 1, 1.0);
    std::vector<Transition> tx;
    for (;;) {
        base = base0;
        tx.assign(base.size(), Transition{});
        Diagnostics pass_diags;
        for (std::size_t k = 0; k + 1 < base.size(); ++k) {
            BaseLeg& in = base[k];
            BaseLeg& out = base[k + 1];
            const PlanLeg& fix_leg = nodes[k + 1].carrier;  // the fix, or a resolved point, between the two
            // After a hold the aircraft leaves the fix on the hold's inbound course, overflying it.
            const auto hold_it = holds.find(k + 1);
            const bool hold_here = hold_it != holds.end();
            const double in_az =
                hold_here ? legs[static_cast<std::size_t>(hold_it->second)].hold->inbound_course_deg : in.exit_az;
            const double delta = geo::wrap180(out.entry_az - in_az);
            const double corridor = std::max(in.corridor, out.corridor);
            if (in.arc || out.arc) {
                if (std::abs(delta) > opt.rf_tangent_tolerance_deg) {
                    // A DME arc (AF) joined or left at an angle: a fly-by fillet.
                    const bool into_arc = out.dme_arc && !in.arc && !hold_here;
                    const bool out_of_arc = in.dme_arc && !out.arc && !hold_here;
                    if (into_arc || out_of_arc) {
                        if (!arc_fillet(in, out, into_arc, fix_leg, radius_for(fix_leg) * radius_scale[k + 1], corridor,
                                        tx[k], pass_diags)) {
                            diags.append(pass_diags);
                            return std::nullopt;
                        }
                        continue;
                    }
                    // The end of a constructed turn (not an RF or DME arc) at a fix
                    // followed by a corner: flown over, as from any fly-over fix.
                    const bool constructed = in.arc && !in.dme_arc && in.role && std::string(in.role) != "rf";
                    if (!(constructed && !out.arc)) {
                        std::ostringstream os;
                        if (out.dme_arc || in.dme_arc) {
                            os << "DME arc join at " << fix_leg.fix_ident << " (course change " << delta
                               << " deg) follows " << (hold_here ? "a hold" : in.arc ? "a turn or arc" : "a leg")
                               << " and precedes " << (out.arc ? "a turn or arc" : "a leg")
                               << "; only a straight leg can be filleted onto or off an arc";
                            diags.error("plan.af_join", os.str(), fix_leg.id);
                        } else if (out.arc && out.role && std::string(out.role) != "rf" && in.role &&
                                   std::string(in.role) != "rf") {
                            os << "consecutive constructed turns at " << fix_leg.fix_ident << " are not tangent (course "
                               << "change " << delta << " deg)";
                            diags.error("plan.turn_tangent", os.str(), fix_leg.id);
                        } else {
                            os << "RF join at " << fix_leg.fix_ident << " is not tangent (course change " << delta
                               << " deg)";
                            diags.error("plan.rf_tangent", os.str(), fix_leg.id);
                        }
                        return std::nullopt;
                    }
                } else {
                    continue;
                }
            }
            if (std::abs(delta) < opt.min_turn_deg) continue;
            double sigma = sgn(delta);
            double turn = std::abs(delta);
            // A published turn direction onto the next leg (at its start) against the
            // shorter way: the long way round, as a fly-over.
            bool published_long = false;
            if (in.leg_index != out.leg_index && !hold_here) {
                const TurnDirection td = legs[static_cast<std::size_t>(out.leg_index)].turn;
                if (td != TurnDirection::None && turn > 10.0 && (td == TurnDirection::Right) != (delta > 0)) {
                    sigma = td == TurnDirection::Right ? 1.0 : -1.0;
                    turn = 360.0 - turn;
                    published_long = true;
                    std::ostringstream os;
                    os << "turn at " << fix_leg.fix_ident << " flown " << (sigma > 0 ? "right" : "left")
                       << " as published (" << turn << " deg, the long way)";
                    pass_diags.info("plan.published_turn", os.str(), fix_leg.id);
                }
            }
            Transition& t = tx[k];
            const double radius = radius_for(fix_leg) * radius_scale[k + 1];
            if (!fix_leg.fly_over && !hold_here && !in.arc && !published_long && turn > opt.max_flyby_turn_deg) {
                // Beyond the fly-by limit an FMS overflies the fix instead.
                std::ostringstream os;
                os << "fly-by turn of " << turn << " deg at " << fix_leg.fix_ident << " exceeds "
                   << opt.max_flyby_turn_deg << " deg; flown as a fly-over";
                pass_diags.warning("plan.flyby_turn", os.str(), fix_leg.id);
            }
            if (!fix_leg.fly_over && !hold_here && !in.arc && !published_long && turn <= opt.max_flyby_turn_deg) {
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

        // Check that transitions fit inside each TF leg. A leg too short for them
        // has its transitions flown tighter (down to 35 % of the design radius), as
        // an FMS reduces turn anticipation, rather than being rejected.
        bool refit = false;
        for (std::size_t k = 0; k < base.size(); ++k) {
            const BaseLeg& b = base[k];
            if (!b.arc && b.trim_start + b.trim_end > b.length - 10.0) {
                const PlanLeg& leg = legs[static_cast<std::size_t>(b.leg_index)];
                const bool reducible_start = b.trim_start > 0.0 && radius_scale[k] > 0.36;
                const bool reducible_end = b.trim_end > 0.0 && radius_scale[k + 1] > 0.36;
                if (reducible_start || reducible_end) {
                    if (b.trim_start > 0.0) radius_scale[k] = std::max(0.35, 0.8 * radius_scale[k]);
                    if (b.trim_end > 0.0) radius_scale[k + 1] = std::max(0.35, 0.8 * radius_scale[k + 1]);
                    refit = true;
                    continue;
                }
                std::ostringstream os;
                os << describe(leg, b.leg_index) << " is " << b.length << " m long but its transitions need "
                   << b.trim_start + b.trim_end << " m";
                diags.error("plan.transition_fit", os.str(), leg.id);
                return std::nullopt;
            }
        }
        if (refit) continue;
        for (std::size_t k = 0; k < radius_scale.size(); ++k) {
            if (radius_scale[k] < 1.0) {
                std::ostringstream os;
                os << "turn at " << nodes[k].carrier.fix_ident << " flown at " << std::lround(100.0 * radius_scale[k])
                   << " % of its design radius: the adjacent legs are too short";
                pass_diags.warning("plan.transition_radius", os.str(), nodes[k].carrier.id);
            }
        }
        diags.append(pass_diags);
        break;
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
    route.crossings_.back().position = nodes[0].carrier.fix;
    if (const auto h0 = holds.find(0); h0 != holds.end()) {
        const PlanLeg& hold_leg = legs[static_cast<std::size_t>(h0->second)];
        const auto hb = build_hold(hold_leg, h0->second, legs[0].path.course_deg.value_or(0.0), opt,
                                   legs[0].corridor_half_width, diags);
        if (!hb) return std::nullopt;
        for (RouteSegment seg : hb->segments) push(std::move(seg));
        for (std::size_t lap = 0; lap < hb->passage_offsets.size(); ++lap) {
            RouteCrossing hc{h0->second, hold_leg.fix_ident, hold_leg.id, hb->passage_offsets[lap],
                             CrossingKind::HoldPassage};
            hc.hold_lap = static_cast<int>(lap) + 1;
            hc.hold_laps = hb->laps;
            hc.position = hold_leg.fix;
            route.crossings_.push_back(std::move(hc));
        }
    }
    for (std::size_t k = 0; k < base.size(); ++k) {
        const BaseLeg& b = base[k];
        if (b.arc) {
            push(make_arc(b.center, b.radius, b.theta0, b.sweep, b.leg_index, b.role ? b.role : "rf", b.corridor));
        } else {
            push(make_geodesic(b.path, b.trim_start, b.length - b.trim_end, b.leg_index, b.role ? b.role : "leg",
                               b.corridor));
        }
        const Node& node = nodes[k + 1];
        const PlanLeg& leg = legs[static_cast<std::size_t>(b.leg_index)];
        RouteCrossing c{b.leg_index, node.carrier.fix_ident, leg.id, s, CrossingKind::FixPassage};
        c.position = node.carrier.fix;
        const auto hold_it = holds.find(k + 1);
        if (k + 1 == base.size() && hold_it == holds.end()) {
            c.kind = CrossingKind::RouteEnd;
        } else if (tx[k].kind == TxKind::FlyBy) {
            c.kind = CrossingKind::FlyByBisector;
            c.station = s + tx[k].crossing_offset;
        }
        if (node.crossing) route.crossings_.push_back(std::move(c));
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
                hc.position = hold_leg.fix;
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
        const RouteSegment& a = route.segments_[i - 1];
        const RouteSegment& b = route.segments_[i];
        const double jump = geo::wrap180(route.point_at(b.s_start + 1e-3).azimuth_deg -
                                         route.point_at(a.s_end - 1e-3).azimuth_deg);
        if (std::abs(jump) > opt.rf_tangent_tolerance_deg) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(b.leg_index)];
            std::ostringstream os;
            os << "course jumps " << jump << " deg between '" << a.role << "' and '" << b.role << "' segments near "
               << leg.fix_ident;
            diags.warning("plan.heading_jump", os.str(), leg.id);
        }
    }
    return route;
}

}  // namespace strangetide
