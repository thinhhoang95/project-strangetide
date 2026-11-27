// Plan section 5: constant-wind turn and pull-up, descent deceleration,
// physics identities, analytic shear projections, frame choice, buffet.

#include "strangetide/geodesy.hpp"
#include "strangetide/guidance.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

// RK4 on the dynamics with fixed controls, holding the listed states frozen
// (the fixtures prescribe "same speed").
StateVector integrate(StateVector x, const Controls& u, const AircraftModel& ac, const WeatherModel& wx,
                      const ModelOptions& opt, double duration, double h, bool hold_speed) {
    StageContext ctx;
    StageOutputs out;
    auto f = [&](double t, const StateVector& s) {
        evaluate_stage(t, s, u, 0.0, ac, wx, opt, ctx, out);
        StateVector d = out.xdot;
        if (hold_speed) {
            d[kTas] = 0;
            d[kMass] = 0;
            d[kThrust] = 0;
        }
        return d;
    };
    double t = 0;
    while (t < duration - 1e-12) {
        const double step = std::min(h, duration - t);
        const StateVector k1 = f(t, x);
        StateVector tmp;
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + 0.5 * step * k1[i];
        const StateVector k2 = f(t + 0.5 * step, tmp);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + 0.5 * step * k2[i];
        const StateVector k3 = f(t + 0.5 * step, tmp);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + step * k3[i];
        const StateVector k4 = f(t + step, tmp);
        for (std::size_t i = 0; i < kStateSize; ++i) x[i] += step / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        t += step;
    }
    return x;
}

}  // namespace

TEST_CASE("Constant-wind level turn fixture", "[dynamics][fixture]") {
    const AircraftModel ac = make_synthetic_twinjet();
    const double bank = 25 * units::deg;
    Controls u;
    u.bank_cmd = bank;
    u.gamma_dot_cmd = 0.0;
    const StateVector x0 = test::state(200.0, 0.0, 0.0, bank);

    // Instantaneous rates: radius and quarter-turn time.
    const auto still = test::isa_weather();
    StageContext ctx;
    StageOutputs out;
    evaluate_stage(0.0, x0, u, 0.0, ac, *still, test::flat_options(), ctx, out);
    const double radius = 200.0 / out.psi_dot;
    CHECK_THAT(radius, WithinAbs(8747.15, 0.05));
    CHECK_THAT((units::pi / 2) / out.psi_dot, WithinAbs(68.70, 0.005));
    CHECK_THAT(out.n_realized, WithinAbs(1.0 / std::cos(bank), 1e-12));

    // Integrate a quarter turn without and with a 10 m/s east wind.
    const double t_quarter = (units::pi / 2) / out.psi_dot;
    const auto wind = test::isa_weather(10.0, 0.0);
    const StateVector a = integrate(x0, u, ac, *still, test::flat_options(), t_quarter, 0.05, true);
    const StateVector b = integrate(x0, u, ac, *wind, test::flat_options(), t_quarter, 0.05, true);
    CHECK_THAT(a[kPsi], WithinAbs(units::pi / 2, 1e-9));
    CHECK_THAT(b[kPsi], WithinAbs(units::pi / 2, 1e-9));  // same turn time in a constant wind
    const geo::LocalTangentPlane ltp({0.0, 0.0});
    const auto pa = ltp.forward({a[kLat] / units::deg, a[kLon] / units::deg});
    const auto pb = ltp.forward({b[kLat] / units::deg, b[kLon] / units::deg});
    CHECK_THAT(pa[0], WithinAbs(8747.15, 1.0));  // right turn from north ends R east, R north
    CHECK_THAT(pa[1], WithinAbs(8747.15, 1.0));
    CHECK_THAT(pb[0] - pa[0], WithinAbs(687.0, 0.1));
    CHECK_THAT(pb[1] - pa[1], WithinAbs(0.0, 0.1));
}

TEST_CASE("Transient pull-up shares one load factor", "[dynamics][fixture]") {
    AircraftModel ac = make_synthetic_twinjet();
    ac.n_cmd_max = 2.0;  // "sufficient lift available"
    const double bank = 25 * units::deg;
    Controls u;
    u.bank_cmd = bank;
    u.gamma_dot_cmd = 0.01;
    const StateVector x = test::state(200.0, 5 * units::deg, 0.0, bank);
    StageContext ctx;
    StageOutputs out;
    evaluate_stage(0.0, x, u, 0.0, ac, *test::isa_weather(), test::flat_options(), ctx, out);
    CHECK_FALSE(out.lift_limited);
    CHECK_FALSE(out.command_limited);
    CHECK_THAT(out.n_realized, WithinAbs(1.32421, 1e-5));
    CHECK_THAT(out.gamma_dot, WithinAbs(0.01, 1e-12));
    CHECK_THAT(out.psi_dot, WithinAbs(0.02755, 1e-5));
    // The drag polar uses the same realized lift.
    CHECK_THAT(out.cl, WithinRel(out.n_realized * x[kMass] * phys::g0 / (ctx.air.q * ac.wing_area), 1e-12));

    // Unattainable command: clipped load and recomputed achieved rates.
    ac.n_cmd_max = 1.2;
    evaluate_stage(0.0, x, u, 0.0, ac, *test::isa_weather(), test::flat_options(), ctx, out);
    CHECK(out.command_limited);
    CHECK_THAT(out.n_realized, WithinAbs(1.2, 1e-12));
    CHECK(out.gamma_dot < 0.01);
    CHECK_THAT(out.psi_dot, WithinRel(1.2 * phys::g0 * std::sin(bank) / (200.0 * std::cos(5 * units::deg)), 1e-12));
}

TEST_CASE("Descent deceleration force fixture", "[dynamics][fixture]") {
    AircraftModel ac = make_synthetic_twinjet();
    ac.flaps[0].k_induced = 1e-12;  // drag set directly through cd_min
    ac.wave_drag_factor = 0.0;
    const auto wx = test::isa_weather(-15.0, 4.0);  // constant wind: no A_W
    StateVector x = test::state(150.0, -3 * units::deg, 0.3, 0.0, 60000.0, 10000.0);
    StageContext ctx;
    prepare_stage(0.0, x, 0.0, ac, *wx, test::flat_options(), ctx);
    auto vdot_at = [&](double drag) {
        AircraftModel a = ac;
        a.flaps[0].cd_min = drag / (ctx.air.q * a.wing_area);
        StageContext c = ctx;
        c.aero = a.aero_at(0.0);
        Controls u;
        u.thrust_cmd = 10000.0;
        StageOutputs out;
        finish_stage(c, u, a, out);
        return out.v_dot;
    };
    CHECK_THAT(vdot_at(40794.4), WithinAbs(0.0, 1e-4));  // zero acceleration at D = 40.79 kN
    CHECK_THAT(vdot_at(35000.0), WithinAbs(0.0966, 1e-4));
    CHECK_THAT(vdot_at(50000.0), WithinAbs(-0.1534, 1e-4));

    // Geometric -3 deg ground path in a 20 m/s headwind: solve the air-relative gamma.
    const auto head = test::isa_weather(0.0, -20.0);  // flying north into a north wind
    double gamma = -3 * units::deg;
    for (int i = 0; i < 50; ++i) {
        const double v_along = 150.0 * std::cos(gamma) - 20.0;
        gamma = std::asin(v_along * std::tan(-3 * units::deg) / 150.0);
    }
    StateVector y = test::state(150.0, gamma, 0.0, 0.0);
    prepare_stage(0.0, y, 0.0, ac, *head, test::flat_options(), ctx);
    const double path = std::atan2(ctx.v_ground[2], std::hypot(ctx.v_ground[0], ctx.v_ground[1]));
    CHECK_THAT(path / units::deg, WithinAbs(-3.0, 1e-9));
    CHECK(gamma > -3 * units::deg);  // a headwind needs a shallower air-relative path
}

TEST_CASE("Still-air energy identity", "[dynamics]") {
    const AircraftModel ac = make_synthetic_twinjet();
    Controls u;
    u.gamma_dot_cmd = 0.003;
    u.bank_cmd = 10 * units::deg;
    const StateVector x = test::state(180.0, 2 * units::deg, 1.0, 10 * units::deg, 61000.0, 90000.0);
    StageContext ctx;
    StageOutputs out;
    evaluate_stage(0.0, x, u, 0.0, ac, *test::isa_weather(), test::flat_options(), ctx, out);
    const double lhs = (x[kThrust] - out.drag) * x[kTas];
    const double rhs = x[kMass] * (phys::g0 * out.xdot[kH] + x[kTas] * out.v_dot);
    CHECK_THAT(lhs, WithinRel(rhs, 1e-12));
}

TEST_CASE("Analytic shear: all three projections of the material derivative", "[dynamics][fixture]") {
    const AircraftModel ac = make_synthetic_twinjet();
    auto wx = std::make_shared<ColumnWeather>(atmosphere::AtmosphereColumn(), std::vector<WindLayer>{{0, 0, 0}}, 0.0);
    const Mat3 G = {Vec3{1e-3, -2e-3, 4e-3}, Vec3{3e-3, 5e-4, -1e-3}, Vec3{-2e-4, 1e-4, 0.0}};
    const Vec3 rate = {0.02, -0.01, 0.005};
    wx->set_linear_field({0.0, 0.0}, 0.0, G, rate);
    const double gamma = 4 * units::deg, psi = 0.7;
    const StateVector x = test::state(160.0, gamma, psi, 0.0);
    StageContext ctx;
    prepare_stage(0.0, x, 0.0, ac, *wx, test::flat_options(), ctx);
    // Independent evaluation of A_W = dW/dt + G v_g at the reference point (W = 0 there).
    const Vec3 ev = {std::cos(gamma) * std::sin(psi), std::cos(gamma) * std::cos(psi), std::sin(gamma)};
    const Vec3 eg = {-std::sin(gamma) * std::sin(psi), -std::sin(gamma) * std::cos(psi), std::cos(gamma)};
    const Vec3 ep = {std::cos(psi), -std::sin(psi), 0.0};
    Vec3 vg{}, aw{};
    for (std::size_t i = 0; i < 3; ++i) vg[i] = 160.0 * ev[i];
    for (std::size_t i = 0; i < 3; ++i) aw[i] = rate[i] + G[i][0] * vg[0] + G[i][1] * vg[1] + G[i][2] * vg[2];
    auto dot = [](const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    CHECK_THAT(ctx.a_wind_v, WithinAbs(dot(aw, ev), 1e-12));
    CHECK_THAT(ctx.a_wind_gamma, WithinAbs(dot(aw, eg), 1e-12));
    CHECK_THAT(ctx.a_wind_psi, WithinAbs(dot(aw, ep), 1e-12));
    CHECK(std::abs(ctx.a_wind_v) > 0.05);
    CHECK(std::abs(ctx.a_wind_gamma) > 0.01);
    CHECK(std::abs(ctx.a_wind_psi) > 0.05);
    // A time-invariant field still has a nonzero derivative along the path.
    wx->set_linear_field({0.0, 0.0}, 0.0, G, Vec3{0, 0, 0});
    prepare_stage(0.0, x, 0.0, ac, *wx, test::flat_options(), ctx);
    CHECK(std::abs(ctx.a_wind_v) > 0.05);
}

TEST_CASE("Earth-frame transport terms make wings-level flight follow the geodesic", "[dynamics][geodesy]") {
    const AircraftModel ac = make_synthetic_twinjet();
    auto wx = test::isa_weather();
    StateVector x0 = test::state(230.0, 0.0, 50 * units::deg, 0.0);
    x0[kLat] = 30 * units::deg;
    x0[kLon] = 100 * units::deg;
    Controls u;  // wings level, gamma_dot_cmd = 0
    const double duration = 2200.0;  // ~506 km
    ModelOptions with;
    with.gravity_varies_with_height = false;
    const StateVector a = integrate(x0, u, ac, *wx, with, duration, 1.0, true);
    const StateVector b = integrate(x0, u, ac, *wx, test::flat_options(), duration, 1.0, true);
    const geo::GeodesicPath ref = geo::GeodesicPath::between(
        {30.0, 100.0}, geo::direct({30.0, 100.0}, 50.0, 230.0 * duration).point);
    double along = 0, cross_a = 0, cross_b = 0;
    ref.project({a[kLat] / units::deg, a[kLon] / units::deg}, along, cross_a, 0.0);
    ref.project({b[kLat] / units::deg, b[kLon] / units::deg}, along, cross_b, 0.0);
    CHECK(std::abs(cross_a) < 50.0);    // geodesic tracked
    CHECK(std::abs(cross_b) > 2000.0);  // the flat model flies a rhumb-like line
    // Level flight on the curved Earth needs slightly less than 1 g (centrifugal relief).
    StageContext ctx;
    StageOutputs out;
    evaluate_stage(0.0, x0, u, 0.0, ac, *wx, with, ctx, out);
    CHECK(out.n_realized < 1.0);
    CHECK_THAT(1.0 - out.n_realized, WithinAbs(230.0 * 230.0 / (phys::g0 * 6.37e6), 1e-4));
}

TEST_CASE("Buffet-infeasible wings-level state is reported", "[dynamics][guidance]") {
    const AircraftModel ac = make_synthetic_twinjet();
    StateVector x = test::state(0, 0.0, 0.0, 0.0, 78000.0);
    x[kH] = 41000 * units::ft;
    StageContext ctx;
    const auto wx = test::isa_weather();
    // M0.60 at FL410 and MTOW: the raw buffet onset is below 1 g.
    x[kTas] = 0.60 * airdata::speed_of_sound(atmosphere::isa_temperature(atmosphere::geopotential_from_geometric(x[kH])));
    prepare_stage(0.0, x, 0.0, ac, *wx, ModelOptions{}, ctx);
    CHECK(ctx.n_buffet < 1.0);

    Diagnostics d;
    FlightPlan plan;
    PlanLeg a;
    a.id = "a";
    a.type = LegType::IF;
    a.fix_ident = "A";
    a.fix = {0.0, 0.0};
    PlanLeg b = a;
    b.id = "b";
    b.type = LegType::TF;
    b.fix_ident = "B";
    b.fix = {1.0, 0.0};
    plan.legs = {a, b};
    const auto route = compile_plan(plan, CompileOptions{}, d);
    REQUIRE(route);
    ProfileParams prof;
    GuidanceState gs;
    GuidanceInputs in;
    in.aircraft = &ac;
    in.route = &*route;
    in.profile = &prof;
    GuidanceOutput go;
    compute_guidance(ctx, route->project({0.0, 0.0}, 0), gs, in, go);
    CHECK(go.wings_level_infeasible);
    CHECK(go.bank_limit == 0.0);
}

TEST_CASE("Linear wind field derivatives match finite differences away from the reference and across the dateline",
          "[weather]") {
    // Review 1: the analytic derivative was inconsistent with the sampled wind
    // away from the reference point.
    ColumnWeather wx(atmosphere::AtmosphereColumn(), std::vector<WindLayer>{{0, 0, 0}}, 0.0);
    const Mat3 G = {Vec3{1e-3, -2e-3, 4e-3}, Vec3{3e-3, 5e-4, -1e-3}, Vec3{-2e-4, 1e-4, 0.0}};
    const Vec3 rate = {0.02, -0.01, 0.005};
    wx.set_linear_field({10.0, 179.8}, 100.0, G, rate);
    for (const geo::LatLon at : {geo::LatLon{10.0, 179.8}, geo::LatLon{10.6, -179.5}, geo::LatLon{9.3, 179.1}}) {
        const double h = 3000.0, t = 250.0;
        WeatherSample s0;
        wx.sample(t, at.lat_deg * units::deg, at.lon_deg * units::deg, h, s0);
        auto wind_at = [&](geo::LatLon p, double hh, double tt) {
            WeatherSample s;
            wx.sample(tt, p.lat_deg * units::deg, p.lon_deg * units::deg, hh, s);
            return s.wind;
        };
        // The model's gradient is that of the Earth-fixed wind vector (the
        // dynamics' transport term rotates the full ground velocity, wind
        // included), so a displaced sample is re-expressed in the ENU frame at
        // `at` before differencing.
        auto enu = [](geo::LatLon p) {
            const double f = p.lat_deg * units::deg, l = p.lon_deg * units::deg;
            return Mat3{Vec3{-std::sin(l), std::cos(l), 0.0},
                        Vec3{-std::sin(f) * std::cos(l), -std::sin(f) * std::sin(l), std::cos(f)},
                        Vec3{std::cos(f) * std::cos(l), std::cos(f) * std::sin(l), std::sin(f)}};
        };
        auto in_frame_at = [&](geo::LatLon p) {
            const Mat3 rp = enu(p), ra = enu(at);
            const Vec3 w = wind_at(p, h, t);
            Vec3 ecef{}, out{};
            for (std::size_t k = 0; k < 3; ++k) {
                for (std::size_t i = 0; i < 3; ++i) ecef[k] += rp[i][k] * w[i];
            }
            for (std::size_t i = 0; i < 3; ++i) {
                for (std::size_t k = 0; k < 3; ++k) out[i] += ra[i][k] * ecef[k];
            }
            return out;
        };
        const double d = 5.0;
        INFO("at " << at.lat_deg << ", " << at.lon_deg);
        // East, north and up columns of dW/dx in the local ENU frame, and dW/dt.
        const Vec3 we1 = in_frame_at(geo::direct(at, 90.0, d).point);
        const Vec3 we0 = in_frame_at(geo::direct(at, 270.0, d).point);
        const Vec3 wn1 = in_frame_at(geo::direct(at, 0.0, d).point);
        const Vec3 wn0 = in_frame_at(geo::direct(at, 180.0, d).point);
        const Vec3 wu1 = wind_at(at, h + d, t), wu0 = wind_at(at, h - d, t);
        const Vec3 wt1 = wind_at(at, h, t + 1.0), wt0 = wind_at(at, h, t - 1.0);
        // A surface displacement d is d (R + h) / R long at height h.
        const double lat = at.lat_deg * units::deg;
        const double de = d * (geo::normal_radius(lat) + h) / geo::normal_radius(lat);
        const double dn = d * (geo::meridian_radius(lat) + h) / geo::meridian_radius(lat);
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK_THAT(s0.dwind_dx[i][0], WithinAbs((we1[i] - we0[i]) / (2 * de), 2e-8));
            CHECK_THAT(s0.dwind_dx[i][1], WithinAbs((wn1[i] - wn0[i]) / (2 * dn), 2e-8));
            CHECK_THAT(s0.dwind_dx[i][2], WithinAbs((wu1[i] - wu0[i]) / (2 * d), 2e-7));
            CHECK_THAT(s0.dwind_dt[i], WithinAbs((wt1[i] - wt0[i]) / 2.0, 1e-9));
        }
    }
}
