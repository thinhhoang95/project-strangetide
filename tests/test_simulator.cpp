// Whole-flight rollout, replay agreement, physics identities over a flight,
// impossible initial states, interior-violation detection, the clock/RTA
// fixture and UTC handling.

#include <algorithm>

#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

TEST_CASE("First-build baseline reaches the gate with every margin satisfied", "[simulator]") {
    const Scenario sc = make_first_build_scenario(40.0);
    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    s.sample_interval = 1.0;
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    CHECK(t.feasible());
    REQUIRE(t.crossings.size() == 3);
    CHECK(t.crossings[0].fix == "SYNA");
    CHECK(t.crossings[1].fix == "SYNB");
    CHECK(t.crossings[1].kind == CrossingKind::FlyByBisector);
    CHECK(t.crossings[2].fix == "SYNG");
    // Gate state in its published bases.
    CHECK_THAT(t.crossings[2].qnh_altitude / units::ft, WithinAbs(3000.0, 300.0));
    CHECK(t.crossings[2].ias / units::kt >= 130.0);
    CHECK(t.crossings[2].ias / units::kt <= 155.0);
    CHECK(t.crossings[2].flap == 4.0);
    // Wind-affected fly-by: bank stays within the commanded limit, track within the corridor.
    double max_bank = 0;
    for (const auto& smp : t.samples) max_bank = std::max(max_bank, std::abs(smp.bank_deg));
    CHECK(max_bank > 5.0);
    CHECK(max_bank <= 25.0 + 1e-6);
    CHECK(t.margin("route.corridor")->margin > 0.5);
    // Results carry versions and UTC.
    CHECK(t.model_version == "SYN-TWIN-1@0.1.0");
    CHECK(format_utc(t.epoch_unix) == "2026-11-27T06:00:00.000Z");
}

TEST_CASE("Fuel flow integrates to the reported burn over a whole flight", "[simulator][physics]") {
    const Scenario sc = make_first_build_scenario(40.0);
    SimSettings s;
    s.integrator = IntegratorKind::RK4;
    s.step_enroute = 1.0;
    s.step_terminal = 1.0;
    s.sample_interval = 0.0;
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    REQUIRE(t.reached_gate());
    // Independent quadrature of the sampled fuel-flow history against the
    // integrated mass state.
    double integral = 0;
    for (std::size_t i = 1; i < t.samples.size(); ++i) {
        integral += 0.5 * (t.samples[i].fuel_flow + t.samples[i - 1].fuel_flow) * (t.samples[i].t - t.samples[i - 1].t);
    }
    REQUIRE(t.samples.size() > 100);
    CHECK_THAT(integral, WithinRel(t.samples.front().mass - t.samples.back().mass, 2e-3));
}

TEST_CASE("Event-aligned RK4 converges and agrees with adaptive Dormand-Prince", "[simulator][replay]") {
    const Scenario sc = make_first_build_scenario(40.0);
    std::vector<Trajectory> runs;
    for (double h : {4.0, 2.0, 1.0}) {
        SimSettings s;
        s.step_enroute = h;
        s.step_terminal = h / 2;
        s.record_samples = false;
        runs.push_back(simulate(sc.problem, sc.baseline, s));
        REQUIRE(runs.back().reached_gate());
    }
    const ReplayReport rep = replay(sc.problem, sc.baseline, runs.back());
    INFO(rep.reason);
    CHECK(rep.accepted);
    // Release gates from the plan: 1 s at metering fixes, 0.1 % of trip fuel.
    for (const Trajectory& r : runs) {
        for (std::size_t i = 0; i < r.crossings.size(); ++i) {
            CHECK_THAT(r.crossings[i].t, WithinAbs(rep.replay.crossings[i].t, 1.0));
        }
        CHECK_THAT(r.fuel_used, WithinRel(rep.replay.fuel_used, 1e-3));
    }
    // Step halving reduces the error.
    const double e0 = std::abs(runs[0].fuel_used - rep.replay.fuel_used);
    const double e2 = std::abs(runs[2].fuel_used - rep.replay.fuel_used);
    CHECK(e2 <= e0 + 0.05);
}

TEST_CASE("Impossible initial states get explicit diagnostics", "[simulator][input]") {
    auto check = [](auto mutate, const char* code) {
        Scenario sc = make_first_build_scenario(0.0);
        mutate(sc.problem);
        Diagnostics d;
        CHECK_FALSE(make_initial_state(sc.problem, d));
        INFO(d.to_string());
        CHECK(d.contains(code));
        const Trajectory t = simulate(sc.problem, sc.baseline, SimSettings{});
        CHECK(t.status == RunStatus::InvalidInitialState);
    };
    check([](Problem& p) { p.initial.speed = 0.40; }, "initial.lift");  // below stall at FL350
    check([](Problem& p) { p.initial.zero_fuel_mass = p.aircraft.oew - 1000; }, "initial.mass");
    check([](Problem& p) { p.initial.speed = 0.86; }, "initial.envelope");  // above MMO
    check([](Problem& p) { p.initial.fuel = -5; }, "initial.fuel");
    check(
        [](Problem& p) {
            p.initial.altitude = 39500 * units::ft;
            p.initial.zero_fuel_mass = p.aircraft.mzfw;
            p.initial.fuel = p.aircraft.mtow - p.aircraft.mzfw;
            p.initial.flight_path_angle = 2 * units::deg;
        },
        "initial.trim");
}

namespace {

// A short raised-cosine gust along the inbound course, superposed on still ISA air.
class GustWeather final : public WeatherModel {
public:
    GustWeather(double t0, double duration, double amplitude, double toward_deg)
        : t0_(t0), T_(duration), A_(amplitude), dir_(toward_deg * units::deg) {}
    void sample(double t_unix, double lat, double lon, double h_ell, WeatherSample& out) const override {
        base_.sample(t_unix, lat, lon, h_ell, out);
        const double tau = t_unix - t0_;
        if (tau <= 0 || tau >= T_) return;
        const double w = 2 * units::pi / T_;
        const double mag = A_ * 0.5 * (1 - std::cos(w * tau));
        const double rate = A_ * 0.5 * w * std::sin(w * tau);
        out.wind[0] = mag * std::sin(dir_);
        out.wind[1] = mag * std::cos(dir_);
        out.dwind_dt[0] = rate * std::sin(dir_);
        out.dwind_dt[1] = rate * std::cos(dir_);
    }
    std::string version() const override { return "gust-test"; }

private:
    ColumnWeather base_{atmosphere::AtmosphereColumn(), {{0, 0, 0}}, 0.0};
    double t0_, T_, A_, dir_;
};

}  // namespace

TEST_CASE("A violation between nodes is found by replay extremum search", "[simulator][replay]") {
    Scenario sc = make_first_build_scenario(0.0);
    sc.problem.initial.speed = 0.80;  // close to MMO 0.82
    ProfileParams prof = sc.baseline;
    prof.cruise_mach = 0.80;
    // A 5 s, 18 m/s headwind gust peaking at t = 304.8 s, between the 4 s RK4 nodes.
    sc.problem.weather = std::make_shared<GustWeather>(sc.problem.epoch_unix + 302.3, 5.0, 18.0, 44.0);
    SimSettings coarse;
    coarse.step_enroute = 4.0;
    coarse.record_samples = false;
    coarse.max_duration = 600.0;
    SimSettings searched = coarse;
    searched.verify_extrema = true;
    const Trajectory a = simulate(sc.problem, prof, coarse);
    const Trajectory b = simulate(sc.problem, prof, searched);
    const MarginRecord* ma = a.margin("envelope.mmo");
    const MarginRecord* mb = b.margin("envelope.mmo");
    REQUIRE(ma);
    REQUIRE(mb);
    CHECK_FALSE(mb->satisfied());     // reported as a violation ...
    CHECK(mb->margin < ma->margin);   // ... deeper than the node samples show
    CHECK(mb->unit == "Mach");        // in the placard's own unit
    CHECK(mb->t > 302.3);
    CHECK(mb->t < 307.3);
    CHECK(mb->leg_id == "SYN SYNB");  // on the leg where it happened
    // The placard guard logs the onset with its exact time.
    const auto it = std::find_if(b.events.begin(), b.events.end(),
                                 [](const EventRecord& e) { return e.detail == "MMO exceeded"; });
    REQUIRE(it != b.events.end());
    CHECK(it->t > 302.3);
}

namespace {

// A 120 km leg due east along the equator, A -> B.
FlightPlan equator_leg(std::optional<TimeWindow> rta = std::nullopt) {
    FlightPlan plan;
    PlanLeg a;
    a.id = "A";
    a.type = LegType::IF;
    a.fix_ident = "A";
    a.fix = {0.0, 100.0};
    PlanLeg b = a;
    b.id = "B";
    b.type = LegType::TF;
    b.fix_ident = "B";
    b.fix = geo::direct(a.fix, 90.0, 120000.0).point;
    b.rta = rta;
    plan.legs = {a, b};
    return plan;
}

}  // namespace

TEST_CASE("Clock fixture: a 120 km leg at TAS 200 m/s is crossed at the simulated time", "[simulator][fixture]") {
    // Level flight at FL250 in still ISA air holding Mach for TAS 200 m/s. Along
    // the equator at height h the path is (a + h) / a longer than the surface
    // geodesic, so B is crossed at 120000 (a + h) / a / 200 s.
    Scenario sc = make_first_build_scenario(0.0);
    Problem& p = sc.problem;
    p.weather = test::isa_weather();
    Diagnostics d;
    const FlightPlan plan = equator_leg();
    p.route = *compile_plan(plan, CompileOptions{}, d);
    p.gate = GateSpec{};
    p.gate.speedbrake_retracted = false;
    const double H = 25000 * units::ft;
    const double a_sound = atmosphere::ambient_from_pT(atmosphere::isa_pressure(H), atmosphere::isa_temperature(H)).a;
    p.initial.position = plan.legs[0].fix;
    p.initial.altitude = H;
    p.initial.altitude_datum = AltitudeDatum::PressureAltitude;
    p.initial.speed = 200.0;
    p.initial.speed_basis = airdata::SpeedBasis::TAS;
    p.initial.heading_deg = 90.0;
    ProfileParams prof = sc.baseline;
    prof.cruise_pressure_altitude = H;
    prof.cruise_mach = 200.0 / a_sound;
    prof.tod_station = kInf;
    prof.decel_station = kInf;
    SimSettings s;
    s.step_enroute = 1.0;
    s.record_samples = true;
    s.sample_interval = 10.0;
    const Trajectory t = simulate(p, prof, s);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    REQUIRE(t.crossings.size() == 2);
    const double h = t.samples.back().h_ell;
    const double expected = 120000.0 * (geo::kWgs84A + h) / geo::kWgs84A / 200.0;
    CHECK_THAT(t.crossings[1].t, WithinAbs(expected, 0.05));
    CHECK(expected > 600.5);  // the height term is resolved, not absorbed by the tolerance
    for (const auto& smp : t.samples) CHECK_THAT(smp.tas, WithinAbs(200.0, 5e-3));
}

TEST_CASE("Provably unreachable RTA uses a certified ground-speed bound", "[optimizer][fixture]") {
    CHECK_THAT(earliest_arrival_bound(120000.0, 220.0), WithinAbs(545.4545, 1e-4));
    Scenario sc = make_first_build_scenario(0.0);
    FlightPlan plan = equator_leg(TimeWindow{-kInf, 530.0, 0.0, {}});
    Diagnostics d;
    sc.problem.route = *compile_plan(plan, CompileOptions{}, d);
    sc.problem.initial.position = plan.legs[0].fix;
    sc.problem.gate = GateSpec{};
    const auto proof = prove_rta_unreachable(sc.problem, 220.0);
    REQUIRE(proof);
    CHECK(proof->constraint_id == "rta.B");
    // The straight leg's corridor does not shorten the distance; 560 s is reachable at 220 m/s.
    plan.legs[1].rta = TimeWindow{-kInf, 560.0, 0.0, {}};
    sc.problem.route = *compile_plan(plan, CompileOptions{}, d);
    CHECK_FALSE(prove_rta_unreachable(sc.problem, 220.0));

    // The derived bound is certified for a plain column: it exceeds the fastest
    // ground speed of a whole flight, and it is withheld for an unbounded field.
    const Scenario fb = make_first_build_scenario(40.0);
    const auto gs = ground_speed_bound(fb.problem);
    REQUIRE(gs);
    SimSettings s = fb.optimizer.rollout;
    s.record_samples = true;
    s.sample_interval = 1.0;
    const Trajectory t = simulate(fb.problem, fb.baseline, s);
    double gs_seen = 0;
    for (const auto& smp : t.samples) gs_seen = std::max(gs_seen, smp.ground_speed);
    CHECK(*gs > gs_seen);
    CHECK(*gs < gs_seen + 250.0);  // a bound, but not a vacuous one
    auto field = std::make_shared<ColumnWeather>(atmosphere::AtmosphereColumn(), std::vector<WindLayer>{{0, 0, 0}}, 0.0);
    field->set_linear_field({0.0, 100.0}, 0.0, Mat3{}, Vec3{0.01, 0, 0});
    Problem withheld = fb.problem;
    withheld.weather = field;
    std::string why;
    CHECK_FALSE(ground_speed_bound(withheld, &why));
    CHECK_FALSE(why.empty());

    // A wrong user cap cannot overrule a verified trajectory: the baseline flies
    // M0.78 at FL350 (about 230 m/s) and meets a 530 s window, so a "proof" from
    // a 220 m/s cap is discarded with a diagnostic.
    plan.legs[1].rta = TimeWindow{-kInf, 530.0, 0.0, {}};
    sc.problem.route = *compile_plan(plan, CompileOptions{}, d);
    OptimizerSettings os = sc.optimizer;
    os.bounds.mach_grid = 1;
    os.ground_speed_bound = 220.0;
    const OptimizationResult conflict = optimize(sc.problem, sc.baseline, os);
    INFO(conflict.reason);
    CHECK(conflict.baseline_verified);
    CHECK(conflict.outcome != OptimizationOutcome::DemonstrablyUnreachable);
    CHECK(conflict.diagnostics.contains("rta.proof_conflict"));

    // With the derived certified bound, a window no envelope speed can make is
    // reported distinctly from a search failure.
    const auto gs_sc = ground_speed_bound(sc.problem);
    REQUIRE(gs_sc);
    const double t_min = 120000.0 / *gs_sc;
    plan.legs[1].rta = TimeWindow{-kInf, t_min - 10.0, 0.0, {}};
    sc.problem.route = *compile_plan(plan, CompileOptions{}, d);
    os.ground_speed_bound = 0;
    const OptimizationResult r = optimize(sc.problem, sc.baseline, os);
    INFO(r.reason);
    CHECK(r.outcome == OptimizationOutcome::DemonstrablyUnreachable);
    CHECK(r.diagnostics.contains("rta.unreachable"));
}

TEST_CASE("Distance lower bound on a curved route accounts for the corridor", "[optimizer]") {
    // A 90-degree RF arc of radius 5 NM: a path 1 NM inside it is pi/2 NM shorter.
    const geo::LatLon c{10.0, 100.0};
    const double r = 5 * units::nm;
    const geo::LatLon p_start = geo::direct(c, 0.0, r).point;
    const geo::LatLon p_end = geo::direct(c, 90.0, r).point;
    FlightPlan plan;
    PlanLeg w;
    w.id = "W";
    w.type = LegType::IF;
    w.fix_ident = "W";
    w.fix = geo::direct(p_start, 270.0, 10 * units::nm).point;
    PlanLeg n = w;
    n.id = "N";
    n.type = LegType::TF;
    n.fix_ident = "N";
    n.fix = p_start;
    PlanLeg e = n;
    e.id = "E";
    e.type = LegType::RF;
    e.fix_ident = "E";
    e.fix = p_end;
    e.arc_center = c;
    e.turn = TurnDirection::Right;
    plan.legs = {w, n, e};
    Diagnostics d;
    const auto route = compile_plan(plan, CompileOptions{}, d);
    REQUIRE(route);
    const double L = route->length();
    CHECK_THAT(distance_lower_bound(*route, 0.0, L, 0.0), WithinAbs(L, 1e-9));
    const double arc = 0.5 * units::pi * r;
    CHECK_THAT(distance_lower_bound(*route, 0.0, L, 1 * units::nm),
               WithinAbs(L - 0.5 * units::pi * 1 * units::nm, 0.01 * arc));
    // Only the straight part: no reduction.
    CHECK_THAT(distance_lower_bound(*route, 0.0, 5 * units::nm, 1 * units::nm), WithinAbs(5 * units::nm, 1e-9));
}

TEST_CASE("UTC formatting round trip", "[simulator]") {
    const double t = parse_utc("2026-11-27T06:00:00Z");
    CHECK_THAT(t, WithinAbs(1795759200.0, 1e-6));
    CHECK(format_utc(t + 3354.468) == "2026-11-27T06:55:54.468Z");
    CHECK(format_utc(parse_utc("2024-02-29T23:59:59Z") + 1.0) == "2024-03-01T00:00:00.000Z");
    CHECK(std::isnan(parse_utc("not a time")));
}

TEST_CASE("Zero usable fuel terminates at the start without negative fuel", "[simulator][events]") {
    // Review 1: events already true at initialization were missed.
    Scenario sc = make_first_build_scenario(0.0);
    sc.problem.initial.fuel = 0.0;
    SimSettings s;
    s.record_samples = true;
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    CHECK(t.status == RunStatus::FuelExhausted);
    CHECK(t.t_end == 0.0);
    CHECK(t.fuel_used <= 1e-12);
    CHECK(t.mass_end >= sc.problem.initial.zero_fuel_mass - 1e-9);
}

TEST_CASE("Crossings record where they happened and enforce the passage tolerance", "[simulator][route]") {
    // Review 1: a projected station alone counted as a fix passage.
    Scenario sc = make_first_build_scenario(40.0);
    const Trajectory t = simulate(sc.problem, sc.baseline, sc.optimizer.rollout);
    REQUIRE(t.feasible());
    const CrossingRecord& gate = t.crossings.back();
    const PlanLeg& gate_leg = sc.problem.route.plan().legs.back();
    CHECK_THAT(geo::inverse({gate.lat_deg, gate.lon_deg}, gate_leg.fix).distance, WithinAbs(gate.miss_distance, 1e-6));
    CHECK(gate.miss_distance < 200.0);
    const MarginRecord* passage = t.margin("passage." + gate_leg.id);
    REQUIRE(passage);
    CHECK(passage->satisfied());

    // Started 0.9 NM beside the final course 0.6 NM before the gate, in landing
    // configuration: the gate station is reached before the track converges, so
    // the passage happens well away from the fix.
    Problem& p = sc.problem;
    const double s_gate = sc.problem.route.crossing_for_leg(static_cast<int>(p.route.plan().legs.size()) - 1)->station;
    const PathPoint before = p.route.point_at(s_gate - 0.6 * units::nm);
    p.initial.position = geo::direct(before.position, before.azimuth_deg + 90.0, 0.9 * units::nm).point;
    p.initial.heading_deg = before.azimuth_deg;
    p.initial.altitude = 3000 * units::ft;
    p.initial.altitude_datum = AltitudeDatum::Qnh;
    p.initial.speed = 145 * units::kt;
    p.initial.speed_basis = airdata::SpeedBasis::IAS;
    p.initial.flap_detent = p.aircraft.detent_index("FULL");
    p.initial.gear_down = true;
    p.initial.fuel = 3000;
    ProfileParams prof = sc.baseline;
    prof.cruise_pressure_altitude = atmosphere::pressure_altitude(atmosphere::pressure_at_baro_altitude(3000 * units::ft, p.qnh));
    prof.tod_station = kInf;
    prof.decel_station = -1e9;
    const Trajectory off = simulate(p, prof, sc.optimizer.rollout);
    INFO(off.status_detail);
    REQUIRE(off.reached_gate());
    const CrossingRecord& g = off.crossings.back();
    CHECK(g.miss_distance > 0.3 * units::nm);
    CHECK_THAT(geo::inverse({g.lat_deg, g.lon_deg}, gate_leg.fix).distance, WithinAbs(g.miss_distance, 1e-6));
    REQUIRE(off.margin("passage." + gate_leg.id));
    CHECK(off.margin("passage." + gate_leg.id)->satisfied());  // inside the 1 NM gate corridor
    // A tighter declared gate tolerance makes the same passage a violation.
    p.gate.passage_tolerance = 0.2 * units::nm;
    const Trajectory tight = simulate(p, prof, sc.optimizer.rollout);
    REQUIRE(tight.margin("passage." + gate_leg.id));
    CHECK_FALSE(tight.margin("passage." + gate_leg.id)->satisfied());
    CHECK_FALSE(tight.feasible());
}

namespace {

// Still ISA air whose wind becomes non-finite after `t_bad`.
class BrokenWeather final : public WeatherModel {
public:
    explicit BrokenWeather(double t_bad) : t_bad_(t_bad) {}
    void sample(double t_unix, double lat, double lon, double h_ell, WeatherSample& out) const override {
        base_.sample(t_unix, lat, lon, h_ell, out);
        if (t_unix >= t_bad_) out.wind[0] = std::numeric_limits<double>::quiet_NaN();
    }
    std::string version() const override { return "broken-test"; }

private:
    ColumnWeather base_{atmosphere::AtmosphereColumn(), {{0, 0, 0}}, 0.0};
    double t_bad_;
};

}  // namespace

TEST_CASE("Integration failure is reported, never committed", "[simulator][replay]") {
    // Review 1: a rejected adaptive step could be committed at the minimum size.
    // From t = 100 s no step size can be accepted: the run must stop explicitly
    // with the last accepted state, not continue with a rejected one.
    Scenario sc = make_first_build_scenario(0.0);
    sc.problem.weather = std::make_shared<BrokenWeather>(sc.problem.epoch_unix + 100.0);
    SimSettings s;
    s.integrator = IntegratorKind::DormandPrince45;
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    CHECK(t.status == RunStatus::IntegrationFailure);
    CHECK(t.diagnostics.contains("integration.step"));
    CHECK(t.t_end < 100.0);
    CHECK(t.t_end > 90.0);
    CHECK(std::isfinite(t.mass_end));
}
