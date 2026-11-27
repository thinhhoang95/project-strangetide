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

TEST_CASE("Fuel integral and energy over a whole flight", "[simulator][physics]") {
    const Scenario sc = make_first_build_scenario(40.0);
    SimSettings s;
    s.integrator = IntegratorKind::RK4;
    s.step_enroute = 1.0;
    s.step_terminal = 1.0;
    s.sample_interval = 0.0;
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    REQUIRE(t.reached_gate());
    double integral = 0;
    for (std::size_t i = 1; i < t.samples.size(); ++i) {
        integral += 0.5 * (t.samples[i].fuel_flow + t.samples[i - 1].fuel_flow) * (t.samples[i].t - t.samples[i - 1].t);
    }
    CHECK_THAT(integral, WithinRel(t.fuel_used, 2e-3));
    CHECK_THAT(t.mass_start - t.mass_end, WithinAbs(t.fuel_used, 1e-9));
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

TEST_CASE("Clock and provably unreachable RTA fixture", "[optimizer][fixture]") {
    // 120 km at 200 m/s crosses at 600 s; with GS <= 220 m/s the earliest is 545.45 s.
    CHECK_THAT(120000.0 / 200.0, WithinAbs(600.0, 1e-12));
    CHECK_THAT(earliest_arrival_bound(120000.0, 220.0), WithinAbs(545.4545, 1e-4));

    Scenario sc = make_first_build_scenario(0.0);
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
    b.rta = TimeWindow{-kInf, 530.0};
    plan.legs = {a, b};
    Diagnostics d;
    auto route = compile_plan(plan, CompileOptions{}, d);
    REQUIRE(route);
    sc.problem.route = *route;
    sc.problem.initial.position = a.fix;
    const auto proof = prove_rta_unreachable(sc.problem, 220.0);
    REQUIRE(proof);
    CHECK(proof->constraint_id == "rta.B");
    plan.legs[1].rta = TimeWindow{-kInf, 560.0};
    auto route2 = compile_plan(plan, CompileOptions{}, d);
    sc.problem.route = *route2;
    CHECK_FALSE(prove_rta_unreachable(sc.problem, 220.0));
    // The optimizer reports the unreachable case distinctly from a search failure.
    plan.legs[1].rta = TimeWindow{-kInf, 530.0};
    sc.problem.route = *compile_plan(plan, CompileOptions{}, d);
    OptimizerSettings os = sc.optimizer;
    os.ground_speed_bound = 220.0;
    const OptimizationResult r = optimize(sc.problem, sc.baseline, os);
    CHECK(r.outcome == OptimizationOutcome::DemonstrablyUnreachable);
}

TEST_CASE("UTC formatting round trip", "[simulator]") {
    const double t = parse_utc("2026-11-27T06:00:00Z");
    CHECK_THAT(t, WithinAbs(1795759200.0, 1e-6));
    CHECK(format_utc(t + 3354.468) == "2026-11-27T06:55:54.468Z");
    CHECK(format_utc(parse_utc("2024-02-29T23:59:59Z") + 1.0) == "2024-03-01T00:00:00.000Z");
    CHECK(std::isnan(parse_utc("not a time")));
}
