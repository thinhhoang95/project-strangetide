// The plan's first build target, end to end: a feasible baseline, a replayed
// candidate with equal or better cost, then a headwind change that makes the
// original descent schedule miss the gate, and a verified re-plan.

#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

const OptimizationResult& headwind_solution() {
    static const OptimizationResult r = [] {
        const Scenario sc = make_first_build_scenario(40.0);
        return optimize(sc.problem, sc.baseline, test::quick_optimizer(sc.optimizer));
    }();
    return r;
}

}  // namespace

TEST_CASE("First build target: verified candidate no worse than the feasible baseline", "[optimizer]") {
    const OptimizationResult& r = headwind_solution();
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(r.baseline.feasible());
    CHECK(r.baseline_verified);
    REQUIRE(r.replay);
    CHECK(r.replay->accepted);
    CHECK(r.replay->max_crossing_time_error <= 1.0);
    CHECK(r.trajectory.feasible());
    CHECK(r.trajectory.objective <= r.baseline.objective + 1e-6);
    // The RTA window at the metering fix holds at the actual crossing event.
    const MarginRecord* rta = r.trajectory.margin("rta.SYN SYNB");
    REQUIRE(rta);
    CHECK(rta->satisfied());
    CHECK(r.best.cruise_mach >= 0.74 - 1e-9);
    CHECK(r.best.cruise_mach <= 0.80 + 1e-9);
}

TEST_CASE("First build target: headwind change makes the old schedule miss, re-plan recovers", "[optimizer]") {
    const OptimizationResult& before = headwind_solution();
    REQUIRE(before.outcome == OptimizationOutcome::VerifiedFeasible);
    const Scenario calm = make_first_build_scenario(0.0);  // only the wind differs
    // The original descent schedule flown as planned (no reactive drag) misses the gate.
    ProfileParams as_planned = before.best;
    as_planned.automatic_speedbrake = false;
    const Trajectory missed = simulate(calm.problem, as_planned, calm.optimizer.rollout);
    REQUIRE(missed.reached_gate());
    CHECK_FALSE(missed.feasible());
    const MarginRecord* gate_alt = missed.margin("gate.altitude");
    const MarginRecord* gate_spd = missed.margin("gate.speed");
    REQUIRE(gate_alt);
    REQUIRE(gate_spd);
    CHECK((!gate_alt->satisfied() || !gate_spd->satisfied()));
    // Even with reactive drag management the old schedule stays infeasible (it is early at the RTA fix).
    const Trajectory reactive = simulate(calm.problem, before.best, calm.optimizer.rollout);
    CHECK_FALSE(reactive.feasible());
    REQUIRE(reactive.margin("rta.SYN SYNB"));
    CHECK_FALSE(reactive.margin("rta.SYN SYNB")->satisfied());

    const OptimizationResult after = optimize(calm.problem, before.best, test::quick_optimizer(calm.optimizer));
    INFO(after.reason);
    REQUIRE(after.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(after.trajectory.feasible());
    REQUIRE(after.replay);
    CHECK(after.replay->accepted);
    // With more ground speed the verified top of descent is earlier along the route.
    CHECK(after.best.tod_station < before.best.tod_station);
}
