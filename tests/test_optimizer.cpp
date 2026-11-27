// The plan's first build target, end to end: a feasible baseline, a replayed
// candidate with equal or better cost, then a headwind change that makes the
// original descent schedule miss the gate, and a verified re-plan.

#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

// The first-build problem flown without reactive drag management, so a schedule
// is a fixed open-loop plan and a wind change is the only perturbation.
Scenario first_build(double headwind_kt, DescentMode mode = DescentMode::Path) {
    Scenario sc = make_first_build_scenario(headwind_kt);
    sc.baseline.automatic_speedbrake = false;
    sc.baseline.descent_mode = mode;
    return sc;
}

const OptimizationResult& headwind_solution(DescentMode mode = DescentMode::Path) {
    static const OptimizationResult path = [] {
        const Scenario sc = first_build(40.0);
        return optimize(sc.problem, sc.baseline, test::quick_optimizer(sc.optimizer));
    }();
    static const OptimizationResult speed = [] {
        const Scenario sc = first_build(40.0, DescentMode::Speed);
        return optimize(sc.problem, sc.baseline, test::quick_optimizer(sc.optimizer));
    }();
    return mode == DescentMode::Path ? path : speed;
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
    // Selection is on replayed objectives: the returned schedule's replay is no
    // worse than the verified baseline's.
    REQUIRE(std::isfinite(r.replay_objective));
    REQUIRE(std::isfinite(r.baseline_replay_objective));
    CHECK(r.replay_objective <= r.baseline_replay_objective + 1e-9);
    CHECK(r.tie_tolerance > 0);
    CHECK(r.trajectory.objective <= r.baseline.objective + r.tie_tolerance);
    // The RTA window at the metering fix holds at the actual crossing event.
    const MarginRecord* rta = r.trajectory.margin("rta.SYN SYNB");
    REQUIRE(rta);
    CHECK(rta->satisfied());
    CHECK(r.best.cruise_mach >= 0.74 - 1e-9);
    CHECK(r.best.cruise_mach <= 0.80 + 1e-9);
    CHECK_FALSE(r.best.automatic_speedbrake);
    CHECK(r.wall_time <= test::quick_optimizer(first_build(40.0).optimizer).time_budget);
}

TEST_CASE("First build target: headwind change makes the old schedule miss, re-plan recovers", "[optimizer]") {
    // Speed mode: the open-loop TOD schedule is what the wind change breaks (a VNAV path re-plans its own TOD).
    const OptimizationResult& before = headwind_solution(DescentMode::Speed);
    REQUIRE(before.outcome == OptimizationOutcome::VerifiedFeasible);
    const Scenario windy = first_build(40.0, DescentMode::Speed);
    const Scenario calm = first_build(0.0, DescentMode::Speed);  // only the wind differs
    // The verified schedule is feasible in the wind it was planned for ...
    const Trajectory planned = simulate(windy.problem, before.best, windy.optimizer.rollout);
    REQUIRE(planned.feasible());
    // ... and the same open-loop schedule misses in calm air.
    const Trajectory missed = simulate(calm.problem, before.best, calm.optimizer.rollout);
    REQUIRE(missed.reached_gate());
    CHECK_FALSE(missed.feasible());
    const MarginRecord* gate_alt = missed.margin("gate.altitude");
    const MarginRecord* gate_spd = missed.margin("gate.speed");
    const MarginRecord* rta = missed.margin("rta.SYN SYNB");
    REQUIRE(gate_alt);
    REQUIRE(gate_spd);
    REQUIRE(rta);
    CHECK((!gate_alt->satisfied() || !gate_spd->satisfied() || !rta->satisfied()));

    const OptimizationResult after = optimize(calm.problem, before.best, test::quick_optimizer(calm.optimizer));
    INFO(after.reason);
    REQUIRE(after.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(after.trajectory.feasible());
    REQUIRE(after.replay);
    CHECK(after.replay->accepted);
    // With more ground speed the verified top of descent is earlier along the route.
    CHECK(after.best.tod_station < before.best.tod_station);
}

TEST_CASE("Only admissible configuration sequences can be returned", "[optimizer]") {
    // Review 1: Phase A and the baseline fallback ignored DecisionBounds::sequences.
    const Scenario sc = first_build(40.0);
    REQUIRE(sc.baseline.config_sequence == 0);
    OptimizerSettings os = test::quick_optimizer(sc.optimizer);
    os.bounds.sequences = {1};
    os.bounds.mach_grid = 1;
    const OptimizationResult r = optimize(sc.problem, sc.baseline, os);
    INFO(r.reason);
    CHECK_FALSE(r.baseline_admissible);
    CHECK(r.diagnostics.contains("optimizer.baseline_sequence"));
    if (r.outcome == OptimizationOutcome::VerifiedFeasible) CHECK(r.best.config_sequence == 1);
    for (const CandidateSummary& c : r.candidates) {
        if (c.feasible) CHECK(c.params.config_sequence == 1);
    }
}
