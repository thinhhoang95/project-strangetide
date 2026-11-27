// Re-planning after a change: distance-to-gate station mapping (holds excluded),
// schedule remapping, the warm-started optimizer (local search first, cold
// fallback), restarts from a previous trajectory with an elapsed-time initial
// state, and trajectory splicing.

#include <algorithm>
#include <map>

#include "strangetide/optimizer.hpp"
#include "strangetide/route.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

Scenario first_build(DescentMode mode) {
    Scenario sc = make_first_build_scenario(40.0);
    sc.baseline.automatic_speedbrake = false;
    sc.baseline.descent_mode = mode;
    return sc;
}

CompileOptions first_build_compile() {
    CompileOptions co;
    co.design_ground_speed = 500 * units::kt;
    co.design_bank = 25 * units::deg;
    return co;
}

// The first-build problem on another plan (same everything else).
Problem with_plan(const Problem& P, FlightPlan plan) {
    Diagnostics d;
    auto r = compile_plan(plan, first_build_compile(), d);
    INFO(d.to_string());
    REQUIRE(r);
    Problem Q = P;
    Q.route = std::move(*r);
    return Q;
}

// "Before" route: a dog-leg through SYNX between SYNA and SYNB (~1 NM longer);
// the first-build route is then the direct-to that cuts it.
Problem with_detour(const Problem& P) {
    FlightPlan plan = P.route.plan();
    PlanLeg x = plan.legs[1];
    x.id = "SYN SYNX";
    x.fix_ident = "SYNX";
    x.fix = geo::LatLon{12.5, 108.3};
    x.rta.reset();
    x.altitude.reset();
    x.speed.reset();
    plan.legs.insert(plan.legs.begin() + 1, x);
    Problem Q = with_plan(P, plan);
    if (Q.gate.leg_index >= 0) ++Q.gate.leg_index;
    return Q;
}

// A level holding pattern (one lap) at SYNB.
Problem with_hold(const Problem& P) {
    FlightPlan plan = P.route.plan();
    PlanLeg h;
    h.id = "SYN HOLD SYNB";
    h.type = LegType::HM;
    h.fix_ident = "SYNB";
    h.fix = plan.legs[1].fix;
    HoldSpec spec;
    spec.inbound_course_deg = geo::inverse(plan.legs[0].fix, plan.legs[1].fix).azi2_deg;
    spec.turn = TurnDirection::Right;
    spec.laps = 1;
    h.hold = spec;
    plan.legs.insert(plan.legs.begin() + 2, h);
    Problem Q = with_plan(P, plan);
    if (Q.gate.leg_index >= 0) ++Q.gate.leg_index;
    return Q;
}

OptimizerSettings quick(const Scenario& sc) { return test::quick_optimizer(sc.optimizer); }

const OptimizationResult& solved(DescentMode mode, bool detour) {
    static std::map<std::pair<int, bool>, OptimizationResult> cache;
    const auto key = std::make_pair(static_cast<int>(mode), detour);
    auto it = cache.find(key);
    if (it == cache.end()) {
        const Scenario sc = first_build(mode);
        const Problem P = detour ? with_detour(sc.problem) : sc.problem;
        it = cache.emplace(key, optimize(P, sc.baseline, quick(sc))).first;
    }
    return it->second;
}

}  // namespace

TEST_CASE("Distance to the gate maps stations both ways and skips holding patterns", "[warm]") {
    const Scenario sc = first_build(DescentMode::Speed);
    const Problem& P = sc.problem;
    const double s0 = P.route.nearest(P.initial.position).station;
    const double total = distance_to_gate(P, s0);
    CHECK(total > 300 * units::nm);
    for (double d : {0.0, 10 * units::nm, 100 * units::nm, total - 1.0}) {
        CHECK_THAT(distance_to_gate(P, station_at_distance_to_gate(P, d)), WithinAbs(d, 1e-6));
    }
    CHECK_THAT(station_at_distance_to_gate(P, total + 50 * units::nm), WithinAbs(P.route.segments().front().s_start, 1e-9));

    // A hold adds path length but no distance to the gate (up to the different
    // transition at the hold fix: a hold exit instead of a fly-by turn).
    const Problem H = with_hold(P);
    CHECK(H.route.length() > P.route.length() + 5 * units::nm);
    const double s0h = H.route.nearest(H.initial.position).station;
    CHECK_THAT(distance_to_gate(H, s0h), WithinAbs(total, 2.0 * units::nm));
    // 50 NM before the gate lies after the hold on both routes, at the same place.
    const geo::LatLon a = P.route.point_at(station_at_distance_to_gate(P, 50 * units::nm)).position;
    const geo::LatLon b = H.route.point_at(station_at_distance_to_gate(H, 50 * units::nm)).position;
    CHECK(geo::inverse(a, b).distance < 0.5 * units::nm);
}

TEST_CASE("A schedule is remapped by distance to the gate and the estimate offset", "[warm]") {
    const Scenario sc = first_build(DescentMode::Speed);
    const Problem before = with_detour(sc.problem);
    const Problem& after = sc.problem;
    const OptimizationResult& prev = solved(DescentMode::Speed, true);
    INFO(prev.reason);
    REQUIRE(prev.outcome == OptimizationOutcome::VerifiedFeasible);
    REQUIRE(prev.best.tod_station < 1e100);
    REQUIRE(prev.best.decel_station < 1e100);
    std::string note;
    const ProfileParams q = remap_schedule(prev.best, before, after, &note);
    INFO(note);
    CHECK(q.cruise_mach == prev.best.cruise_mach);
    CHECK(q.config_sequence == prev.best.config_sequence);
    CHECK_THAT(distance_to_gate(after, q.decel_station), WithinAbs(distance_to_gate(before, prev.best.decel_station), 1.0));
    const double off_before =
        distance_to_gate(before, prev.best.tod_station) - distance_to_gate(before, estimate_tod_station(before, prev.best));
    const double off_after = distance_to_gate(after, q.tod_station) - distance_to_gate(after, estimate_tod_station(after, prev.best));
    CHECK_THAT(off_after, WithinAbs(off_before, 1.0));
    // The direct-to shortens the route; the stations move with it.
    CHECK(q.tod_station < prev.best.tod_station);

    // Path mode: TOD and deceleration are outputs and are left unset.
    ProfileParams path = prev.best;
    path.descent_mode = DescentMode::Path;
    const ProfileParams qp = remap_schedule(path, before, after);
    CHECK(qp.tod_station >= 1e100);
    CHECK(qp.decel_station >= 1e100);
}

TEST_CASE("A warm start searches locally and matches the cold re-plan", "[warm][optimizer]") {
    for (DescentMode mode : {DescentMode::Speed, DescentMode::Path}) {
        INFO("mode " << (mode == DescentMode::Path ? "path" : "speed"));
        const Scenario sc = first_build(mode);
        const Problem before = with_detour(sc.problem);
        const OptimizationResult& prev = solved(mode, true);
        REQUIRE(prev.outcome == OptimizationOutcome::VerifiedFeasible);
        const OptimizationResult& cold = solved(mode, false);
        REQUIRE(cold.outcome == OptimizationOutcome::VerifiedFeasible);

        const ProfileParams mapped = remap_schedule(prev.best, before, sc.problem);
        OptimizerSettings ws = quick(sc);
        ws.warm_start = WarmStart{mapped};
        const OptimizationResult warm = optimize(sc.problem, mapped, ws);
        INFO(warm.reason);
        REQUIRE(warm.outcome == OptimizationOutcome::VerifiedFeasible);
        CHECK(warm.warm_start == "local");
        CHECK(warm.warm_rollouts == warm.rollouts);
        CHECK(warm.rollouts * 2 < cold.rollouts);
        REQUIRE(warm.replay);
        CHECK(warm.replay->accepted);
        CHECK(warm.replay_objective <= cold.replay_objective + 2.0 * cold.tie_tolerance);
        CHECK(warm.best.config_sequence == mapped.config_sequence);
    }
}

TEST_CASE("A warm start that cannot meet the RTA locally falls back to the cold search", "[warm][optimizer]") {
    const Scenario sc = first_build(DescentMode::Speed);
    const OptimizationResult& cold = solved(DescentMode::Speed, false);
    REQUIRE(cold.outcome == OptimizationOutcome::VerifiedFeasible);
    // The slowest Mach with no window: the RTA at SYNB (1380-1440 s) is missed there.
    ProfileParams p = cold.best;
    p.cruise_mach = 0.74;
    p.climb_mach = std::min(p.climb_mach, 0.74);
    p.descent_mach = 0.74;
    OptimizerSettings ws = quick(sc);
    WarmStart w{p};
    w.mach_half_width = 0.0;
    ws.warm_start = w;
    const OptimizationResult r = optimize(sc.problem, p, ws);
    INFO(r.reason);
    CHECK(r.warm_start == "cold fallback");
    CHECK(r.warm_rollouts > 0);
    CHECK(r.rollouts > r.warm_rollouts);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(r.trajectory.margin("rta.SYN SYNB")->met());

    // Without the fallback the local result is returned as it is.
    ws.warm_start->cold_fallback = false;
    const OptimizationResult only = optimize(sc.problem, p, ws);
    CHECK(only.warm_start == "local");
    CHECK(only.outcome != OptimizationOutcome::VerifiedFeasible);
}

TEST_CASE("An initial state with elapsed time keeps the plan's clock", "[warm][simulator]") {
    const Scenario sc = first_build(DescentMode::Speed);
    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    const Trajectory t0 = simulate(sc.problem, sc.baseline, s);
    Problem later = sc.problem;
    later.initial.elapsed = 1000.0;
    const Trajectory t1 = simulate(later, sc.baseline, s);
    REQUIRE(t0.reached_gate());
    REQUIRE(t1.reached_gate());
    REQUIRE_FALSE(t1.samples.empty());
    CHECK(t1.samples.front().t == 1000.0);
    // Steady weather: the same flight, shifted by 1000 s.
    CHECK_THAT(t1.t_end - 1000.0, WithinAbs(t0.t_end, 1e-6));
    CHECK_THAT(t1.fuel_used, WithinAbs(t0.fuel_used, 1e-6));
    CHECK_THAT(t1.objective, WithinAbs(t0.objective, 1e-6));
    // RTAs stay on the plan's clock: the same crossing is now 1000 s later.
    CHECK_THAT(t1.crossing("SYNB")->t, WithinAbs(t0.crossing("SYNB")->t + 1000.0, 1e-6));
    CHECK_THAT(t1.margin("rta.SYN SYNB")->margin, WithinAbs(t0.margin("rta.SYN SYNB")->margin - 1000.0, 1e-6));
}

TEST_CASE("A restart from a previous trajectory flies the rest of the same flight", "[warm][optimizer]") {
    const Scenario sc = first_build(DescentMode::Path);
    const OptimizationResult& prev = solved(DescentMode::Path, false);
    REQUIRE(prev.outcome == OptimizationOutcome::VerifiedFeasible);
    REQUIRE_FALSE(prev.trajectory.samples.empty());
    Diagnostics d;
    const auto P2 = restart_problem(sc.problem, prev.trajectory, 900.0, d);
    INFO(d.to_string());
    REQUIRE(P2);
    CHECK(P2->initial.elapsed <= 900.0);
    CHECK(P2->initial.elapsed > 880.0);
    CHECK(P2->initial.altitude_datum == AltitudeDatum::Ellipsoidal);
    CHECK(d.contains("restart.state"));

    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    const Trajectory rest = simulate(*P2, prev.best, s);
    INFO(rest.status_detail);
    REQUIRE(rest.reached_gate());
    CHECK_THAT(rest.t_end, WithinAbs(prev.trajectory.t_end, 5.0));
    CHECK_THAT(rest.crossing("SYNB")->t, WithinAbs(prev.trajectory.crossing("SYNB")->t, 2.0));
    CHECK_THAT(rest.mass_end, WithinAbs(prev.trajectory.mass_end, 5.0));

    const Trajectory whole = splice_trajectory(prev.trajectory, rest, P2->initial.elapsed, P2->time_cost);
    CHECK_THAT(whole.fuel_used, WithinAbs(prev.trajectory.mass_start - rest.mass_end, 1e-9));
    CHECK_THAT(whole.fuel_used, WithinAbs(prev.trajectory.fuel_used, 5.0));
    CHECK(std::is_sorted(whole.samples.begin(), whole.samples.end(),
                         [](const TrajectorySample& a, const TrajectorySample& b) { return a.t < b.t; }));
    CHECK(whole.samples.front().t == prev.trajectory.samples.front().t);
    CHECK(whole.crossing("SYNG"));
    CHECK(whole.margin("rta.SYN SYNB"));

    // Restarting before the first sample, or without samples, is refused.
    Diagnostics d2;
    CHECK_FALSE(restart_problem(sc.problem, prev.trajectory, -10.0, d2));
    CHECK(d2.contains("restart.time"));
    Trajectory bare = prev.trajectory;
    bare.samples.clear();
    CHECK_FALSE(restart_problem(sc.problem, bare, 900.0, d2));
    CHECK(d2.contains("restart.samples"));

    // The suffix re-plan is warm-started from the previous schedule.
    OptimizerSettings ws = quick(sc);
    ws.warm_start = WarmStart{remap_schedule(prev.best, sc.problem, *P2)};
    const OptimizationResult rr = optimize(*P2, ws.warm_start->params, ws);
    INFO(rr.reason);
    CHECK(rr.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(rr.rollouts < prev.rollouts);
}
