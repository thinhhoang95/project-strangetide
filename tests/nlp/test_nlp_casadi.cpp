// CasADi/Ipopt sparse-NLP tests (milestone 5). Built only with
// -DSTRANGETIDE_WITH_CASADI=ON (executable strangetide_nlp_tests, ctest
// nlp_casadi_tests); the CasADi-free parts are in tests/test_nlp_support.cpp.

// Slow Ipopt solves are tagged [.slow] (hidden): run them with
// strangetide_nlp_tests "[slow]" or -DSTRANGETIDE_NLP_SLOW_TESTS=ON (ctest nlp_casadi_slow_tests).
#include <cstdint>
#include <new>
#include <random>

#if defined(_WIN32) && defined(__GNUC__)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

#include "strangetide/optimizer.hpp"

#include "strangetide/nlp/arrival_nlp.hpp"
#include "test_helpers.hpp"

using namespace strangetide;
using namespace strangetide::nlp;
using casadi::DM;
using casadi::MX;

namespace {

struct Fixture {
    Scenario sc = make_first_build_scenario(40.0);
    Surrogates sg;
    ModelConstants K;
    casadi::Function stage;
    Fixture() {
        Diagnostics d;
        sg = build_surrogates(sc.problem, 0.0, sc.problem.route.length(), -600.0, 5000.0, SurrogateOptions{}, d);
        K = make_model_constants(sc.problem.aircraft);
        stage = make_stage_function(sg, K);
    }
};

const Fixture& fixture() {
    static const Fixture f;
    return f;
}

struct Point {
    NlpX x;
    NlpU u;
    double t, frac;
    PhaseConfig cfg;
};

std::vector<Point> sample_points() {
    const AircraftModel& ac = fixture().sc.problem.aircraft;
    const PhaseConfig clean = make_phase_config(ac, 0, 0, 0, 0);
    return {
        {{40 * units::nm, 10668.0, 231.0, 63800}, {0.0, 0.45, 0.0}, 300.0, 0.0, clean},             // cruise
        {{166 * units::nm, 10668.0, 228.0, 63300}, {0.001, 0.5, 0.0}, 1400.0, 0.0, clean},          // in the fly-by
        {{250 * units::nm, 6000.0, 190.0, 63000}, {-2.5 * units::deg, 0.0, 0.0}, 2200.0, 0.0, clean},  // idle descent
        {{300 * units::nm, 3500.0, 150.0, 62900}, {-3 * units::deg, 0.0, 0.6}, 2400.0, 0.0, clean},    // speedbrake
        {{320 * units::nm, 2500.0, 130.0, 62800}, {0.0, 0.1, 0.0}, 2700.0, 0.3, make_phase_config(ac, 0, 1, 0, 0)},
        {{328 * units::nm, 1000.0, 100.0, 62700}, {0.0, 0.2, 0.0}, 2900.0, 0.6, make_phase_config(ac, 2, 2, 0, 1)},
        {{331 * units::nm, 900.0, 75.0, 62700}, {-3 * units::deg, 0.3, 0.0}, 3000.0, 0.0, make_phase_config(ac, 4, 4, 1, 1)},
        // At the wave-drag onset (M - M_crit ~ 0): the C3 boundary of max(0, dM)^4.
        {{100 * units::nm, 10668.0, 225.0, 63600}, {0.0, 0.5, 0.0}, 800.0, 0.0, clean},
    };
}

std::vector<double> native_outputs(const Point& p) {
    const Fixture& f = fixture();
    const StageEval<double> e = smooth_stage(f.sg, f.K, p.x, p.u, p.t, p.frac, p.cfg);
    return {e.sdot, e.hdot, e.vdot, e.mdot, e.cas, e.mach, e.hp, e.eas, e.q, e.p, e.g, e.cl_buffet, e.cl_max, e.ratio,
            e.h_msl, e.n, e.thrust, e.ff, e.temp, e.tan_bank};
}

std::vector<double> casadi_outputs(const Point& p) {
    const Fixture& f = fixture();
    const std::vector<DM> r = f.stage(std::vector<DM>{DM(std::vector<double>(p.x.begin(), p.x.end())),
                                                       DM(std::vector<double>(p.u.begin(), p.u.end())), DM(p.t),
                                                       DM(p.frac), DM(std::vector<double>(p.cfg.c.begin(), p.cfg.c.end()))});
    std::vector<double> out = static_cast<std::vector<double>>(r.at(0));
    const std::vector<double> aux = static_cast<std::vector<double>>(r.at(1));
    out.insert(out.end(), aux.begin(), aux.end());
    return out;
}

// One verified solve of the first-build arrival, seeded from the native
// optimizer's verified optimum (also the fallback).
struct Solved {
    Scenario sc = make_first_build_scenario(40.0);
    OptimizationResult native;
    Trajectory dense;  // the native optimum, rolled out with 1 s samples
    ArrivalSpec spec;
    nlp::WarmStart guess;
    NlpResult r;
    double guess_fuel = kNaN;
};

const Solved& solved() {
    static const Solved s = [] {
        Solved x;
        x.native = optimize(x.sc.problem, x.sc.baseline, x.sc.optimizer);
        SimSettings rs = x.sc.optimizer.rollout;
        rs.record_samples = true;
        rs.sample_interval = 1.0;
        x.dense = simulate(x.sc.problem, x.native.best, rs);
        Diagnostics d;
        SpecOptions so;
        so.cruise_mach_lo = x.sc.optimizer.bounds.mach_min;
        so.cruise_mach_hi = x.sc.optimizer.bounds.mach_max;
        x.spec = *derive_arrival_spec(x.sc.problem, x.native.best, x.dense, so, d);
        x.guess = guess_from_trajectory(x.sc.problem, x.spec, x.dense);
        x.guess_fuel = replay_nlp(x.sc.problem, x.native.best, x.spec, x.guess).fuel_replay;
        ArrivalOptions ao;
        ao.refine_rounds = 1;
        x.r = solve_arrival(x.sc.problem, x.native.best, x.spec, x.guess, false, NlpSettings{}, ao, &x.native.trajectory);
        return x;
    }();
    return s;
}

}  // namespace

TEST_CASE("CasADi stage function equals its native twin (values)", "[nlp][casadi]") {
    for (const Point& p : sample_points()) {
        const std::vector<double> a = native_outputs(p), b = casadi_outputs(p);
        REQUIRE(a.size() == b.size());
        for (std::size_t i = 0; i < a.size(); ++i) {
            INFO("output " << i << " at t=" << p.t);
            CHECK_THAT(b[i], WithinAbs(a[i], 1e-9 * (1.0 + std::abs(a[i]))));
        }
    }
}

TEST_CASE("CasADi directional derivatives match finite differences of the native twin", "[nlp][casadi]") {
    const Fixture& f = fixture();
    // z = (x, u, t, frac); the Jacobian of every output by CasADi AD.
    const MX z = MX::sym("z", 9), cfg = MX::sym("cfg", static_cast<casadi_int>(kCfgSize));
    const std::vector<MX> o = f.stage(std::vector<MX>{z(casadi::Slice(0, 4)), z(casadi::Slice(4, 7)),
                                                      z(casadi_int{7}), z(casadi_int{8}), cfg});
    const MX y = MX::vertcat({o.at(0), o.at(1)});
    const casadi::Function jac("stage_jacobian", {z, cfg}, {MX::jacobian(y, z)});
    const double scale[9] = {1e3, 100.0, 1.0, 100.0, 0.01, 0.1, 0.1, 10.0, 0.1};
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> U(-1.0, 1.0);
    for (const Point& p : sample_points()) {
        std::vector<double> z0 = {p.x[0], p.x[1], p.x[2], p.x[3], p.u[0], p.u[1], p.u[2], p.t, p.frac};
        const DM J = jac(std::vector<DM>{DM(z0), DM(std::vector<double>(p.cfg.c.begin(), p.cfg.c.end()))}).at(0);
        for (int trial = 0; trial < 3; ++trial) {
            std::vector<double> d(9);
            for (int k = 0; k < 9; ++k) d[static_cast<std::size_t>(k)] = U(rng) * scale[k];
            if (p.cfg.c[2] == p.cfg.c[3] && p.cfg.c[6] == p.cfg.c[7]) d[8] = 0.0;  // steady phase: frac is inert
            const std::vector<double> Jd = static_cast<std::vector<double>>(casadi::DM::mtimes(J, DM(d)));
            const double eps = 1e-5;
            auto at = [&](double sgn) {
                Point q = p;
                for (int k = 0; k < 4; ++k) q.x[static_cast<std::size_t>(k)] += sgn * eps * d[static_cast<std::size_t>(k)];
                for (int k = 0; k < 3; ++k) q.u[static_cast<std::size_t>(k)] += sgn * eps * d[static_cast<std::size_t>(k) + 4];
                q.t += sgn * eps * d[7];
                q.frac += sgn * eps * d[8];
                return native_outputs(q);
            };
            const std::vector<double> fp = at(1.0), fm = at(-1.0), f0 = native_outputs(p);
            for (std::size_t i = 0; i < Jd.size(); ++i) {
                const double fd = (fp[i] - fm[i]) / (2 * eps);
                INFO("output " << i << " at t=" << p.t << " trial " << trial);
                CHECK_THAT(Jd[i], WithinAbs(fd, 1e-5 * (std::abs(fd) + 1e-5 * std::abs(f0[i])) + 1e-9));
            }
        }
    }
}

TEST_CASE("First-build arrival: NLP verified by replay, no worse than the native schedule", "[nlp][casadi][solve]") {
    const Solved& s = solved();
    INFO(s.r.reason);
    REQUIRE(s.r.outcome == NlpOutcome::Verified);
    REQUIRE(s.r.replay);
    CHECK(s.r.replay->accepted);
    CHECK_FALSE(s.r.fallback);
    CHECK(s.r.replay->max_crossing_time_error <= 1.0);
    CHECK(s.r.trajectory.feasible());
    const MarginRecord* rta = s.r.trajectory.margin("rta.SYN SYNB");
    REQUIRE(rta);
    CHECK(rta->satisfied());
    const MarginRecord* gate = s.r.trajectory.margin("gate.speed");
    REQUIRE(gate);
    CHECK(gate->satisfied());
    // The schedule it started from, flown in the same reduced model, burns more;
    // and it beats the native optimizer's verified trajectory (selection rule).
    CHECK(s.r.replay->fuel_replay <= s.guess_fuel + 1.0);
    CHECK(s.r.improved);
    CHECK(s.r.trajectory.objective < s.native.trajectory.objective - s.r.tie_tolerance);
    REQUIRE(s.r.rounds.size() == 2);  // one refinement round, warm-started
    CHECK(s.r.rounds[1].warm);
}

TEST_CASE("Warm start: the same structure re-converges in a few iterations", "[nlp][casadi][warm]") {
    const Solved& s = solved();
    REQUIRE(s.r.outcome == NlpOutcome::Verified);
    REQUIRE(s.r.solution.duals_optimal);
    ArrivalNlp nlp(s.sc.problem, s.native.best, s.r.spec, NlpSettings{});
    nlp::WarmStart w, c;
    const NlpSolveStats warm = nlp.solve(s.r.solution, true, w);
    INFO(warm.status);
    CHECK(warm.success);
    // A handful of iterations from the optimal primal-dual point (5 on the NLP
    // branch, 6 since the native seed changed with VNAV PATH and the leg types);
    // the comparison that matters is against the cold restart below.
    CHECK(warm.iterations <= 8);
    // The same primal point without multipliers and without warm-start options.
    const NlpSolveStats cold = nlp.solve(primal_only(s.r.solution), false, c);
    CHECK(cold.success);
    CHECK(cold.iterations > warm.iterations);
    // Two local solves of a non-convex NLP from different starts: within 0.01 %.
    CHECK_THAT(warm.objective, WithinAbs(cold.objective, 0.12));
}

TEST_CASE("An unverified iterate never replaces the verified fallback", "[nlp][casadi][acceptance]") {
    const Solved& s = solved();
    REQUIRE(s.r.outcome == NlpOutcome::Verified);
    NlpSettings st;
    st.replay.crossing_time = 1e-9;  // an agreement no replay can meet
    st.replay.fuel_absolute = 0.0;
    st.replay.fuel_fraction = 0.0;
    const NlpResult r =
        solve_arrival(s.sc.problem, s.native.best, s.r.spec, s.r.solution, true, st, {}, &s.native.trajectory);
    INFO(r.reason);
    CHECK(r.outcome == NlpOutcome::Unverified);
    CHECK(r.fallback);
    CHECK_FALSE(r.improved);
    CHECK(r.trajectory.t_end == s.native.trajectory.t_end);
    CHECK(r.trajectory.fuel_used == s.native.trajectory.fuel_used);
    REQUIRE(r.replay);
    CHECK_FALSE(r.replay->accepted);
}

// ---------------------------------------------------------------------------
// Review-3 regressions (docs/reviews/2026-11-28_gemini_review_3_nlp.md)

TEST_CASE("CasADi stage equals its twin beyond the tables' padded ranges (no zero-return)", "[nlp][casadi]") {
    const Fixture& f = fixture();
    const AircraftModel& ac = f.sc.problem.aircraft;
    const PhaseConfig clean = make_phase_config(ac, 0, 0, 0, 0);
    const double L = f.sc.problem.route.length();
    // Mach ~0.15 (below the buffet and engine Mach axes), Mach ~1.05 at FL360,
    // and a station 2.5 km past the end of the route (inside the NLP's s bound).
    const std::vector<Point> pts = {
        {{300 * units::nm, 300.0, 50.0, 62800}, {0.0, 0.3, 0.0}, 2500.0, 0.0, clean},
        {{60 * units::nm, 11000.0, 310.0, 63700}, {0.0, 0.5, 0.0}, 500.0, 0.0, clean},
        {{L + 2500.0, 900.0, 75.0, 62700}, {-3 * units::deg, 0.3, 0.0}, 3000.0, 0.0, make_phase_config(ac, 4, 4, 1, 1)},
    };
    for (const Point& p : pts) {
        const std::vector<double> a = native_outputs(p), b = casadi_outputs(p);
        REQUIRE(a.size() == b.size());
        for (std::size_t i = 0; i < a.size(); ++i) {
            INFO("output " << i << " at t=" << p.t);
            CHECK(std::isfinite(b[i]));
            CHECK_THAT(b[i], WithinAbs(a[i], 1e-9 * (1.0 + std::abs(a[i]))));
        }
    }
}

TEST_CASE("A missed soft constraint rejects the replay (the NLP enforces it as hard)", "[nlp][casadi][acceptance]") {
    const Solved& s = solved();
    REQUIRE(s.r.outcome == NlpOutcome::Verified);
    const NlpReplayReport ok = replay_nlp(s.sc.problem, s.native.best, s.r.spec, s.r.solution);
    REQUIRE(ok.accepted);
    // The same flight against a soft gate speed window it misses by ~20 kt.
    Problem P = s.sc.problem;
    P.soft.speed = true;
    P.gate.speed->lower = 100 * units::kt;
    P.gate.speed->upper = 120 * units::kt;
    const NlpReplayReport rp = replay_nlp(P, s.native.best, s.r.spec, s.r.solution);
    INFO(rp.reason);
    CHECK(rp.trajectory.feasible());  // soft: no hard violation ...
    CHECK_FALSE(rp.trajectory.all_met());
    CHECK(rp.trajectory.penalty > 0.0);  // ... but a penalty, now reported
    CHECK_THAT(rp.trajectory.objective, WithinAbs(rp.trajectory.fuel_used + rp.trajectory.penalty, 1e-9));
    CHECK_FALSE(rp.trajectory.unable.empty());
    CHECK_FALSE(rp.accepted);
}

TEST_CASE("Without a feasible fallback a failed solve returns no trajectory, never a vacuous one",
          "[nlp][casadi][acceptance]") {
    const Solved& s = solved();
    NlpSettings st;
    st.max_iter = 1;
    const NlpResult r = solve_arrival(s.sc.problem, s.native.best, s.spec, s.guess, false, st, {}, nullptr);
    INFO(r.reason);
    CHECK(r.outcome == NlpOutcome::Failed);
    CHECK_FALSE(r.fallback);
    CHECK_FALSE(r.trajectory.reached_gate());
    CHECK_FALSE(r.trajectory.feasible());
    CHECK(r.trajectory.margin("nlp.verified") != nullptr);
    // An infeasible fallback is not a verified fallback either.
    Trajectory bad = s.native.trajectory;
    bad.status = RunStatus::TimeLimit;
    const NlpResult r2 = solve_arrival(s.sc.problem, s.native.best, s.spec, s.guess, false, st, {}, &bad);
    CHECK_FALSE(r2.fallback);
    CHECK_FALSE(r2.trajectory.feasible());
}

TEST_CASE("Hermite-Simpson solves and verifies; a multiple-shooting record is no dual warm start for it",
          "[nlp][casadi][solve]") {
    const Solved& s = solved();
    REQUIRE(s.r.outcome == NlpOutcome::Verified);
    NlpSettings hs;
    hs.transcription = Transcription::HermiteSimpson;
    ArrivalNlp nlp(s.sc.problem, s.native.best, s.r.spec, hs);
    nlp::WarmStart w;
    const NlpSolveStats st = nlp.solve(s.r.solution, true, w);
    INFO(st.status);
    CHECK_FALSE(st.warm);  // another transcription: primal only, cold options
    REQUIRE(st.success);
    CHECK(w.transcription == "hermite-simpson");
    CHECK_FALSE(w.phases.front().lam_path_mid.empty());  // midpoint path constraints
    const NlpReplayReport rp = replay_nlp(s.sc.problem, s.native.best, s.r.spec, w);
    INFO(rp.reason);
    CHECK(rp.accepted);
    // Its own optimal record does warm-start it.
    nlp::WarmStart w2;
    const NlpSolveStats st2 = nlp.solve(w, true, w2);
    CHECK(st2.warm);
    CHECK(st2.success);
    CHECK(st2.iterations <= 10);
}

TEST_CASE("set_window: one window per basis; a shifted RTA re-converges warm on the same instance",
          "[nlp][casadi][warm]") {
    const Solved& s = solved();
    REQUIRE(s.r.outcome == NlpOutcome::Verified);
    ArrivalNlp nlp(s.sc.problem, s.native.best, s.r.spec, NlpSettings{});
    CHECK_FALSE(nlp.set_window("no.such.window", 0.0, 1.0));
    CHECK_FALSE(nlp.set_window("gate.speed", 0.0, 1.0, true));  // the gate has no Mach window
    // The RTA window 1380-1440 s moved 30 s earlier (bounds as enforced: 1 s insets).
    REQUIRE(nlp.set_window("rta.SYN SYNB", 1350.0 + 1.0, 1410.0 - 1.0));
    nlp::WarmStart w;
    const NlpSolveStats st = nlp.solve(s.r.solution, true, w);
    INFO(st.status);
    CHECK(st.warm);
    CHECK(st.success);
    CHECK(st.iterations <= 40);
    const double t_synb = w.phases.front().t0 + w.phases.front().duration;
    CHECK(t_synb <= 1409.0 + 1e-3);
    CHECK(t_synb >= 1351.0 - 1e-3);
}

TEST_CASE("Soft RTA window solves with slack and verifies in replay", "[nlp][casadi][acceptance]") {
    Scenario sc = make_first_build_scenario(40.0);
    sc.problem.soft.time = true;
    FlightPlan plan = sc.problem.route.plan();
    for (PlanLeg& l : plan.legs) {
        if (l.fix_ident != "SYNB" || !l.rta) continue;
        l.rta->earliest = -kInf;
        l.rta->latest = 1200.0;  // unreachable at M <= 0.80
        l.rta->published = "at or before +1200 s";
    }
    CompileOptions co;
    co.design_ground_speed = 500 * units::kt;
    co.design_bank = 25 * units::deg;
    Diagnostics d;
    auto compiled = compile_plan(plan, co, d);
    REQUIRE(compiled);
    sc.problem.route = std::move(*compiled);
    SimSettings rs = sc.optimizer.rollout;
    rs.record_samples = true;
    rs.sample_interval = 1.0;
    const Trajectory native = simulate(sc.problem, sc.baseline, rs);
    REQUIRE(native.reached_gate());
    REQUIRE(native.feasible());
    REQUIRE_FALSE(native.all_met());
    SpecOptions so;
    so.cruise_mach_lo = sc.optimizer.bounds.mach_min;
    so.cruise_mach_hi = sc.optimizer.bounds.mach_max;
    const auto spec = derive_arrival_spec(sc.problem, sc.baseline, native, so, d);
    REQUIRE(spec);
    const nlp::WarmStart guess = guess_from_trajectory(sc.problem, *spec, native);
    NlpSettings st;
    ArrivalOptions ao;
    ao.refine_rounds = 1;
    const NlpResult r = solve_arrival(sc.problem, sc.baseline, *spec, guess, false, st, ao, &native);
    INFO(r.reason);
    REQUIRE(r.outcome == NlpOutcome::Verified);
    REQUIRE(r.replay);
    CHECK(r.replay->accepted);
    CHECK(r.replay->trajectory.feasible());
    CHECK_FALSE(r.replay->trajectory.all_met());
    CHECK(r.replay->trajectory.penalty > 0.0);
    const MarginRecord* rm = r.replay->trajectory.margin("rta.SYN SYNB");
    REQUIRE(rm != nullptr);
    REQUIRE(r.solution.soft_slacks.count("rta.SYN SYNB") == 1);
    const double sc_sl = r.solution.soft_slacks.at("rta.SYN SYNB").slack;
    CHECK(sc_sl > 100.0);
    CHECK_THAT(sc_sl, WithinAbs(rm->slack(), st.replay.slack_time));
    // A corrupted predicted slack outside the tolerance rejects the replay.
    nlp::WarmStart bad = r.solution;
    bad.soft_slacks["rta.SYN SYNB"].slack += 5.0;
    const NlpReplayReport rp_bad = replay_nlp(sc.problem, sc.baseline, r.spec, bad, st.replay);
    CHECK_FALSE(rp_bad.accepted);
}

TEST_CASE("Time-affine weather surrogate solves with sparse phase times and verifies in replay",
          "[nlp][casadi][solve]") {
    Scenario sc = make_first_build_scenario(40.0);
    auto cw = make_column_weather(sc.problem.qnh, 5.0, -5.0, 270.0, 16.0 * units::kt, 40.0 * units::kt);
    const Mat3 grad{};
    const Vec3 rate = {0.0008, -0.0004, 0.0};  // linear wind tendency in time (~3 m/s over an hour)
    cw->set_linear_field(sc.problem.route.point_at(0.0).position, sc.problem.epoch_unix, grad, rate);
    sc.problem.weather = cw;
    const OptimizationResult nat = optimize(sc.problem, sc.baseline, test::quick_optimizer(sc.optimizer));
    REQUIRE(nat.outcome == OptimizationOutcome::VerifiedFeasible);
    SimSettings rs = sc.optimizer.rollout;
    rs.record_samples = true;
    rs.sample_interval = 1.0;
    const Trajectory native = simulate(sc.problem, nat.best, rs);
    REQUIRE(native.reached_gate());
    REQUIRE(native.feasible());
    Diagnostics d;
    SpecOptions so;
    so.cruise_mach_lo = sc.optimizer.bounds.mach_min;
    so.cruise_mach_hi = sc.optimizer.bounds.mach_max;
    const auto spec = derive_arrival_spec(sc.problem, nat.best, native, so, d);
    REQUIRE(spec);
    Surrogates sg = surrogates_for(sc.problem, *spec, SurrogateOptions{}, d);
    CHECK_FALSE(sg.time_invariant);
    CHECK(sg.time_affine);
    const nlp::WarmStart guess = guess_from_trajectory(sc.problem, *spec, native);
    NlpSettings st;
    ArrivalOptions ao;
    ao.refine_rounds = 1;
    const NlpResult r = solve_arrival(sc.problem, nat.best, *spec, guess, false, st, ao, &nat.trajectory);
    INFO(r.reason);
    REQUIRE(r.outcome == NlpOutcome::Verified);
    REQUIRE(r.replay);
    CHECK(r.replay->accepted);
    CHECK(r.replay->max_crossing_time_error <= st.replay.crossing_time);
    // Warm-start re-solve also works with sparse phase-start time variables.
    ArrivalNlp nlp(sc.problem, nat.best, r.spec, st);
    nlp::WarmStart w2;
    const NlpSolveStats st2 = nlp.solve(r.solution, true, w2);
    INFO(st2.status);
    CHECK(st2.warm);
    CHECK(st2.success);
    CHECK(st2.iterations <= 15);
}

TEST_CASE("Start inside a hold and at hold entry verify with hold speed satisfied", "[nlp][casadi][solve][start][.slow]") {
    const char* hold_json = R"({
      "schema": "strangetide.scenario/1",
      "name": "hold start casadi test",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "weather": {"msl_pressure": "1010 hPa"},
      "route": {"legs": [
        {"fix": "SYNA", "position": "13.4, 109.4"},
        {"fix": "SYNB", "position": "11.4, 107.4", "altitude": "at or below FL150",
         "hold": {"turn": "R", "leg_time": "1 min", "laps": 2}},
        {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
      ]},
      "initial": {"position": "SYNA", "altitude": "FL250", "speed": "M0.70"},
      "end": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt",
              "flap": "FULL", "gear_down": true}
    })";
    Diagnostics ld;
    auto sc = parse_scenario_json(hold_json, ".", ld);
    REQUIRE(sc);
    const OptimizationResult nat = optimize(sc->problem, sc->baseline, test::quick_optimizer(sc->optimizer));
    REQUIRE(nat.outcome == OptimizationOutcome::VerifiedFeasible);
    SimSettings rs = sc->optimizer.rollout;
    rs.record_samples = true;
    rs.sample_interval = 1.0;
    const Trajectory dense = simulate(sc->problem, nat.best, rs);
    REQUIRE(dense.reached_gate());
    double t_entry = kNaN, t_lap1 = kNaN;
    for (const CrossingRecord& c : dense.crossings) {
        if (c.fix == "SYNB" && c.kind != CrossingKind::HoldPassage) t_entry = c.t;
        if (c.kind == CrossingKind::HoldPassage && std::isnan(t_lap1)) t_lap1 = c.t;
    }
    REQUIRE(std::isfinite(t_entry));
    REQUIRE(std::isfinite(t_lap1));
    for (double t0 : {t_entry, t_lap1 + 60.0}) {
        SpecOptions so;
        so.start_time = t0;
        so.cruise_mach_lo = sc->optimizer.bounds.mach_min;
        so.cruise_mach_hi = sc->optimizer.bounds.mach_max;
        Diagnostics d;
        const auto spec = derive_arrival_spec(sc->problem, nat.best, dense, so, d);
        INFO("t0=" << t0 << " " << d.to_string());
        REQUIRE(spec);
        CHECK(spec->phases[0].kind == PhaseKind::Hold);
        const nlp::WarmStart guess = guess_from_trajectory(sc->problem, *spec, dense);
        ArrivalOptions ao;
        ao.refine_rounds = 1;
        const NlpResult r = solve_arrival(sc->problem, nat.best, *spec, guess, false, NlpSettings{}, ao, &nat.trajectory);
        INFO("t0=" << t0 << " " << r.reason);
        REQUIRE(r.outcome == NlpOutcome::Verified);
        REQUIRE(r.replay);
        CHECK(r.replay->accepted);
        const MarginRecord* hm = r.replay->trajectory.margin("procedure.hold_speed");
        REQUIRE(hm != nullptr);
        CHECK(hm->satisfied());
    }
}

TEST_CASE("Mid-transit starts, soft-crossing start, and fail-fast unsupported_result", "[nlp][casadi][solve][start][.slow]") {
    const Solved& s = solved();

    SECTION("mid-flap and mid-gear transit starts verify without backward actuator jumps") {
        double t_flap = kNaN, t_gear = kNaN;
        for (const TrajectorySample& sm : s.dense.samples) {
            const double frac = sm.flap - std::floor(sm.flap);
            if (std::isnan(t_flap) && frac > 0.25 && frac < 0.75) t_flap = sm.t;
            if (std::isnan(t_gear) && sm.gear > 0.25 && sm.gear < 0.75) t_gear = sm.t;
        }
        REQUIRE(std::isfinite(t_flap));
        REQUIRE(std::isfinite(t_gear));
        for (double t0 : {t_flap, t_gear}) {
            SpecOptions so;
            so.start_time = t0;
            so.cruise_mach_lo = s.sc.optimizer.bounds.mach_min;
            so.cruise_mach_hi = s.sc.optimizer.bounds.mach_max;
            Diagnostics d;
            const auto spec = derive_arrival_spec(s.sc.problem, s.native.best, s.dense, so, d);
            REQUIRE(spec);
            CHECK(spec->phases[0].kind == PhaseKind::Transit);
            const nlp::WarmStart guess = guess_from_trajectory(s.sc.problem, *spec, s.dense);
            ArrivalOptions ao;
            ao.refine_rounds = 1;
            const NlpResult r =
                solve_arrival(s.sc.problem, s.native.best, *spec, guess, false, NlpSettings{}, ao, &s.native.trajectory);
            INFO("t0=" << t0 << " " << r.reason);
            REQUIRE(r.outcome == NlpOutcome::Verified);
            REQUIRE(r.replay);
            CHECK(r.replay->accepted);
        }
    }

    SECTION("exact crossing at a missed soft RTA fix verifies with replay slack agreement") {
        Scenario sc = make_first_build_scenario(40.0);
        sc.problem.soft.time = true;
        FlightPlan plan = sc.problem.route.plan();
        for (PlanLeg& l : plan.legs) {
            if (l.fix_ident != "SYNB" || !l.rta) continue;
            l.rta->earliest = -kInf;
            l.rta->latest = 1200.0;
            l.rta->published = "at or before +1200 s";
        }
        CompileOptions co;
        co.design_ground_speed = 500 * units::kt;
        co.design_bank = 25 * units::deg;
        Diagnostics d;
        auto compiled = compile_plan(plan, co, d);
        REQUIRE(compiled);
        sc.problem.route = std::move(*compiled);
        SimSettings rs = sc.optimizer.rollout;
        rs.record_samples = true;
        rs.sample_interval = 1.0;
        const Trajectory native = simulate(sc.problem, sc.baseline, rs);
        REQUIRE(native.reached_gate());
        const CrossingRecord* synb = native.crossing("SYNB");
        REQUIRE(synb != nullptr);
        SpecOptions so;
        so.start_time = synb->t;
        so.cruise_mach_lo = sc.optimizer.bounds.mach_min;
        so.cruise_mach_hi = sc.optimizer.bounds.mach_max;
        const auto spec = derive_arrival_spec(sc.problem, sc.baseline, native, so, d);
        REQUIRE(spec);
        const nlp::WarmStart guess = guess_from_trajectory(sc.problem, *spec, native);
        ArrivalOptions ao;
        ao.refine_rounds = 1;
        const NlpResult r = solve_arrival(sc.problem, sc.baseline, *spec, guess, false, NlpSettings{}, ao, &native);
        INFO(r.reason);
        REQUIRE(r.outcome == NlpOutcome::Verified);
        REQUIRE(r.replay);
        CHECK(r.replay->accepted);
    }

    SECTION("unsupported_result and empty ArrivalSpec return immediately and preserve verified fallback") {
        SpecOptions so;
        so.start_time = -5.0;
        Diagnostics d;
        CHECK_FALSE(derive_arrival_spec(s.sc.problem, s.native.best, s.dense, so, d));
        const NlpResult ur = unsupported_result(d, {}, &s.native.trajectory);
        CHECK(ur.outcome == NlpOutcome::Unsupported);
        CHECK(ur.fallback);
        CHECK_FALSE(ur.improved);
        CHECK(ur.wall_time < 1.0);
        CHECK(ur.rounds.empty());
        CHECK(ur.trajectory.feasible());
        // Empty spec passed directly to solve_arrival fails immediately without Ipopt.
        const NlpResult er = solve_arrival(s.sc.problem, s.native.best, ArrivalSpec{}, nlp::WarmStart{}, false,
                                           NlpSettings{}, {}, &s.native.trajectory);
        CHECK(er.outcome == NlpOutcome::Failed);
        CHECK(er.fallback);
        CHECK(er.wall_time < 1.0);
        CHECK(er.rounds.empty());
    }
}

TEST_CASE("Climb starts verify across mid-climb to cruise, short hop, climb-only gate, and low-altitude t=0",
          "[nlp][casadi][solve][start][climb][.slow]") {
    auto solve_scenario_starts = [](const char* scenario_json, const std::vector<double>& fracs) {
        Diagnostics ld;
        auto sc = parse_scenario_json(scenario_json, ".", ld);
        INFO(ld.to_string());
        REQUIRE(sc);
        const OptimizationResult nat = optimize(sc->problem, sc->baseline, test::quick_optimizer(sc->optimizer));
        REQUIRE(nat.outcome == OptimizationOutcome::VerifiedFeasible);
        SimSettings rs = sc->optimizer.rollout;
        rs.record_samples = true;
        rs.sample_interval = 1.0;
        const Trajectory dense = simulate(sc->problem, nat.best, rs);
        REQUIRE(dense.reached_gate());

        double hp0 = dense.samples.front().pressure_altitude;
        double hp_top = hp0;
        double t_top = 0.0;
        for (const TrajectorySample& s : dense.samples) {
            if (s.pressure_altitude > hp_top) {
                hp_top = s.pressure_altitude;
                t_top = s.t;
            }
            if (s.mode == VerticalMode::Cruise &&
                std::abs(s.pressure_altitude - nat.best.cruise_pressure_altitude) <= 15.0 * units::ft &&
                std::abs(s.gamma_deg) <= 0.5) {
                hp_top = std::max(hp_top, nat.best.cruise_pressure_altitude);
                t_top = s.t;
                break;
            }
        }

        for (double frac : fracs) {
            double t0 = 0.0;
            if (frac > 0.0) {
                const double target_hp = hp0 + frac * (hp_top - hp0);
                for (std::size_t i = 1; i < dense.samples.size(); ++i) {
                    const TrajectorySample& a = dense.samples[i - 1];
                    const TrajectorySample& b = dense.samples[i];
                    if (b.t > t_top + 1e-6) break;
                    if (a.pressure_altitude <= target_hp && b.pressure_altitude > target_hp) {
                        t0 = a.t + (target_hp - a.pressure_altitude) / (b.pressure_altitude - a.pressure_altitude) *
                                       (b.t - a.t);
                        break;
                    }
                }
            }
            SpecOptions so;
            so.start_time = t0;
            so.cruise_mach_lo = sc->optimizer.bounds.mach_min;
            so.cruise_mach_hi = sc->optimizer.bounds.mach_max;
            Diagnostics d;
            const auto spec = derive_arrival_spec(sc->problem, nat.best, dense, so, d);
            INFO("frac=" << frac << " t0=" << t0 << " " << d.to_string());
            REQUIRE(spec);
            CHECK(spec->phases[0].kind == PhaseKind::Climb);
            const nlp::WarmStart guess = guess_from_trajectory(sc->problem, *spec, dense);
            ArrivalOptions ao;
            ao.refine_rounds = 1;
            const NlpResult r =
                solve_arrival(sc->problem, nat.best, *spec, guess, false, NlpSettings{}, ao, &nat.trajectory);
            INFO("frac=" << frac << " t0=" << t0 << " " << r.reason);
            REQUIRE(r.outcome == NlpOutcome::Verified);
            REQUIRE(r.replay);
            CHECK(r.replay->accepted);
        }
    };

    SECTION("t=0 low-altitude climb and mid-climb through climb ceiling to cruise gate") {
        const char* json = R"({
          "schema": "strangetide.scenario/1",
          "name": "climb to cruise casadi test",
          "epoch": "2026-11-27T06:00:00Z",
          "aircraft": "synthetic",
          "qnh": "1010 hPa",
          "route": {"legs": [
            {"fix": "SYNG", "position": "11.4, 104.6"},
            {"fix": "CLB1", "position": "11.6, 105.4", "altitude": "at or below FL150"},
            {"fix": "SYNB", "position": "11.4, 107.4"},
            {"fix": "SYNA", "position": "13.4, 109.4"}
          ]},
          "initial": {"altitude": "5000 ft", "speed": "240 kt", "vertical_speed": "+2000 fpm"},
          "end": "SYNA"
        })";
        solve_scenario_starts(json, {0.0, 0.5});
    }

    SECTION("short hop climb straight into descent with no cruise level") {
        const char* json = R"({
          "schema": "strangetide.scenario/1",
          "name": "short hop casadi test",
          "epoch": "2026-11-27T06:00:00Z",
          "aircraft": "synthetic",
          "qnh": "1010 hPa",
          "transition_altitude": "11000 ft",
          "weather": {
            "msl_pressure": "1010 hPa",
            "isa_deviation": "5 K",
            "wind": [
              {"altitude": "0 ft", "from": "250", "speed": "10 kt"},
              {"altitude": "20000 ft", "from": "260", "speed": "25 kt"}
            ]
          },
          "route": {"legs": [
            {"fix": "HOP0", "position": "10.80, 106.65"},
            {"fix": "HOP1", "position": "11.50, 107.35", "altitude": "at or above 10000 ft"},
            {"fix": "HOP2", "position": "12.05, 107.90", "corridor": "1 NM"}
          ]},
          "initial": {"position": "HOP0", "altitude": "3000 ft", "speed": "240 kt", "vertical_speed": "+2000 fpm",
                      "zero_fuel_mass": "56 t", "fuel": "4 t", "flap": "0"},
          "profile": {"cruise_altitude": "FL250", "climb_cas": "280 kt"},
          "end": {"fix": "HOP2", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt",
                  "flap": "FULL", "gear_down": true}
        })";
        solve_scenario_starts(json, {0.0, 0.5});
    }

    SECTION("departure climb ending mid-climb at a SID fix") {
        const char* json = R"({
          "schema": "strangetide.scenario/1",
          "name": "climb gate casadi test",
          "epoch": "2026-11-27T06:00:00Z",
          "aircraft": "synthetic",
          "qnh": "1010 hPa",
          "transition_altitude": "11000 ft",
          "weather": {
            "msl_pressure": "1010 hPa",
            "isa_deviation": "5 K",
            "wind": [
              {"altitude": "0 ft", "from": "220", "speed": "10 kt"},
              {"altitude": "20000 ft", "from": "250", "speed": "25 kt"}
            ]
          },
          "route": {"legs": [
            {"fix": "DEP0", "position": "10.82, 106.67"},
            {"fix": "CLB1", "position": "11.02, 106.92", "altitude": "at or above 5000 ft", "speed": "at or below 245 kt"},
            {"fix": "CLB2", "position": "11.22, 107.18"}
          ]},
          "initial": {"position": "DEP0", "altitude": "1500 ft", "speed": "220 kt", "vertical_speed": "+2000 fpm",
                      "zero_fuel_mass": "56 t", "fuel": "4 t", "flap": "0"},
          "profile": {"cruise_altitude": "FL350", "climb_cas": "280 kt"},
          "end": {"fix": "CLB2", "altitude": "at or above 11000 ft"}
        })";
        solve_scenario_starts(json, {0.0, 0.5});
    }
}

#if defined(_WIN32) && defined(__GNUC__)
namespace {
int g_handler_calls = 0;
void counting_handler() {
    ++g_handler_calls;
    std::set_new_handler(nullptr);  // the next failure throws
}
void* volatile g_sink = nullptr;
}  // namespace

TEST_CASE("MSVCRT heap bridge: new_handler loop, nothrow and aligned forms", "[nlp][runtime]") {
    constexpr std::size_t huge = std::size_t{1} << 62;
    g_handler_calls = 0;
    const std::new_handler old = std::set_new_handler(counting_handler);
    bool threw = false;
    try {
        g_sink = ::operator new(huge);
    } catch (const std::bad_alloc&) {
        threw = true;
    }
    std::set_new_handler(old);
    CHECK(threw);
    CHECK(g_handler_calls == 1);  // the C++ allocation loop consults the handler
    g_sink = ::operator new(huge, std::nothrow);
    CHECK(g_sink == nullptr);
    g_sink = ::operator new(huge, std::align_val_t{64}, std::nothrow);
    CHECK(g_sink == nullptr);
    void* a = ::operator new(256, std::align_val_t{64}, std::nothrow);
    REQUIRE(a != nullptr);
    CHECK(reinterpret_cast<std::uintptr_t>(a) % 64 == 0);
    ::operator delete(a, std::align_val_t{64}, std::nothrow);
    // C++ allocations are MSVCRT heap blocks: MSVCRT's own free releases them.
    using Free = void (*)(void*);
    const auto msvcrt_free =
        reinterpret_cast<Free>(reinterpret_cast<void*>(GetProcAddress(GetModuleHandleA("msvcrt.dll"), "free")));
    REQUIRE(msvcrt_free != nullptr);
    msvcrt_free(::operator new(100));
}
#endif
