// CasADi/Ipopt sparse-NLP tests (milestone 5). Built only with
// -DSTRANGETIDE_WITH_CASADI=ON (executable strangetide_nlp_tests, ctest
// nlp_casadi_tests); the CasADi-free parts are in tests/test_nlp_support.cpp.

#include <random>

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
            e.h_msl, e.n, e.thrust, e.ff, e.temp};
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
        x.spec = *derive_arrival_spec(x.sc.problem, x.native.best, x.dense, SpecOptions{}, d);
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
    CHECK_THAT(warm.objective, WithinAbs(cold.objective, 0.05));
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
