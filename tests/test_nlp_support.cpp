// CasADi-free parts of the sparse-NLP backend (milestone 5): smooth surrogates,
// the reduced model against the native stage functions, the phase sequence and
// the warm-start splicing logic. These run in every toolchain.

#include <cmath>

#include "strangetide/nlp/initial_guess.hpp"
#include "strangetide/nlp/replay.hpp"
#include "strangetide/nlp/smooth_table.hpp"
#include "test_helpers.hpp"

using namespace strangetide;
using namespace strangetide::nlp;

namespace {

double f2(double x, double y) { return std::sin(x) + x * y * y; }

// A first-build native trajectory with dense samples (the NLP's initial guess source).
struct FirstBuild {
    Scenario sc;
    Trajectory native;
};

const FirstBuild& first_build() {
    static const FirstBuild fb = [] {
        FirstBuild f{make_first_build_scenario(40.0), {}};
        SimSettings s = f.sc.optimizer.rollout;
        s.record_samples = true;
        s.sample_interval = 2.0;
        f.native = simulate(f.sc.problem, f.sc.baseline, s);
        return f;
    }();
    return fb;
}

}  // namespace

TEST_CASE("Smooth table interpolates its data; derivative tables are exact", "[nlp][surrogate]") {
    std::vector<double> xs, ys, v;
    for (int i = 0; i <= 10; ++i) xs.push_back(0.2 * i);
    for (int j = 0; j <= 7; ++j) ys.push_back(-1.0 + 0.3 * j * j / 7.0 + 0.1 * j);  // non-uniform
    for (double x : xs) {
        for (double y : ys) v.push_back(f2(x, y));
    }
    const SmoothTable t = SmoothTable::fit("f2", {xs, ys}, v);
    double max_node = 0, max_mid = 0;
    for (std::size_t i = 0; i < xs.size(); ++i) {
        for (std::size_t j = 0; j < ys.size(); ++j) {
            const double p[2] = {xs[i], ys[j]};
            max_node = std::max(max_node, std::abs(t.eval1(p) - v[i * ys.size() + j]));
            if (i + 1 < xs.size() && j + 1 < ys.size()) {
                const double q[2] = {0.5 * (xs[i] + xs[i + 1]), 0.5 * (ys[j] + ys[j + 1])};
                max_mid = std::max(max_mid, std::abs(t.eval1(q) - f2(q[0], q[1])));
            }
        }
    }
    CHECK(max_node < 1e-10);
    CHECK(max_mid < 2e-3);
    // The derivative table equals central differences of the spline itself.
    const SmoothTable dx = t.derivative(0), dy = t.derivative(1);
    for (double x : {0.13, 0.77, 1.91}) {
        for (double y : {-0.95, -0.2, 0.61}) {
            const double h = 1e-6;
            const double pp[2] = {x + h, y}, pm[2] = {x - h, y}, qp[2] = {x, y + h}, qm[2] = {x, y - h}, p[2] = {x, y};
            CHECK_THAT(dx.eval1(p), WithinAbs((t.eval1(pp) - t.eval1(pm)) / (2 * h), 1e-6));
            CHECK_THAT(dy.eval1(p), WithinAbs((t.eval1(qp) - t.eval1(qm)) / (2 * h), 1e-6));
        }
    }
    // Padding: finite near the edge, and reported as outside the data domain.
    const double out[2] = {2.1, -1.05};
    double val = 0;
    bool ood = false;
    t.eval(out, std::span<double>(&val, 1), &ood);
    CHECK(std::isfinite(val));
    CHECK(ood);
}

TEST_CASE("Smooth table on a long, strongly non-uniform axis reproduces linear data", "[nlp][surrogate]") {
    // A route station grid: 1 NM spacing in turns, growing to 10 NM on legs (SGN-HAN has ~200 points).
    std::vector<double> s{0.0};
    for (int block = 0; block < 12; ++block) {
        for (int i = 0; i < 6; ++i) s.push_back(s.back() + 1852.0);           // a turn
        for (double h = 1.5; h < 10.0; h += 0.5) s.push_back(s.back() + h * 1852.0);  // spacing grows
    }
    s.push_back(s.back() + 6.16 * 1852.0);
    const std::vector<double> h = {0.0, 1000.0, 2000.0, 3000.0, 4000.0};
    std::vector<double> v;
    for (double x : s) {
        for (double y : h) {
            v.push_back(288.0 - 0.0065 * y);  // constant along s
            v.push_back(1e-5 * x + y);         // linear
        }
    }
    const SmoothTable t = SmoothTable::fit("long", {s, h}, v, 2);
    double worst0 = 0, worst1 = 0;
    for (std::size_t i = 0; i + 1 < s.size(); ++i) {
        for (double f : {0.25, 0.5, 0.75}) {
            const double x = s[i] + f * (s[i + 1] - s[i]);
            const double p[2] = {x, 1500.0};
            double out[2];
            t.eval(p, out);
            worst0 = std::max(worst0, std::abs(out[0] - (288.0 - 0.0065 * 1500.0)));
            worst1 = std::max(worst1, std::abs(out[1] - (1e-5 * x + 1500.0)));
        }
    }
    INFO("points " << s.size());
    CHECK(worst0 < 1e-8);
    CHECK(worst1 < 1e-8);

    // The end of the SGN-HAN station grid (spacing growing x1.5 per point to the gate).
    std::vector<double> g;
    for (int i = 0; i <= 30; ++i) g.push_back(708.1558 * 1852.0 + i * 1852.0);
    for (double x : {739.5786, 741.7127, 744.9139, 751.0736}) g.push_back(x * 1852.0);
    std::vector<double> c;
    for (std::size_t i = 0; i < g.size(); ++i) c.push_back(292.081);
    for (int pad : {0, 2}) {
        const SmoothTable t2 = SmoothTable::fit("end", {g}, c, 1, pad);
        double worst2 = 0;
        std::string where;
        for (double x : g) {
            const double p[1] = {x};
            const double e = std::abs(t2.eval1(p) - 292.081);
            if (e > 1e-8) where += std::to_string(x / 1852.0) + ":" + std::to_string(e) + " ";
            worst2 = std::max(worst2, e);
        }
        INFO("pad " << pad << " bad points " << where);
        CHECK(worst2 < 1e-8);
    }
}

TEST_CASE("Aircraft table surrogates keep positivity and monotonicity", "[nlp][surrogate]") {
    const AircraftModel ac = make_synthetic_twinjet();
    Diagnostics d;
    const SmoothTable ff = SmoothTable::from_table(ac.engines.fuel_flow);
    const SmoothCheck c = check_surrogate(ff, ac.engines.fuel_flow, 2, false, 3, &d);
    INFO(c.note);
    CHECK(c.max_abs_error < 1e-9);
    CHECK(c.monotone);
    CHECK(c.max_rel_deviation < 0.02);
    const SmoothCheck ci = check_surrogate(SmoothTable::from_table(ac.engines.idle_thrust), ac.engines.idle_thrust, -1, true,
                                           4, &d);
    CHECK(ci.positive);
    CHECK_FALSE(d.has_errors());
}

TEST_CASE("Smooth reduced model agrees with the native stage functions", "[nlp][model]") {
    const FirstBuild& fb = first_build();
    const Problem& P = fb.sc.problem;
    Diagnostics d;
    const Surrogates sg = build_surrogates(P, 0.0, P.route.length(), -600.0, 5000.0, SurrogateOptions{}, d);
    INFO(sg.note);
    CHECK(sg.max_wind_error < 0.3);
    CHECK(sg.max_temp_error < 0.05);
    CHECK(sg.max_p_rel_error < 1e-4);
    const ModelConstants K = make_model_constants(P.aircraft);
    struct Case {
        double t, s, h, V, m, gamma, eta, sb, flap, gear;
    };
    const Case cases[] = {
        {300.0, 40 * units::nm, 10668.0, 231.0, 63800, 0.0, 0.45, 0.0, 0, 0},           // cruise
        {2200.0, 250 * units::nm, 6000.0, 190.0, 63000, -2.5 * units::deg, 0.0, 0.0, 0, 0},  // idle descent
        {2400.0, 300 * units::nm, 3500.0, 150.0, 62900, -3.0 * units::deg, 0.0, 0.6, 0, 0},  // with speedbrake
        {2800.0, 328 * units::nm, 1500.0, 95.0, 62700, -3.0 * units::deg, 0.2, 0.0, 2, 1},   // F2, gear down
    };
    for (const Case& c : cases) {
        const NlpX x = {c.s, c.h, c.V, c.m};
        const NlpU u = {c.gamma, c.eta, c.sb};
        const PhaseConfig cfg = make_phase_config(P.aircraft, c.flap, c.flap, c.gear, c.gear);
        const StageEval<double> e = smooth_stage(sg, K, x, u, c.t, 0.0, cfg);
        NativeStage ns;
        native_stage(P, c.t, x, u, c.flap, c.gear, ns);
        INFO("case t=" << c.t);
        CHECK_FALSE(ns.out_of_domain);
        CHECK_THAT(e.sdot, WithinAbs(ns.xdot[kS], 0.05));
        CHECK_THAT(e.hdot, WithinAbs(ns.xdot[kHe], 0.01));
        CHECK_THAT(e.vdot, WithinAbs(ns.xdot[kV], 3e-3));
        CHECK_THAT(e.mdot, WithinRel(ns.xdot[kM], 0.01));
        CHECK_THAT(e.cas, WithinAbs(ns.ctx.air.cas, 0.01));
        CHECK_THAT(e.mach, WithinAbs(ns.ctx.air.mach, 1e-4));
        CHECK_THAT(e.hp, WithinAbs(ns.ctx.air.pressure_altitude, 1.0));
    }
}

TEST_CASE("Phase sequence of the first-build arrival", "[nlp][phases]") {
    const FirstBuild& fb = first_build();
    REQUIRE(fb.native.reached_gate());
    Diagnostics d;
    const auto spec = derive_arrival_spec(fb.sc.problem, fb.sc.baseline, fb.native, SpecOptions{}, d);
    INFO(d.to_string());
    REQUIRE(spec);
    std::string ids;
    for (const PhaseSpec& p : spec->phases) ids += p.id + " ";
    INFO(ids);
    REQUIRE(spec->phases.size() >= 8);
    CHECK(spec->phases[0].id == "cruise[START>SYNB]");
    CHECK(spec->phases[0].end == PhaseSpec::End::Station);
    bool rta = false;
    for (const WindowSpec& w : spec->phases[0].end_windows) rta = rta || w.id == "rta.SYN SYNB";
    CHECK(rta);
    CHECK(spec->phases[1].id == "cruise[SYNB>TOD]");
    CHECK(spec->phases[2].id.rfind("descent[TOD>", 0) == 0);
    // The 10,000 ft speed-limit capture is an event; the limit applies after it.
    std::size_t cap = 0;
    while (cap < spec->phases.size() && spec->phases[cap].to != "10000ft") ++cap;
    REQUIRE(cap + 1 < spec->phases.size());
    CHECK(spec->phases[cap].end == PhaseSpec::End::BaroAltitude);
    auto has_cap = [](const PhaseSpec& p, const std::string& id) {
        for (const SpeedCapSpec& c : p.caps) {
            if (c.id == id) return true;
        }
        return false;
    };
    CHECK_FALSE(has_cap(spec->phases[cap], "speed_limit"));
    CHECK(has_cap(spec->phases[cap + 1], "speed_limit"));
    CHECK(has_cap(spec->phases.back(), "vfe"));
    CHECK(has_cap(spec->phases.back(), "vle"));
    CHECK(has_cap(spec->phases[0], "cruise_mach"));
    const PhaseSpec& last = spec->phases.back();
    CHECK(last.gate);
    CHECK(last.config.flap_b == 4.0);
    CHECK(last.config.gear_b == 1.0);
    bool gate_alt = false, gate_spd = false;
    for (const WindowSpec& w : last.end_windows) {
        gate_alt = gate_alt || w.id == "gate.altitude";
        gate_spd = gate_spd || w.id == "gate.speed";
    }
    CHECK(gate_alt);
    CHECK(gate_spd);
    int transits = 0;
    for (const PhaseSpec& p : spec->phases) {
        if (p.kind == PhaseKind::Transit) {
            ++transits;
            CHECK(p.duration_lb == p.duration_ub);
        }
        CHECK(p.anchor_station >= p.s_end_guess - 1.0);
    }
    CHECK(transits == 5);  // F1, F2, GEAR, F3, FULL
    // The primal guess starts at the initial state and matches the native gate time.
    const nlp::WarmStart g = guess_from_trajectory(fb.sc.problem, *spec, fb.native);
    REQUIRE(compatible(g, *spec));
    CHECK(g.phases.front().x.front() == spec->x0);
    CHECK_THAT(g.t_end, WithinAbs(fb.native.t_end, 2.0));
    // Station events carry their own leg: the SYNB fly-by bisector lies on the
    // arc of the next leg, yet replay must check SYNB's RTA there.
    const auto& legs = fb.sc.problem.route.plan().legs;
    REQUIRE(spec->phases[0].end_leg >= 0);
    CHECK(legs[static_cast<std::size_t>(spec->phases[0].end_leg)].fix_ident == "SYNB");
    const NlpReplayReport rp = replay_nlp(fb.sc.problem, fb.sc.baseline, *spec, g);
    CHECK(rp.trajectory.margin("rta.SYN SYNB") != nullptr);
    CHECK(rp.trajectory.margin("gate.altitude") != nullptr);
    CHECK(rp.trajectory.crossings.size() >= 2);
}

TEST_CASE("Warm-start splicing: remesh, matched, filled and dropped phases", "[nlp][warm]") {
    // A synthetic three-phase record with multipliers.
    auto phase = [](const std::string& id, PhaseKind kind, double s0, double s1, int n, double lam) {
        PhaseRecord r;
        r.id = id;
        r.kind = kind;
        r.tau = uniform_mesh(n);
        r.duration = (s1 - s0) / 200.0;
        r.has_duals = true;
        for (int i = 0; i <= n; ++i) {
            const double f = static_cast<double>(i) / n;
            r.x.push_back({s0 + f * (s1 - s0), 10000.0 - 5000.0 * f, 200.0, 60000.0 - 100.0 * f});
            r.lam_x.push_back({0, 0, 0, 0});
        }
        for (int i = 0; i < n; ++i) {
            r.u.push_back({-0.03, 0.1, 0.0});
            r.lam_u.push_back({0, lam, 0});
            r.lam_defect.push_back({lam, 2 * lam, 3 * lam, 4 * lam});
        }
        r.lam_path["vmo"] = std::vector<double>(static_cast<std::size_t>(n) + 1, lam / n);
        r.lam_event["station"] = 7.0;
        r.s_begin = s0;
        r.s_end = s1;
        r.anchor_label = "GATE";
        r.anchor_station = 300000.0;
        return r;
    };
    nlp::WarmStart prev;
    prev.has_duals = true;
    prev.gate_station = 300000.0;
    prev.phases = {phase("cruise[START>A]", PhaseKind::Cruise, 0, 100000, 4, 1.0),
                   phase("cruise[A>TOD]", PhaseKind::Cruise, 100000, 150000, 2, 2.0),
                   phase("descent[TOD>GATE]", PhaseKind::Descent, 150000, 300000, 6, 3.0)};
    prev.phases[0].anchor_label = "A";
    prev.phases[0].anchor_station = 100000.0;
    double t = 0;
    for (PhaseRecord& r : prev.phases) {
        r.t0 = t;
        t += r.duration;
    }

    SECTION("mesh refinement keeps values and re-weights path multipliers") {
        const std::vector<double> fine = uniform_mesh(12);
        const PhaseRecord r = remesh(prev.phases[2], fine);
        REQUIRE(r.x.size() == 13);
        CHECK_THAT(r.x[6][kS], WithinAbs(prev.phases[2].x[3][kS], 1e-9));
        CHECK_THAT(r.lam_defect[11][kV], WithinAbs(9.0, 1e-12));  // costate-like: not scaled
        double sum_old = 0, sum_new = 0;
        for (double v : prev.phases[2].lam_path.at("vmo")) sum_old += v;
        for (double v : r.lam_path.at("vmo")) sum_new += v;
        CHECK_THAT(sum_new, WithinRel(sum_old, 0.05));  // the density is preserved
        CHECK_THAT(r.lam_u[0][kEta], WithinAbs(3.0 * 0.5, 1e-12));  // interval halved
    }

    SECTION("a hold inserted and a waypoint removed") {
        // New structure: the route grew by a 20 km hold at A; A's own phase is
        // unchanged, the descent keeps its distance to the gate.
        ArrivalSpec spec;
        spec.gate_station = 320000.0;
        spec.x0 = prev.phases[0].x[0];
        auto ps = [](const std::string& id, PhaseKind kind, PhaseSpec::End end, double s_end, int n,
                     const std::string& anchor, double anchor_s) {
            PhaseSpec p;
            p.id = id;
            p.kind = kind;
            p.end = end;
            p.end_station = s_end;
            p.tau = uniform_mesh(n);
            p.anchor_label = anchor;
            p.anchor_station = anchor_s;
            p.duration_lb = 0.5;
            p.duration_ub = 1e5;
            return p;
        };
        spec.phases = {ps("cruise[START>A]", PhaseKind::Cruise, PhaseSpec::End::Station, 100000, 4, "A", 100000),
                       ps("hold[A>A/exit]", PhaseKind::Hold, PhaseSpec::End::Station, 120000, 6, "A/exit", 120000),
                       ps("cruise[A/exit>TOD]", PhaseKind::Cruise, PhaseSpec::End::Free, 0, 2, "GATE", 320000),
                       ps("descent[TOD>GATE]", PhaseKind::Descent, PhaseSpec::End::Station, 320000, 8, "GATE", 320000)};
        // Guess (a rollout on the new structure).
        nlp::WarmStart guess;
        guess.gate_station = spec.gate_station;
        double s = 0;
        const double ends[] = {100000, 120000, 170000, 320000};
        for (std::size_t k = 0; k < spec.phases.size(); ++k) {
            PhaseRecord r;
            r.id = spec.phases[k].id;
            r.tau = spec.phases[k].tau;
            const int n = spec.phases[k].intervals();
            for (int i = 0; i <= n; ++i) {
                const double f = static_cast<double>(i) / n;
                r.x.push_back({s + f * (ends[k] - s), 10668.0, 230.0, 60000.0});
            }
            r.u.assign(static_cast<std::size_t>(n), NlpU{0.0, 0.5, 0.0});
            r.duration = (ends[k] - s) / 230.0;
            r.s_begin = s;
            r.s_end = ends[k];
            s = ends[k];
            guess.phases.push_back(r);
        }
        SpliceReport rep;
        const nlp::WarmStart w = splice_warm_start(prev, spec, guess, {}, &rep);
        INFO(rep.summary());
        REQUIRE(compatible(w, spec));
        CHECK(rep.matched.size() == 2);   // cruise[START>A], descent[TOD>GATE]
        CHECK(rep.filled.size() == 2);    // the hold and the renamed cruise
        CHECK(rep.dropped.size() == 1);   // cruise[A>TOD]
        // The hold comes from the rollout segment, with zero duals.
        const PhaseRecord& hold = w.phases[1];
        CHECK_FALSE(hold.has_duals);
        CHECK_THAT(hold.x.back()[kS], WithinAbs(120000.0, 1e-9));
        // The descent keeps its distance to the gate and its multipliers.
        const PhaseRecord& des = w.phases[3];
        CHECK(des.has_duals);
        CHECK_THAT(des.x.back()[kS], WithinAbs(320000.0, 1e-6));
        CHECK_THAT(des.x.front()[kS], WithinAbs(170000.0, 1e-6));
        CHECK_THAT(des.lam_event.at("station"), WithinAbs(7.0, 1e-12));
        CHECK(w.has_duals);
        // Same structure: splicing is the identity on matched phases.
        ArrivalSpec same;
        same.gate_station = prev.gate_station;
        same.x0 = spec.x0;
        same.phases = {ps("cruise[START>A]", PhaseKind::Cruise, PhaseSpec::End::Station, 100000, 4, "A", 100000),
                       ps("cruise[A>TOD]", PhaseKind::Cruise, PhaseSpec::End::Free, 0, 2, "GATE", 300000),
                       ps("descent[TOD>GATE]", PhaseKind::Descent, PhaseSpec::End::Station, 300000, 6, "GATE", 300000)};
        const nlp::WarmStart id = splice_warm_start(prev, same, prev, {}, &rep);
        for (std::size_t k = 0; k < 3; ++k) {
            for (std::size_t i = 0; i < prev.phases[k].x.size(); ++i) {
                CHECK_THAT(id.phases[k].x[i][kS], WithinAbs(prev.phases[k].x[i][kS], 1e-6));
            }
            CHECK_THAT(id.phases[k].duration, WithinAbs(prev.phases[k].duration, 1e-9));
        }
    }
}
