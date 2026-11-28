// CasADi-free parts of the sparse-NLP backend (milestone 5): smooth surrogates,
// the reduced model against the native stage functions, the phase sequence and
// the warm-start splicing logic. These run in every toolchain.

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"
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
    SpecOptions so;
    so.cruise_mach_lo = fb.sc.optimizer.bounds.mach_min;
    so.cruise_mach_hi = fb.sc.optimizer.bounds.mach_max;
    const auto spec = derive_arrival_spec(fb.sc.problem, fb.sc.baseline, fb.native, so, d);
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
        PhaseRecord src = prev.phases[2];
        // An O(1) impulse at the last node (a level-off) and interior state-bound
        // multipliers (densities).
        src.lam_path["vmo"].back() = 5.0;
        for (std::size_t i = 1; i + 1 < src.lam_x.size(); ++i) src.lam_x[i][kV] = 0.6;
        const PhaseRecord r = remesh(src, fine);
        REQUIRE(r.x.size() == 13);
        CHECK_THAT(r.x[6][kS], WithinAbs(prev.phases[2].x[3][kS], 1e-9));
        CHECK_THAT(r.lam_defect[11][kV], WithinAbs(9.0, 1e-12));  // costate-like: not scaled
        // Interior: density x weight (the node weight halves); the end impulse is kept.
        const auto& lam = r.lam_path.at("vmo");
        CHECK_THAT(lam[6], WithinAbs(0.5 * 0.5, 1e-12));
        CHECK_THAT(lam.back(), WithinAbs(5.0, 1e-12));
        CHECK_THAT(lam.front(), WithinAbs(0.5, 1e-12));
        CHECK_THAT(r.lam_x[6][kV], WithinAbs(0.3, 1e-12));  // interior state-bound multiplier re-weighted
        CHECK_THAT(r.lam_u[0][kEta], WithinAbs(3.0 * 0.5, 1e-12));  // interval halved
    }

    SECTION("a matched phase whose span changes scales its multipliers; a new predecessor drops the link") {
        ArrivalSpec spec;
        spec.gate_station = 300000.0;
        spec.x0 = prev.phases[0].x[0];
        PhaseSpec a;
        a.id = "cruise[START>B]";  // new: replaces cruise[START>A] and cruise[A>TOD]
        a.kind = PhaseKind::Cruise;
        a.tau = uniform_mesh(4);
        a.anchor_label = "GATE";
        a.anchor_station = 300000.0;
        a.duration_lb = 0.5;
        a.duration_ub = 1e5;
        a.gamma_min = -0.05;
        a.gamma_max = 0.05;
        PhaseSpec d = a;
        d.id = "descent[TOD>GATE]";
        d.kind = PhaseKind::Descent;
        d.tau = uniform_mesh(6);
        d.end = PhaseSpec::End::Station;
        d.end_station = 300000.0;
        d.gamma_max = 0.0;
        spec.phases = {a, d};
        nlp::WarmStart guess;
        guess.gate_station = spec.gate_station;
        for (const PhaseSpec& p : spec.phases) {
            PhaseRecord r;
            r.id = p.id;
            r.tau = p.tau;
            const double s0 = p.id == a.id ? 0.0 : 200000.0, s1 = p.id == a.id ? 200000.0 : 300000.0;
            for (int i = 0; i <= p.intervals(); ++i) {
                r.x.push_back({s0 + (s1 - s0) * i / p.intervals(), 10668.0, 230.0, 60000.0});
            }
            r.u.assign(static_cast<std::size_t>(p.intervals()), NlpU{0.04, 0.5, 0.3});
            r.duration = (s1 - s0) / 230.0;
            r.s_begin = s0;
            r.s_end = s1;
            guess.phases.push_back(r);
        }
        for (const auto mode : {SpliceOptions::Unmatched::FromGuess, SpliceOptions::Unmatched::DistanceToGate}) {
            SpliceOptions so;
            so.unmatched = mode;
            SpliceReport rep;
            nlp::WarmStart prev2 = prev;
            prev2.phases[2].lam_link = {1.0, 2.0, 3.0, 4.0};
            for (NlpU& u : prev2.phases[2].u) u[kSb] = 0.5;  // a descent with the speedbrake out
            const nlp::WarmStart w = splice_warm_start(prev2, spec, guess, so, &rep);
            INFO(rep.summary());
            REQUIRE(compatible(w, spec));
            CHECK(w.partial);  // a phase filled/remapped: moderate warm options
            const PhaseRecord& des = w.phases[1];
            // Its predecessor is new (zero duals): the linkage multiplier is dropped.
            CHECK(des.lam_link == NlpX{});
            // Span 150 km -> 100 km: duration and the length-proportional multipliers scale by 2/3.
            const double ratio = 100000.0 / 150000.0;
            CHECK_THAT(des.duration, WithinRel(prev.phases[2].duration * ratio, 1e-9));
            CHECK_THAT(des.lam_u[0][kEta], WithinRel(3.0 * ratio, 1e-9));
            CHECK_THAT(des.lam_path.at("vmo")[3], WithinRel(3.0 / 6 * ratio, 1e-9));
            CHECK_THAT(des.lam_defect[2][kV], WithinAbs(9.0, 1e-12));  // costates: not scaled
            CHECK_THAT(des.x.front()[kS], WithinAbs(200000.0, 1e-6));
            if (mode == SpliceOptions::Unmatched::DistanceToGate) {
                // Remapped controls inside the cruise's bounds (none of the descent's speedbrake).
                for (const NlpU& u : w.phases[0].u) CHECK(u[kSb] == 0.0);
            }
        }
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

// ---------------------------------------------------------------------------
// Review-3 regressions (docs/reviews/2026-11-28_gemini_review_3_nlp.md)

namespace {

CompiledRoute recompile_first_build(const FlightPlan& plan) {
    CompileOptions co;  // as make_first_build_scenario
    co.design_ground_speed = 500 * units::kt;
    co.design_bank = 25 * units::deg;
    Diagnostics d;
    auto r = compile_plan(plan, co, d);
    if (!r) throw std::runtime_error("route compile failed: " + d.to_string());
    return std::move(*r);
}

Trajectory dense_rollout(const Problem& p, const ProfileParams& prof, SimSettings s) {
    s.record_samples = true;
    s.sample_interval = 2.0;
    return simulate(p, prof, s);
}

double crossing_time(const Trajectory& t, const std::string& fix) {
    const CrossingRecord* c = t.crossing(fix);
    return c ? c->t : kNaN;
}

}  // namespace

TEST_CASE("Replay objective counts from the NLP start; a fallback flown from earlier is compared spliced",
          "[nlp][acceptance]") {
    const FirstBuild& fb = first_build();
    Problem P = fb.sc.problem;
    P.time_cost = 0.5;
    SpecOptions so;
    so.start_time = 600.0;  // mid-cruise, before SYNB
    Diagnostics d;
    const auto spec = derive_arrival_spec(P, fb.sc.baseline, fb.native, so, d);
    INFO(d.to_string());
    REQUIRE(spec);
    const nlp::WarmStart g = guess_from_trajectory(P, *spec, fb.native);
    const NlpReplayReport rp = replay_nlp(P, fb.sc.baseline, *spec, g);
    CHECK(rp.trajectory.t_start == 600.0);
    CHECK_THAT(rp.trajectory.objective,
               WithinAbs(rp.trajectory.fuel_used + 0.5 * (rp.trajectory.t_end - 600.0) + rp.trajectory.penalty, 1e-9));

    // The fallback: the native flight from t = 0. A candidate that is that same
    // flight from t0 on is no improvement once both are compared over one flight.
    Trajectory fallback = fb.native;
    fallback.objective = fallback.fuel_used + 0.5 * (fallback.t_end - fallback.t_start) + fallback.penalty;
    Trajectory suffix = fb.native;
    const TrajectorySample s0 = sample_at(fb.native, 600.0);
    suffix.t_start = 600.0;
    suffix.mass_start = s0.mass;
    suffix.fuel_used = suffix.mass_start - suffix.mass_end;
    suffix.objective = suffix.fuel_used + 0.5 * (suffix.t_end - 600.0) + suffix.penalty;
    suffix.samples.erase(std::remove_if(suffix.samples.begin(), suffix.samples.end(),
                                        [](const TrajectorySample& s) { return s.t < 600.0; }),
                         suffix.samples.end());
    for (TrajectorySample& s : suffix.samples) s.fuel_used = s0.mass - s.mass;
    // The trap: the partial objective is far below the whole flight's.
    REQUIRE(suffix.objective < fallback.objective - 100.0);
    const FallbackComparison c = compare_with_fallback(P, *spec, suffix, fallback);
    INFO(c.reason);
    CHECK(c.comparable);
    CHECK(c.spliced);
    CHECK_FALSE(c.improved);
    CHECK_THAT(c.candidate_objective, WithinAbs(fallback.objective, 1e-6));
    CHECK(c.trajectory.t_start == 0.0);
    CHECK_THAT(c.tie_tolerance, WithinAbs(std::max(5.0, 0.001 * suffix.fuel_used) + 0.5 * 1.0, 1e-9));
    // A fallback that does not pass through the NLP's initial state is not comparable.
    Trajectory other = fallback;
    for (TrajectorySample& s : other.samples) s.mass -= 50.0;
    const FallbackComparison c2 = compare_with_fallback(P, *spec, suffix, other);
    CHECK_FALSE(c2.comparable);
    CHECK_FALSE(c2.improved);
}

TEST_CASE("An empty spec is rejected, never replayed into a vacuous trajectory", "[nlp][acceptance]") {
    const FirstBuild& fb = first_build();
    const ArrivalSpec empty;
    const nlp::WarmStart none;
    std::string why;
    CHECK_FALSE(compatible(none, empty, &why));
    const NlpReplayReport rp = replay_nlp(fb.sc.problem, fb.sc.baseline, empty, none);
    CHECK_FALSE(rp.accepted);
    CHECK_FALSE(rp.trajectory.feasible());
}

TEST_CASE("An AT speed window is one feasible window (insets collapse)", "[nlp][phases]") {
    const FirstBuild& fb = first_build();
    Problem P = fb.sc.problem;
    P.gate.speed->lower = P.gate.speed->upper = 140 * units::kt;  // AT 140 kt IAS, no tolerance
    Diagnostics d;
    const auto spec = derive_arrival_spec(P, fb.sc.baseline, fb.native, SpecOptions{}, d);
    REQUIRE(spec);
    int n = 0;
    for (const WindowSpec& w : spec->phases.back().end_windows) {
        if (w.id != "gate.speed") continue;
        ++n;
        CHECK(w.lower <= w.upper);
        CHECK_FALSE(w.mach);
        CHECK_THAT(w.lower, WithinAbs(P.aircraft.cas_from_ias(140 * units::kt, spec->phases.back().config.flap_b), 1e-9));
    }
    CHECK(n == 1);
}

TEST_CASE("Persisting speed limits behind a mid-route start reach the NLP and the replay", "[nlp][phases]") {
    const FirstBuild& fb = first_build();
    Problem P = fb.sc.problem;
    FlightPlan plan = P.route.plan();
    for (PlanLeg& l : plan.legs) {
        if (l.fix_ident != "SYNB") continue;
        SpeedWindow w;
        w.upper = 300 * units::kt;
        w.basis = airdata::SpeedBasis::IAS;
        w.published = "at or below 300 kt";
        l.speed = w;
        l.speed_persists = true;
    }
    P.route = recompile_first_build(plan);
    const Trajectory native = dense_rollout(P, fb.sc.baseline, fb.sc.optimizer.rollout);
    REQUIRE(native.reached_gate());
    const double t_synb = crossing_time(native, "SYNB");
    REQUIRE(std::isfinite(t_synb));
    SpecOptions so;
    so.start_time = t_synb + 60.0;  // SYNB is behind the start
    Diagnostics d;
    const auto spec = derive_arrival_spec(P, fb.sc.baseline, native, so, d);
    INFO(d.to_string());
    REQUIRE(spec);
    const std::string id = "procedure.speed_persistence.SYN SYNB";
    for (const PhaseSpec& ph : spec->phases) {
        INFO(ph.id);
        const auto it = std::find_if(ph.caps.begin(), ph.caps.end(), [&](const SpeedCapSpec& c) { return c.id == id; });
        REQUIRE(it != ph.caps.end());
        // The IAS cap converted with this phase's flap calibration (the tighter end).
        const double cas = std::min(P.aircraft.cas_from_ias(300 * units::kt, ph.config.flap_a),
                                    P.aircraft.cas_from_ias(300 * units::kt, ph.config.flap_b));
        CHECK_THAT(it->value + it->backoff, WithinAbs(cas, 1e-9));
    }
    // Replay keeps its own persistence state from the route (not from the phases).
    const nlp::WarmStart g = guess_from_trajectory(P, *spec, native);
    const NlpReplayReport rp = replay_nlp(P, fb.sc.baseline, *spec, g);
    CHECK(rp.trajectory.margin(id) != nullptr);
}

TEST_CASE("Timed (EFC) holds are rejected by the phase derivation", "[nlp][phases]") {
    const FirstBuild& fb = first_build();
    Problem P = fb.sc.problem;
    FlightPlan plan = P.route.plan();
    std::size_t ib = 0;
    while (plan.legs[ib].fix_ident != "SYNB") ++ib;
    PlanLeg hold;
    hold.id = "HOLD SYNB";
    hold.type = LegType::HM;
    hold.fix_ident = "SYNB";
    hold.fix = plan.legs[ib].fix;
    hold.corridor_half_width = plan.legs[ib].corridor_half_width;
    hold.source = "user hold";
    AltitudeWindow hw;
    hw.lower = 34000 * units::ft;
    hw.datum = AltitudeDatum::PressureAltitude;
    hw.altimeter_setting = phys::p0;
    hold.altitude = hw;
    HoldSpec hs;
    hs.inbound_course_deg = geo::inverse(plan.legs[ib - 1].fix, plan.legs[ib].fix).azi2_deg;
    hs.exit = HoldSpec::Exit::Time;
    hs.exit_time = crossing_time(fb.native, "SYNB") + 120.0;
    hs.max_laps = 3;
    hold.hold = hs;
    plan.legs.insert(plan.legs.begin() + static_cast<std::ptrdiff_t>(ib) + 1, hold);
    const int gate_leg0 = static_cast<int>(P.route.plan().legs.size()) - 1;
    const double gate0 = P.route.crossing_for_leg(gate_leg0)->station;
    P.route = recompile_first_build(plan);
    const double gate1 = P.route.crossing_for_leg(static_cast<int>(plan.legs.size()) - 1)->station;
    ProfileParams prof = fb.sc.baseline;
    prof.tod_station += gate1 - gate0;
    prof.decel_station += gate1 - gate0;
    const Trajectory native = dense_rollout(P, prof, fb.sc.optimizer.rollout);
    REQUIRE(native.reached_gate());
    Diagnostics d;
    const auto spec = derive_arrival_spec(P, prof, native, SpecOptions{}, d);
    CHECK_FALSE(spec);
    bool coded = false;
    for (const Diagnostic& x : d.items()) coded = coded || x.code == "nlp.spec.hold_exit";
    CHECK(coded);
}

TEST_CASE("Smooth reduced model: model options, strong crosswind and turns", "[nlp][model]") {
    const FirstBuild& fb = first_build();
    for (const bool flat : {false, true}) {
        Problem P = fb.sc.problem;
        if (flat) {
            P.model.earth_frame_terms = false;
            P.model.gravity_varies_with_height = false;
        }
        Diagnostics d;
        const Surrogates sg = build_surrogates(P, 0.0, P.route.length(), -600.0, 5000.0, SurrogateOptions{}, d);
        const ModelConstants K = make_model_constants(P.aircraft, P.model);
        const PhaseConfig clean = make_phase_config(P.aircraft, 0, 0, 0, 0);
        struct Case {
            double t, s, h, V, m, gamma;
        };
        for (const Case& c : {Case{300.0, 40 * units::nm, 10668.0, 231.0, 63800, 0.0},
                              Case{2200.0, 250 * units::nm, 6000.0, 190.0, 63000, -2.5 * units::deg}}) {
            const NlpX x = {c.s, c.h, c.V, c.m};
            const NlpU u = {c.gamma, 0.3, 0.0};
            const StageEval<double> e = smooth_stage(sg, K, x, u, c.t, 0.0, clean);
            NativeStage ns;
            native_stage(P, c.t, x, u, 0, 0, ns);
            INFO("flat " << flat << " t " << c.t);
            // ModelOptions: the same gravity and frame terms as prepare_stage.
            CHECK_THAT(e.g, WithinAbs(ns.ctx.g, flat ? 1e-12 : 1e-6));
            CHECK_THAT(e.n, WithinAbs(ns.n, 2e-4));
            CHECK_THAT(e.vdot, WithinAbs(ns.xdot[kV], 3e-3));
        }
        if (flat) continue;
        // A crosswind stronger than the horizontal airspeed of a trial iterate:
        // finite, as the native model (crab limited the same way).
        {
            const NlpX x = {40 * units::nm, 10668.0, 8.0, 63800};
            const NlpU u = {0.0, 0.3, 0.0};
            const StageEval<double> e = smooth_stage(sg, K, x, u, 300.0, 0.0, clean);
            NativeStage ns;
            native_stage(P, 300.0, x, u, 0, 0, ns);
            REQUIRE(std::abs(e.w_cross) > 0.9 * x[kV]);
            CHECK(std::isfinite(e.sdot));
            CHECK(std::isfinite(e.vdot));
            CHECK_THAT(e.sdot, WithinAbs(ns.xdot[kS], 0.05));
        }
        // In the SYNB fly-by: both models fly the coordinated turn (banked load).
        {
            const RouteSegment* arc = nullptr;
            for (const RouteSegment& seg : P.route.segments()) {
                if (seg.kind == SegmentKind::Arc) arc = &seg;
            }
            REQUIRE(arc);
            const NlpX x = {0.5 * (arc->s_start + arc->s_end), 10668.0, 228.0, 63300};
            const NlpU u = {0.0, 0.5, 0.0};
            const StageEval<double> e = smooth_stage(sg, K, x, u, 1400.0, 0.0, clean);
            NativeStage ns;
            native_stage(P, 1400.0, x, u, 0, 0, ns);
            INFO("bank " << ns.ctx.bank / units::deg << " deg, smooth turn load " << e.turn_load);
            CHECK(std::abs(ns.ctx.bank) > 5 * units::deg);
            CHECK(e.turn_load > 1.01);
            CHECK_THAT(e.turn_load, WithinRel(1.0 / std::cos(ns.ctx.bank), 0.01));
            CHECK_THAT(e.n, WithinRel(ns.n, 0.01));
        }
    }
}

TEST_CASE("Barometric altitude is the standard atmosphere's on both sides of 11 km", "[nlp][model]") {
    const double setting = 1010.0 * units::hpa;
    for (double h : {3000.0, 10900.0, 11100.0, 12500.0, 15000.0}) {
        const double p = atmosphere::pressure_at_baro_altitude(h, setting);
        INFO("h " << h);
        CHECK_THAT(baro_altitude_std<DoubleMath>(p, setting), WithinAbs(atmosphere::baro_altitude(p, setting), 0.01));
    }
}

TEST_CASE("Weather surrogate resolves the tropopause kink (the SGN-HAN cruise temperature bias)", "[nlp][surrogate]") {
    // FL350 a few tens of metres below the tropopause: the 11 km lapse break sits
    // inside one 250 m height cell of a uniform grid, where a cubic interpolant
    // rings (+0.196 K at the SGN-HAN cruise height before the fix).
    const FirstBuild& fb = first_build();
    const Problem& P = fb.sc.problem;
    double worst[2] = {0, 0};
    for (const bool cluster : {false, true}) {
        SurrogateOptions o;
        o.cluster_kinks = cluster;
        Diagnostics d;
        const Surrogates sg = build_surrogates(P, 0.0, P.route.length(), -600.0, 5000.0, o, d);
        const double s = 40 * units::nm;
        const PathPoint pp = P.route.point_at(s);
        for (double h = 10700.0; h <= 11300.0; h += 5.0) {
            WeatherSample ws;
            P.weather->sample(P.epoch_unix + 300.0, pp.position.lat_deg * units::deg, pp.position.lon_deg * units::deg, h, ws);
            double f[kWeatherFields];
            SmoothLookup{&sg}.weather(s, h, 300.0, f);
            worst[cluster ? 1 : 0] = std::max(worst[cluster ? 1 : 0], std::abs(f[kTemp] - ws.ambient.T));
        }
        INFO(sg.note);
        if (cluster) CHECK(sg.note.find("(0 slope kinks") == std::string::npos);
    }
    INFO("uniform " << worst[0] << " K, clustered " << worst[1] << " K");
    CHECK(worst[0] > 0.05);  // the uniform grid's ringing at the kink
    CHECK(worst[1] < 0.02);
    CHECK(worst[1] < 0.25 * worst[0]);
}

TEST_CASE("Surrogate checks sample between the dense interpolation nodes", "[nlp][surrogate]") {
    const FirstBuild& fb = first_build();
    Diagnostics d;
    const Surrogates sg = build_surrogates(fb.sc.problem, 0.0, fb.sc.problem.route.length(), -600.0, 5000.0,
                                           SurrogateOptions{}, d);
    INFO(d.to_string());
    CHECK_FALSE(d.has_errors());  // positivity of every engine table, fuel flow included
    REQUIRE(sg.checks.size() == 4);
    for (const SmoothCheck& c : sg.checks) {
        INFO(c.name << ": " << c.note);
        // Samples on the dense nodes would show no deviation at all.
        CHECK(c.max_abs_deviation > 0.0);
        CHECK(c.positive);
    }
}

TEST_CASE("Mesh refinement splits intervals longer than the phase's limit", "[nlp][mesh]") {
    ArrivalSpec spec;
    PhaseSpec p;
    p.id = "config F1[F1>F2]";
    p.kind = PhaseKind::Config;
    p.tau = uniform_mesh(2);
    p.max_interval = 30.0;
    spec.phases = {p};
    nlp::WarmStart sol;
    PhaseRecord r;
    r.id = p.id;
    r.tau = p.tau;
    r.duration = 450.0;  // 225 s per interval
    sol.phases = {r};
    const std::vector<std::vector<double>> err = {{0.0, 0.0}};
    ArrivalSpec a = spec;
    CHECK(refine_mesh(a, err, 64) == 0);  // without the durations: errors only
    CHECK(refine_mesh(a, err, 64, &sol) == 2);
    CHECK(a.phases[0].intervals() == 4);
    // A NaN error splits too (never read as accurate).
    ArrivalSpec b = spec;
    CHECK(refine_mesh(b, {{kNaN, 0.0}}, 64) == 1);
}

TEST_CASE("Phase derivation handles clean gates, low-altitude/capped cruise, level windows and climb capture",
          "[nlp][phases]") {
    const FirstBuild& fb = first_build();
    auto has_cap = [](const PhaseSpec& p, const std::string& id) {
        for (const SpeedCapSpec& c : p.caps) {
            if (c.id == id) return true;
        }
        return false;
    };

    SECTION("no configuration transits when the gate is clean even if config_sequences is populated") {
        Problem P = fb.sc.problem;
        REQUIRE_FALSE(P.config_sequences.empty());
        P.gate.min_flap_detent = 0;
        P.gate.gear_down = false;
        P.gate.speed = SpeedWindow{};
        P.gate.speed->lower = 200 * units::kt;
        P.gate.speed->upper = 250 * units::kt;
        P.gate.speed->basis = airdata::SpeedBasis::IAS;
        ProfileParams prof = fb.sc.baseline;
        prof.decel_station = P.route.length() + 100.0 * units::nm;
        const Trajectory native = dense_rollout(P, prof, fb.sc.optimizer.rollout);
        REQUIRE(native.reached_gate());
        Diagnostics d;
        const auto spec = derive_arrival_spec(P, prof, native, SpecOptions{}, d);
        INFO(d.to_string());
        REQUIRE(spec);
        for (const PhaseSpec& ph : spec->phases) {
            CHECK(ph.kind != PhaseKind::Transit);
            CHECK(ph.kind != PhaseKind::Config);
            CHECK_FALSE(has_cap(ph, "vfe"));
        }
    }

    SECTION("cruise_mach_min is dropped when infeasible against schedule, caps or fix speed windows") {
        Problem P = fb.sc.problem;
        FlightPlan plan = P.route.plan();
        for (PlanLeg& l : plan.legs) {
            if (l.fix_ident != "SYNB") continue;
            SpeedWindow sw;
            sw.upper = 270 * units::kt;  // below M0.74 (~316 kt) at FL240
            sw.basis = airdata::SpeedBasis::IAS;
            sw.published = "at or below 270 kt";
            l.speed = sw;
            AltitudeWindow aw;
            aw.upper = 24000 * units::ft;  // equal to cruise level: must not be inset below FL240
            aw.datum = AltitudeDatum::PressureAltitude;
            aw.altimeter_setting = phys::p0;
            l.altitude = aw;
            l.rta.reset();
        }
        P.route = recompile_first_build(plan);
        P.initial.altitude = 24000 * units::ft;
        P.initial.speed = 270 * units::kt;
        P.initial.speed_basis = airdata::SpeedBasis::IAS;
        ProfileParams prof = fb.sc.baseline;
        prof.cruise_pressure_altitude = 24000 * units::ft;
        prof.cruise_mach = 0.68;
        prof.tod_station = 240 * units::nm;
        const Trajectory native = dense_rollout(P, prof, fb.sc.optimizer.rollout);
        REQUIRE(native.reached_gate());
        SpecOptions so;
        so.cruise_mach_lo = 0.74;
        so.cruise_mach_hi = 0.80;
        Diagnostics d;
        const auto spec = derive_arrival_spec(P, prof, native, so, d);
        INFO(d.to_string());
        REQUIRE(spec);
        REQUIRE(spec->phases.size() >= 2);
        CHECK(spec->phases[0].id == "cruise[START>SYNB]");
        CHECK(has_cap(spec->phases[0], "cruise_mach"));
        CHECK_FALSE(has_cap(spec->phases[0], "cruise_mach_min"));
        CHECK_FALSE(has_cap(spec->phases[1], "cruise_mach_min"));
        bool found_alt = false;
        for (const WindowSpec& w : spec->phases[0].end_windows) {
            if (w.id != "alt.SYN SYNB") continue;
            found_alt = true;
            CHECK(w.upper >= prof.cruise_pressure_altitude);
        }
        CHECK(found_alt);
    }

    SECTION("climb-to-cruise advances the NLP start past level capture until settled") {
        Problem P = fb.sc.problem;
        P.initial.altitude = 15000 * units::ft;
        P.initial.speed = 280 * units::kt;
        P.initial.speed_basis = airdata::SpeedBasis::IAS;
        ProfileParams prof = fb.sc.baseline;
        prof.cruise_pressure_altitude = 35000 * units::ft;
        const Trajectory native = dense_rollout(P, prof, fb.sc.optimizer.rollout);
        REQUIRE(native.reached_gate());
        double t_capture = kNaN;
        for (const EventRecord& e : native.events) {
            if (e.kind == "mode" && e.detail.rfind("CRUISE", 0) == 0) {
                t_capture = e.t;
                break;
            }
        }
        REQUIRE(std::isfinite(t_capture));
        SpecOptions so;
        so.start_time = kNaN;  // auto-start at first cruise capture
        Diagnostics d;
        const auto spec = derive_arrival_spec(P, prof, native, so, d);
        INFO(d.to_string());
        REQUIRE(spec);
        CHECK(spec->t0 > t_capture);
        const TrajectorySample s0 = sample_at(native, spec->t0);
        CHECK(std::abs(s0.pressure_altitude - prof.cruise_pressure_altitude) <= 10.0 * units::ft + 1e-6);
        CHECK(std::abs(s0.gamma_deg) <= 0.25 + 1e-6);
    }
}

TEST_CASE("Soft constraints: phase flags, replay slack agreement, and class-0 vs class-1 fallback ranking",
          "[nlp][acceptance]") {
    const FirstBuild& fb = first_build();

    SECTION("derive_arrival_spec marks soft windows and persisting caps according to Problem::soft") {
        Problem P = fb.sc.problem;
        P.soft.time = true;
        P.soft.altitude = true;
        P.soft.speed = true;
        Diagnostics d;
        const auto spec = derive_arrival_spec(P, fb.sc.baseline, fb.native, SpecOptions{}, d);
        REQUIRE(spec);
        bool saw_rta = false, saw_gate_alt = false, saw_gate_spd = false;
        for (const PhaseSpec& ph : spec->phases) {
            for (const WindowSpec& w : ph.end_windows) {
                CHECK(w.soft);
                if (w.id == "rta.SYN SYNB") saw_rta = true;
                if (w.id == "gate.altitude") saw_gate_alt = true;
                if (w.id == "gate.speed") saw_gate_spd = true;
            }
        }
        CHECK(saw_rta);
        CHECK(saw_gate_alt);
        CHECK(saw_gate_spd);
    }

    SECTION("compare_with_fallback ranks zero-slack (class 0) strictly ahead of slack (class 1)") {
        Problem P = fb.sc.problem;
        P.soft.time = true;
        Diagnostics d;
        const auto spec = derive_arrival_spec(P, fb.sc.baseline, fb.native, SpecOptions{}, d);
        REQUIRE(spec);
        Trajectory met = fb.native;
        met.objective = 2000.0;
        Trajectory slack = fb.native;
        MarginRecord m;
        m.id = "rta.SYN SYNB";
        m.kind = "time";
        m.unit = "s";
        m.soft = true;
        m.evaluated = true;
        m.tolerance = 0.05;
        m.margin = -20.0;  // missed by 19.95 s
        slack.margins.push_back(m);
        slack.penalty = 500.0;
        slack.objective = 1000.0;  // artificially lower than `met`, still class 1
        REQUIRE(met.all_met());
        REQUIRE(slack.feasible());
        REQUIRE_FALSE(slack.all_met());
        // Class 1 cannot displace class 0 even with a lower objective.
        const FallbackComparison c1 = compare_with_fallback(P, *spec, slack, met);
        CHECK(c1.comparable);
        CHECK_FALSE(c1.improved);
        // Class 0 beats class 1 even with a higher objective.
        const FallbackComparison c2 = compare_with_fallback(P, *spec, met, slack);
        CHECK(c2.comparable);
        CHECK(c2.improved);
    }
}

TEST_CASE("Weather surrogate: per-axis degrees, 2D time-affine reduction, and kink cap", "[nlp][surrogate]") {
    SECTION("per-axis max_degrees fits cubic in (x, y) and quadratic in t") {
        const std::vector<double> xs = {0.0, 1.0, 2.0, 3.0, 4.0};
        const std::vector<double> ys = {0.0, 1.0, 2.0, 3.0, 4.0};
        const std::vector<double> ts = {0.0, 100.0, 200.0, 300.0, 400.0};
        std::vector<double> v;
        auto fn = [](double x, double y, double t) { return x * x * x - 2.0 * y * y + 0.01 * t + 1e-5 * t * t; };
        for (double x : xs) {
            for (double y : ys) {
                for (double t : ts) v.push_back(fn(x, y, t));
            }
        }
        const SmoothTable tb = SmoothTable::fit("mix", {xs, ys, ts}, v, 1, 2, std::vector<int>{3, 3, 2});
        CHECK(tb.degrees() == std::vector<long long>{3, 3, 2});
        const SmoothTable dt = tb.derivative(2);
        CHECK(dt.degrees() == std::vector<long long>{3, 3, 1});
        const double p[3] = {1.7, 2.3, 165.0};
        CHECK_THAT(tb.eval1(p), WithinAbs(fn(p[0], p[1], p[2]), 1e-9));
        CHECK_THAT(dt.eval1(p), WithinAbs(0.01 + 2e-5 * p[2], 1e-9));
    }

    SECTION("linear-in-time weather reduces to a 2D affine-in-time surrogate matching native_stage") {
        const FirstBuild& fb = first_build();
        Problem P = fb.sc.problem;
        auto cw = std::make_shared<ColumnWeather>(atmosphere::AtmosphereColumn{},
                                                  std::vector<WindLayer>{WindLayer{0.0, 5.0, -3.0},
                                                                         WindLayer{12000.0, 25.0, -10.0}});
        const Mat3 grad = {Vec3{1e-5, 0.0, 0.0}, Vec3{0.0, -1e-5, 0.0}, Vec3{0.0, 0.0, 0.0}};
        const Vec3 rate = {0.002, -0.001, 0.0};  // m/s^2 linear wind tendency
        cw->set_linear_field(P.route.point_at(0.0).position, P.epoch_unix, grad, rate);
        P.weather = cw;
        Diagnostics d;
        const Surrogates sg = build_surrogates(P, 0.0, P.route.length(), 0.0, 3600.0, SurrogateOptions{}, d);
        INFO(sg.note);
        CHECK_FALSE(sg.time_invariant);
        CHECK(sg.time_affine);
        CHECK(sg.weather.dimensions() == 2);
        CHECK(sg.weather.outputs() == static_cast<int>(2 * kWeatherFields));
        CHECK(sg.max_wind_error < 0.1);
        const ModelConstants K = make_model_constants(P.aircraft, P.model);
        const PhaseConfig clean = make_phase_config(P.aircraft, 0, 0, 0, 0);
        const NlpX x = {80 * units::nm, 10668.0, 230.0, 63500.0};
        const NlpU u = {0.0, 0.45, 0.0};
        for (double t : {200.0, 1800.0, 3400.0}) {
            const StageEval<double> e = smooth_stage(sg, K, x, u, t, 0.0, clean);
            NativeStage ns;
            native_stage(P, t, x, u, 0.0, 0.0, ns);
            CHECK_THAT(e.sdot, WithinAbs(ns.xdot[kS], 0.05));
            CHECK_THAT(e.vdot, WithinAbs(ns.xdot[kV], 5e-3));
        }
    }

    SECTION("max_kinks caps height kink clustering") {
        const FirstBuild& fb = first_build();
        SurrogateOptions o;
        o.max_kinks = 1;
        const std::vector<double> kinks =
            weather_kink_heights(fb.sc.problem, {40 * units::nm}, {0.0}, o);
        CHECK(kinks.size() <= 1);
    }
}

TEST_CASE("Fail-fast start checks, hold starts, mid-transit starts, and exact-crossing starts", "[nlp][phases]") {
    const FirstBuild& fb = first_build();
    auto has_cap = [](const PhaseSpec& p, const std::string& id) {
        for (const SpeedCapSpec& c : p.caps) {
            if (c.id == id) return true;
        }
        return false;
    };

    SECTION("fail-fast rejects out-of-range and at-gate starts with nlp.spec.unsupported_start") {
        for (double bad_t : {-10.0, kInf, fb.native.t_end - 0.1, fb.native.t_end + 5.0}) {
            SpecOptions so;
            so.start_time = bad_t;
            Diagnostics d;
            const auto spec = derive_arrival_spec(fb.sc.problem, fb.sc.baseline, fb.native, so, d);
            CHECK_FALSE(spec);
            CHECK(d.contains("nlp.spec.unsupported_start"));
        }
    }

    SECTION("fail-fast rejects a tight fixed-path turn whose minimum-speed bank exceeds bank_max_cmd") {
        Problem P = fb.sc.problem;
        CompileOptions co;
        co.design_ground_speed = 180 * units::kt;  // tight turn radius for FL350 cruise
        co.design_bank = 25 * units::deg;
        Diagnostics cd;
        auto compiled = compile_plan(P.route.plan(), co, cd);
        REQUIRE(compiled);
        P.route = std::move(*compiled);
        const Trajectory native = dense_rollout(P, fb.sc.baseline, fb.sc.optimizer.rollout);
        REQUIRE(native.reached_gate());
        SpecOptions so;
        so.start_time = 0.0;
        Diagnostics d;
        const auto spec = derive_arrival_spec(P, fb.sc.baseline, native, so, d);
        CHECK_FALSE(spec);
        CHECK(d.contains("nlp.spec.unsupported_start"));
    }

    SECTION("starting inside a hold or at hold entry derives PhaseKind::Hold with hold_speed; after exit derives Descent") {
        const char* hold_json = R"({
          "schema": "strangetide.scenario/1",
          "name": "hold start test",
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
        const Trajectory native = dense_rollout(sc->problem, sc->baseline, sc->optimizer.rollout);
        REQUIRE(native.reached_gate());
        double t_entry = kNaN, t_lap1 = kNaN, t_exit = kNaN;
        for (const CrossingRecord& c : native.crossings) {
            if (c.fix == "SYNB" && c.kind != CrossingKind::HoldPassage) t_entry = c.t;
            if (c.kind == CrossingKind::HoldPassage) {
                if (std::isnan(t_lap1)) t_lap1 = c.t;
                t_exit = c.t;
            }
        }
        REQUIRE(std::isfinite(t_entry));
        REQUIRE(std::isfinite(t_lap1));
        REQUIRE(std::isfinite(t_exit));

        for (double t0 : {t_entry, t_lap1 + 60.0}) {
            SpecOptions so;
            so.start_time = t0;
            Diagnostics d;
            const auto spec = derive_arrival_spec(sc->problem, sc->baseline, native, so, d);
            INFO("t0=" << t0 << " " << d.to_string());
            REQUIRE(spec);
            REQUIRE_FALSE(spec->phases.empty());
            CHECK(spec->phases[0].kind == PhaseKind::Hold);
            CHECK(spec->phases[0].level);
            CHECK(std::isnan(spec->phases[0].level_hp));
            CHECK(has_cap(spec->phases[0], "hold_speed"));
        }
        {
            SpecOptions so;
            so.start_time = t_exit + 5.0;
            Diagnostics d;
            const auto spec = derive_arrival_spec(sc->problem, sc->baseline, native, so, d);
            INFO(d.to_string());
            REQUIRE(spec);
            REQUIRE_FALSE(spec->phases.empty());
            CHECK(spec->phases[0].kind == PhaseKind::Descent);
            CHECK_FALSE(has_cap(spec->phases[0], "hold_speed"));
        }
    }

    SECTION("starting during a flap or gear transit begins immediately with pinned Transit phases") {
        double t_flap = kNaN, t_gear = kNaN;
        for (const TrajectorySample& s : fb.native.samples) {
            const double frac = s.flap - std::floor(s.flap);
            if (std::isnan(t_flap) && frac > 0.2 && frac < 0.8) t_flap = s.t;
            if (std::isnan(t_gear) && s.gear > 0.2 && s.gear < 0.8) t_gear = s.t;
        }
        REQUIRE(std::isfinite(t_flap));
        REQUIRE(std::isfinite(t_gear));
        for (double t0 : {t_flap, t_gear}) {
            const TrajectorySample s0 = sample_at(fb.native, t0);
            SpecOptions so;
            so.start_time = t0;
            Diagnostics d;
            const auto spec = derive_arrival_spec(fb.sc.problem, fb.sc.baseline, fb.native, so, d);
            INFO("t0=" << t0 << " " << d.to_string());
            REQUIRE(spec);
            REQUIRE_FALSE(spec->phases.empty());
            CHECK(spec->phases[0].kind == PhaseKind::Transit);
            CHECK_THAT(spec->phases[0].config.flap_a, WithinAbs(s0.flap, 1e-9));
            CHECK_THAT(spec->phases[0].config.gear_a, WithinAbs(s0.gear, 1e-9));
            // Actuator positions are continuous and never move backwards across phases.
            for (std::size_t k = 0; k < spec->phases.size(); ++k) {
                const PhaseConfig& cfg = spec->phases[k].config;
                CHECK(cfg.flap_b >= cfg.flap_a - 1e-9);
                CHECK(cfg.gear_b >= cfg.gear_a - 1e-9);
                if (k > 0) {
                    CHECK_THAT(cfg.flap_a, WithinAbs(spec->phases[k - 1].config.flap_b, 1e-9));
                    CHECK_THAT(cfg.gear_a, WithinAbs(spec->phases[k - 1].config.gear_b, 1e-9));
                }
            }
        }
    }

    SECTION("exact-crossing start captures persisting speed limits and soft start windows") {
        Problem P = fb.sc.problem;
        P.soft.time = true;
        FlightPlan plan = P.route.plan();
        for (PlanLeg& l : plan.legs) {
            if (l.fix_ident != "SYNB") continue;
            SpeedWindow sw;
            sw.upper = 290 * units::kt;
            sw.basis = airdata::SpeedBasis::IAS;
            l.speed = sw;
            l.speed_persists = true;
            l.rta = TimeWindow{-kInf, 1200.0, 0.0, "at or before +1200 s"};
        }
        P.route = recompile_first_build(plan);
        const Trajectory native = dense_rollout(P, fb.sc.baseline, fb.sc.optimizer.rollout);
        REQUIRE(native.reached_gate());
        const double t_synb = crossing_time(native, "SYNB");
        REQUIRE(std::isfinite(t_synb));
        SpecOptions so;
        so.start_time = t_synb;
        Diagnostics d;
        const auto spec = derive_arrival_spec(P, fb.sc.baseline, native, so, d);
        INFO(d.to_string());
        REQUIRE(spec);
        CHECK(has_cap(spec->phases[0], "procedure.speed_persistence.SYN SYNB"));
        bool has_soft_rta = false;
        for (const WindowSpec& ws : spec->start_windows) {
            if (ws.id == "rta.SYN SYNB" && ws.soft) has_soft_rta = true;
        }
        CHECK(has_soft_rta);
    }
}

TEST_CASE("Climb phase derivation covers mid-climb, short hop, climb-only gate, and t=0 low-altitude starts",
          "[nlp][phases]") {
    const FirstBuild& fb = first_build();
    auto has_cap = [](const PhaseSpec& p, const std::string& id) {
        for (const SpeedCapSpec& c : p.caps) {
            if (c.id == id) return true;
        }
        return false;
    };

    SECTION("mid-climb derives Climb -> TOC -> Cruise -> Descent while default NaN start stays in settled cruise") {
        Problem P = fb.sc.problem;
        P.initial.altitude = 15000 * units::ft;
        P.initial.speed = 280 * units::kt;
        P.initial.speed_basis = airdata::SpeedBasis::IAS;
        P.initial.vertical_speed = 1500.0 * units::ft / 60.0;
        ProfileParams prof = fb.sc.baseline;
        prof.cruise_pressure_altitude = 35000 * units::ft;
        const Trajectory native = dense_rollout(P, prof, fb.sc.optimizer.rollout);
        REQUIRE(native.reached_gate());

        double t_mid_climb = kNaN;
        for (const TrajectorySample& s : native.samples) {
            if (s.mode == VerticalMode::Climb && s.pressure_altitude >= 25000.0 * units::ft) {
                t_mid_climb = s.t;
                break;
            }
        }
        REQUIRE(std::isfinite(t_mid_climb));

        for (double t0 : {0.0, t_mid_climb}) {
            SpecOptions so;
            so.start_time = t0;
            Diagnostics d;
            const auto spec = derive_arrival_spec(P, prof, native, so, d);
            INFO("t0=" << t0 << " " << d.to_string());
            REQUIRE(spec);
            REQUIRE(spec->phases.size() >= 3);
            const PhaseSpec& p0 = spec->phases[0];
            CHECK(p0.kind == PhaseKind::Climb);
            CHECK_FALSE(p0.level);
            CHECK(p0.ceiling);
            CHECK_FALSE(p0.speedbrake);
            CHECK_FALSE(p0.buffet_reserve);
            CHECK(p0.gamma_min == 0.0);
            CHECK(p0.gamma_max > 5.0 * units::deg);
            CHECK(has_cap(p0, "climb_cas"));
            CHECK(has_cap(p0, "climb_mach"));
            bool saw_toc_to_cruise = false;
            for (std::size_t k = 0; k + 1 < spec->phases.size(); ++k) {
                if (spec->phases[k].kind == PhaseKind::Climb &&
                    spec->phases[k].end == PhaseSpec::End::PressureAltitude &&
                    spec->phases[k + 1].kind == PhaseKind::Cruise) {
                    saw_toc_to_cruise = true;
                    CHECK_THAT(spec->phases[k].end_altitude, WithinAbs(prof.cruise_pressure_altitude, 1e-6));
                }
            }
            CHECK(saw_toc_to_cruise);
        }

        // Default start (NaN) remains settled cruise, unchanged.
        {
            SpecOptions so;
            so.start_time = kNaN;
            Diagnostics d;
            const auto spec = derive_arrival_spec(P, prof, native, so, d);
            INFO(d.to_string());
            REQUIRE(spec);
            CHECK(spec->phases[0].kind == PhaseKind::Cruise);
        }
    }

    SECTION("short hop climbs straight into descent with no cruise level and releases 10,000 ft speed limit") {
        const char* hop_json = R"({
          "schema": "strangetide.scenario/1",
          "name": "short hop test",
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
        Diagnostics ld;
        auto sc = parse_scenario_json(hop_json, ".", ld);
        REQUIRE(sc);
        const Trajectory native = dense_rollout(sc->problem, sc->baseline, sc->optimizer.rollout);
        REQUIRE(native.reached_gate());
        SpecOptions so;
        so.start_time = 0.0;
        Diagnostics d;
        const auto spec = derive_arrival_spec(sc->problem, sc->baseline, native, so, d);
        INFO(d.to_string());
        REQUIRE(spec);
        CHECK(spec->phases[0].kind == PhaseKind::Climb);
        CHECK(has_cap(spec->phases[0], "speed_limit"));
        bool saw_cruise = false, saw_release = false, saw_climb_to_descent = false, saw_descent_capture = false;
        for (std::size_t k = 0; k < spec->phases.size(); ++k) {
            const PhaseSpec& ph = spec->phases[k];
            if (ph.kind == PhaseKind::Cruise) saw_cruise = true;
            if (ph.kind == PhaseKind::Climb && ph.end == PhaseSpec::End::BaroAltitude &&
                k + 1 < spec->phases.size() && !has_cap(spec->phases[k + 1], "speed_limit")) {
                saw_release = true;
            }
            if (ph.kind == PhaseKind::Climb && k + 1 < spec->phases.size() &&
                spec->phases[k + 1].kind == PhaseKind::Descent) {
                saw_climb_to_descent = true;
            }
            if (ph.kind == PhaseKind::Descent && ph.end == PhaseSpec::End::BaroAltitude &&
                k + 1 < spec->phases.size() && has_cap(spec->phases[k + 1], "speed_limit")) {
                saw_descent_capture = true;
            }
        }
        CHECK_FALSE(saw_cruise);
        CHECK(saw_release);
        CHECK(saw_climb_to_descent);
        CHECK(saw_descent_capture);
    }

    SECTION("climb-only gate ends mid-climb with SID altitude/speed windows and 10,000 ft release") {
        const char* clb_json = R"({
          "schema": "strangetide.scenario/1",
          "name": "climb gate test",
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
        Diagnostics ld;
        auto sc = parse_scenario_json(clb_json, ".", ld);
        REQUIRE(sc);
        const Trajectory native = dense_rollout(sc->problem, sc->baseline, sc->optimizer.rollout);
        REQUIRE(native.reached_gate());
        SpecOptions so;
        so.start_time = 0.0;
        Diagnostics d;
        const auto spec = derive_arrival_spec(sc->problem, sc->baseline, native, so, d);
        INFO(d.to_string());
        REQUIRE(spec);
        REQUIRE(spec->phases.size() >= 3);
        bool saw_clb1_alt = false, saw_clb1_spd = false, saw_release = false;
        for (const PhaseSpec& ph : spec->phases) {
            CHECK(ph.kind == PhaseKind::Climb);
            if (ph.end == PhaseSpec::End::BaroAltitude) saw_release = true;
            if (ph.to == "CLB1") {
                for (const WindowSpec& w : ph.end_windows) {
                    if (w.kind == WindowSpec::Kind::Altitude) saw_clb1_alt = true;
                    if (w.kind == WindowSpec::Kind::Speed) saw_clb1_spd = true;
                }
            }
        }
        CHECK(saw_clb1_alt);
        CHECK(saw_clb1_spd);
        CHECK(saw_release);
        CHECK(spec->phases.back().gate);
        CHECK_FALSE(has_cap(spec->phases.back(), "speed_limit"));
    }

    SECTION("t=0 low-altitude climb with climb ceiling and start during ceiling hold preserve feasibility") {
        const char* pc_json = R"({
          "schema": "strangetide.scenario/1",
          "name": "partial climb ceiling test",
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
        Diagnostics ld;
        auto sc = parse_scenario_json(pc_json, ".", ld);
        REQUIRE(sc);
        const Trajectory native = dense_rollout(sc->problem, sc->baseline, sc->optimizer.rollout);
        REQUIRE(native.reached_gate());
        // t=0 start: 5000 ft -> 10000ft release -> CLB1 -> TOC -> Cruise -> SYNA.
        {
            SpecOptions so;
            so.start_time = 0.0;
            Diagnostics d;
            const auto spec = derive_arrival_spec(sc->problem, sc->baseline, native, so, d);
            INFO(d.to_string());
            REQUIRE(spec);
            CHECK(spec->phases[0].kind == PhaseKind::Climb);
            CHECK(has_cap(spec->phases[0], "speed_limit"));
            CHECK(spec->phases.back().kind == PhaseKind::Cruise);
        }
        // Start during the FL150 altitude hold before CLB1.
        double t_hold = kNaN;
        for (const TrajectorySample& s : native.samples) {
            if (s.mode == VerticalMode::AltitudeHold &&
                std::abs(s.pressure_altitude - 15000.0 * units::ft) < 30.0 * units::ft) {
                t_hold = s.t + 5.0;
                break;
            }
        }
        REQUIRE(std::isfinite(t_hold));
        {
            SpecOptions so;
            so.start_time = t_hold;
            Diagnostics d;
            const auto spec = derive_arrival_spec(sc->problem, sc->baseline, native, so, d);
            INFO(d.to_string());
            REQUIRE(spec);
            CHECK(spec->phases[0].kind == PhaseKind::Climb);
            CHECK(spec->phases[0].to == "CLB1");
            bool found_clb1 = false;
            for (const WindowSpec& w : spec->phases[0].end_windows) {
                if (w.kind == WindowSpec::Kind::Altitude) {
                    found_clb1 = true;
                    CHECK(w.upper >= sample_at(native, t_hold).pressure_altitude - 1e-6);
                }
            }
            CHECK(found_clb1);
        }
    }
}
