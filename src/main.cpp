// strangetide command-line driver.
//
//   strangetide demo [--out DIR]
//       The plan's first build target: baseline, optimize, then change only the
//       headwind so the original schedule misses the gate, and re-optimize.
//   strangetide fly SCENARIO.json [--optimize] [--out DIR]
//   strangetide route --airac DIR --route "FIX AWY FIX ..." [--arrival ICAO] [--star NAME]
//                     [--star-transition T] [--runway RWY] [--approach NAME]
//                     [--approach-transition T] [--gate FIX] [--missed-approach]
//                     [--departure ICAO --departure-runway RWY [--sid NAME] [--sid-transition T]]
//                     [--magvar DEG] [--segments]
//   strangetide sweep --airac DIR [--airports A,B,...] [--sample N] [--seed S] [--out DIR]
//   strangetide bench [--runs N]
//   strangetide aircraft-dump OUT.json [--model synthetic|b737-800-prior]

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "strangetide/airac.hpp"
#include "strangetide/report.hpp"
#include "strangetide/scenario.hpp"

using namespace strangetide;

namespace strangetide {
// src/leg_sweep.cpp
int run_leg_sweep(const std::string& airac_dir, const std::vector<std::string>& airports, int sample, unsigned seed,
                  const std::string& out_dir);
}  // namespace strangetide

namespace {

struct Args {
    std::vector<std::string> positional;
    std::map<std::string, std::string> options;
    bool has(const std::string& k) const { return options.count(k) != 0; }
    std::string get(const std::string& k, const std::string& def = {}) const {
        const auto it = options.find(k);
        return it == options.end() ? def : it->second;
    }
};

Args parse_args(int argc, char** argv) {
    Args a;
    for (int i = 2; i < argc; ++i) {
        std::string s = argv[i];
        if (s.rfind("--", 0) == 0) {
            const std::string key = s.substr(2);
            if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) {
                a.options[key] = argv[++i];
            } else {
                a.options[key] = "1";
            }
        } else {
            a.positional.push_back(s);
        }
    }
    return a;
}

void write_outputs(const std::string& dir, const std::string& stem, const Trajectory& t, const ProfileParams& p,
                   const Problem& problem) {
    if (dir.empty()) return;
    std::filesystem::create_directories(dir);
    const std::string base = (std::filesystem::path(dir) / stem).string();
    write_samples_csv(t, base + ".csv");
    write_text(base + ".json", trajectory_json(t, p, problem));
    std::cout << "  wrote " << base << ".csv and .json\n";
}

void heading(const std::string& title) { std::cout << "\n=== " << title << " ===\n"; }

int cmd_demo(const Args& args) {
    const std::string out = args.get("out");
    const double headwind = 40.0;

    heading("1. Baseline schedule, 40 kt westerly at altitude");
    Scenario a = make_first_build_scenario(headwind);
    std::cout << "route: SYNA -TF-> SYNB (fly-by, RTA 1380-1440 s) -TF-> SYNG (gate 3000 ft QNH, 130-155 kt IAS, "
                 "FULL, gear down)\n";
    std::cout << "fly-by radius " << a.problem.route.transition_radius() / units::nm << " NM, route length "
              << a.problem.route.length() / units::nm << " NM\n";
    std::cout << "baseline: " << describe_profile(a.baseline, a.problem) << "\n";
    SimSettings fine = a.optimizer.rollout;
    fine.record_samples = true;
    const Trajectory base = simulate(a.problem, a.baseline, fine);
    std::cout << trajectory_summary(base) << crossing_report(base) << margin_report(base);
    const ReplayReport base_replay = replay(a.problem, a.baseline, base);
    std::cout << "full replay (Dormand-Prince 5(4) + extremum search): " << base_replay.reason << ", "
              << base_replay.replay.wall_time * 1000.0 << " ms, max crossing-time error "
              << base_replay.max_crossing_time_error << " s, fuel error " << base_replay.fuel_error << " kg\n";
    write_outputs(out, "1_baseline", base, a.baseline, a.problem);

    heading("2. Optimize the schedule for the 40 kt westerly");
    const OptimizationResult ra = optimize(a.problem, a.baseline, a.optimizer);
    std::cout << optimization_report(ra, a.problem);
    if (ra.outcome == OptimizationOutcome::VerifiedFeasible) {
        std::cout << trajectory_summary(ra.trajectory) << crossing_report(ra.trajectory);
        write_outputs(out, "2_optimized_headwind", ra.trajectory, ra.best, a.problem);
    }

    heading("3. Same schedule, headwind removed (only the wind changes)");
    Scenario b = make_first_build_scenario(0.0);
    const ProfileParams original = ra.outcome == OptimizationOutcome::VerifiedFeasible ? ra.best : a.baseline;
    std::cout << "schedule: " << describe_profile(original, b.problem) << "\n";
    const Trajectory missed = simulate(b.problem, original, fine);
    std::cout << trajectory_summary(missed) << crossing_report(missed) << "violations:\n"
              << margin_report(missed, true);
    write_outputs(out, "3_original_schedule_no_wind", missed, original, b.problem);

    heading("4. Re-optimize for the new wind");
    const OptimizationResult rb = optimize(b.problem, original, b.optimizer);
    std::cout << optimization_report(rb, b.problem);
    if (rb.outcome == OptimizationOutcome::VerifiedFeasible) {
        std::cout << trajectory_summary(rb.trajectory) << crossing_report(rb.trajectory)
                  << margin_report(rb.trajectory);
        write_outputs(out, "4_reoptimized_no_wind", rb.trajectory, rb.best, b.problem);
    }
    return 0;
}

int cmd_fly(const Args& args) {
    if (args.positional.empty()) {
        std::cerr << "usage: strangetide fly SCENARIO.json [--optimize] [--out DIR]\n";
        return 2;
    }
    Diagnostics d;
    auto sc = load_scenario_file(args.positional[0], d);
    if (!d.empty()) std::cerr << d.to_string();
    if (!sc) return 1;
    std::cout << "scenario: " << sc->name << "\nlegs:\n";
    for (const auto& leg : sc->problem.route.plan().legs) {
        std::cout << "  " << to_string(leg.type) << " " << leg.fix_ident << " (" << leg.id << ")";
        if (leg.altitude) std::cout << " alt " << leg.altitude->published;
        if (leg.speed) std::cout << " spd " << leg.speed->published;
        std::cout << "\n";
    }
    std::cout << "baseline: " << describe_profile(sc->baseline, sc->problem) << "\n";
    SimSettings s = sc->optimizer.rollout;
    s.record_samples = true;
    const Trajectory t = simulate(sc->problem, sc->baseline, s);
    std::cout << trajectory_summary(t) << crossing_report(t) << margin_report(t);
    write_outputs(args.get("out"), "baseline", t, sc->baseline, sc->problem);
    if (args.has("optimize")) {
        const OptimizationResult r = optimize(sc->problem, sc->baseline, sc->optimizer);
        std::cout << optimization_report(r, sc->problem);
        const bool verified = r.outcome == OptimizationOutcome::VerifiedFeasible ||
                              r.outcome == OptimizationOutcome::VerifiedWithSlack;
        if (verified) {
            std::cout << trajectory_summary(r.trajectory) << crossing_report(r.trajectory)
                      << margin_report(r.trajectory);
            write_outputs(args.get("out"), "optimized", r.trajectory, r.best, sc->problem);
        }
        return r.outcome == OptimizationOutcome::VerifiedFeasible ? 0 : verified ? 4 : 3;
    }
    return t.feasible() ? 0 : 3;
}

int cmd_route(const Args& args) {
    Diagnostics d;
    const auto t0 = std::chrono::steady_clock::now();
    auto db = airac::Database::load(args.get("airac", "airac/airac"), d);
    if (!db) {
        std::cerr << d.to_string();
        return 1;
    }
    std::cout << "AIRAC " << db->cycle() << ": " << db->fix_count() << " fixes, " << db->airway_count()
              << " airways, loaded in "
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s\n";
    airac::RouteRequest req;
    req.route = args.get("route");
    req.arrival_airport = args.get("arrival");
    req.star = args.get("star");
    req.star_transition = args.get("star-transition");
    req.runway = args.get("runway");
    req.approach = args.get("approach");
    req.approach_transition = args.get("approach-transition");
    req.gate_fix = args.get("gate");
    req.departure_airport = args.get("departure");
    req.departure_runway = args.get("departure-runway");
    req.sid = args.get("sid");
    req.sid_transition = args.get("sid-transition");
    req.missed_approach = args.has("missed-approach");
    if (args.has("magvar")) req.magnetic_variation_deg = std::stod(args.get("magvar"));
    auto plan = airac::build_flight_plan(*db, req, d);
    if (plan) {
        std::cout << "plan " << plan->id << ":\n";
        for (const auto& leg : plan->legs) {
            std::cout << "  " << to_string(leg.type) << " " << leg.fix_ident << " " << leg.fix.lat_deg << ","
                      << leg.fix.lon_deg << (leg.fly_over ? " fly-over" : "") << " [" << leg.id << "]";
            if (leg.altitude) std::cout << " alt " << leg.altitude->published << " (" << to_string(leg.altitude->datum) << ")";
            if (leg.speed) std::cout << " spd " << leg.speed->published;
            if (leg.path.course_deg) {
                std::cout << " crs " << *leg.path.course_deg << "T";
                if (leg.path.published_course_deg) {
                    std::cout << " (" << *leg.path.published_course_deg << "M var " << leg.path.magnetic_variation_deg
                              << ")";
                }
            }
            if (!leg.path.navaid_ident.empty()) std::cout << " nav " << leg.path.navaid_ident << (leg.path.navaid ? "" : "?");
            if (leg.path.dme_distance) std::cout << " D" << *leg.path.dme_distance / units::nm;
            if (leg.path.radial_deg) std::cout << " R" << *leg.path.radial_deg << "T";
            std::cout << "\n";
        }
        auto route = compile_plan(*plan, CompileOptions{}, d);
        if (route) {
            std::cout << "compiled: " << route->segments().size() << " segments, " << route->length() / units::nm
                      << " NM\n";
            for (const auto& c : route->crossings()) {
                std::cout << "  crossing " << c.fix_ident << " at " << c.station / units::nm << " NM"
                          << (c.kind == CrossingKind::FlyByBisector ? " (fly-by bisector)" : "") << " "
                          << c.position.lat_deg << "," << c.position.lon_deg << "\n";
            }
            if (args.has("segments")) {
                for (const auto& sg : route->segments()) {
                    const PathPoint a = route->point_at(sg.s_start + 1e-3);
                    const PathPoint b = route->point_at(sg.s_end - 1e-3);
                    std::cout << "    " << sg.role << " leg " << sg.leg_index << " " << sg.s_start / units::nm << "-"
                              << sg.s_end / units::nm << " NM  " << a.position.lat_deg << "," << a.position.lon_deg
                              << " -> " << b.position.lat_deg << "," << b.position.lon_deg << " crs "
                              << a.azimuth_deg << " -> " << b.azimuth_deg << "\n";
                }
            }
        }
    }
    if (!d.empty()) std::cout << d.to_string();
    return d.has_errors() ? 1 : 0;
}

int cmd_bench(const Args& args) {
    const int runs = std::max(1, std::stoi(args.get("runs", "20")));
    Scenario sc = make_first_build_scenario(40.0);
    const Problem& P = sc.problem;
    Diagnostics d;
    const auto x0 = make_initial_state(P, d);
    if (!x0) {
        std::cerr << d.to_string();
        return 1;
    }
    // Bare RHS
    StageContext ctx;
    StageOutputs so;
    Controls u;
    u.thrust_cmd = (*x0)[kThrust];
    const int n_rhs = 200000;
    auto t0 = std::chrono::steady_clock::now();
    double sink = 0;
    for (int i = 0; i < n_rhs; ++i) {
        evaluate_stage(0.0, *x0, u, P.epoch_unix, P.aircraft, *P.weather, P.model, ctx, so);
        sink += so.xdot[kTas];
    }
    const double rhs_ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n_rhs;
    std::cout << "bare dynamics RHS (no guidance/projection): " << rhs_ns << " ns  [" << (sink != 0 ? "" : " ") << "]\n";
    // Full rollouts
    std::vector<double> ms;
    SimSettings s = sc.optimizer.rollout;
    long steps = 0, rhs = 0;
    for (int i = 0; i < runs; ++i) {
        const Trajectory t = simulate(P, sc.baseline, s);
        ms.push_back(t.wall_time * 1000.0);
        steps = t.steps;
        rhs = t.rhs_evaluations;
    }
    std::sort(ms.begin(), ms.end());
    auto pct = [&](double q) {
        const auto n = static_cast<double>(ms.size());
        return ms[static_cast<std::size_t>(std::min(n - 1.0, q * n))];
    };
    std::cout << "full rollout (" << P.route.length() / units::nm << " NM, RK4 4 s/2 s, " << steps << " steps, " << rhs
              << " RHS): p50 " << pct(0.5) << " ms, p95 " << pct(0.95) << " ms, p99 " << pct(0.99) << " ms over "
              << runs << " runs\n";
    const auto rt0 = std::chrono::steady_clock::now();
    const ReplayReport rep = replay(P, sc.baseline, simulate(P, sc.baseline, s));
    std::cout << "full replay (DP45 + extremum search): " << rep.replay.wall_time * 1000.0 << " ms ("
              << rep.replay.steps << " steps), end-to-end "
              << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - rt0).count() << " ms\n";
    return 0;
}

int cmd_sweep(const Args& args) {
    std::vector<std::string> airports;
    std::istringstream in(args.get("airports"));
    for (std::string a; std::getline(in, a, ',');) {
        if (!a.empty()) airports.push_back(a);
    }
    return run_leg_sweep(args.get("airac", "airac/airac"), airports, std::stoi(args.get("sample", "0")),
                         static_cast<unsigned>(std::stoul(args.get("seed", "1"))), args.get("out"));
}

int cmd_aircraft_dump(const Args& args) {
    if (args.positional.empty()) {
        std::cerr << "usage: strangetide aircraft-dump OUT.json\n";
        return 2;
    }
    const AircraftModel ac = args.get("model", "synthetic") == "b737-800-prior" ? make_b737_800_prior() : make_synthetic_twinjet();
    return write_text(args.positional[0], aircraft_to_json(ac)) ? 0 : 1;
}

void usage() {
    std::cout << "strangetide - 4D airliner trajectory prediction and fixed-route optimization\n"
                 "commands:\n"
                 "  demo [--out DIR]                       first build target (baseline, optimize, wind change)\n"
                 "  fly SCENARIO.json [--optimize] [--out DIR]\n"
                 "  route --airac DIR --route \"...\" [--arrival ICAO --star S --runway R --approach A\n"
                 "        --approach-transition T --gate FIX]\n"
                 "  sweep --airac DIR [--airports A,B] [--sample N] [--out DIR]  compile every procedure\n"
                 "  bench [--runs N]                       single-prediction latency\n"
                 "  aircraft-dump OUT.json                 write the synthetic aircraft package\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage();
        return 0;
    }
    const std::string cmd = argv[1];
    const Args args = parse_args(argc, argv);
    try {
        if (cmd == "demo") return cmd_demo(args);
        if (cmd == "fly") return cmd_fly(args);
        if (cmd == "route") return cmd_route(args);
        if (cmd == "sweep") return cmd_sweep(args);
        if (cmd == "bench") return cmd_bench(args);
        if (cmd == "aircraft-dump") return cmd_aircraft_dump(args);
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    usage();
    return 2;
}
