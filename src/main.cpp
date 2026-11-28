// strangetide command-line driver.
//
//   strangetide demo [--out DIR] [--descent-mode path|speed]
//       The plan's first build target: baseline, optimize, then change only the
//       headwind so the original schedule misses the gate, and re-optimize.
//   strangetide fly SCENARIO.json [--optimize] [--descent-mode path|speed] [--out DIR]
//   strangetide route --airac DIR --route "FIX AWY FIX ..." [--arrival ICAO] [--star NAME]
//                     [--star-transition T] [--runway RWY] [--approach NAME]
//                     [--approach-transition T] [--gate FIX] [--missed-approach]
//                     [--departure ICAO --departure-runway RWY [--sid NAME] [--sid-transition T]]
//                     [--magvar DEG] [--segments]
//   strangetide sweep --airac DIR [--airports A,B,...] [--sample N] [--seed S] [--out DIR]
//   strangetide bench [--runs N] [--descent-mode path|speed]
//   strangetide aircraft-dump OUT.json [--model synthetic|b737-800-prior]
//   strangetide replan BEFORE.json AFTER.json [--restart-at SECONDS] [--no-cold] [--descent-mode M] [--out DIR]
//       Optimize BEFORE, then re-plan AFTER (an edited route, a new forecast)
//       warm-started from that solution, against a cold re-plan; with
//       --restart-at, also restart from the previous trajectory at that elapsed
//       time and optimize only the remaining flight.
//   strangetide grib FILE.grib2... [--point "LAT,LON" [--time ISO8601] [--vertical-wind]]
//       Inventory of GRIB2 messages; with --point, the gridded weather's
//       vertical profile there (every 1000 ft of geometric height).

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "strangetide/airac.hpp"
#include "strangetide/friendly.hpp"
#include "strangetide/gridded_weather.hpp"
#include "strangetide/platform.hpp"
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

// --descent-mode path|speed (default: the scenario's own, which defaults to path).
bool apply_descent_mode(const Args& args, ProfileParams& p) {
    if (!args.has("descent-mode")) return true;
    const std::string m = args.get("descent-mode");
    if (m == "path") {
        p.descent_mode = DescentMode::Path;
    } else if (m == "speed") {
        p.descent_mode = DescentMode::Speed;
    } else {
        std::cerr << "error: --descent-mode is path or speed\n";
        return false;
    }
    return true;
}

int cmd_demo(const Args& args) {
    const std::string out = args.get("out");
    const double headwind = 40.0;

    heading("1. Baseline schedule, 40 kt westerly at altitude");
    Scenario a = make_first_build_scenario(headwind);
    if (!apply_descent_mode(args, a.baseline)) return 2;
    std::cout << "route: SYNA -TF-> SYNB (fly-by, RTA 1380-1440 s) -TF-> SYNG (gate 3000 ft QNH, 130-155 kt IAS, "
                 "FULL, gear down)\n";
    std::cout << "fly-by radius " << a.problem.route.transition_radius() / units::nm << " NM, route length "
              << a.problem.route.length() / units::nm << " NM\n";
    std::cout << "baseline: " << describe_profile(a.baseline, a.problem) << "\n";
    SimSettings fine = a.optimizer.rollout;
    fine.record_samples = true;
    const Trajectory base = simulate(a.problem, a.baseline, fine);
    std::cout << trajectory_summary(base) << crossing_report(base) << vertical_path_report(base) << margin_report(base);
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
    ProfileParams original = ra.outcome == OptimizationOutcome::VerifiedFeasible ? ra.best : a.baseline;
    if (!apply_descent_mode(args, original)) return 2;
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
        std::cerr << "usage: strangetide fly SCENARIO.json [--optimize] [--descent-mode path|speed] [--out DIR]\n";
        return 2;
    }
    Diagnostics d;
    std::optional<Scenario> sc;
    if (args.has("descent-mode")) {
        // The mode goes into the scenario before it is planned (fuel and turn sizing
        // come from a baseline rollout in that mode).
        const std::string m = args.get("descent-mode");
        if (m != "path" && m != "speed") {
            std::cerr << "error: --descent-mode is path or speed\n";
            return 2;
        }
        std::ifstream in(args.positional[0], std::ios::binary);
        nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
        if (j.is_discarded() || !j.is_object()) {
            std::cerr << "error: cannot read " << args.positional[0] << " as JSON\n";
            return 1;
        }
        j["profile"]["descent_mode"] = m;
        const std::string base = std::filesystem::path(args.positional[0]).parent_path().string();
        sc = parse_scenario_json(j.dump(), base.empty() ? "." : base, d);
    } else {
        sc = load_scenario_file(args.positional[0], d);
    }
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
    std::cout << trajectory_summary(t) << crossing_report(t) << vertical_path_report(t) << margin_report(t);
    write_outputs(args.get("out"), "baseline", t, sc->baseline, sc->problem);
    if (args.has("optimize")) {
        const OptimizationResult r = optimize(sc->problem, sc->baseline, sc->optimizer);
        std::cout << optimization_report(r, sc->problem);
        const bool verified = r.outcome == OptimizationOutcome::VerifiedFeasible ||
                              r.outcome == OptimizationOutcome::VerifiedWithSlack;
        if (verified) {
            std::cout << trajectory_summary(r.trajectory) << crossing_report(r.trajectory)
                      << vertical_path_report(r.trajectory) << margin_report(r.trajectory);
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
    if (!apply_descent_mode(args, sc.baseline)) return 2;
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

int cmd_replan(const Args& args) {
    if (args.positional.size() < 2) {
        std::cerr << "usage: strangetide replan BEFORE.json AFTER.json [--restart-at SECONDS] [--no-cold] "
                     "[--descent-mode path|speed] [--out DIR]\n";
        return 2;
    }
    Diagnostics d;
    auto load = [&](const std::string& path) -> std::optional<Scenario> {
        if (!args.has("descent-mode")) return load_scenario_file(path, d);
        std::ifstream in(path, std::ios::binary);
        nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
        if (j.is_discarded() || !j.is_object()) {
            d.error("cli.json", "cannot read " + path + " as JSON", path);
            return std::nullopt;
        }
        j["profile"]["descent_mode"] = args.get("descent-mode");
        const std::string base = std::filesystem::path(path).parent_path().string();
        return parse_scenario_json(j.dump(), base.empty() ? "." : base, d);
    };
    auto before = load(args.positional[0]);
    auto after = load(args.positional[1]);
    if (!before || !after) {
        std::cerr << d.to_string();
        return 1;
    }
    auto verified = [](const OptimizationResult& r) {
        return r.outcome == OptimizationOutcome::VerifiedFeasible || r.outcome == OptimizationOutcome::VerifiedWithSlack;
    };
    auto line = [](const std::string& label, const OptimizationResult& r) {
        char buf[320];
        std::snprintf(buf, sizeof buf, "  %-26s %-20s fuel %8.1f kg  ETA +%7.1f s  rollouts %4d (local %3d)  wall %6.2f s  %s\n",
                      label.c_str(), std::string(to_string(r.outcome)).c_str(), r.trajectory.fuel_used,
                      r.trajectory.t_end, r.rollouts, r.warm_rollouts, r.wall_time,
                      r.warm_start.empty() ? "" : ("[" + r.warm_start + "]").c_str());
        std::cout << buf;
    };

    // 1. The previous plan.
    const OptimizationResult prev = optimize(before->problem, before->baseline, before->optimizer);
    std::cout << "before: " << before->name << "\n";
    line("previous plan (cold)", prev);
    if (!verified(prev)) {
        std::cerr << "error: the previous plan has no verified solution to warm-start from\n";
        return 3;
    }
    std::cout << "  " << describe_profile(prev.best, before->problem) << "\n";
    std::cout << "after: " << after->name << "\n";

    // 2. Cold re-plan of the changed problem (the reference).
    if (!args.has("no-cold")) {
        const OptimizationResult cold = optimize(after->problem, after->baseline, after->optimizer);
        line("re-plan, cold", cold);
        if (verified(cold)) std::cout << "    " << describe_profile(cold.best, after->problem) << "\n";
    }

    // 3. Warm re-plan: the previous schedule mapped onto the new route.
    std::string note;
    const ProfileParams mapped = remap_schedule(prev.best, before->problem, after->problem, &note);
    std::cout << "  remapped: " << note << "\n";
    OptimizerSettings ws = after->optimizer;
    ws.warm_start = WarmStart{mapped};
    const OptimizationResult warm = optimize(after->problem, mapped, ws);
    line("re-plan, warm", warm);
    if (verified(warm)) {
        std::cout << "    " << describe_profile(warm.best, after->problem) << "\n";
        write_outputs(args.get("out"), "replan_warm", warm.trajectory, warm.best, after->problem);
    }
    int rc = verified(warm) ? 0 : 3;

    // 4. Restart from the previous trajectory: only the remaining flight.
    if (args.has("restart-at")) {
        const double t_restart = std::stod(args.get("restart-at"));
        Diagnostics rd;
        const auto P2 = restart_problem(after->problem, prev.trajectory, t_restart, rd);
        if (!rd.empty()) std::cout << rd.to_string();
        if (!P2) return 1;
        const ProfileParams m2 = remap_schedule(prev.best, before->problem, *P2);
        if (!args.has("no-cold")) {
            const OptimizationResult rc_cold = optimize(*P2, m2, after->optimizer);
            line("restart, cold", rc_cold);
        }
        OptimizerSettings rs = after->optimizer;
        rs.warm_start = WarmStart{m2};
        const OptimizationResult rr = optimize(*P2, m2, rs);
        line("restart, warm", rr);
        if (verified(rr)) {
            const Trajectory whole = splice_trajectory(prev.trajectory, rr.trajectory, P2->initial.elapsed, P2->time_cost, P2->soft);
            char buf[200];
            std::snprintf(buf, sizeof buf, "    whole flight (spliced at %.1f s): fuel %.1f kg, ETA +%.1f s, %s\n",
                          P2->initial.elapsed, whole.fuel_used, whole.t_end, whole.feasible() ? "feasible" : "infeasible");
            std::cout << buf;
            write_outputs(args.get("out"), "restart_warm", whole, rr.best, *P2);
        } else {
            rc = 3;
        }
    }
    return rc;
}

int cmd_grib(const Args& args) {
    if (args.positional.empty()) {
        std::cerr << "usage: strangetide grib FILE.grib2... [--point \"LAT,LON\" [--time ISO8601] [--vertical-wind]]\n";
        return 2;
    }
    Diagnostics d;
    for (const std::string& file : args.positional) {
        std::ifstream in(file, std::ios::binary);
        if (!in) {
            std::cerr << "cannot open " << file << "\n";
            return 1;
        }
        std::vector<std::uint8_t> buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        const auto inv = grib2::inventory(buf.data(), buf.size(), d);
        std::cout << file << ": " << inv.size() << " messages\n";
        for (const auto& m : inv) {
            char line[200];
            std::snprintf(line, sizeof line, "  %10zu  %-6s level %3d %10.1f  run %s +%5.1f h  grid 3.%d %dx%d  pack 5.%d\n",
                          m.offset, m.name.c_str(), m.level_type, m.level_type == 100 ? m.level / 100.0 : m.level,
                          format_utc(static_cast<double>(m.reference_time)).c_str(),
                          static_cast<double>(m.forecast_seconds) / 3600.0, m.grid_template, m.ni, m.nj,
                          m.packing_template);
            std::cout << line;
        }
    }
    if (args.has("point")) {
        const auto pos = friendly::parse_position(args.get("point"), d, "--point");
        if (!pos) {
            std::cerr << d.to_string();
            return 2;
        }
        GriddedWeatherOptions o;
        o.vertical_wind = args.has("vertical-wind");
        o.region = grib2::Box{pos->lat_deg - 1, pos->lat_deg + 1, pos->lon_deg - 1, pos->lon_deg + 1};
        const auto w = GriddedWeather::load(args.positional, o, d);
        if (!w) {
            std::cerr << d.to_string();
            return 1;
        }
        const double t = args.has("time") ? parse_utc(args.get("time")) : w->coverage().t_first;
        if (std::isnan(t)) {
            std::cerr << "--time must be YYYY-MM-DDTHH:MM:SSZ\n";
            return 2;
        }
        std::cout << w->version() << "\nprofile at " << pos->lat_deg << ", " << pos->lon_deg << ", " << format_utc(t)
                  << "\n    h (ft)   p (hPa)   Hp (ft)   T (K)  ISA dev   wind from/kt    w (m/s)\n";
        for (int ft = 0; ft <= 45000; ft += 1000) {
            WeatherSample s;
            w->sample(t, pos->lat_deg * units::deg, pos->lon_deg * units::deg, ft * units::ft, s);
            const double spd = std::hypot(s.wind[0], s.wind[1]);
            const double from = std::fmod(std::atan2(-s.wind[0], -s.wind[1]) / units::deg + 360.0, 360.0);
            char line[160];
            std::snprintf(line, sizeof line, "  %7d  %8.1f  %8.0f  %6.1f  %+6.1f   %03.0f/%5.1f   %+7.3f\n", ft,
                          s.ambient.p / 100.0, atmosphere::pressure_altitude(s.ambient.p) / units::ft, s.ambient.T,
                          s.isa_deviation, from, spd / units::kt, s.wind[2]);
            std::cout << line;
        }
        if (w->clamped_samples() > 0) std::cout << "(outside the grid or the forecast times: edge values held)\n";
    }
    if (d.has_errors()) std::cerr << d.to_string();
    return d.has_errors() ? 1 : 0;
}

void usage() {
    std::cout << "strangetide - 4D airliner trajectory prediction and fixed-route optimization\n"
                 "commands:\n"
                 "  demo [--out DIR] [--descent-mode M]    first build target (baseline, optimize, wind change)\n"
                 "  fly SCENARIO.json [--optimize] [--descent-mode path|speed] [--out DIR]\n"
                 "  route --airac DIR --route \"...\" [--arrival ICAO --star S --runway R --approach A\n"
                 "        --approach-transition T --gate FIX]\n"
                 "  sweep --airac DIR [--airports A,B] [--sample N] [--out DIR]  compile every procedure\n"
                 "  bench [--runs N] [--descent-mode M]    single-prediction latency\n"
                 "  aircraft-dump OUT.json                 write the synthetic aircraft package\n"
                 "  replan BEFORE.json AFTER.json [--restart-at S] [--no-cold]\n"
                 "                                         warm-started re-plan after a route or weather change\n"
                 "  grib FILE.grib2... [--point \"LAT,LON\" [--time T] [--vertical-wind]]\n"
                 "                                         GRIB2 inventory and a gridded-weather profile\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage();
        return 0;
    }
    // A long solve in a window-less process would otherwise be throttled by
    // Windows (EcoQoS) after a few seconds.
    request_full_cpu_performance();
    const std::string cmd = argv[1];
    const Args args = parse_args(argc, argv);
    try {
        if (cmd == "demo") return cmd_demo(args);
        if (cmd == "fly") return cmd_fly(args);
        if (cmd == "route") return cmd_route(args);
        if (cmd == "sweep") return cmd_sweep(args);
        if (cmd == "bench") return cmd_bench(args);
        if (cmd == "aircraft-dump") return cmd_aircraft_dump(args);
        if (cmd == "grib") return cmd_grib(args);
        if (cmd == "replan") return cmd_replan(args);
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    usage();
    return 2;
}
