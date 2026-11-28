// Experiments for the sparse multiphase NLP (milestone 5).
//
//   strangetide_nlp_experiments solve      [--out DIR]   NLP vs native optimizer, first-build arrival
//   strangetide_nlp_experiments compare    [--out DIR]   multiple shooting vs Hermite-Simpson, mesh refinement
//   strangetide_nlp_experiments warm-small [--out DIR]   warm vs cold after a wind change and an RTA shift
//   strangetide_nlp_experiments warm-structure [--out DIR]  hold inserted, direct-to, TOD moved
//   strangetide_nlp_experiments sgn-han    [--out DIR]   cruise + descent of the SGN-HAN scenario
//
// Each writes a JSON summary (and the trajectories as CSV) into DIR.

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <sstream>
#include <tuple>

#include "strangetide/nlp/arrival_nlp.hpp"
#include "strangetide/report.hpp"
#include "strangetide/scenario.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

using namespace strangetide;
using namespace strangetide::nlp;
using nlohmann::json;

namespace {

// Windows throttles long-running background processes (EcoQoS) several times
// after a few seconds; wall-time numbers need it off. SetProcessInformation(
// ProcessPowerThrottling) with ControlMask = EXECUTION_SPEED and StateMask = 0
// opts this process out. Looked up at run time (Windows 10 1709+).
bool disable_power_throttling() {
#ifdef _WIN32
    struct PowerThrottlingState {
        ULONG Version;
        ULONG ControlMask;
        ULONG StateMask;
    };
    using SetInfo = BOOL(WINAPI*)(HANDLE, int, LPVOID, DWORD);
    const HMODULE k32 = GetModuleHandleA("kernel32.dll");
    const auto set = k32 ? reinterpret_cast<SetInfo>(reinterpret_cast<void*>(GetProcAddress(k32, "SetProcessInformation")))
                         : nullptr;
    if (!set) return false;
    PowerThrottlingState s{1 /* PROCESS_POWER_THROTTLING_CURRENT_VERSION */,
                           0x1 /* PROCESS_POWER_THROTTLING_EXECUTION_SPEED */, 0 /* not throttled */};
    return set(GetCurrentProcess(), 4 /* ProcessPowerThrottling */, &s, sizeof(s)) != 0;
#else
    return true;
#endif
}

double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

struct Args {
    std::string cmd;
    std::map<std::string, std::string> opt;
    [[nodiscard]] std::string get(const std::string& k, const std::string& d = "") const {
        const auto it = opt.find(k);
        return it == opt.end() ? d : it->second;
    }
};

Args parse(int argc, char** argv) {
    Args a;
    if (argc > 1) a.cmd = argv[1];
    for (int i = 2; i < argc; ++i) {
        std::string s = argv[i];
        if (s.rfind("--", 0) == 0) {
            const std::string k = s.substr(2);
            if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) a.opt[k] = argv[++i];
            else a.opt[k] = "1";
        }
    }
    return a;
}

Trajectory dense_rollout(const Problem& p, const ProfileParams& prof, SimSettings s) {
    s.record_samples = true;
    s.sample_interval = 1.0;
    return simulate(p, prof, s);
}

std::string fmt(double v, int prec = 1) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(prec) << v;
    return os.str();
}

json stats_json(const NlpSolveStats& s) {
    return {{"status", s.status},       {"success", s.success},       {"warm", s.warm},
            {"iterations", s.iterations}, {"solve_wall_s", s.solve_wall}, {"build_wall_s", s.build_wall},
            {"objective_kg", s.objective}, {"variables", s.variables},  {"constraints", s.constraints},
            {"intervals", s.intervals}};
}

json replay_json(const NlpReplayReport& r) {
    return {{"accepted", r.accepted},
            {"reason", r.reason},
            {"max_crossing_time_error_s", r.max_crossing_time_error},
            {"worst_crossing", r.worst_crossing},
            {"fuel_nlp_kg", r.fuel_nlp},
            {"fuel_replay_kg", r.fuel_replay},
            {"fuel_error_kg", r.fuel_error},
            {"t_gate_nlp_s", r.t_gate_nlp},
            {"t_gate_replay_s", r.t_gate_replay},
            {"max_defect", {{"s_m", r.max_defect[kS]}, {"h_m", r.max_defect[kHe]}, {"V_mps", r.max_defect[kV]},
                            {"m_kg", r.max_defect[kM]}}},
            {"rhs_evaluations", r.trajectory.rhs_evaluations},
            {"replay_wall_s", r.trajectory.wall_time}};
}

// Smallest margins of the replayed trajectory (top n), for the report.
json margins_json(const Trajectory& t, std::size_t n = 12) {
    std::vector<const MarginRecord*> v;
    for (const MarginRecord& m : t.margins) {
        if (m.evaluated) v.push_back(&m);
    }
    auto score = [](const MarginRecord* m) {
        const double s = m->unit == "Mach" ? m->margin * 600 : m->unit == "ft" ? m->margin / 100 : m->margin;
        return s;
    };
    std::sort(v.begin(), v.end(), [&](auto a, auto b) { return score(a) < score(b); });
    json j = json::array();
    for (std::size_t i = 0; i < v.size() && i < n; ++i) {
        j.push_back({{"id", v[i]->id}, {"margin", v[i]->margin}, {"unit", v[i]->unit}, {"t", v[i]->t},
                     {"satisfied", v[i]->satisfied()}});
    }
    return j;
}

void print_result(const std::string& title, const NlpResult& r) {
    std::cout << "--- " << title << ": " << to_string(r.outcome) << " (" << r.reason << ")\n";
    for (const NlpSolveStats& s : r.rounds) {
        std::cout << "  ipopt " << s.status << ", " << s.iterations << " it, solve " << fmt(s.solve_wall, 2) << " s, build "
                  << fmt(s.build_wall, 2) << " s, J " << fmt(s.objective, 2) << " kg, " << s.variables << " vars, "
                  << s.constraints << " cons, " << s.intervals << " intervals" << (s.warm ? " [warm]" : " [cold]") << "\n"
                  << "    callbacks: f " << fmt(s.t_f, 2) << " g " << fmt(s.t_g, 2) << " grad_f " << fmt(s.t_grad_f, 2)
                  << " jac_g " << fmt(s.t_jac_g, 2) << " hess_l " << fmt(s.t_hess_l, 2) << " s\n";
    }
    if (r.replay) {
        const NlpReplayReport& p = *r.replay;
        std::cout << "  replay " << (p.accepted ? "accepted" : "REJECTED") << ": " << p.reason << "; fuel nlp "
                  << fmt(p.fuel_nlp, 2) << " / replay " << fmt(p.fuel_replay, 2) << " kg, gate t " << fmt(p.t_gate_nlp, 2)
                  << " / " << fmt(p.t_gate_replay, 2) << " s, max crossing err " << fmt(p.max_crossing_time_error, 3)
                  << " s (" << p.worst_crossing << "), defects s " << fmt(p.max_defect[kS], 2) << " m, h "
                  << fmt(p.max_defect[kHe], 2) << " m, V " << fmt(p.max_defect[kV], 3) << " m/s, m "
                  << fmt(p.max_defect[kM], 3) << " kg\n";
        for (const MarginRecord* m : p.trajectory.violations()) {
            std::cout << "    violated " << m->id << " " << m->margin << " " << m->unit << " at t=" << m->t << "\n";
        }
    }
}

void print_phases(const ArrivalSpec& spec, const nlp::WarmStart* sol) {
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        const PhaseSpec& p = spec.phases[k];
        std::cout << "  " << std::setw(32) << std::left << p.id << std::right << " N=" << std::setw(3) << p.intervals()
                  << " guess " << std::setw(7) << fmt(p.duration_guess) << " s";
        if (sol && k < sol->phases.size()) {
            const PhaseRecord& r = sol->phases[k];
            std::cout << "  ->  " << std::setw(7) << fmt(r.duration) << " s, end s " << fmt(r.x.back()[kS] / units::nm, 2)
                      << " NM, h " << fmt(r.x.back()[kHe] / units::ft, 0) << " ft, V " << fmt(r.x.back()[kV] / units::kt, 1)
                      << " kt TAS, m " << fmt(r.x.back()[kM], 1);
        }
        std::cout << "\n";
    }
}

void write_json(const std::string& dir, const std::string& name, const json& j) {
    if (dir.empty()) return;
    std::filesystem::create_directories(dir);
    std::ofstream(std::filesystem::path(dir) / name) << j.dump(2) << "\n";
}

void write_traj(const std::string& dir, const std::string& name, const Trajectory& t) {
    if (dir.empty()) return;
    std::filesystem::create_directories(dir);
    write_samples_csv(t, (std::filesystem::path(dir) / name).string());
}

// The first-build arrival with its native optimum (dense rollout of it).
struct Case {
    Scenario sc;
    OptimizationResult native;
    Trajectory dense;  // dense rollout of the native best schedule
    double native_wall = 0;
};

Case first_build_case(double headwind, bool optimize_native = true) {
    Case c{make_first_build_scenario(headwind), {}, {}, 0};
    const double t0 = now();
    if (optimize_native) {
        c.native = optimize(c.sc.problem, c.sc.baseline, c.sc.optimizer);
    } else {
        c.native.best = c.sc.baseline;
        c.native.outcome = OptimizationOutcome::SearchExhausted;
    }
    c.native_wall = now() - t0;
    c.dense = dense_rollout(c.sc.problem, c.native.best, c.sc.optimizer.rollout);
    return c;
}

NlpSettings default_settings() {
    NlpSettings s;
    s.print_level = 0;
    return s;
}

int cmd_solve(const Args& a) {
    const std::string out = a.get("out");
    const double wind = std::stod(a.get("wind", "40"));
    Case c = first_build_case(wind);
    std::cout << "native optimizer: " << to_string(c.native.outcome) << ", fuel " << fmt(c.native.trajectory.fuel_used, 2)
              << " kg, t " << fmt(c.native.trajectory.t_end, 1) << " s, " << c.native.rollouts << " rollouts, "
              << fmt(c.native.wall_time, 2) << " s\n";
    Diagnostics d;
    SpecOptions so;
    so.cruise_mach_lo = c.sc.optimizer.bounds.mach_min;  // the native search bounds
    so.cruise_mach_hi = c.sc.optimizer.bounds.mach_max;
    auto spec = derive_arrival_spec(c.sc.problem, c.native.best, c.dense, so, d);
    if (!spec) {
        std::cerr << d.to_string() << "\n";
        return 1;
    }
    const nlp::WarmStart guess = guess_from_trajectory(c.sc.problem, *spec, c.dense);
    std::cout << spec->note << "\n";
    NlpSettings s = default_settings();
    if (a.opt.count("hs")) s.transcription = Transcription::HermiteSimpson;
    if (a.opt.count("print")) s.print_level = std::stoi(a.get("print"));
    if (a.opt.count("jit")) s.jit = true;
    if (a.opt.count("sub")) s.surrogate.table_subdivisions = std::stoi(a.get("sub"));
    if (a.opt.count("lbfgs")) s.exact_hessian = false;
    {
        // The surrogates the NLP instance builds (same span and options).
        Diagnostics dd;
        const Surrogates sg = surrogates_for(c.sc.problem, *spec, s.surrogate, dd);
        std::cout << sg.note << "\n";
    }
    print_phases(*spec, nullptr);
    // Reduced-model cost of the native schedule: replay the guess itself.
    const NlpReplayReport guess_replay = replay_nlp(c.sc.problem, c.native.best, *spec, guess, s.replay);
    std::cout << "native schedule in the reduced model (replayed guess): fuel " << fmt(guess_replay.fuel_replay, 2)
              << " kg, gate " << fmt(guess_replay.t_gate_replay, 1) << " s, " << guess_replay.reason << "\n";
    const Trajectory* fallback = c.native.outcome == OptimizationOutcome::VerifiedFeasible ? &c.native.trajectory : nullptr;
    ArrivalOptions ao;
    ao.refine_rounds = std::stoi(a.get("refine", "0"));
    const NlpResult r = solve_arrival(c.sc.problem, c.native.best, *spec, guess, false, s, ao, fallback);
    print_result("NLP cold from the native optimum", r);
    print_phases(r.spec, &r.solution);
    if (!r.solution.phases.empty()) {
        // Diagnostic: the same controls on the smooth model (transcription error only).
        Diagnostics dd;
        double dur = 0;
        for (const PhaseSpec& p : r.spec.phases) dur += p.duration_guess;
        const Surrogates sg = build_surrogates(c.sc.problem, r.spec.x0[kS] - 5 * units::nm, r.spec.gate_station + 5 * units::nm,
                                               r.spec.t0 - 900.0, r.spec.t0 + 1.5 * dur + 1800.0, s.surrogate, dd);
        NlpReplayTolerances tol = s.replay;
        tol.smooth_model = &sg;
        const NlpReplayReport sm = replay_nlp(c.sc.problem, c.native.best, r.spec, r.solution, tol);
        std::cout << "  smooth-model replay: gate t " << fmt(sm.t_gate_replay, 2) << " s, fuel " << fmt(sm.fuel_replay, 2)
                  << " kg, max crossing err " << fmt(sm.max_crossing_time_error, 3) << " s, defects s "
                  << fmt(sm.max_defect[kS], 2) << " m, V " << fmt(sm.max_defect[kV], 3) << " m/s, m "
                  << fmt(sm.max_defect[kM], 3) << " kg\n";
        for (std::size_t k = 0; k < sm.node_states.size(); ++k) {
            const NlpX& ya = sm.node_states[k].back();
            const NlpX& yb = r.solution.phases[k].x.back();
            std::cout << "    end of " << std::setw(30) << std::left << r.spec.phases[k].id << std::right << " smooth-replay - nlp: s "
                      << fmt(ya[kS] - yb[kS], 1) << " m, h " << fmt(ya[kHe] - yb[kHe], 2) << " m, V "
                      << fmt(ya[kV] - yb[kV], 3) << " m/s, m " << fmt(ya[kM] - yb[kM], 3) << " kg\n";
        }
        if (a.opt.count("rates")) {
            const ModelConstants K = make_model_constants(c.sc.problem.aircraft, c.sc.problem.model);
            for (std::size_t k = 0; k < r.solution.phases.size(); ++k) {
                const PhaseRecord& rec = r.solution.phases[k];
                const PhaseSpec& ph = r.spec.phases[k];
                for (std::size_t i = 0; i < rec.u.size(); i += std::max<std::size_t>(1, rec.u.size() / 3)) {
                    const double t = rec.t0 + rec.tau[i] * rec.duration;
                    const double frac = ph.config.transit ? rec.tau[i] : 0.0;
                    const StageEval<double> e = smooth_stage(sg, K, rec.x[i], rec.u[i], t, frac, ph.config);
                    NativeStage ns;
                    native_stage(c.sc.problem, t, rec.x[i], rec.u[i], ph.config.flap_at(frac), ph.config.gear_at(frac), ns);
                    std::cout << "    rates " << std::setw(28) << std::left << ph.id << std::right << " i" << i << " sdot "
                              << fmt(e.sdot - ns.xdot[kS], 4) << " hdot " << fmt(e.hdot - ns.xdot[kHe], 4) << " vdot "
                              << fmt(e.vdot - ns.xdot[kV], 5) << " mdot " << fmt(e.mdot - ns.xdot[kM], 6) << " | thrust "
                              << fmt(e.thrust - ns.thrust, 1) << " drag " << fmt(e.drag - ns.drag, 1) << " n "
                              << fmt(e.n - ns.n, 5) << " wa " << fmt(e.w_along, 2) << "\n";
                }
            }
        }
        const auto err = interval_errors(c.sc.problem, sg, r.spec, r.solution, NlpX{1.0, 1.0, 1.0, 1.0});
        for (std::size_t k = 0; k < err.size(); ++k) {
            const PhaseRecord& rec = r.solution.phases[k];
            double worst = 0;
            std::size_t wi = 0;
            for (std::size_t i = 0; i < err[k].size(); ++i) {
                if (err[k][i] > worst) {
                    worst = err[k][i];
                    wi = i;
                }
            }
            std::cout << "    local error " << std::setw(30) << std::left << r.spec.phases[k].id << std::right << " max "
                      << fmt(worst, 3) << " (interval " << wi << ", h " << fmt((rec.tau[wi + 1] - rec.tau[wi]) * rec.duration, 1)
                      << " s, u " << fmt(rec.u[wi][kGammaU] / units::deg, 2) << " deg " << fmt(rec.u[wi][kEta], 3) << " "
                      << fmt(rec.u[wi][kSb], 3) << ")\n";
        }
    }
    json j = {{"native", {{"outcome", std::string(to_string(c.native.outcome))},
                          {"fuel_kg", c.native.trajectory.fuel_used},
                          {"t_gate_s", c.native.trajectory.t_end},
                          {"wall_s", c.native.wall_time},
                          {"rollouts", c.native.rollouts}}},
              {"native_in_reduced_model", replay_json(guess_replay)},
              {"nlp", {{"outcome", std::string(to_string(r.outcome))},
                       {"reason", r.reason},
                       {"stats", stats_json(r.stats)},
                       {"wall_s", r.wall_time}}}};
    if (r.replay) {
        j["nlp"]["replay"] = replay_json(*r.replay);
        j["nlp"]["margins"] = margins_json(r.replay->trajectory);
        write_traj(out, "nlp_replay.csv", r.replay->trajectory);
    }
    write_traj(out, "native.csv", c.dense);
    write_json(out, "results.json", j);
    return r.outcome == NlpOutcome::Verified ? 0 : 2;
}

}  // namespace

double gate_station_of(const Problem& p);

// Surrogate error along a cut (debugging aid).
int cmd_probe(const Args& a) {
    Diagnostics d;
    Scenario sc = make_first_build_scenario(40.0);
    if (a.opt.count("scenario")) sc = *load_scenario_file(a.get("scenario"), d);
    const Problem& P = sc.problem;
    std::cout << "route length " << P.route.length() / units::nm << " NM, gate " << gate_station_of(P) / units::nm << " NM\n";
    for (const RouteSegment& seg : P.route.segments()) {
        if (seg.s_end > std::stod(a.get("s0", "158")) * units::nm) {
            std::cout << "  segment " << seg.role << " " << seg.s_start / units::nm << " - " << seg.s_end / units::nm << " NM\n";
        }
    }
    const Surrogates sg = build_surrogates(P, std::stod(a.get("lo", "0")) * units::nm, P.route.length(), -900, 6000,
                                           NlpSettings{}.surrogate, d);
    std::cout << "s knots near the cut:";
    for (double k : sg.weather.axes()[0].knots) {
        if (k > std::stod(a.get("s0", "158")) * units::nm) std::cout << " " << fmt(k / units::nm, 4);
    }
    std::cout << "\n";
    {
        const auto& kn = sg.weather.axes()[0].knots;
        for (std::size_t i = 1; i < kn.size(); ++i) {
            const double dk = kn[i] - kn[i - 1];
            if (dk > 0 && dk < 0.2 * units::nm) std::cout << "  tight knots " << kn[i - 1] / units::nm << " -> " << kn[i] / units::nm << " NM (" << dk << " m)\n";
        }
    }
    std::cout << sg.note << "\n";
    {
        const double hh = std::stod(a.get("h", "9988"));
        for (double s : sg.s_grid) {
            if (s < std::stod(a.get("s0", "158")) * units::nm) continue;
            const PathPoint pp = P.route.point_at(s);
            WeatherSample ws;
            P.weather->sample(P.epoch_unix + 1000, pp.position.lat_deg * units::deg, pp.position.lon_deg * units::deg, hh, ws);
            double f[kWeatherFields];
            const double x[2] = {s, hh};
            sg.weather.eval(x, f);
            std::cout << "  grid s " << fmt(s / units::nm, 4) << " NM: T sample " << fmt(ws.ambient.T, 3) << " spline " << fmt(f[kTemp], 3) << " lat " << pp.position.lat_deg << " lon " << pp.position.lon_deg << "\n";
        }
    }
    const double h = std::stod(a.get("h", "9988"));
    for (double snm = std::stod(a.get("s0", "158")); snm <= std::stod(a.get("s1", "176")); snm += 0.25) {
        const double s = snm * units::nm;
        const PathPoint pp = P.route.point_at(s);
        WeatherSample ws;
        P.weather->sample(P.epoch_unix + 1000, pp.position.lat_deg * units::deg, pp.position.lon_deg * units::deg, h, ws);
        const double az = pp.azimuth_deg * units::deg;
        const double wa = ws.wind[0] * std::sin(az) + ws.wind[1] * std::cos(az);
        double f[kWeatherFields], rf[kRouteFields];
        const double x[3] = {s, h, 1000};
        sg.weather.eval(x, f);
        const double xs[1] = {s};
        sg.route.eval(xs, rf);
        const double sa = f[kWEast] * std::sin(rf[kAzimuth]) + f[kWNorth] * std::cos(rf[kAzimuth]);
        std::cout << fmt(snm, 2) << " NM az " << fmt(pp.azimuth_deg, 3) << " kappa " << pp.curvature << " wa " << fmt(wa, 4)
                  << " spline " << fmt(sa, 4) << " err " << fmt(sa - wa, 4) << " | T " << fmt(ws.ambient.T, 3) << " spline "
                  << fmt(f[kTemp], 3) << "\n";
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Shared helpers for the comparison and warm-start experiments

// Transcription error alone: the solution replayed on the NLP's own smooth model.
struct SmoothCheck2 {
    double crossing = kNaN, s = kNaN, fuel = kNaN;
};
SmoothCheck2 smooth_check(const Problem& p, const ProfileParams& prof, const NlpResult& r, const SurrogateOptions& so) {
    SmoothCheck2 c;
    if (r.solution.phases.empty()) return c;
    Diagnostics d;
    const Surrogates sg = surrogates_for(p, r.spec, so, d);  // the run's own surrogate options
    NlpReplayTolerances tol;
    tol.smooth_model = &sg;
    const NlpReplayReport rep = replay_nlp(p, prof, r.spec, r.solution, tol);
    c.crossing = rep.max_crossing_time_error;
    c.s = rep.max_defect[kS];
    c.fuel = rep.fuel_error;
    return c;
}

json phases_json(const NlpResult& r) {
    json j = json::array();
    for (std::size_t k = 0; k < r.solution.phases.size() && k < r.spec.phases.size(); ++k) {
        const PhaseRecord& p = r.solution.phases[k];
        j.push_back({{"id", p.id},
                     {"N", p.intervals()},
                     {"duration_s", p.duration},
                     {"t_end_s", p.t0 + p.duration},
                     {"end_station_nm", p.x.back()[kS] / units::nm},
                     {"end_h_ft", p.x.back()[kHe] / units::ft},
                     {"end_tas_kt", p.x.back()[kV] / units::kt},
                     {"end_mass_kg", p.x.back()[kM]}});
    }
    return j;
}

json result_json(const NlpResult& r, const Problem* problem = nullptr, const ProfileParams* prof = nullptr,
                 const NlpSettings& settings = NlpSettings{}) {
    json rounds = json::array();
    int it = 0;
    double sw = 0, bw = 0;
    for (const NlpSolveStats& s : r.rounds) {
        rounds.push_back(stats_json(s));
        it += s.iterations;
        sw += s.solve_wall;
        bw += s.build_wall;
    }
    json j = {{"outcome", std::string(to_string(r.outcome))},
              {"reason", r.reason},
              {"rounds", rounds},
              {"iterations_total", it},
              {"solve_wall_total_s", sw},
              {"build_wall_total_s", bw},
              {"wall_s", r.wall_time},
              {"nlp_fuel_kg", r.nlp_fuel},
              {"nlp_t_end_s", r.nlp_time},
              {"phases", r.spec.phases.size()},
              {"intervals", r.spec.total_intervals()},
              {"variables_last", r.stats.variables},
              {"improved_on_fallback", r.improved},
              {"fallback_returned", r.fallback},
              {"candidate_objective_kg", r.candidate_objective},
              {"fallback_objective_kg", r.fallback_objective},
              {"tie_tolerance_kg", r.tie_tolerance},
              {"reported_round", r.round},
              {"phase_summary", phases_json(r)}};
    if (r.replay) j["replay"] = replay_json(*r.replay);
    if (problem && prof) {
        const SmoothCheck2 c = smooth_check(*problem, *prof, r, settings.surrogate);
        j["smooth_model_replay"] = {{"max_crossing_time_error_s", c.crossing}, {"max_s_defect_m", c.s}, {"fuel_error_kg", c.fuel}};
    }
    return j;
}

double spec_fuel(const ArrivalSpec& spec, const nlp::WarmStart& sol) {
    return sol.phases.empty() ? kNaN : spec.x0[kM] - sol.phases.back().x.back()[kM];
}

int total_iterations(const NlpResult& r) {
    int it = 0;
    for (const NlpSolveStats& s : r.rounds) it += s.iterations;
    return it;
}

double total_solve(const NlpResult& r) {
    double w = 0;
    for (const NlpSolveStats& s : r.rounds) w += s.solve_wall;
    return w;
}

double total_build(const NlpResult& r) {
    double w = 0;
    for (const NlpSolveStats& s : r.rounds) w += s.build_wall;
    return w;
}

// One line per run (console, for the RESULTS tables).
void summary_line(const std::string& label, const NlpResult& r) {
    std::cout << "| " << label << " | " << to_string(r.outcome) << " | " << total_iterations(r) << " ("
              << r.rounds.size() << " solve" << (r.rounds.size() == 1 ? "" : "s") << ") | " << fmt(total_solve(r), 2) << " | "
              << fmt(total_build(r), 2) << " | " << fmt(r.nlp_fuel, 2) << " | ";
    if (r.replay) {
        std::cout << fmt(r.replay->fuel_replay, 2) << " | " << fmt(r.replay->t_gate_replay, 1) << " | "
                  << fmt(r.replay->max_crossing_time_error, 3) << " | " << fmt(r.replay->fuel_error, 3) << " | "
                  << fmt(r.replay->max_defect[kS], 1) << " |";
    } else {
        std::cout << " - | - | - | - | - |";
    }
    std::cout << " " << r.spec.total_intervals() << " |\n";
}

void summary_header() {
    std::cout << "| run | outcome | Ipopt iterations | solve s | build s | NLP fuel kg | replay fuel kg | replay gate s | "
                 "crossing err s | fuel err kg | max s defect m | intervals |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n";
}

CompiledRoute recompile(const FlightPlan& plan) {
    CompileOptions co;  // as make_first_build_scenario
    co.design_ground_speed = 500 * units::kt;
    co.design_bank = 25 * units::deg;
    Diagnostics d;
    auto r = compile_plan(plan, co, d);
    if (!r) throw std::runtime_error("route compile failed: " + d.to_string());
    return std::move(*r);
}

double gate_station_of(const Problem& p) {
    const auto& legs = p.route.plan().legs;
    const int g = p.gate.leg_index >= 0 ? p.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* c = p.route.crossing_for_leg(g);
    return c ? c->station : p.route.length();
}

// A problem variant flown first with a rollout of `profile`: its phase spec and
// the rollout guess (the "fresh seed" of a cold start).
struct Variant {
    std::string name;
    Problem problem;
    ProfileParams profile;
    Trajectory dense;
    ArrivalSpec spec;
    nlp::WarmStart guess;
};

// The first-build native search bounds on the cruise Mach (SpecOptions leaves it
// unbounded by default).
SpecOptions first_build_spec_options() {
    SpecOptions so;
    so.cruise_mach_lo = DecisionBounds{}.mach_min;
    so.cruise_mach_hi = DecisionBounds{}.mach_max;
    return so;
}

Variant make_variant(const std::string& name, Problem p, ProfileParams prof, const SimSettings& rollout,
                     const SpecOptions& so = first_build_spec_options()) {
    Variant v{name, std::move(p), prof, {}, {}, {}};
    v.dense = dense_rollout(v.problem, v.profile, rollout);
    if (!v.dense.reached_gate()) throw std::runtime_error(name + ": rollout did not reach the gate");
    Diagnostics d;
    auto spec = derive_arrival_spec(v.problem, v.profile, v.dense, so, d);
    if (!spec) throw std::runtime_error(name + ": " + d.to_string());
    v.spec = *spec;
    v.guess = guess_from_trajectory(v.problem, v.spec, v.dense);
    return v;
}

NlpSettings experiment_settings() {
    NlpSettings s;
    s.print_level = 0;
    return s;
}

// The base case of the warm-start experiments: first build, 40 kt, native optimum,
// NLP solved cold (one refinement round) and verified.
struct Base {
    Case c;
    Variant v;
    NlpResult r;
};

Base solve_base(int refine) {
    Base b{first_build_case(40.0), {}, {}};
    b.v = make_variant("base", b.c.sc.problem, b.c.native.best, b.c.sc.optimizer.rollout);
    ArrivalOptions ao;
    ao.refine_rounds = refine;
    b.r = solve_arrival(b.v.problem, b.v.profile, b.v.spec, b.v.guess, false, experiment_settings(), ao,
                        &b.c.native.trajectory);
    return b;
}

NlpResult warm_from(const Variant& v, const nlp::WarmStart& prev, SpliceOptions sopt, int refine, const Trajectory* fallback,
                    SpliceReport* rep, const NlpSettings& s) {
    ArrivalOptions ao;
    ao.refine_rounds = refine;
    const nlp::WarmStart init = splice_warm_start(prev, v.spec, v.guess, sopt, rep);
    return solve_arrival(v.problem, v.profile, v.spec, init, true, s, ao, fallback);
}

std::pair<NlpResult, NlpResult> cold_vs_warm(const Variant& v, const nlp::WarmStart& prev, SpliceOptions sopt, int refine,
                                             const Trajectory* fallback, SpliceReport* rep, const NlpSettings& s) {
    ArrivalOptions ao;
    ao.refine_rounds = refine;
    NlpResult cold = solve_arrival(v.problem, v.profile, v.spec, v.guess, false, s, ao, fallback);
    NlpResult warm = warm_from(v, prev, sopt, refine, fallback, rep, s);
    return {std::move(cold), std::move(warm)};
}

// A file name from a run label (no spaces or punctuation).
std::string file_label(const std::string& label) {
    std::string out;
    for (const char ch : label) {
        const bool ok = std::isalnum(static_cast<unsigned char>(ch)) != 0 || ch == '-' || ch == '.';
        out += ok ? static_cast<char>(std::tolower(static_cast<unsigned char>(ch))) : '_';
    }
    return out;
}

// ---------------------------------------------------------------------------
// Experiment: multiple shooting vs Hermite-Simpson, and mesh refinement.
int cmd_compare(const Args& a) {
    const std::string out = a.get("out");
    Case c = first_build_case(40.0);
    struct Config {
        std::string label;
        Transcription tr;
        int rk4;
        double mesh;  // interval-length divisor
        int refine;
    };
    const std::vector<Config> configs = {
        {"MS RK4x1, base mesh", Transcription::MultipleShooting, 1, 1.0, 0},
        {"MS RK4x2, base mesh", Transcription::MultipleShooting, 2, 1.0, 0},
        {"MS RK4x4, base mesh", Transcription::MultipleShooting, 4, 1.0, 0},
        {"HS, base mesh", Transcription::HermiteSimpson, 1, 1.0, 0},
        {"HS, 2x mesh", Transcription::HermiteSimpson, 1, 2.0, 0},
        {"MS RK4x2, coarse mesh (1/2) + 2 refinements", Transcription::MultipleShooting, 2, 0.5, 2},
        {"MS RK4x2, base mesh + 2 refinements", Transcription::MultipleShooting, 2, 1.0, 2},
        {"HS, base mesh + 2 refinements", Transcription::HermiteSimpson, 1, 1.0, 2},
    };
    json runs = json::array();
    summary_header();
    std::vector<std::string> extra;
    for (const Config& cf : configs) {
        SpecOptions so = first_build_spec_options();
        so.cruise_dt /= cf.mesh;
        so.descent_dt /= cf.mesh;
        so.config_dt /= cf.mesh;
        so.hold_dt /= cf.mesh;
        const Variant v = make_variant(cf.label, c.sc.problem, c.native.best, c.sc.optimizer.rollout, so);
        NlpSettings s = experiment_settings();
        s.transcription = cf.tr;
        s.rk4_steps = cf.rk4;
        ArrivalOptions ao;
        ao.refine_rounds = cf.refine;
        const NlpResult r = solve_arrival(v.problem, v.profile, v.spec, v.guess, false, s, ao, &c.native.trajectory);
        summary_line(cf.label, r);
        json j = result_json(r, &v.problem, &v.profile, s);
        {
            const auto& sm = j["smooth_model_replay"];
            std::ostringstream os;
            os << "| " << cf.label << " | " << r.spec.total_intervals() << " | " << j["variables_last"].dump() << " | "
               << fmt(sm["max_crossing_time_error_s"].get<double>(), 3) << " | " << fmt(sm["max_s_defect_m"].get<double>(), 2)
               << " | " << fmt(sm["fuel_error_kg"].get<double>(), 4) << " | " << (r.improved ? "yes" : "no") << " |";
            extra.push_back(os.str());
        }
        j["label"] = cf.label;
        j["transcription"] = std::string(to_string(cf.tr));
        j["rk4_steps"] = cf.rk4;
        j["mesh_divisor"] = cf.mesh;
        j["refine_rounds"] = cf.refine;
        runs.push_back(j);
    }
    std::cout << "\ntranscription error (replay on the NLP's own smooth model):\n"
              << "| run | intervals | variables | crossing err s | max s defect m | fuel err kg | beats native |\n"
              << "|---|---|---|---|---|---|---|\n";
    for (const std::string& l : extra) std::cout << l << "\n";
    write_json(out, "results.json",
               {{"native", {{"fuel_kg", c.native.trajectory.fuel_used}, {"t_gate_s", c.native.trajectory.t_end},
                            {"wall_s", c.native.wall_time}}},
                {"runs", runs}});
    return 0;
}

// ---------------------------------------------------------------------------
// Experiment: warm vs cold after small changes (same structure).
int cmd_warm_small(const Args& a) {
    const std::string out = a.get("out");
    const Base b = solve_base(1);
    std::cout << "base: " << to_string(b.r.outcome) << " (" << b.r.reason << "), fuel " << fmt(b.r.nlp_fuel, 2) << " kg, "
              << total_iterations(b.r) << " iterations\n";
    if (b.r.outcome != NlpOutcome::Verified) return 2;
    const NlpSettings s = experiment_settings();
    json runs = json::array();
    summary_header();
    summary_line("base (40 kt), cold from the native optimum", b.r);
    runs.push_back({{"label", "base"}, {"result", result_json(b.r)}});
    // Wind perturbations: only the weather changes; the seed is a rollout of the
    // previous native schedule in the new wind.
    for (double wind : {35.0, 45.0}) {
        Scenario sc = make_first_build_scenario(wind);
        const Variant v = make_variant("wind " + fmt(wind, 0) + " kt", sc.problem, b.c.native.best, sc.optimizer.rollout);
        SpliceReport rep;
        auto [cold, warm] = cold_vs_warm(v, b.r.solution, {}, 1, nullptr, &rep, s);
        summary_line(v.name + ", cold (rollout seed)", cold);
        summary_line(v.name + ", warm (previous NLP, duals)", warm);
        runs.push_back({{"label", v.name}, {"splice", rep.summary()}, {"cold", result_json(cold, &v.problem, &v.profile)}, {"warm", result_json(warm, &v.problem, &v.profile)}});
    }
    // RTA shift: [1380, 1440] -> [1350, 1410] at SYNB (the previous crossing, 1439 s, becomes late).
    {
        Problem p = b.c.sc.problem;
        FlightPlan plan = p.route.plan();
        for (PlanLeg& l : plan.legs) {
            if (l.fix_ident == "SYNB") l.rta = TimeWindow{1350.0, 1410.0, 0.0, "1350-1410 s"};
        }
        p.route = recompile(plan);
        const Variant v = make_variant("RTA 1350-1410 s", p, b.c.native.best, b.c.sc.optimizer.rollout);
        SpliceReport rep;
        auto [cold, warm] = cold_vs_warm(v, b.r.solution, {}, 1, nullptr, &rep, s);
        summary_line(v.name + ", cold (rollout seed)", cold);
        summary_line(v.name + ", warm (previous NLP, duals)", warm);
        json jr = {{"label", v.name}, {"splice", rep.summary()}, {"cold", result_json(cold, &v.problem, &v.profile)}, {"warm", result_json(warm, &v.problem, &v.profile)}};
        // Same solver instance: only the window bounds change (no rebuild, no recompilation).
        ArrivalNlp nlp(b.v.problem, b.v.profile, b.r.spec, s);
        nlp::WarmStart s0, s1;
        const NlpSolveStats st0 = nlp.solve(b.r.solution, true, s0);  // re-converge on this instance
        nlp.set_window("rta.SYN SYNB", 1350.0 + 1.0, 1410.0 - 1.0);
        const NlpSolveStats st1 = nlp.solve(s0, true, s1);
        const NlpReplayReport rp = replay_nlp(p, b.c.native.best, nlp.spec(), s1, s.replay);
        std::cout << "| RTA shift on the same instance (set_window), warm | " << (rp.accepted ? "verified" : "unverified")
                  << " | " << st1.iterations << " | " << fmt(st1.solve_wall, 2) << " | 0 (reused) | "
                  << fmt(spec_fuel(nlp.spec(), s1), 2) << " | " << fmt(rp.fuel_replay, 2) << " | " << fmt(rp.t_gate_replay, 1)
                  << " | " << fmt(rp.max_crossing_time_error, 3) << " | " << fmt(rp.fuel_error, 3) << " | "
                  << fmt(rp.max_defect[kS], 1) << " | " << nlp.spec().total_intervals() << " |\n";
        jr["same_instance"] = {{"reconverge", stats_json(st0)}, {"shifted", stats_json(st1)}, {"replay", replay_json(rp)}};
        runs.push_back(jr);
    }
    write_json(out, "results.json", {{"runs", runs}});
    return 0;
}

// ---------------------------------------------------------------------------
// Experiment: warm vs cold after structure changes.
int cmd_warm_structure(const Args& a) {
    const std::string out = a.get("out");
    const Base b = solve_base(1);
    std::cout << "base: " << to_string(b.r.outcome) << " (" << b.r.reason << "), fuel " << fmt(b.r.nlp_fuel, 2) << " kg, "
              << total_iterations(b.r) << " iterations\n";
    if (b.r.outcome != NlpOutcome::Verified) return 2;
    const NlpSettings s = experiment_settings();
    const Problem& P0 = b.c.sc.problem;
    const ProfileParams& best = b.c.native.best;
    const double gate0 = gate_station_of(P0);
    json runs = json::array();
    summary_header();
    summary_line("base (40 kt), cold from the native optimum", b.r);

    auto record = [&](const Variant& v, const std::string& mode, const NlpResult& cold, const NlpResult& warm,
                      const SpliceReport& rep) {
        summary_line(v.name + ", cold (rollout seed)", cold);
        summary_line(v.name + ", warm " + mode + (warm.stats.partial_warm ? " [partial-splice options]" : ""), warm);
        std::cout << "    splice: " << rep.summary() << "\n";
        std::cout << "    phases:";
        for (const PhaseSpec& p : v.spec.phases) std::cout << " " << p.id;
        std::cout << "\n";
        runs.push_back({{"label", v.name},
                        {"warm_mode", mode},
                        {"splice", rep.summary()},
                        {"cold", result_json(cold, &v.problem, &v.profile)},
                        {"warm", result_json(warm, &v.problem, &v.profile)}});
        if (cold.replay) write_traj(out, file_label(v.name) + "_cold.csv", cold.replay->trajectory);
        if (warm.replay) write_traj(out, file_label(v.name + " warm " + std::to_string(runs.size())) + ".csv",
                                    warm.replay->trajectory);
    };

    const std::string only = a.get("only");
    // 1. A hold inserted at SYNB (one lap, right turns, at the cruise level).
    if (only.empty() || only == "hold") {
        Problem p = P0;
        FlightPlan plan = p.route.plan();
        std::size_t ib = 0;
        while (plan.legs[ib].fix_ident != "SYNB") ++ib;
        PlanLeg hold;
        hold.id = "HOLD SYNB";
        hold.type = LegType::HM;
        hold.fix_ident = "SYNB";
        hold.fix = plan.legs[ib].fix;
        hold.corridor_half_width = plan.legs[ib].corridor_half_width;
        hold.source = "user hold";
        // At the cruise level: the compiler sizes the pattern (ICAO speed, turn radius) for
        // the hold's altitude, 10,000 ft by default, which is not flyable at FL350.
        AltitudeWindow hw;
        hw.lower = 34000 * units::ft;
        hw.datum = AltitudeDatum::PressureAltitude;
        hw.altimeter_setting = phys::p0;
        hw.published = "at or above FL340";
        hold.altitude = hw;
        HoldSpec hs;
        hs.inbound_course_deg = geo::inverse(plan.legs[ib - 1].fix, plan.legs[ib].fix).azi2_deg;
        hs.turn = TurnDirection::Right;
        hs.exit = HoldSpec::Exit::Laps;
        hs.laps = 1;
        hold.hold = hs;
        plan.legs.insert(plan.legs.begin() + static_cast<std::ptrdiff_t>(ib) + 1, hold);
        p.route = recompile(plan);
        ProfileParams prof = best;
        const double shift = gate_station_of(p) - gate0;
        prof.tod_station += shift;
        prof.decel_station += shift;
        const Variant v = make_variant("hold at SYNB", p, prof, b.c.sc.optimizer.rollout);
        SpliceReport rep;
        auto [cold, warm] = cold_vs_warm(v, b.r.solution, {}, 1, nullptr, &rep, s);
        record(v, "(spliced; hold from the rollout, zero duals)", cold, warm, rep);
    }
    // 2. Direct-to: SYNA -> SYNG (SYNB and its RTA removed).
    if (only.empty() || only == "direct") {
        Problem p = P0;
        FlightPlan plan = p.route.plan();
        plan.legs.erase(std::remove_if(plan.legs.begin(), plan.legs.end(),
                                       [](const PlanLeg& l) { return l.fix_ident == "SYNB"; }),
                        plan.legs.end());
        p.route = recompile(plan);
        ProfileParams prof = best;
        const double gate = gate_station_of(p);
        prof.tod_station = gate - (gate0 - best.tod_station);
        prof.decel_station = gate - (gate0 - best.decel_station);
        const Variant v = make_variant("direct-to SYNG", p, prof, b.c.sc.optimizer.rollout);
        ArrivalOptions ao;
        ao.refine_rounds = 1;
        const NlpResult cold = solve_arrival(v.problem, v.profile, v.spec, v.guess, false, s, ao, nullptr);  // once
        for (const auto mode : {SpliceOptions::Unmatched::DistanceToGate, SpliceOptions::Unmatched::FromGuess}) {
            SpliceOptions so;
            so.unmatched = mode;
            SpliceReport rep;
            const NlpResult warm = warm_from(v, b.r.solution, so, 1, nullptr, &rep, s);
            record(v, mode == SpliceOptions::Unmatched::DistanceToGate ? "(new cruise by distance to the gate)"
                                                                       : "(new cruise from the rollout)",
                   cold, warm, rep);
        }
    }
    // 3. TOD moved before SYNB: "at or below FL250" at SYNB.
    if (only.empty() || only == "tod") {
        Problem p = P0;
        FlightPlan plan = p.route.plan();
        for (PlanLeg& l : plan.legs) {
            if (l.fix_ident != "SYNB") continue;
            AltitudeWindow w;
            w.upper = 25000 * units::ft;
            w.datum = AltitudeDatum::PressureAltitude;
            w.altimeter_setting = phys::p0;
            w.published = "at or below FL250";
            l.altitude = w;
        }
        p.route = recompile(plan);
        ProfileParams prof = best;
        prof.tod_station = estimate_tod_station(p, best) - 3 * units::nm;
        const Variant v = make_variant("TOD before SYNB (FL250B)", p, prof, b.c.sc.optimizer.rollout);
        ArrivalOptions ao;
        ao.refine_rounds = 1;
        const NlpResult cold = solve_arrival(v.problem, v.profile, v.spec, v.guess, false, s, ao, nullptr);  // once
        for (const auto mode : {SpliceOptions::Unmatched::FromGuess, SpliceOptions::Unmatched::DistanceToGate}) {
            SpliceOptions so;
            so.unmatched = mode;
            SpliceReport rep;
            const NlpResult warm = warm_from(v, b.r.solution, so, 1, nullptr, &rep, s);
            record(v, mode == SpliceOptions::Unmatched::FromGuess ? "(new phases from the rollout)"
                                                                  : "(new phases by distance to the gate)",
                   cold, warm, rep);
        }
    }
    write_json(out, "results.json", {{"runs", runs}});
    return 0;
}

// ---------------------------------------------------------------------------
// Experiment: SGN-HAN cruise + descent (B737-800 prior, AIRAC route).
int cmd_sgn_han(const Args& a) {
    const std::string out = a.get("out");
    const std::string path = a.get("scenario", "data/scenarios/sgn_han_b738.json");
    Diagnostics d;
    auto sc = load_scenario_file(path, d);
    if (!sc) {
        std::cerr << d.to_string() << "\n";
        return 1;
    }
    const double t0 = now();
    const OptimizationResult nat = optimize(sc->problem, sc->baseline, sc->optimizer);
    const double native_wall = now() - t0;
    std::cout << "native optimizer: " << to_string(nat.outcome) << ", fuel " << fmt(nat.trajectory.fuel_used, 2) << " kg, t "
              << fmt(nat.trajectory.t_end, 1) << " s, " << fmt(native_wall, 1) << " s\n";
    SpecOptions so;
    so.start_time = kNaN;  // from the native top of climb (cruise capture)
    so.cruise_mach_lo = sc->optimizer.bounds.mach_min;
    so.cruise_mach_hi = sc->optimizer.bounds.mach_max;
    const Variant v = make_variant("SGN-HAN", sc->problem, nat.best, sc->optimizer.rollout, so);
    std::cout << v.spec.note << "\n";
    print_phases(v.spec, nullptr);
    {
        // Finite stage values at every guess node (smooth model).
        Diagnostics dd;
        const Surrogates sg = surrogates_for(v.problem, v.spec, NlpSettings{}.surrogate, dd);
        std::cout << sg.note << "\n";
        const ModelConstants K = make_model_constants(v.problem.aircraft, v.problem.model);
        int bad = 0;
        for (std::size_t k = 0; k < v.guess.phases.size() && bad < 5; ++k) {
            const PhaseRecord& r = v.guess.phases[k];
            for (std::size_t i = 0; i < r.x.size() && bad < 5; ++i) {
                const NlpU& u = r.u[std::min(i, r.u.size() - 1)];
                const double frac = v.spec.phases[k].config.transit ? r.tau[i] : 0.0;
                const StageEval<double> e =
                    smooth_stage(sg, K, r.x[i], u, r.t0 + r.tau[i] * r.duration, frac, v.spec.phases[k].config);
                if (!std::isfinite(e.sdot + e.hdot + e.vdot + e.mdot + e.cas)) {
                    ++bad;
                    std::cout << "  non-finite stage at " << r.id << " node " << i << ": s " << r.x[i][kS] / units::nm
                              << " NM h " << r.x[i][kHe] << " V " << r.x[i][kV] << " m " << r.x[i][kM] << " | gamma "
                              << u[kGammaU] << " eta " << u[kEta] << " sb " << u[kSb] << " | sdot " << e.sdot << " vdot "
                              << e.vdot << " w " << e.w_along << "/" << e.w_cross << " T " << e.temp << " p " << e.p
                              << " hp " << e.hp << " thrust " << e.thrust << " ff " << e.ff << "\n";
                }
            }
        }
    }
    const TrajectorySample s0 = sample_at(v.dense, v.spec.t0);
    const double native_fuel_from_start = s0.mass - v.dense.mass_end;
    const double native_time_from_start = v.dense.t_end - v.spec.t0;
    NlpSettings s = experiment_settings();
    if (a.opt.count("sub")) s.surrogate.table_subdivisions = std::stoi(a.get("sub"));
    ArrivalOptions ao;
    ao.refine_rounds = std::stoi(a.get("refine", "1"));
    const Trajectory* fb = (nat.outcome == OptimizationOutcome::VerifiedFeasible ||
                            nat.outcome == OptimizationOutcome::VerifiedWithSlack)
                               ? &nat.trajectory
                               : nullptr;
    const NlpResult r = solve_arrival(v.problem, v.profile, v.spec, v.guess, false, s, ao, fb);
    print_result("SGN-HAN NLP", r);
    json attribution = json::array();
    if (!r.solution.phases.empty() && r.replay) {
        // Drift attribution with frozen controls (Codex consult, item 1): the NLP's
        // controls, durations and mesh replayed on smooth models differing in one
        // ingredient each, against the NLP's own times and the native-stage replay.
        struct Model {
            std::string label;
            SurrogateOptions so;
            bool frame_terms;
        };
        SurrogateOptions uniform = s.surrogate;
        uniform.cluster_kinks = false;
        const std::vector<Model> models = {{"smooth (NLP surrogates)", s.surrogate, true},
                                           {"smooth, uniform h grid (no kink clusters)", uniform, true},
                                           {"smooth, no frame terms", s.surrogate, false}};
        auto at_station = [](const Trajectory& t, double station) {
            for (const CrossingRecord& c : t.crossings) {
                if (std::abs(c.station - station) < 5.0) return c.t;
            }
            return kNaN;
        };
        {
            // Local transcription error per phase (smooth model, m / m / m/s / kg per interval).
            Diagnostics dd;
            const Surrogates sg = surrogates_for(v.problem, r.spec, s.surrogate, dd);
            const auto err = interval_errors(v.problem, sg, r.spec, r.solution, NlpX{1.0, 1.0, 0.01, 0.01});
            for (std::size_t k = 0; k < err.size(); ++k) {
                double worst = 0, sum = 0;
                for (double e : err[k]) {
                    worst = std::max(worst, e);
                    sum += e;
                }
                std::cout << "  local error " << std::setw(34) << std::left << r.spec.phases[k].id << std::right << " max "
                          << fmt(worst, 2) << " sum " << fmt(sum, 2) << " (" << err[k].size() << " intervals)\n";
            }
        }
        std::vector<NlpReplayReport> reps;
        for (const Model& m : models) {
            Problem P2 = v.problem;
            P2.model.earth_frame_terms = m.frame_terms;
            Diagnostics dd;
            const Surrogates sg = surrogates_for(P2, r.spec, m.so, dd);
            NlpReplayTolerances tol = s.replay;
            tol.smooth_model = &sg;
            reps.push_back(replay_nlp(P2, v.profile, r.spec, r.solution, tol));
            std::cout << "  " << m.label << ": " << sg.note << "\n";
        }
        std::cout << "\ndrift attribution (crossing time minus the NLP's, s; frozen NLP controls):\n| fix | NLP t s | native "
                     "replay | ";
        for (const Model& m : models) std::cout << m.label << " | ";
        std::cout << "\n|---|---|---|---|---|---|\n";
        for (std::size_t k = 0; k < r.spec.phases.size(); ++k) {
            const PhaseSpec& ph = r.spec.phases[k];
            if (ph.end != PhaseSpec::End::Station) continue;
            const double tn = r.solution.phases[k].t0 + r.solution.phases[k].duration;
            const double tr = at_station(r.replay->trajectory, ph.end_station);
            json row = {{"fix", ph.to}, {"t_nlp_s", tn}, {"native_replay_late_s", tr - tn}};
            std::cout << "| " << ph.to << " | " << fmt(tn, 2) << " | " << fmt(tr - tn, 3) << " | ";
            for (std::size_t q = 0; q < models.size(); ++q) {
                const double ts = at_station(reps[q].trajectory, ph.end_station);
                std::cout << fmt(ts - tn, 3) << " | ";
                row[models[q].label] = ts - tn;
            }
            std::cout << "\n";
            attribution.push_back(row);
        }
    }
    print_phases(r.spec, &r.solution);
    summary_header();
    summary_line("SGN-HAN, cold from the native optimum", r);
    std::cout << "native from the NLP start (t=" << fmt(v.spec.t0, 1) << " s): fuel " << fmt(native_fuel_from_start, 2)
              << " kg, time " << fmt(native_time_from_start, 1) << " s\n";
    json j = {{"native", {{"outcome", std::string(to_string(nat.outcome))},
                          {"fuel_kg", nat.trajectory.fuel_used},
                          {"t_gate_s", nat.trajectory.t_end},
                          {"wall_s", native_wall},
                          {"fuel_from_nlp_start_kg", native_fuel_from_start},
                          {"time_from_nlp_start_s", native_time_from_start}}},
              {"nlp_start_s", v.spec.t0},
              {"nlp", result_json(r, &v.problem, &v.profile, s)},
              {"drift_attribution", attribution}};
    if (r.replay) {
        j["nlp"]["margins"] = margins_json(r.replay->trajectory);
        write_traj(out, "nlp_replay.csv", r.replay->trajectory);
    }
    write_traj(out, "native.csv", v.dense);
    write_json(out, "results.json", j);
    return r.outcome == NlpOutcome::Verified ? 0 : 2;
}

// Debug: solve from the baseline schedule (as the CasADi tests do), then
// re-solve warm from the solution on a fresh instance.
int cmd_rewarm(const Args& a) {
    Scenario sc = make_first_build_scenario(40.0);
    SimSettings rs = sc.optimizer.rollout;
    rs.record_samples = true;
    rs.sample_interval = 1.0;
    const Trajectory native = simulate(sc.problem, sc.baseline, rs);
    Diagnostics d;
    const ArrivalSpec spec = *derive_arrival_spec(sc.problem, sc.baseline, native, first_build_spec_options(), d);
    const nlp::WarmStart guess = guess_from_trajectory(sc.problem, spec, native);
    NlpSettings s = experiment_settings();
    ArrivalOptions ao;
    ao.refine_rounds = std::stoi(a.get("refine", "1"));
    const NlpResult r = solve_arrival(sc.problem, sc.baseline, spec, guess, false, s, ao, &native);
    print_result("baseline-seeded solve", r);
    if (a.opt.count("print")) s.print_level = std::stoi(a.get("print"));
    ArrivalNlp nlp(sc.problem, sc.baseline, r.spec, s);
    nlp::WarmStart w;
    const NlpSolveStats st = nlp.solve(r.solution, true, w);
    std::cout << "re-solve warm: " << st.status << ", " << st.iterations << " it, J " << fmt(st.objective, 2) << "\n";
    nlp::WarmStart c;
    const NlpSolveStats sc2 = nlp.solve(primal_only(r.solution), false, c);
    std::cout << "re-solve cold (same primal): " << sc2.status << ", " << sc2.iterations << " it, J " << fmt(sc2.objective, 2)
              << "\n";
    return 0;
}

// Diagnostic: evaluate every NLP variable bound and constraint at the native
// seed (before Ipopt runs) and print every violation per phase.
int seed_check_one(const std::string& path) {
    Diagnostics d;
    auto sc = load_scenario_file(path, d);
    if (!sc) {
        std::cerr << d.to_string() << "\n";
        return 1;
    }
    const OptimizationResult nat = optimize(sc->problem, sc->baseline, sc->optimizer);
    std::cout << "=== " << path << " ===\n";
    std::cout << "native: " << to_string(nat.outcome) << ", fuel " << fmt(nat.trajectory.fuel_used, 2) << " kg, t "
              << fmt(nat.trajectory.t_end, 1) << " s, config_req=" << (configuration_required(sc->problem) ? 1 : 0)
              << ", descent_req=" << (descent_required(sc->problem, nat.best) ? 1 : 0)
              << ", cruise_hp=" << fmt(nat.best.cruise_pressure_altitude / units::ft, 0) << " ft"
              << ", soft(t/a/s)=" << sc->problem.soft.time << "/" << sc->problem.soft.altitude << "/"
              << sc->problem.soft.speed << "\n";
    SpecOptions so;
    so.start_time = kNaN;
    so.cruise_mach_lo = sc->optimizer.bounds.mach_min;
    so.cruise_mach_hi = sc->optimizer.bounds.mach_max;
    const Variant v = make_variant(path, sc->problem, nat.best, sc->optimizer.rollout, so);
    std::cout << "native events (mode/phase/config):\n";
    for (const EventRecord& e : v.dense.events) {
        if (e.kind == "mode" || e.kind == "phase" || e.kind == "config") {
            std::cout << "  t=" << fmt(e.t, 1) << " s=" << fmt(e.station / units::nm, 2) << " NM [" << e.kind << "] "
                      << e.detail << "\n";
        }
    }
    std::cout << v.spec.note << "\n";
    for (const PhaseSpec& ph : v.spec.phases) {
        std::cout << "  " << ph.id << " N=" << ph.intervals() << " dur=" << fmt(ph.duration_guess, 1) << " ["
                  << fmt(ph.duration_lb, 1) << "," << fmt(ph.duration_ub, 1) << "] s="
                  << fmt(ph.s_begin_guess / units::nm, 2) << "->" << fmt(ph.s_end_guess / units::nm, 2)
                  << " NM gam=[" << fmt(ph.gamma_min / units::deg, 1) << "," << fmt(ph.gamma_max / units::deg, 1)
                  << "] lvl=" << ph.level << " bank=" << (ph.max_bank < 1e10 ? fmt(ph.max_bank / units::deg, 1) : "inf")
                  << " caps=";
        for (const SpeedCapSpec& c : ph.caps) {
            std::cout << c.id << (c.lower ? ">=" : "<=")
                      << (c.mach ? fmt(c.value, 3) + "M" : fmt(c.value / units::kt, 1) + "kt") << " ";
        }
        if (!ph.end_windows.empty()) {
            std::cout << "wins=";
            for (const WindowSpec& w : ph.end_windows) {
                std::cout << w.id << "[" << (w.lower > -1e100 ? fmt(w.lower, 2) : "-inf") << ","
                          << (w.upper < 1e100 ? fmt(w.upper, 2) : "+inf") << "] ";
            }
        }
        std::cout << "\n";
    }
    NlpSettings s = experiment_settings();
    ArrivalNlp nlp(v.problem, v.profile, v.spec, s);
    const auto viols = nlp.evaluate(v.guess, 1e-4);
    std::cout << "seed constraint/bound violations (>" << 1e-4 << "): " << viols.size() << " rows\n";
    struct Agg {
        int count = 0;
        double max_viol = 0;
        ConstraintViolation worst;
    };
    std::map<std::tuple<std::string, std::string, std::string>, Agg> agg;
    for (const ConstraintViolation& cv : viols) {
        auto& a2 = agg[{cv.phase, cv.kind, cv.name}];
        ++a2.count;
        if (cv.violation > a2.max_viol) {
            a2.max_viol = cv.violation;
            a2.worst = cv;
        }
    }
    for (const auto& [k, ag] : agg) {
        const ConstraintViolation& w = ag.worst;
        std::cout << "  " << std::setw(32) << std::left << w.phase << std::setw(8) << w.kind << std::setw(36) << w.name
                  << " count=" << std::setw(3) << std::right << ag.count << " worst=" << fmt(w.violation, 4)
                  << " (at idx " << w.index << ": val=" << fmt(w.value, 4) << " ["
                  << (w.lb > -1e100 ? fmt(w.lb, 4) : "-inf") << ", " << (w.ub < 1e100 ? fmt(w.ub, 4) : "+inf") << "])\n";
    }
    const NlpReplayReport gr = replay_nlp(v.problem, v.profile, v.spec, v.guess, s.replay);
    std::cout << "seed replay: " << (gr.accepted ? "accepted" : "REJECTED") << " (" << gr.reason << "); fuel "
              << fmt(gr.fuel_replay, 2) << " kg, gate t " << fmt(gr.t_gate_replay, 1) << " s, max xing err "
              << fmt(gr.max_crossing_time_error, 3) << " s\n";
    for (const MarginRecord* m : gr.trajectory.violations()) {
        std::cout << "  seed replay violated: " << m->id << " " << m->margin << " " << m->unit << " at t=" << m->t << "\n";
    }
    return 0;
}

int cmd_seed_check(const Args& a) {
    if (a.opt.count("all")) {
        std::vector<std::string> files;
        for (const auto& e : std::filesystem::directory_iterator("data/scenarios")) {
            if (e.path().extension() == ".json") files.push_back(e.path().string());
        }
        std::sort(files.begin(), files.end());
        int rc = 0;
        for (const std::string& f : files) rc |= seed_check_one(f);
        return rc;
    }
    return seed_check_one(a.get("scenario", "data/scenarios/sgn_han_b738.json"));
}

int main(int argc, char** argv) {
    const Args a = parse(argc, argv);
    std::cout << "power throttling (EcoQoS) disabled: " << (disable_power_throttling() ? "yes" : "NO") << "\n";
    try {
        if (a.cmd == "solve") return cmd_solve(a);
        if (a.cmd == "probe") return cmd_probe(a);
        if (a.cmd == "rewarm") return cmd_rewarm(a);
        if (a.cmd == "compare") return cmd_compare(a);
        if (a.cmd == "warm-small") return cmd_warm_small(a);
        if (a.cmd == "warm-structure") return cmd_warm_structure(a);
        if (a.cmd == "sgn-han") return cmd_sgn_han(a);
        if (a.cmd == "seed-check") return cmd_seed_check(a);
        std::cerr << "usage: strangetide_nlp_experiments solve|compare|warm-small|warm-structure|sgn-han|seed-check [--out DIR]\n";
        return 1;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 3;
    }
}
