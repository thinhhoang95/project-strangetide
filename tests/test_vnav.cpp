// VNAV PATH (the default descent mode): the plan's geometric-path fixture, the
// vertical path built backward from the end, path tracking in wind, captures from
// above and below, holds and partial starts in descent, the path-mode optimizer
// with an RTA, prefix-cache exactness, and final-approach angles from AIRAC and JSON.

#include <algorithm>
#include <cmath>
#include <sstream>

#include "strangetide/airac.hpp"
#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

Scenario load(const std::string& json, Diagnostics* out = nullptr) {
    Diagnostics d;
    auto sc = parse_scenario_json(json, std::string(STRANGETIDE_SOURCE_DIR) + "/data/scenarios", d);
    INFO(d.to_string());
    REQUIRE(sc);
    if (out) *out = d;
    return std::move(*sc);
}

Scenario load_file(const std::string& name) {
    Diagnostics d;
    auto sc = load_scenario_file(std::string(STRANGETIDE_SOURCE_DIR) + "/data/scenarios/" + name, d);
    INFO(d.to_string());
    REQUIRE(sc);
    return std::move(*sc);
}

Trajectory fly(const Scenario& sc, double sample = 5.0) {
    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    s.sample_interval = sample;
    return simulate(sc.problem, sc.baseline, s);
}

const EventRecord* event(const Trajectory& t, const std::string& kind, const std::string& detail) {
    for (const auto& e : t.events) {
        if (e.kind == kind && e.detail.find(detail) != std::string::npos) return &e;
    }
    return nullptr;
}

std::vector<const CrossingRecord*> passages(const Trajectory& t, const std::string& fix) {
    std::vector<const CrossingRecord*> out;
    for (const auto& c : t.crossings) {
        if (c.fix == fix) out.push_back(&c);
    }
    return out;
}

// Largest |deviation| from the path while it is tracked (PATH samples), ft.
double max_tracking_deviation_ft(const Trajectory& t) {
    double m = 0;
    for (const auto& s : t.samples) {
        if (s.mode == VerticalMode::Path && !std::isnan(s.path_altitude)) {
            m = std::max(m, std::abs(s.pressure_altitude - s.path_altitude) / units::ft);
        }
    }
    return m;
}

// SYNA -> SYNB -> SYNG with the synthetic twinjet, wind WIND at altitude.
const char* kRoute = R"({
  "schema": "strangetide.scenario/1",
  "name": "vnav",
  "epoch": "2026-11-27T06:00:00Z",
  "aircraft": "synthetic",
  "qnh": "1010 hPa",
  "transition_altitude": "11000 ft",
  "weather": {"msl_pressure": "1010 hPa", "isa_deviation": "5 K",
              "wind": [{"altitude": "0 ft", "from": "WIND", "speed": "16 kt"},
                       {"altitude": "10000 m", "from": "WIND", "speed": "40 kt"}]},
  "route": {"legs": [
     {"fix": "SYNA", "position": "13.4, 109.4"},
     {"fix": "SYNB", "position": "11.4, 107.4"},
     {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
  ]},
  "initial": START,
  "end": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL",
          "gear_down": true}
})";

std::string route(const std::string& start, const std::string& wind_from = "270") {
    std::string s = kRoute;
    s.replace(s.find("START"), 5, start);
    while (s.find("WIND") != std::string::npos) s.replace(s.find("WIND"), 4, wind_from);
    return s;
}

void require_identical(const Trajectory& a, const Trajectory& b) {
    REQUIRE(a.status == b.status);
    CHECK(a.t_end == b.t_end);
    CHECK(a.fuel_used == b.fuel_used);
    CHECK(a.objective == b.objective);
    CHECK(a.steps == b.steps);
    REQUIRE(a.crossings.size() == b.crossings.size());
    for (std::size_t i = 0; i < a.crossings.size(); ++i) {
        CHECK(a.crossings[i].t == b.crossings[i].t);
        CHECK(a.crossings[i].pressure_altitude == b.crossings[i].pressure_altitude);
    }
    REQUIRE(a.margins.size() == b.margins.size());
    for (std::size_t i = 0; i < a.margins.size(); ++i) {
        CHECK(a.margins[i].id == b.margins[i].id);
        CHECK(a.margins[i].margin == b.margins[i].margin);
    }
    REQUIRE(a.events.size() == b.events.size());
    for (std::size_t i = 0; i < a.events.size(); ++i) {
        CHECK(a.events[i].t == b.events[i].t);
        CHECK(a.events[i].detail == b.events[i].detail);
    }
    REQUIRE(a.vertical_paths.size() == b.vertical_paths.size());
    for (std::size_t i = 0; i < a.vertical_paths.size(); ++i) {
        CHECK(a.vertical_paths[i].tod_station == b.vertical_paths[i].tod_station);
        CHECK(a.vertical_paths[i].points.size() == b.vertical_paths[i].points.size());
    }
}

}  // namespace

TEST_CASE("VNAV fixture: required air-relative gamma for a -3 deg ground path in head and tail wind",
          "[vnav][fixture]") {
    // Plan section 5: for a geometric -3 deg ground path in wind, solve
    // h_dot = V_g,along tan(-3 deg) for the air-relative gamma along the path.
    const double theta = -3.0 * units::deg;
    const double V = 140.0;
    struct Case {
        double wind_along, wind_up, gamma_deg, hdot;
    };
    for (const Case& c : {Case{0.0, 0.0, -3.0, -7.327034}, Case{-20.0, 0.0, -2.571620, -6.281544},
                          Case{20.0, 0.0, -3.428380, -8.372114}, Case{0.0, 1.0, -3.408698, -7.324108}}) {
        INFO("along " << c.wind_along << " m/s, up " << c.wind_up << " m/s");
        const double g = required_air_gamma(theta, V, c.wind_along, c.wind_up);
        CHECK_THAT(g / units::deg, WithinAbs(c.gamma_deg, 1e-5));
        // The defining relations hold to rounding.
        const double vg = V * std::cos(g) + c.wind_along;
        CHECK_THAT(vg * std::tan(theta), WithinAbs(c.hdot, 1e-5));
        CHECK_THAT(V * std::sin(g) + c.wind_up, WithinAbs(vg * std::tan(theta), 1e-9));
    }
    // A headwind needs a shallower air path, a tailwind a steeper one.
    CHECK(required_air_gamma(theta, V, -20.0) > theta);
    CHECK(required_air_gamma(theta, V, 20.0) < theta);
}

TEST_CASE("VNAV path tracking in head and tail wind", "[vnav][simulator]") {
    std::optional<VerticalPath> head_path, tail_path;
    for (const char* wind : {"270", "090"}) {  // the route flies west: 270 is a headwind
        INFO("wind from " << wind);
        const Scenario sc = load(route(R"({"position": "SYNA", "altitude": "FL350", "speed": "M0.78"})", wind));
        REQUIRE(sc.baseline.descent_mode == DescentMode::Path);  // the default
        const Trajectory t = fly(sc, 2.0);
        INFO(t.status_detail);
        REQUIRE(t.reached_gate());
        for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
        CHECK(event(t, "mode", "PATH"));
        REQUIRE(t.vertical_paths.size() == 2);  // at the start, and the update 20 NM before the TOD
        CHECK(t.vertical_paths[0].reason == "start");
        CHECK(t.vertical_paths[1].reason == "update before T/D");
        const VerticalPath& vp = t.vertical_paths.back();
        CHECK(vp.descends());
        // Tracking: the informational margin and the samples agree on a small deviation.
        const MarginRecord* dev = t.margin("vnav.path_deviation");
        REQUIRE(dev);
        CHECK(dev->informational);
        CHECK(dev->satisfied());
        const double max_dev = max_tracking_deviation_ft(t);
        CHECK(max_dev < 100.0);
        CHECK(kPathDeviationReference / units::ft - dev->margin >= max_dev - 1.0);
        // The path is energy-exact idle where unconstrained, then the approach deceleration.
        REQUIRE_FALSE(vp.segments.empty());
        CHECK(vp.segments.front().kind == VerticalPath::Kind::Idle);
        CHECK(vp.decel_station < vp.end_station);
        CHECK(event(t, "phase", "deceleration onset"));
        // The gate in its own datum.
        CHECK_THAT(t.crossings.back().qnh_altitude / units::ft, WithinAbs(3000.0, 300.0));
        (std::string(wind) == "270" ? head_path : tail_path) = vp;
    }
    // A tailwind stretches the idle path over the ground: an earlier TOD and a
    // shallower ground path angle than in a headwind.
    REQUIRE(head_path);
    REQUIRE(tail_path);
    CHECK(tail_path->tod_station < head_path->tod_station - 3 * units::nm);
    CHECK(tail_path->segments.front().angle < head_path->segments.front().angle);
}

TEST_CASE("VNAV geometric segments where the idle path would miss a restriction", "[vnav][simulator]") {
    // "At or below FL150" 76 NM before the gate: the idle path from the gate is far
    // higher there, so the restriction is pinned and the stretch to the gate is a
    // geometric segment (thrust needed). "At or above FL250" 25 NM before that
    // forces a second, steeper-than-idle one (drag required) before it.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "geometric",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "route": {"legs": [
         {"fix": "SYNA", "position": "13.4, 109.4"},
         {"fix": "HIGH", "position": "11.5, 106.33", "altitude": "at or above FL250"},
         {"fix": "LOWW", "position": "11.45, 105.9", "altitude": "at or below FL150"},
         {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
      ]},
      "initial": {"position": "SYNA", "altitude": "FL350", "speed": "M0.78"},
      "end": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL",
              "gear_down": true}
    })";
    const Scenario sc = load(json);
    const Trajectory t = fly(sc, 2.0);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    REQUIRE_FALSE(t.vertical_paths.empty());
    const VerticalPath& vp = t.vertical_paths.back();
    for (const std::string& n : vp.notes) FAIL_CHECK("path note: " << n);
    auto constraint = [&](const std::string& fix) -> const VerticalPath::Constraint* {
        for (const auto& c : vp.constraints) {
            if (c.fix == fix) return &c;
        }
        return nullptr;
    };
    const VerticalPath::Constraint* low = constraint("LOWW");
    const VerticalPath::Constraint* high = constraint("HIGH");
    REQUIRE(low);
    REQUIRE(high);
    CHECK(low->pinned);
    CHECK(high->pinned);
    // Pinned one-sided bounds are laid 50 ft inside.
    CHECK_THAT(low->path_altitude / units::ft, WithinAbs(14950.0, 1.0));
    CHECK_THAT(high->path_altitude / units::ft, WithinAbs(25050.0, 1.0));
    // Geometric segments end at each pin: shallower than idle after LOWW (thrust),
    // steeper than idle between HIGH and LOWW (idle thrust, drag required).
    int geometric = 0;
    for (const auto& sg : vp.segments) geometric += sg.kind == VerticalPath::Kind::Geometric;
    CHECK(geometric >= 2);
    CHECK_FALSE(vp.idle_at(0.5 * (low->station + vp.end_station - 15 * units::nm)));
    CHECK(vp.idle_at(0.5 * (high->station + low->station)));
    CHECK(event(t, "drag", "DRAG REQUIRED"));
    // Flown through the pins in their own datum.
    CHECK(passages(t, "LOWW").front()->pressure_altitude <= 15000 * units::ft);
    CHECK(passages(t, "HIGH").front()->pressure_altitude >= 25000 * units::ft);
    CHECK(max_tracking_deviation_ft(t) < 150.0);
}

TEST_CASE("VNAV capture from above and intercept from below", "[vnav][simulator]") {
    SECTION("above the path: idle descent, speedbrake to rejoin, capture") {
        // FL250 only 60 NM before the gate: the path there is some 7000 ft lower.
        const Scenario probe = load(route(R"({"position": "SYNB", "altitude": "FL250", "speed": "280 kt"})"));
        const auto& legs = probe.problem.route.plan().legs;
        const geo::LatLon start = geo::direct(legs[2].fix, 90.0, 60 * units::nm).point;
        std::ostringstream pos;
        pos.precision(10);
        pos << R"({"position": ")" << start.lat_deg << ", " << start.lon_deg
            << R"(", "altitude": "FL250", "speed": "280 kt", "vertical_speed": "-1000 fpm"})";
        const Scenario sc = load(route(pos.str()));
        const Trajectory t = fly(sc, 2.0);
        INFO(t.status_detail);
        REQUIRE(t.reached_gate());
        CHECK(t.feasible());
        const EventRecord* above = event(t, "mode", "above the path: idle descent to capture");
        const EventRecord* capture = event(t, "mode", "path capture from above");
        REQUIRE(above);
        REQUIRE(capture);
        CHECK(above->t == 0.0);
        CHECK(capture->t > above->t);
        CHECK(event(t, "drag", "rejoin the path"));
        CHECK(t.margin("gate.altitude")->satisfied());
    }
    SECTION("below the path: level until the path comes down, then intercept") {
        // Cruise FL350 planned, but the start is at FL150 70 NM before the gate, past
        // the TOD and some 8000 ft under the path.
        std::string json = route(R"({"position": "SYNB", "altitude": "FL150", "speed": "280 kt"})");
        json.insert(json.rfind('}'), R"(, "profile": {"cruise_altitude": "FL350"})");
        const Scenario probe = load(json);
        const auto& legs = probe.problem.route.plan().legs;
        const geo::LatLon start = geo::direct(legs[2].fix, 90.0, 70 * units::nm).point;
        std::ostringstream pos;
        pos.precision(10);
        pos << R"({"position": ")" << start.lat_deg << ", " << start.lon_deg
            << R"(", "altitude": "FL150", "speed": "280 kt"})";
        std::string json2 = route(pos.str());
        json2.insert(json2.rfind('}'), R"(, "profile": {"cruise_altitude": "FL350"})");
        const Scenario sc = load(json2);
        const Trajectory t = fly(sc, 2.0);
        INFO(t.status_detail);
        REQUIRE(t.reached_gate());
        CHECK(t.feasible());
        const EventRecord* below = event(t, "mode", "below the path: level until the intercept");
        const EventRecord* intercept = event(t, "mode", "path intercept from below");
        REQUIRE(below);
        REQUIRE(intercept);
        CHECK(below->t == 0.0);
        // Level at FL150 until the intercept.
        for (const auto& s : t.samples) {
            if (s.t < intercept->t) CHECK_THAT(s.pressure_altitude / units::ft, WithinAbs(15000.0, 60.0));
        }
        CHECK(max_tracking_deviation_ft(t) < 400.0);  // the capture band, then convergence
    }
}

TEST_CASE("VNAV hold in descent: level at the entry altitude, the path resumes after the exit", "[vnav][holds]") {
    const Scenario sc = load_file("partial_hold.json");
    REQUIRE(sc.baseline.descent_mode == DescentMode::Path);
    const Trajectory t = fly(sc, 2.0);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    const auto at_b = passages(t, "SYNB");
    REQUIRE(at_b.size() == 3);  // arrival, lap 1, lap 2 (exit)
    for (const auto* c : at_b) CHECK_THAT(c->pressure_altitude, WithinAbs(at_b[0]->pressure_altitude, 30.0));
    CHECK(at_b[0]->pressure_altitude <= 15000 * units::ft + 1.0);  // the hold fix's "at or below FL150"
    // The path is rebuilt from the hold exit, and flown to the gate.
    bool rebuilt = false;
    for (const auto& vp : t.vertical_paths) rebuilt = rebuilt || vp.reason == "hold exit";
    CHECK(rebuilt);
    CHECK(t.vertical_paths.back().reason == "hold exit");
    CHECK(t.margin("gate.altitude")->satisfied());
}

TEST_CASE("VNAV partial start in descent", "[vnav][partial]") {
    const Scenario sc = load_file("partial_descent.json");
    REQUIRE(sc.baseline.descent_mode == DescentMode::Path);
    const Trajectory t = fly(sc, 2.0);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    REQUIRE_FALSE(t.vertical_paths.empty());
    CHECK(t.vertical_paths.front().reason == "start");
    CHECK(t.vertical_paths.front().built_station > 1 * units::nm);  // mid-route
    CHECK(event(t, "mode", "PATH"));
    CHECK(max_tracking_deviation_ft(t) < 150.0);

    // The optimizer in path mode, replay-verified.
    OptimizerSettings os = test::quick_optimizer(sc.optimizer);
    os.bounds.sequences = {0};
    const OptimizationResult r = optimize(sc.problem, sc.baseline, os);
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    REQUIRE(r.replay);
    CHECK(r.replay->accepted);
    CHECK(r.trajectory.objective <= r.baseline.objective + r.tie_tolerance);
}

TEST_CASE("VNAV optimizer: RTAs met through speeds, replay agreement", "[vnav][optimizer]") {
    SECTION("cruise Mach and descent CAS for the first-build target (RTA at the metering fix)") {
        const Scenario sc = make_first_build_scenario(40.0);
        REQUIRE(sc.baseline.descent_mode == DescentMode::Path);
        const OptimizationResult r = optimize(sc.problem, sc.baseline, test::quick_optimizer(sc.optimizer));
        INFO(r.reason);
        REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
        REQUIRE(r.replay);
        CHECK(r.replay->accepted);
        CHECK(r.replay->max_crossing_time_error <= 1.0);
        CHECK(r.replay->fuel_error <= 0.001 * r.trajectory.fuel_used);
        CHECK(r.trajectory.margin("rta.SYN SYNB")->satisfied());
        CHECK(r.best.descent_mode == DescentMode::Path);
        CHECK(r.best.descent_cas >= 250 * units::kt - 1e-9);
        CHECK(r.best.descent_cas <= 310 * units::kt + 1e-9);
        // The result reports the TOD and deceleration point its path produced.
        CHECK(r.best.tod_station < 1e100);
        CHECK(r.best.decel_station < 1e100);
        CHECK(r.best.tod_station < r.best.decel_station);
        CHECK(r.replay_objective <= r.baseline_replay_objective + 1e-9);
    }
    SECTION("an RTA at the gate with the Mach fixed: met through the descent CAS") {
        Scenario sc = make_first_build_scenario(40.0);
        FlightPlan plan = sc.problem.route.plan();
        CompileOptions co;
        co.design_ground_speed = 500 * units::kt;  // as the first-build route
        auto recompile = [&] {
            Diagnostics d;
            auto r = compile_plan(plan, co, d);
            REQUIRE(r);
            sc.problem.route = std::move(*r);
        };
        plan.legs[1].rta.reset();  // only the gate's RTA
        recompile();
        OptimizerSettings os = test::quick_optimizer(sc.optimizer);
        os.bounds.mach_min = os.bounds.mach_max = 0.78;
        os.bounds.mach_grid = 1;
        os.bounds.sequences = {0};
        // The gate times at the two descent CAS bounds bracket the window.
        ProfileParams slow = sc.baseline, fast = sc.baseline;
        slow.descent_cas = os.bounds.descent_cas_min;
        fast.descent_cas = os.bounds.descent_cas_max;
        const double t_slow = simulate(sc.problem, slow, os.rollout).t_end;
        const double t_fast = simulate(sc.problem, fast, os.rollout).t_end;
        REQUIRE(t_slow > t_fast + 30.0);
        const double t_mid = 0.5 * (t_slow + t_fast);
        plan.legs[2].rta = TimeWindow{t_mid - 4.0, t_mid + 4.0, 0.0, "gate RTA"};
        recompile();
        const OptimizationResult r = optimize(sc.problem, sc.baseline, os);
        INFO(r.reason);
        REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
        REQUIRE(r.replay);
        CHECK(r.replay->accepted);
        const MarginRecord* rta = r.trajectory.margin("rta.SYN SYNG");
        REQUIRE(rta);
        CHECK(rta->satisfied());
        CHECK(r.best.descent_cas > os.bounds.descent_cas_min);
        CHECK(r.best.descent_cas < os.bounds.descent_cas_max);
    }
}

TEST_CASE("VNAV prefix cache reproduces uncached path-mode rollouts exactly", "[vnav][performance]") {
    const Scenario sc = make_first_build_scenario(40.0);
    const Problem& P = sc.problem;
    const SimSettings S = sc.optimizer.rollout;
    RolloutCache cache(P, S, 10 * units::nm);
    int n = 0;
    for (double mach : {0.76, 0.78}) {
        // Up to the climb CAS (290 kt), the cruise below the crossover is the same: one family per
        // Mach.
        for (double cas : {280.0, 250.0, 290.0, 265.0}) {
            ProfileParams p = sc.baseline;
            p.cruise_mach = p.descent_mach = mach;
            p.descent_cas = cas * units::kt;
            INFO("M" << mach << " descent " << cas << " kt");
            require_identical(cache.simulate(p), simulate(P, p, S));
            ++n;
        }
    }
    // The (ignored) TOD / deceleration stations do not split a family.
    ProfileParams q = sc.baseline;
    q.tod_station += 10 * units::nm;
    require_identical(cache.simulate(q), simulate(P, q, S));
    const auto& st = cache.stats();
    CHECK(st.exact_hits >= 1);
    CHECK(st.prefix_hits >= n / 2);
    CHECK(st.misses <= 2);  // one start per Mach family
    // The shared prefix ends 20 NM before the TOD (the path update), so less is
    // skipped than with scheduled stations.
    CHECK(st.skipped_time > 0.5 * st.flown_time);
}

TEST_CASE("VNAV final-approach angle from AIRAC and JSON", "[vnav][airac]") {
    // The FINAL record's header field 10 is the vertical path angle.
    const std::string text =
        "A,ZZTT,TEST,10.0,106.0,33,0,0,0,0\n\n"
        "FINAL,R09,09,R,3,0, ,0,0,0,3.20\n"
        "IF,AAA,10.000000,107.000000, ,0.0,0.0,2,2500,0,0,0,0,0,0, \n"
        "TF,RW09,10.000000,106.900000,0, ,0.0,0.0,90.0,5.9,1,600,0,0,0,0,3,1, \n";
    Diagnostics d;
    const auto ap = airac::parse_procedures("ZZTT", text, d);
    REQUIRE(ap.procedures.size() == 1);
    CHECK_THAT(ap.procedures[0].vertical_angle_deg, WithinAbs(3.2, 1e-12));

    // Without one (the mini cycle's FINAL V09), the runway's glidepath (3.00) is used,
    // on the leg that ends at the threshold.
    const auto db = airac::Database::load(std::string(STRANGETIDE_TEST_DATA_DIR) + "/airac_mini", d);
    REQUIRE(db);
    airac::RouteRequest req;
    req.route = "ALPHA Z1 CHARL";
    req.arrival_airport = "ZZTT";
    req.star = "TEST1A";
    req.runway = "09";
    req.approach = "V09";
    req.approach_transition = "FOXXX";
    const auto plan = airac::build_flight_plan(*db, req, d);
    INFO(d.to_string());
    REQUIRE(plan);
    int tagged = 0;
    for (const PlanLeg& leg : plan->legs) {
        if (!leg.vertical_angle) continue;
        ++tagged;
        CHECK(leg.fix_ident == "RW09");
        CHECK_THAT(*leg.vertical_angle / units::deg, WithinAbs(3.0, 1e-9));
    }
    CHECK(tagged == 1);

    // Inline legs: the path flies the published angle down to the threshold.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "final angle",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "weather": {"msl_pressure": "1010 hPa", "isa_deviation": "10 K"},
      "route": {"legs": [
         {"fix": "IAF", "position": "11.4, 105.0"},
         {"fix": "FAF", "position": "11.4, 104.75", "altitude": "at or above 2000 ft"},
         {"fix": "RW", "position": "11.4, 104.6", "altitude": "at 500 ft", "vertical_angle": "3 deg"}
      ]},
      "initial": {"position": "IAF", "altitude": "5000 ft", "speed": "200 kt"},
      "end": {"fix": "RW", "speed": "130-160 kt", "flap": "FULL", "gear_down": true}
    })";
    const Scenario sc = load(json);
    REQUIRE(sc.problem.route.plan().legs[2].vertical_angle);
    CHECK_THAT(*sc.problem.route.plan().legs[2].vertical_angle / units::deg, WithinAbs(3.0, 1e-12));
    const Trajectory t = fly(sc, 1.0);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    REQUIRE_FALSE(t.vertical_paths.empty());
    const VerticalPath& vp = t.vertical_paths.back();
    const VerticalPath::Segment* fin = nullptr;
    for (const auto& sg : vp.segments) {
        if (sg.kind == VerticalPath::Kind::Final) fin = &sg;
    }
    REQUIRE(fin);
    CHECK_THAT(fin->angle / units::deg, WithinAbs(3.0, 0.01));  // barometric
    CHECK(fin->geometric_angle > fin->angle);                   // ISA+10: steeper than the barometric angle
    CHECK_THAT(fin->s_end, WithinAbs(vp.end_station, 1.0));
    CHECK(max_tracking_deviation_ft(t) < 100.0);
    Diagnostics bad;
    std::string s = json;
    s.replace(s.find("\"3 deg\""), 7, "\"25 deg\"");
    CHECK_FALSE(parse_scenario_json(s, ".", bad));
    CHECK(bad.contains("schema.vertical_angle"));
}

TEST_CASE("Descent mode option: JSON and default", "[vnav][scenario]") {
    std::string json = route(R"({"position": "SYNA", "altitude": "FL350", "speed": "M0.78"})");
    CHECK(load(json).baseline.descent_mode == DescentMode::Path);
    std::string speed = json;
    speed.insert(speed.rfind('}'), R"(, "profile": {"descent_mode": "speed"})");
    const Scenario s = load(speed);
    CHECK(s.baseline.descent_mode == DescentMode::Speed);
    const Trajectory t = fly(s);
    REQUIRE(t.reached_gate());
    CHECK(t.vertical_paths.empty());  // no path in speed mode
    CHECK_FALSE(event(t, "mode", "PATH"));
    Diagnostics bad;
    std::string wrong = json;
    wrong.insert(wrong.rfind('}'), R"(, "profile": {"descent_mode": "glide"})");
    CHECK_FALSE(parse_scenario_json(wrong, ".", bad));
    CHECK(bad.contains("schema.descent_mode"));
}

// ---------------------------------------------------------------------------
// Code review 3 (VNAV findings 2.1-2.6, test gaps 5.2)

namespace {

// The path altitude at a fix's crossing (a probe run).
double path_altitude_at_fix(const Trajectory& t, const std::string& fix) {
    REQUIRE_FALSE(t.vertical_paths.empty());
    const CrossingRecord* c = t.crossing(fix);
    REQUIRE(c);
    return t.vertical_paths.back().altitude_at(c->station);
}

std::string flight_level(double feet) {
    std::ostringstream os;
    os << "FL" << std::lround(feet / 100.0);
    return os.str();
}

int max_mode_changes_at_one_instant(const Trajectory& t) {
    int best = 0, run = 0;
    double last = -1;
    for (const auto& e : t.events) {
        if (e.kind != "mode") continue;
        run = e.t == last ? run + 1 : 1;
        last = e.t;
        best = std::max(best, run);
    }
    return best;
}

}  // namespace

TEST_CASE("VNAV review 3 (2.1): an intermediate restriction with an unconstrained end still makes a path",
          "[vnav][review3]") {
    // FL350 cruise, "at or below FL200" at MIDF, then an end fix 32 NM later with no
    // altitude: the path must descend for MIDF and never climb back after it.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "intermediate ceiling",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "route": {"legs": [
         {"fix": "SYNA", "position": "13.4, 109.4"},
         {"fix": "MIDF", "position": "11.6, 106.6", "altitude": "at or below FL200"},
         {"fix": "ENDF", "position": "11.5, 106.05"}
      ]},
      "initial": {"position": "SYNA", "altitude": "FL350", "speed": "M0.78"},
      "end": "ENDF"
    })";
    const Scenario sc = load(json);
    const Trajectory t = fly(sc, 2.0);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    REQUIRE_FALSE(t.vertical_paths.empty());
    const VerticalPath& vp = t.vertical_paths.back();
    CHECK(vp.descends());
    CHECK_THAT(vp.end_altitude / units::ft, WithinAbs(19950.0, 1.0));  // level from MIDF at its pin
    const CrossingRecord* mid = t.crossing("MIDF");
    REQUIRE(mid);
    CHECK(mid->pressure_altitude <= 20000 * units::ft);
    for (const auto& s : t.samples) {
        if (s.t > mid->t) CHECK(s.pressure_altitude <= 20000 * units::ft + 50 * units::ft);  // never climbs back
    }
    CHECK_FALSE(event(t, "mode", "climb constraint"));
    // The optimizer searches the descent too (the end alone needs none).
    const OptimizationResult r = optimize(sc.problem, sc.baseline, test::quick_optimizer(sc.optimizer));
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(r.best.tod_station < 1e100);
}

TEST_CASE("VNAV review 3 (2.1): overlapping tolerant AT windows at one fix are both flown", "[vnav][review3]") {
    // AT FL150 +/-100 ft joined with AT FL151 +/-100 ft (a procedure join keeps both):
    // nominal bounds cross, effective intervals overlap on 15000-15100 ft.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "overlapping AT",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "route": {"legs": [
         {"fix": "SYNA", "position": "13.4, 109.4"},
         {"fix": "LOWW", "position": "11.45, 105.9", "altitude": "at FL150"},
         {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
      ]},
      "initial": {"position": "SYNA", "altitude": "FL350", "speed": "M0.78", "zero_fuel_mass": "56 t", "fuel": "6 t"},
      "compile": {"design_ground_speed": "500 kt"},
      "end": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL",
              "gear_down": true}
    })";
    Scenario sc = load(json);
    FlightPlan plan = sc.problem.route.plan();
    AltitudeWindow w2 = *plan.legs[1].altitude;
    w2.lower = w2.upper = 15100 * units::ft;
    w2.published = "at FL151";
    Diagnostics d;
    REQUIRE(add_altitude_window(plan.legs[1], w2, d));
    REQUIRE(plan.legs[1].extra_altitudes.size() == 1);
    CompileOptions co;
    co.design_ground_speed = 500 * units::kt;
    sc.problem.route = *compile_plan(plan, co, d);
    const Trajectory t = fly(sc, 2.0);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    const VerticalPath& vp = t.vertical_paths.back();
    for (const std::string& n : vp.notes) FAIL_CHECK("path note: " << n);
    const auto it =
        std::find_if(vp.constraints.begin(), vp.constraints.end(), [](const auto& c) { return c.fix == "LOWW"; });
    REQUIRE(it != vp.constraints.end());
    CHECK(it->pinned);
    CHECK_THAT(it->path_altitude / units::ft, WithinAbs(15050.0, 1.0));  // the middle of the common interval
    const MarginRecord* a = t.margin("alt.LEG 1 LOWW");
    const MarginRecord* b = t.margin("alt.LEG 1 LOWW#2");
    REQUIRE(a);
    REQUIRE(b);
    CHECK(a->met());
    CHECK(b->met());
}

TEST_CASE("VNAV review 3 (2.1): a ceiling upstream that lies below the end keeps the path ordered",
          "[vnav][review3]") {
    // "At or below 5000 ft" at B, far upstream of the TOD for "at 6000 ft" at END: the
    // path cannot meet both (it would have to climb). It must stay a valid path.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "ceiling below the end",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "route": {"legs": [
         {"fix": "A", "position": "11.4, 107.4"},
         {"fix": "B", "position": "11.4, 106.6", "altitude": "at or below 5000 ft"},
         {"fix": "C", "position": "11.4, 105.6"},
         {"fix": "END", "position": "11.4, 104.6", "altitude": "at 6000 ft"}
      ]},
      "initial": {"position": "A", "altitude": "FL120", "speed": "250 kt"},
      "end": "END"
    })";
    const Scenario sc = load(json);
    const Trajectory t = fly(sc, 5.0);
    REQUIRE_FALSE(t.vertical_paths.empty());
    for (const VerticalPath& vp : t.vertical_paths) {
        if (!vp.valid()) continue;
        for (std::size_t i = 1; i < vp.points.size(); ++i) CHECK(vp.points[i].station > vp.points[i - 1].station);
        CHECK(vp.points.back().station <= vp.end_station + 1.0);
        CHECK(std::any_of(vp.notes.begin(), vp.notes.end(),
                          [](const std::string& n) { return n.find("climb") != std::string::npos; }));
    }
    CHECK(t.vertical_paths.front().valid());
    CHECK(t.reached_gate());
}

TEST_CASE("VNAV review 3 (2.2): capturing the path from above is not trapped by a floor capture", "[vnav][review3]") {
    // Above the path at FL160, 45 NM before the gate, with "at or above" at FLR 25 NM
    // out just under the path: a floor capture (wide band with a soft altitude gain)
    // must not level the aircraft below the path.
    auto json = [](const std::string& floor) {
        std::string legs = std::string(R"([{"fix": "SYNA", "position": "13.4, 109.4"},
            {"fix": "SYNB", "position": "11.4, 107.4"},
            {"fix": "FLR", "position": "11.4, 105.02517")") +
                           (floor.empty() ? "" : ", \"altitude\": \"" + floor + "\"") + R"(},
            {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}])";
        return std::string(R"({"schema": "strangetide.scenario/1", "name": "floor capture",
          "epoch": "2026-11-27T06:00:00Z", "aircraft": "synthetic", "qnh": "1010 hPa", "transition_altitude": "11000 ft",
          "weather": {"msl_pressure": "1010 hPa", "isa_deviation": "5 K",
                      "wind": [{"altitude": "0 ft", "from": "270", "speed": "16 kt"},
                               {"altitude": "10000 m", "from": "270", "speed": "40 kt"}]},
          "route": {"legs": )") +
               legs + R"(},
          "initial": {"position": "11.4, 105.36531", "altitude": "FL160", "speed": "280 kt", "vertical_speed": "-1000 fpm"},
          "end": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL",
                  "gear_down": true}})";
    };
    auto fly_soft = [](const Scenario& sc) {
        SimSettings s = sc.optimizer.rollout;
        s.record_samples = true;
        s.sample_interval = 2.0;
        s.gains.k_alt = 1.0 / 40.0;  // floor capture band 40 s x vertical speed
        return simulate(sc.problem, sc.baseline, s);
    };
    const Scenario probe = load(json(""));
    const Trajectory pt = fly_soft(probe);
    const double floor_ft = std::floor(path_altitude_at_fix(pt, "FLR") / units::ft - 150.0);
    std::ostringstream w;
    w << "at or above " << floor_ft << " ft";
    const Scenario sc = load(json(w.str()));
    const Trajectory t = fly_soft(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    CHECK(event(t, "mode", "above the path"));
    CHECK(event(t, "mode", "path capture from above"));
    CHECK_FALSE(event(t, "mode", "altitude capture"));  // no level-off at the floor while above the path
    for (const auto& s : t.samples) {  // a floor level-off would sit below the path
        if (s.mode == VerticalMode::AltitudeHold && !std::isnan(s.path_altitude)) {
            CHECK(s.pressure_altitude >= s.path_altitude - 50 * units::ft);
        }
    }
}

TEST_CASE("VNAV review 3 (2.3): a gate RTA is met through the descent CAS at another Mach", "[vnav][review3]") {
    Scenario sc = make_first_build_scenario(40.0);
    FlightPlan plan = sc.problem.route.plan();
    CompileOptions co;
    co.design_ground_speed = 500 * units::kt;  // as the first-build route
    auto recompile = [&] {
        Diagnostics d;
        auto r = compile_plan(plan, co, d);
        REQUIRE(r);
        sc.problem.route = std::move(*r);
    };
    plan.legs[1].rta.reset();
    recompile();
    OptimizerSettings os = test::quick_optimizer(sc.optimizer);
    os.bounds.sequences = {0};
    REQUIRE(os.bounds.mach_grid == 3);  // M0.74, 0.77, 0.80
    auto t_end = [&](double mach, double cas) {
        ProfileParams p = sc.baseline;
        p.cruise_mach = p.descent_mach = mach;
        p.climb_mach = std::min(p.climb_mach, mach);
        p.descent_cas = cas * units::kt;
        return simulate(sc.problem, p, os.rollout).t_end;
    };
    // The window sits inside the descent-CAS range at M0.80 but beyond it at M0.74,
    // and every Mach is late at the lowest-fuel (slowest) descent.
    const double t80_slow = t_end(0.80, 250), t80_fast = t_end(0.80, 310);
    const double centre = 0.5 * (t80_slow + t80_fast);
    REQUIRE(t80_slow > centre + 10.0);
    REQUIRE(t80_fast < centre - 10.0);
    REQUIRE(t_end(0.74, 310) > centre + 10.0);
    REQUIRE(t_end(0.77, 250) > centre + 10.0);
    plan.legs[2].rta = TimeWindow{centre - 4.0, centre + 4.0, 0.0, "gate RTA"};
    recompile();
    ProfileParams base = sc.baseline;  // a slow baseline: late, not a fallback
    base.cruise_mach = base.descent_mach = base.climb_mach = 0.74;
    base.descent_cas = 250 * units::kt;
    const OptimizationResult r = optimize(sc.problem, base, os);
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    REQUIRE(r.replay);
    CHECK(r.replay->accepted);
    const MarginRecord* rta = r.trajectory.margin("rta.SYN SYNG");
    REQUIRE(rta);
    CHECK(rta->met());
    CHECK(r.best.cruise_mach > 0.745);
}

TEST_CASE("VNAV review 3 (2.4): path exit and capture do not chatter with a soft path gain", "[vnav][review3]") {
    // Cruise FL350 planned; 45 NM out (past the TOD), some 250 ft below the path and diving
    // at 8000 fpm: the path is intercepted at once (a capture transient), then the aircraft
    // overshoots below it past the 500 ft exit band and is intercepted again later.
    // With k_path = 0.04 the capture band used to reach 625 ft, so exit and capture
    // alternated at one instant, and the recapture hid the deviation as a transient.
    auto start_at = [](const std::string& alt, const char* vs) {
        std::string json = route(std::string(R"({"position": "11.4, 105.36531", "altitude": ")") + alt +
                                 R"(", "speed": "280 kt", "vertical_speed": ")" + vs + "\"}");
        json.insert(json.rfind('}'), R"(, "profile": {"cruise_altitude": "FL350"})");
        return json;
    };
    const Scenario probe = load(start_at("FL150", "-1000 fpm"));
    SimSettings s = probe.optimizer.rollout;
    s.record_samples = true;
    s.sample_interval = 2.0;
    s.gains.k_path = 0.04;
    const Trajectory pt = simulate(probe.problem, probe.baseline, s);
    REQUIRE_FALSE(pt.vertical_paths.empty());
    const VerticalPath& p0 = pt.vertical_paths.front();
    const double h0 = p0.altitude_at(p0.built_station);
    const Scenario sc = load(start_at(flight_level(h0 / units::ft - 250.0), "-8000 fpm"));
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    std::vector<const EventRecord*> intercepts;
    for (const auto& e : t.events) {
        if (e.kind == "mode" && e.detail.find("path intercept from below") != std::string::npos) {
            intercepts.push_back(&e);
        }
    }
    const EventRecord* exit = event(t, "vnav", "path deviation");  // the overshoot did leave the path
    REQUIRE(exit);
    REQUIRE(intercepts.size() == 2);
    CHECK(intercepts[0]->t < exit->t);
    const EventRecord* intercept = intercepts[1];
    CHECK(exit->t < intercept->t);
    CHECK(max_mode_changes_at_one_instant(t) <= 2);
    // The deviation after the recapture is reported: a recapture after leaving the path
    // is not a capture transient.
    double after = 0;
    for (const auto& smp : t.samples) {
        if (smp.t >= intercept->t && smp.mode == VerticalMode::Path && !std::isnan(smp.path_altitude)) {
            after = std::max(after, std::abs(smp.pressure_altitude - smp.path_altitude) / units::ft);
        }
    }
    CHECK(after > 300.0);
    const MarginRecord* dev = t.margin("vnav.path_deviation");
    REQUIRE(dev);
    CHECK(kPathDeviationReference / units::ft - dev->margin >= after - 1.0);
}

TEST_CASE("VNAV review 3 (2.5): prefix cache with descent CAS above the climb CAS, samples and a restart",
          "[vnav][review3][performance]") {
    const Scenario sc = make_first_build_scenario(40.0);
    const Problem& P = sc.problem;
    SimSettings S = sc.optimizer.rollout;
    S.record_samples = true;
    RolloutCache cache(P, S, 10 * units::nm);
    // M0.78 at FL350 is about 265 kt, under the 290 kt climb CAS: the cruise never
    // meets the max(climb, descent CAS) cap, so these schedules are one family.
    for (double cas : {280.0, 300.0, 310.0, 250.0}) {
        ProfileParams p = sc.baseline;
        p.descent_cas = cas * units::kt;
        INFO("descent " << cas << " kt");
        const Trajectory a = cache.simulate(p), b = simulate(P, p, S);
        require_identical(a, b);
        REQUIRE(a.samples.size() == b.samples.size());
        for (std::size_t i = 0; i < a.samples.size(); ++i) {
            CHECK((a.samples[i].path_altitude == b.samples[i].path_altitude ||
                   (std::isnan(a.samples[i].path_altitude) && std::isnan(b.samples[i].path_altitude))));
        }
    }
    CHECK(cache.stats().misses == 1);
    CHECK(cache.stats().prefix_hits == 3);

    // A restart (elapsed time at the start): the statistics count flight time only.
    Problem late = P;
    late.initial.elapsed = 3600.0;
    RolloutCache restarted(late, S, 10 * units::nm);
    const Trajectory first = restarted.simulate(sc.baseline);
    REQUIRE(first.reached_gate());
    const double flown = first.t_end - late.initial.elapsed;
    CHECK_THAT(restarted.stats().flown_time, WithinAbs(flown, 1e-6));
    restarted.simulate(sc.baseline);  // exact repeat
    CHECK(restarted.stats().exact_hits == 1);
    CHECK_THAT(restarted.stats().skipped_time, WithinAbs(flown, 1e-6));
}

TEST_CASE("VNAV review 3 (5.2): restrictions in FL, QNH and MSL across the transition altitude at QNH 970 hPa",
          "[vnav][review3]") {
    // QNH 970 hPa puts flight levels about 1170 ft above QNH altitudes; a cold column
    // separates QNH from MSL. Each AT restriction is pinned and met in its own datum.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "datums",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "970 hPa",
      "transition_altitude": "11000 ft",
      "weather": {"msl_pressure": "970 hPa", "isa_deviation": "-15 K"},
      "route": {"legs": [
         {"fix": "SYNA", "position": "11.4, 109.0"},
         {"fix": "AFL", "position": "11.4, 107.6", "altitude": "at FL140"},
         {"fix": "BQN", "position": "11.4, 106.9", "altitude": "at 8000 ft"},
         {"fix": "CMS", "position": "11.4, 106.2", "altitude": "at 3000 ft MSL"},
         {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
      ]},
      "initial": {"position": "SYNA", "altitude": "FL250", "speed": "M0.70"},
      "end": {"fix": "SYNG", "altitude": "between 1500 ft and 2100 ft", "speed": "130-155 kt", "flap": "FULL",
              "gear_down": true}
    })";
    const Scenario sc = load(json);
    REQUIRE(sc.problem.route.plan().legs[2].altitude->datum == AltitudeDatum::Qnh);
    REQUIRE(sc.problem.route.plan().legs[3].altitude->datum == AltitudeDatum::Msl);
    const Trajectory t = fly(sc, 2.0);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    const VerticalPath& vp = t.vertical_paths.back();
    for (const std::string& n : vp.notes) FAIL_CHECK("path note: " << n);
    CHECK_THAT(t.crossing("AFL")->pressure_altitude / units::ft, WithinAbs(14000.0, 50.0));
    CHECK_THAT(t.crossing("BQN")->qnh_altitude / units::ft, WithinAbs(8000.0, 50.0));
    CHECK_THAT(t.crossing("CMS")->h_msl / units::ft, WithinAbs(3000.0, 50.0));
    // The datums really differ here (the test would not see a datum mix-up otherwise).
    CHECK(t.crossing("BQN")->pressure_altitude / units::ft > 8000.0 + 1000.0);
    CHECK(std::abs(t.crossing("CMS")->qnh_altitude - t.crossing("CMS")->h_msl) / units::ft > 100.0);
    CHECK_THAT(t.crossings.back().qnh_altitude / units::ft, WithinAbs(1800.0, 50.0));
}
