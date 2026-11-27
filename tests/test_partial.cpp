// Partial trajectories from friendly scenario JSON: a minimal initial state
// (position, altitude, airspeed, optional vertical speed) anywhere along the
// route and in any phase, ending at a fix or any position along the route, with
// the cruise level, top of descent, deceleration onset, mass, fuel and flaps
// planned automatically.

#include <algorithm>

#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

// SYNA -> SYNB -> SYNG with the synthetic twinjet; START and END are replaced.
const char* kBase = R"({
  "schema": "strangetide.scenario/1",
  "name": "partial",
  "epoch": "2026-11-27T06:00:00Z",
  "aircraft": "synthetic",
  "qnh": "1010 hPa",
  "transition_altitude": "11000 ft",
  "weather": {"msl_pressure": "1010 hPa", "isa_deviation": "5 K",
              "wind": [{"altitude": "0 ft", "from": "270", "speed": "16 kt"},
                       {"altitude": "10000 m", "from": "270", "speed": "40 kt"}]},
  "route": {"legs": [
     {"fix": "SYNA", "position": "N13 24.0 E109 24.0"},
     {"fix": "SYNB", "position": "11.4N 107.4E", "speed": "at or below 280 kt"},
     {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
  ]},
  "initial": START,
  "end": END
})";

const char* kGate =
    R"({"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL", "gear_down": true})";

std::string scenario(const std::string& start, const std::string& end = kGate) {
    std::string s = kBase;
    s.replace(s.find("START"), 5, start);
    s.replace(s.find("END"), 3, end);
    return s;
}

Scenario load(const std::string& json, Diagnostics* out = nullptr) {
    Diagnostics d;
    auto sc = parse_scenario_json(json, ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    if (out) *out = d;
    return std::move(*sc);
}

Trajectory fly(const Scenario& sc) {
    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    return simulate(sc.problem, sc.baseline, s);
}

const EventRecord* event(const Trajectory& t, const std::string& kind, const std::string& detail) {
    for (const auto& e : t.events) {
        if (e.kind == kind && e.detail.find(detail) != std::string::npos) return &e;
    }
    return nullptr;
}

double station_of(const Scenario& sc) { return sc.problem.route.nearest(sc.problem.initial.position).station; }

// The scenario planned in a descent mode (fuel and turn sizing come from that mode's baseline).
std::string in_mode(std::string json, DescentMode mode) {
    json.insert(json.find("\"initial\""),
                std::string(R"("profile": {"descent_mode": ")") + std::string(to_string(mode)) + "\"},\n  ");
    return json;
}

}  // namespace

TEST_CASE("Minimal initial state mid-route, already descending: auto TOD, planned mass and fuel", "[partial]") {
    Diagnostics d;
    const Scenario sc = load(
        scenario(R"({"position": "12.6, 108.6", "altitude": "FL240", "speed": "290 kt", "vertical_speed": "-1500 fpm"})"),
        &d);
    // Everything not given is planned, each with an info diagnostic.
    CHECK(d.contains("initial.default_mass"));
    CHECK(d.contains("initial.planned_fuel"));
    CHECK(d.contains("profile.vnav"));
    CHECK_FALSE(d.has_errors());
    const Problem& p = sc.problem;
    CHECK(p.initial.altitude_datum == AltitudeDatum::PressureAltitude);
    CHECK(*p.initial.vertical_speed < 0);
    // No climb from a descending start; the descent waits for the path.
    CHECK_THAT(sc.baseline.cruise_pressure_altitude / units::ft, WithinAbs(24000, 1.0));
    CHECK(sc.baseline.tod_station > station_of(sc));
    CHECK(sc.baseline.tod_station < p.route.length());
    const Trajectory t = fly(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    CHECK(t.feasible());
    // The crossing behind the start is not evaluated; the run starts mid-route.
    CHECK(event(t, "crossing", "SYNA behind initial position"));
    CHECK(t.crossings.front().fix == "SYNB");
    // Planned fuel covers the burn plus reserves.
    CHECK(p.initial.fuel > t.fuel_used + p.reserve.final_reserve);
    CHECK(t.margin("fuel.reserve")->satisfied());
}

TEST_CASE("Partial descent is optimized and replay-verified", "[partial][optimizer]") {
    const Scenario sc = load(
        scenario(R"({"position": "12.6, 108.6", "altitude": "FL240", "speed": "290 kt", "vertical_speed": "-1500 fpm"})"));
    OptimizerSettings os = test::quick_optimizer(sc.optimizer);
    os.bounds.sequences = {0};
    const OptimizationResult r = optimize(sc.problem, sc.baseline, os);
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(r.trajectory.feasible());
    CHECK(r.trajectory.objective <= r.baseline.objective + r.tie_tolerance);
}

TEST_CASE("Cruise start: the top of descent is computed and flown", "[partial]") {
    for (DescentMode mode : {DescentMode::Speed, DescentMode::Path}) {
        const Scenario sc = load(in_mode(scenario(R"({"position": "SYNA", "altitude": "FL350", "speed": "M0.78"})"), mode));
        CHECK(sc.baseline.descent_mode == mode);
        CHECK_THAT(sc.baseline.cruise_pressure_altitude / units::ft, WithinAbs(35000, 1.0));
        const double s0 = station_of(sc);
        CHECK(sc.baseline.tod_station > s0 + 20 * units::nm);
        const Trajectory t = fly(sc);
        INFO(t.status_detail << " mode " << to_string(mode));
        REQUIRE(t.reached_gate());
        for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
        const EventRecord* tod = event(t, "phase", "top of descent");
        REQUIRE(tod);
        CHECK(tod->t > 60.0);
        if (mode == DescentMode::Speed) {
            // Speed mode flies the planned TOD.
            CHECK_THAT(tod->station, WithinAbs(sc.baseline.tod_station, 50.0));
        } else {
            // Path mode flies the TOD of its own vertical path (updated 20 NM before
            // it), the pitch-over anticipated by a few seconds.
            REQUIRE_FALSE(t.vertical_paths.empty());
            const double path_tod = t.vertical_paths.back().tod_station;
            CHECK(tod->station <= path_tod + 1.0);
            CHECK(tod->station > path_tod - 1.5 * units::nm);
        }
    }
}

TEST_CASE("Short route with no cruise: the start is past the top of descent", "[partial]") {
    // 45 NM before the gate at FL150: the descent starts at once.
    const Scenario probe = load(scenario(R"({"position": "SYNB", "altitude": "FL150", "speed": "280 kt"})"));
    const auto& legs = probe.problem.route.plan().legs;
    const geo::LatLon start = geo::direct(legs[2].fix, 90.0, 45 * units::nm).point;
    std::ostringstream pos;
    pos.precision(10);
    pos << R"({"position": ")" << start.lat_deg << ", " << start.lon_deg
        << R"(", "altitude": "FL150", "speed": "280 kt"})";
    for (DescentMode mode : {DescentMode::Speed, DescentMode::Path}) {
        const Scenario sc = load(in_mode(scenario(pos.str()), mode));
        CHECK(sc.baseline.tod_station <= station_of(sc) + 1.0);
        const Trajectory t = fly(sc);
        INFO(t.status_detail << " mode " << to_string(mode));
        REQUIRE(t.reached_gate());
        const EventRecord* tod = event(t, "phase", "top of descent");
        REQUIRE(tod);
        // The 3:1 estimate (less 8 NM) puts the TOD behind the start; the path built
        // from the start's own performance finds it a little ahead (within a minute).
        if (mode == DescentMode::Speed) CHECK(tod->t == 0.0);
        else CHECK(tod->t < 60.0);
        CHECK(t.margin("gate.altitude")->satisfied());
    }
}

TEST_CASE("Climb to an end fix: climb constraint, automatic cruise level, no descent", "[partial]") {
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "climb",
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
    Diagnostics d;
    const Scenario sc = load(json, &d);
    CHECK(sc.problem.initial.altitude_datum == AltitudeDatum::Qnh);  // below the transition altitude
    CHECK(sc.baseline.tod_station >= 1e100);                         // the end needs no descent
    CHECK(sc.baseline.decel_station >= 1e100);
    CHECK(sc.baseline.cruise_pressure_altitude > 30000 * units::ft);
    CHECK(d.contains("compile.predicted_speed"));
    const Trajectory t = fly(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    for (const auto* v : t.violations()) FAIL_CHECK("violated " << v->id << " " << v->margin << " " << v->unit);
    // Levels at the constraint, resumes after the fix, then captures the cruise level.
    const EventRecord* cap = event(t, "mode", "climb constraint 15000");
    const EventRecord* resume = event(t, "mode", "climb constraint passed");
    const EventRecord* cruise = event(t, "mode", "cruise level capture");
    REQUIRE(cap);
    REQUIRE(resume);
    REQUIRE(cruise);
    CHECK(cap->t < resume->t);
    CHECK(resume->t < cruise->t);
    const auto clb = std::find_if(t.crossings.begin(), t.crossings.end(), [](const auto& c) { return c.fix == "CLB1"; });
    REQUIRE(clb != t.crossings.end());
    CHECK(clb->pressure_altitude <= 15000 * units::ft + 1.0);
    CHECK(clb->pressure_altitude >= 14500 * units::ft);
    CHECK_THAT(t.crossings.back().pressure_altitude, WithinAbs(sc.baseline.cruise_pressure_altitude, 30.0));
    CHECK_FALSE(event(t, "phase", "top of descent"));
}

TEST_CASE("End at an arbitrary position along the route", "[partial]") {
    const Scenario sc = load(scenario(R"({"position": "SYNA", "altitude": "FL350", "speed": "M0.78"})",
                                      R"({"position": "11.40, 106.00", "altitude": "FL150B"})"));
    const auto& legs = sc.problem.route.plan().legs;
    REQUIRE(legs.size() == 3);
    CHECK(legs.back().fix_ident == "END");
    CHECK(geo::inverse(legs.back().fix, {11.40, 106.00}).distance < 0.5 * units::nm);
    // The end needs a descent (at or below FL150), but no configuration.
    CHECK(sc.baseline.tod_station < 1e100);
    CHECK(sc.baseline.decel_station >= 1e100);
    const Trajectory t = fly(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    CHECK(t.feasible());
    CHECK(t.crossings.back().fix == "END");
    CHECK(t.crossings.back().miss_distance < 200.0);
    CHECK(t.crossings.back().pressure_altitude <= 15000 * units::ft + 1.0);
}

TEST_CASE("Between two arbitrary points, from climb into cruise", "[partial]") {
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "two points",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "route": {"legs": [{"fix": "P1", "position": "10.80, 106.65"}, {"fix": "P2", "position": "N16 03.0 E108 12.0"}]},
      "initial": {"altitude": "FL120", "speed": "280 kt", "vertical_speed": "+1500 fpm"}
    })";
    const Scenario sc = load(json);
    CHECK(sc.problem.initial.altitude_datum == AltitudeDatum::PressureAltitude);
    const Trajectory t = fly(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    CHECK(t.feasible());
    CHECK(t.crossings.back().fix == "P2");
    CHECK(event(t, "mode", "cruise level capture"));
}

TEST_CASE("Initial flap detent and datum are inferred from the initial state", "[partial]") {
    Diagnostics d;
    const Scenario sc = load(
        scenario(R"({"position": "SYNB", "altitude": "4000 ft", "speed": "165 kt", "zero_fuel_mass": "56 t",
                    "fuel": "3000 kg"})"),
        &d);
    CHECK(sc.problem.initial.altitude_datum == AltitudeDatum::Qnh);
    CHECK(sc.problem.initial.flap_detent > 0);  // 165 kt is below the clean minimum speed
    CHECK(d.contains("initial.auto_flap"));
    CHECK_FALSE(d.contains("initial.planned_fuel"));
    CHECK_THAT(sc.problem.initial.zero_fuel_mass, WithinAbs(56000.0, 1e-9));
    Diagnostics d2;
    CHECK(make_initial_state(sc.problem, d2));
    // A clean, fast start keeps the flaps up.
    const Scenario clean = load(scenario(R"({"position": "SYNB", "altitude": "12000 ft", "speed": "300 kt"})"));
    CHECK(clean.problem.initial.flap_detent == 0);
    CHECK(clean.problem.initial.altitude_datum == AltitudeDatum::PressureAltitude);
}

TEST_CASE("Friendly scenario errors name the field", "[partial][input]") {
    Diagnostics d;
    CHECK_FALSE(parse_scenario_json(scenario(R"({"position": "NOWHERE", "altitude": "FL240", "speed": "290 kt"})"), ".", d));
    CHECK(d.contains("schema.position"));
    Diagnostics d2;
    CHECK_FALSE(parse_scenario_json(scenario(R"({"position": "SYNA", "altitude": "FL2x0", "speed": "290 kt"})"), ".", d2));
    CHECK(d2.contains("friendly.altitude"));
    Diagnostics d3;
    CHECK_FALSE(parse_scenario_json(scenario(R"({"position": "SYNA", "altitude": "FL240"})"), ".", d3));
    CHECK(d3.contains("schema.missing"));
}
