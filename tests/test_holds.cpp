// FMS holding patterns: entries from every arrival direction (Dubins entry
// geometry, continuity), level HM laps at the entry altitude with the holding
// speed limit, an HA hold that descends in the pattern until its altitude, and a
// timed exit (expected further clearance).

#include <algorithm>

#include "strangetide/route.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

PlanLeg fix(const char* id, double lat, double lon, LegType t = LegType::TF) {
    PlanLeg l;
    l.id = std::string("T ") + id;
    l.type = t;
    l.fix_ident = id;
    l.fix = {lat, lon};
    return l;
}

PlanLeg hold_at(const PlanLeg& at, double inbound_deg, TurnDirection turn, int laps) {
    PlanLeg h = at;
    h.id = "HOLD " + at.fix_ident;
    h.type = LegType::HM;
    HoldSpec hs;
    hs.inbound_course_deg = inbound_deg;
    hs.turn = turn;
    hs.laps = laps;
    hs.leg_time = 60.0;
    h.hold = hs;
    return h;
}

void check_continuity(const CompiledRoute& r) {
    for (std::size_t i = 1; i < r.segments().size(); ++i) {
        const double s = r.segments()[i].s_start;
        const PathPoint a = r.point_at(s - 0.01);
        const PathPoint b = r.point_at(s + 0.01);
        INFO("joint " << i << " (" << r.segments()[i - 1].role << " -> " << r.segments()[i].role << ")");
        CHECK(geo::inverse(a.position, b.position).distance < 0.5);
        CHECK(std::abs(geo::wrap180(a.azimuth_deg - b.azimuth_deg)) < 0.5);
    }
}

Scenario load(const std::string& json) {
    Diagnostics d;
    auto sc = parse_scenario_json(json, ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    return std::move(*sc);
}

std::vector<const CrossingRecord*> passages(const Trajectory& t, const std::string& ident) {
    std::vector<const CrossingRecord*> out;
    for (const auto& c : t.crossings) {
        if (c.fix == ident) out.push_back(&c);
    }
    return out;
}

}  // namespace

TEST_CASE("Hold entries from every arrival direction are continuous", "[holds][route]") {
    // Arrival on course 090 into X; the hold's inbound course and turn vary, so
    // the entry is direct, teardrop or parallel in turn.
    for (const TurnDirection turn : {TurnDirection::Right, TurnDirection::Left}) {
        for (const double inbound : {90.0, 270.0, 0.0, 180.0, 45.0, 135.0, 225.0, 315.0}) {
            FlightPlan plan;
            const PlanLeg x = fix("X", 10.0, 100.0);
            plan.legs = {fix("W", 10.0, 99.0, LegType::IF), x, hold_at(x, inbound, turn, 2), fix("Y", 10.5, 101.0)};
            Diagnostics d;
            const auto route = compile_plan(plan, CompileOptions{}, d);
            INFO("inbound " << inbound << " turn " << (turn == TurnDirection::Right ? "R" : "L") << "\n" << d.to_string());
            REQUIRE(route);
            check_continuity(*route);
            int hold_segments = 0;
            for (const auto& s : route->segments()) hold_segments += s.role == "hold" || s.role == "hold-entry";
            CHECK(hold_segments >= 6);
            int laps = 0;
            for (const auto& c : route->crossings()) laps += c.kind == CrossingKind::HoldPassage;
            CHECK(laps == 2);
            // Every hold passage is at the fix.
            for (const auto& c : route->crossings()) {
                if (c.kind != CrossingKind::HoldPassage) continue;
                CHECK(geo::inverse(route->point_at(c.station).position, x.fix).distance < 1.0);
            }
        }
    }
}

namespace {

const char* kHoldScenario = R"({
  "schema": "strangetide.scenario/1",
  "name": "hold test",
  "epoch": "2026-11-27T06:00:00Z",
  "aircraft": "synthetic",
  "qnh": "1010 hPa",
  "weather": {"msl_pressure": "1010 hPa"},
  "route": {"legs": [
     {"fix": "SYNA", "position": "13.4, 109.4"},
     {"fix": "SYNB", "position": "11.4, 107.4", "altitude": "at or below FL150", "hold": HOLD},
     {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
  ]},
  "initial": {"position": "SYNA", "altitude": "FL250", "speed": "M0.70"},
  "end": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL",
          "gear_down": true}
})";

std::string with_hold(const std::string& hold) {
    std::string s = kHoldScenario;
    s.replace(s.find("HOLD"), 4, hold);
    return s;
}

}  // namespace

TEST_CASE("HM hold: laps flown level at the entry altitude within the holding speed", "[holds][simulator]") {
    const Scenario sc = load(with_hold(R"({"turn": "R", "leg_time": "1 min", "laps": 2})"));
    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    CHECK(t.feasible());
    const auto at_b = passages(t, "SYNB");
    REQUIRE(at_b.size() == 3);  // arrival, lap 1, lap 2 (exit)
    // Level in the hold, at the altitude of entry.
    for (const auto* c : at_b) CHECK_THAT(c->pressure_altitude, WithinAbs(at_b[0]->pressure_altitude, 30.0));
    // One lap: two one-minute legs plus two 180-degree turns at the 25 deg bank limit (TAS ~285 kt).
    const double lap = at_b[2]->t - at_b[1]->t;
    CHECK(lap > 250.0);
    CHECK(lap < 420.0);
    // ICAO holding speed below 14,000 ft is 230 kt.
    const MarginRecord* hs = t.margin("procedure.hold_speed");
    REQUIRE(hs);
    CHECK(hs->satisfied());
    for (const auto* c : at_b) CHECK(c->ias <= 230 * units::kt + 0.1);
    // The descent resumes after the hold exit and the gate is met.
    CHECK(t.crossings.back().fix == "SYNG");
    CHECK(t.margin("gate.altitude")->satisfied());
}

TEST_CASE("HA hold: descends in the pattern until its altitude, then leaves", "[holds][simulator]") {
    const Scenario sc = load(with_hold(
        R"({"turn": "L", "leg_time": "1 min", "exit": "altitude", "altitude": "at or below 9000 ft", "max_laps": 8})"));
    REQUIRE(sc.problem.route.plan().legs[2].type == LegType::HA);
    SimSettings s = sc.optimizer.rollout;
    const Trajectory t = simulate(sc.problem, sc.baseline, s);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    const auto at_b = passages(t, "SYNB");
    REQUIRE(at_b.size() >= 3);
    // Levels at 9000 ft in the pattern and leaves at the first passage at or below
    // it (+100 ft capture tolerance), not before. The exit is recorded twice at the
    // same instant: as the lap passage and as the hold's exit crossing.
    const CrossingRecord* exit = at_b.back();
    CHECK(exit->qnh_altitude <= 9100 * units::ft);
    CHECK(exit->qnh_altitude >= 8900 * units::ft);
    for (std::size_t i = 1; i < at_b.size(); ++i) {
        if (at_b[i]->t < exit->t - 1.0) CHECK(at_b[i]->qnh_altitude > 9100 * units::ft);
    }
    const MarginRecord* alt = t.margin("alt.HOLD SYNB");
    REQUIRE(alt);
    CHECK(alt->satisfied());
    CHECK(t.margin("gate.altitude")->satisfied());
}

TEST_CASE("Timed hold: leaves at the first passage after the expected further clearance", "[holds][simulator]") {
    const Scenario sc = load(with_hold(R"({"turn": "R", "leg_time": "1 min", "exit_time": "06:35Z"})"));
    const Trajectory t = simulate(sc.problem, sc.baseline, sc.optimizer.rollout);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    const auto at_b = passages(t, "SYNB");
    REQUIRE(at_b.size() >= 2);
    const double efc = 35 * 60.0;  // 06:35Z is 2100 s after the 06:00Z epoch
    CHECK(at_b.back()->t >= efc);
    for (const auto* c : at_b) {
        if (c->t < at_b.back()->t - 1.0) CHECK(c->t < efc);  // no earlier passage after the EFC
    }
    const MarginRecord* m = t.margin("hold.exit_time.HOLD SYNB");
    REQUIRE(m);
    CHECK(m->satisfied());
}

TEST_CASE("Holds at a fix by identifier on any route", "[holds][scenario]") {
    std::string s = kHoldScenario;
    s.replace(s.find(", \"hold\": HOLD"), std::string(", \"hold\": HOLD").size(), "");
    s.insert(s.rfind('}'), R"(, "holds": [{"fix": "SYNB", "inbound_course": "315", "turn": "L", "leg_distance": "4 NM",
        "laps": 1, "speed_limit": "210 kt"}])");
    const Scenario sc = load(s);
    const auto& legs = sc.problem.route.plan().legs;
    REQUIRE(legs.size() == 4);
    REQUIRE(legs[2].hold);
    CHECK(legs[2].hold->turn == TurnDirection::Left);
    CHECK_THAT(legs[2].hold->inbound_course_deg, WithinAbs(315.0, 1e-9));
    REQUIRE(legs[2].hold->leg_distance);
    CHECK_THAT(*legs[2].hold->leg_distance, WithinAbs(4 * units::nm, 1e-6));
    REQUIRE(legs[2].hold->speed_limit);
    const Trajectory t = simulate(sc.problem, sc.baseline, sc.optimizer.rollout);
    REQUIRE(t.reached_gate());
    for (const auto* c : passages(t, "SYNB")) CHECK(c->ias <= 210 * units::kt + 0.1);
}
