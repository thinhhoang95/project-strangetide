// Regression tests for review 2 (Codex and Gemini): each case pins one fixed
// defect so it cannot come back unnoticed.

#include <algorithm>

#include "strangetide/friendly.hpp"
#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;
namespace fr = strangetide::friendly;

namespace {

Scenario load(const std::string& json, Diagnostics* out = nullptr) {
    Diagnostics d;
    auto sc = parse_scenario_json(json, ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    if (out) *out = d;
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

const CrossingRecord* crossing(const Trajectory& t, const std::string& fix) {
    for (const auto& c : t.crossings) {
        if (c.fix == fix) return &c;
    }
    return nullptr;
}

// Level along the equator at 9000 ft: A -> P (220 kt cap, persisting) -> Q -> S.
const char* kCapRoute = R"({
  "schema": "strangetide.scenario/1",
  "name": "caps",
  "epoch": "2026-11-27T06:00:00Z",
  "aircraft": "synthetic",
  "route": {"legs": [
     {"fix": "A", "position": "0, 100"},
     {"fix": "P", "position": "0, 100.25", "speed": "at or below 220 kt", "speed_persists": true},
     {"fix": "Q", "position": "0, 100.6"},
     {"fix": "S", "position": "0, 101.2"}
  ]},
  "initial": START,
  "profile": {"cruise_mach": 0.45},
  "end": "S"
})";

std::string cap_route(const std::string& start) {
    std::string s = kCapRoute;
    s.replace(s.find("START"), 5, start);
    return s;
}

}  // namespace

TEST_CASE("A partial start keeps the speed limit persisting from a fix behind it", "[review2][speed]") {
    // Codex H1: starting past P used to drop P's 220 kt cap.
    const Scenario sc = load(cap_route(R"({"position": "0, 100.35", "altitude": "9000 ft", "speed": "240 kt"})"));
    const Trajectory t = fly(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    CHECK(event(t, "crossing", "P behind initial position"));
    const MarginRecord* cap = t.margin("procedure.speed_persistence.LEG 1 P");
    REQUIRE(cap);
    CHECK(cap->evaluated);
    // Slowed to the cap and held there to the end (no clearance on this route).
    CHECK(crossing(t, "S")->ias <= 220 * units::kt + 0.05 * units::kt);
}

TEST_CASE("Persisting CAS/Mach caps keep both branches and a stable unit", "[review2][speed]") {
    // Codex H2 / Gemini critical: one margin id switched between kt and Mach, and
    // a later cap in the same basis erased a tighter Mach branch.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "pair caps",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "speed_persistence": "all",
      "route": {"legs": [
         {"fix": "A", "position": "0, 100"},
         {"fix": "P", "position": "0, 100.12", "speed": "at or below 300 kt/M0.72"},
         {"fix": "Q", "position": "0, 100.6", "speed": "at or below 290 kt"},
         {"fix": "S", "position": "0, 103.5"}
      ]},
      "initial": {"position": "A", "altitude": "FL150", "speed": "280 kt", "vertical_speed": "+1500 fpm"},
      "profile": {"cruise_altitude": "FL350", "cruise_mach": 0.78},
      "end": "S"
    })";
    const Scenario sc = load(json);
    const Trajectory t = fly(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    // 290 kt does not dominate 300/.72 (its Mach branch is tighter above FL290):
    // the climb above the crossover is held to M0.72 by P's cap.
    CHECK(crossing(t, "S")->mach <= 0.72 + 1e-3);
    // The pair's record below the crossover is in kt; above it a separate Mach record.
    const MarginRecord* kt = t.margin("procedure.speed_persistence.LEG 1 P");
    const MarginRecord* mach = t.margin("procedure.speed_persistence.LEG 1 P [Mach]");
    REQUIRE(kt);
    REQUIRE(mach);
    CHECK(kt->unit == "kt");
    CHECK(mach->unit == "Mach");
    CHECK(mach->tolerance < 1e-3);
    CHECK(mach->met());
}

TEST_CASE("The RTA proof does not count hold laps an early exit skips", "[review2][rta]") {
    // Codex H3 / Gemini critical: eight compiled laps of a timed hold made a
    // reachable RTA after the hold look unreachable.
    FlightPlan plan;
    auto leg = [](const char* id, double lon, LegType type = LegType::TF) {
        PlanLeg l;
        l.id = id;
        l.type = type;
        l.fix_ident = id;
        l.fix = {0.0, lon};
        return l;
    };
    PlanLeg b = leg("B", 100.5);
    PlanLeg hold = b;
    hold.id = "HOLD B";
    hold.type = LegType::HM;
    HoldSpec hs;
    hs.inbound_course_deg = 90;
    hs.leg_time = 60;
    hs.exit = HoldSpec::Exit::Time;
    hs.exit_time = 0;  // leave at the first passage
    hs.max_laps = 8;
    hold.hold = hs;
    PlanLeg c = leg("C", 101.0);
    plan.legs = {leg("A", 100.0, LegType::IF), b, hold, c};
    Diagnostics d;
    Scenario sc = make_first_build_scenario(0.0);
    sc.problem.route = *compile_plan(plan, CompileOptions{}, d);
    sc.problem.initial.position = plan.legs[0].fix;
    sc.problem.gate = GateSpec{};
    const double s_c = sc.problem.route.crossings().back().station;
    const double one_lap_path = 111.32e3 + 2 * 25e3;  // A->B->C plus one generous lap
    REQUIRE(s_c > 3 * one_lap_path);                   // eight compiled laps
    // At 250 m/s the one-lap path takes ~650 s; the eight-lap centreline ~2000+ s.

    auto with_rta = [&](double latest) {
        FlightPlan p2 = plan;
        p2.legs[3].rta = TimeWindow{-kInf, latest, 0.0, "rta"};
        Diagnostics dd;
        sc.problem.route = *compile_plan(p2, CompileOptions{}, dd);
        return prove_rta_unreachable(sc.problem, 250.0);
    };
    CHECK_FALSE(with_rta(900.0));  // reachable with an early exit
    CHECK(with_rta(400.0));        // shorter than A->C at the bound: still provably unreachable
}

TEST_CASE("Window joins use effective intervals and keep AT checks separate", "[review2][restrictions]") {
    // Codex H8 / Gemini: AT 10000 and AT 10150 (each +/-100 ft) overlap; the
    // RTA join intersects tolerances; joins keep the tighter corridor and actions.
    Diagnostics d;
    fr::DatumContext ctx;
    PlanLeg leg;
    leg.id = "X";
    REQUIRE(add_altitude_window(leg, fr::parse_altitude_window("at 10000 ft", ctx, d, "x")->front(), d));
    REQUIRE(add_altitude_window(leg, fr::parse_altitude_window("at 10150 ft", ctx, d, "x")->front(), d));
    CHECK(altitude_windows(leg).size() == 2);  // both checked, each with its tolerance
    CHECK_FALSE(add_altitude_window(leg, fr::parse_altitude_window("at 10400 ft", ctx, d, "x")->front(), d));
    CHECK(d.contains("plan.contradictory_restrictions"));

    PlanLeg r;
    r.id = "R";
    Diagnostics d2;
    REQUIRE(add_time_window(r, TimeWindow{100, 100, 30, "at 100 s +/- 30"}, d2));
    REQUIRE(add_time_window(r, TimeWindow{120, 120, 5, "at 120 s +/- 5"}, d2));
    CHECK_THAT(r.rta->earliest_met(), WithinAbs(115.0, 1e-9));
    CHECK_THAT(r.rta->latest_met(), WithinAbs(125.0, 1e-9));

    PlanLeg into, from;
    into.corridor_half_width = 1852;
    from.corridor_half_width = 0.3 * 1852;
    from.clears_speed_limits = true;
    REQUIRE(merge_restrictions(into, from, d2));
    CHECK_THAT(into.corridor_half_width, WithinAbs(0.3 * 1852, 1e-9));
    CHECK(into.clears_speed_limits);
}

TEST_CASE("Ending at a fix's coordinates keeps that fix and its restrictions", "[review2][route]") {
    // Codex H7: a coordinate end at B erased B's restrictions.
    FlightPlan plan;
    auto leg = [](const char* id, double lon, LegType type = LegType::TF) {
        PlanLeg l;
        l.id = id;
        l.type = type;
        l.fix_ident = id;
        l.fix = {0.0, lon};
        return l;
    };
    plan.legs = {leg("A", 100.0, LegType::IF), leg("B", 100.5), leg("C", 101.0)};
    plan.legs[1].rta = TimeWindow{-kInf, 600.0, 0.0, "rta B"};
    Diagnostics d;
    const auto route = compile_plan(plan, CompileOptions{}, d);
    REQUIRE(route);
    const auto cut = truncate_plan_at(*route, {0.0, 100.5}, "END", d);
    REQUIRE(cut);
    REQUIRE(cut->legs.size() == 2);
    CHECK(cut->legs.back().fix_ident == "B");
    CHECK(cut->legs.back().rta);
    // A point beyond the route's end projects to the end, never past it.
    const PathProjection far = route->nearest({0.0, 101.2});
    CHECK_THAT(far.station, WithinAbs(route->length(), 1e-6));
    CHECK(std::abs(far.cross_track) > 20e3);
}

TEST_CASE("A climb constraint binds at the start and when resuming", "[review2][climb]") {
    // Codex M3: a start just below the cruise level went straight to cruise.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "near cruise",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "route": {"legs": [
         {"fix": "A", "position": "0, 100"},
         {"fix": "K", "position": "0, 100.4", "altitude": "at or below FL149"},
         {"fix": "S", "position": "0, 101"}
      ]},
      "initial": {"altitude": "FL148", "speed": "280 kt"},
      "profile": {"cruise_altitude": "FL150", "cruise_mach": 0.6},
      "end": "S"
    })";
    const Scenario sc = load(json);
    const Trajectory t = fly(sc);
    REQUIRE(t.reached_gate());
    CHECK(crossing(t, "K")->pressure_altitude <= 14900 * units::ft + 1.0);
    CHECK(t.margin("alt.LEG 1 K")->met());
    CHECK_THAT(crossing(t, "S")->pressure_altitude / units::ft, WithinAbs(15000, 30));
}

TEST_CASE("An end fix's own altitude restriction plans a descent", "[review2][vnav]") {
    // Codex M4 / Gemini: only the gate window counted.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "terminal leg",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "route": {"legs": [
         {"fix": "A", "position": "0, 100"},
         {"fix": "E", "position": "0, 102", "altitude": "at or below FL180"}
      ]},
      "initial": {"altitude": "FL250", "speed": "M0.70"},
      "end": "E"
    })";
    const Scenario sc = load(json);
    CHECK(sc.baseline.tod_station < 1e100);
    const Trajectory t = fly(sc);
    REQUIRE(t.reached_gate());
    CHECK(t.margin("alt.LEG 1 E")->met());
    // A partial end in flight carries no landing checks.
    CHECK_FALSE(t.margin("mass.landing"));
    CHECK_FALSE(t.margin("gate.speedbrake"));
}

TEST_CASE("A minimum speed at a fix is targeted inside the 250 kt limit", "[review2][speed]") {
    // Codex M5: lower bounds were checked but never flown.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "min speed",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "route": {"legs": [
         {"fix": "A", "position": "0, 100"},
         {"fix": "M", "position": "0, 100.4", "speed": "at or above 248 kt"},
         {"fix": "S", "position": "0, 100.8"}
      ]},
      "initial": {"altitude": "8000 ft", "speed": "230 kt"},
      "profile": {"cruise_mach": 0.45},
      "end": "S"
    })";
    const Scenario s2 = load(json);
    const Trajectory t = fly(s2);
    REQUIRE(t.reached_gate());
    const CrossingRecord* m = crossing(t, "M");
    REQUIRE(m);
    CHECK(m->ias >= 248 * units::kt);
    CHECK(t.margin("speed.LEG 1 M")->met());
    CHECK(t.margin("envelope.speed_limit")->met());
}

TEST_CASE("A start with flaps out never retracts them, and respects VFE", "[review2][config]") {
    // Gemini: the sequence started at its first step and could retract; the speed
    // target ignored the placard of flaps already out.
    Scenario sc = make_first_build_scenario(0.0);
    Problem& p = sc.problem;
    const auto& legs = p.route.plan().legs;
    const geo::LatLon start = geo::direct(legs[2].fix, 90.0, 25 * units::nm).point;
    p.initial.position = start;
    p.initial.altitude = 3000 * units::ft;
    p.initial.altitude_datum = AltitudeDatum::Qnh;
    p.initial.speed = 175 * units::kt;
    p.initial.speed_basis = airdata::SpeedBasis::IAS;
    p.initial.flap_detent = 3;
    p.initial.fuel = 3000;
    ProfileParams prof = sc.baseline;
    prof.cruise_pressure_altitude =
        atmosphere::pressure_altitude(atmosphere::pressure_at_baro_altitude(3000 * units::ft, p.qnh));
    prof.tod_station = kInf;
    prof.decel_station = -1e9;  // the approach schedule is active from the start
    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    s.sample_interval = 1.0;
    const Trajectory t = simulate(p, prof, s);
    REQUIRE(t.reached_gate());
    double prev = 3.0;
    for (const auto& smp : t.samples) {
        CHECK(smp.flap >= prev - 1e-9);
        prev = smp.flap;
    }
    CHECK(t.margin("envelope.vfe")->met());
}

TEST_CASE("Starting inside a hold flies it level", "[review2][holds]") {
    // Codex M1 / Gemini: a start in the pattern took the route profile instead.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "in hold",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "route": {"legs": [
         {"fix": "SYNA", "position": "13.4, 109.4"},
         {"fix": "SYNB", "position": "11.4, 107.4", "hold": {"turn": "R", "leg_time": "1 min", "laps": 2}},
         {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
      ]},
      "initial": {"position": "START", "altitude": "FL120", "speed": "220 kt"},
      "end": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL",
              "gear_down": true}
    })";
    // A point on the first lap's outbound leg.
    std::string base = json;
    Scenario probe = load(std::string(base).replace(base.find("START"), 5, "SYNA"));
    const CompiledRoute& r = probe.problem.route;
    const RouteSegment* outbound = nullptr;
    for (const auto& seg : r.segments()) {
        if (seg.role == "hold" && seg.kind == SegmentKind::Geodesic) {
            outbound = &seg;
            break;
        }
    }
    REQUIRE(outbound);
    const geo::LatLon mid = r.point_at(0.5 * (outbound->s_start + outbound->s_end)).position;
    std::ostringstream pos;
    pos.precision(10);
    pos << mid.lat_deg << ", " << mid.lon_deg;
    Diagnostics d;
    const Scenario sc = load(std::string(base).replace(base.find("START"), 5, pos.str()), &d);
    const Trajectory t = fly(sc);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    CHECK(t.diagnostics.contains("initial.in_hold"));
    const CrossingRecord* passage = crossing(t, "SYNB");
    REQUIRE(passage);
    CHECK_THAT(passage->pressure_altitude / units::ft, WithinAbs(12000, 60));  // level in the hold
}

TEST_CASE("Friendly ranges carry the unit to a bare first bound; malformed input is a diagnostic", "[review2][friendly]") {
    // Gemini: "1000-2000 m" read 1000 ft; "200-250" threw; "xx:yyZ" parsed.
    Diagnostics d;
    fr::DatumContext c;
    const auto w = fr::parse_altitude_window("1000-2000 m MSL", c, d, "x");
    REQUIRE(w);
    REQUIRE(w->size() == 1);
    CHECK_THAT(w->front().lower, WithinAbs(1000.0, 1e-9));
    CHECK(w->front().datum == AltitudeDatum::Msl);
    // A bare bound next to a flight level is resolved on its own (not an FL).
    c.transition_altitude = 11000 * units::ft;
    const auto mixed = fr::parse_altitude_window("between 9000 and FL150", c, d, "x");
    REQUIRE(mixed);
    REQUIRE(mixed->size() == 2);
    CHECK(mixed->front().datum == AltitudeDatum::Qnh);
    CHECK_NOTHROW(fr::parse_speed_window("200-250", d, "x"));
    CHECK(fr::parse_speed_window("200-250", d, "x"));
    CHECK_FALSE(fr::parse_time("xx:yyZ", 0.0, d, "x"));
    CHECK(d.contains("friendly.time"));
}

TEST_CASE("Auto-flap falls back to the cleanest legal detent, never to FULL by default", "[review2][initial]") {
    // Codex M8 / Gemini: with no detent leaving the 5 kt margin, FULL was returned.
    Scenario sc = make_first_build_scenario(0.0);
    Problem& p = sc.problem;
    p.initial.altitude = 10000 * units::ft;
    p.initial.altitude_datum = AltitudeDatum::Qnh;
    p.initial.speed_basis = airdata::SpeedBasis::CAS;
    // Just above the clean minimum speed: clean is legal but inside the 5 kt preference.
    Problem probe = p;
    probe.initial.flap_detent = 0;
    probe.initial.speed = 250 * units::kt;
    Diagnostics d;
    const auto x = make_initial_state(probe, d);
    REQUIRE(x);
    StageContext ctx;
    prepare_stage(0.0, *x, probe.epoch_unix, probe.aircraft, *probe.weather, probe.model, ctx);
    p.initial.speed = min_operating_cas(ctx, p.aircraft) + 2 * units::kt;
    const int det = auto_flap_detent(p);
    REQUIRE(det >= 0);
    CHECK(det < p.aircraft.detent_count() - 1);
    p.initial.flap_detent = det;
    Diagnostics d2;
    CHECK(make_initial_state(p, d2));
}
