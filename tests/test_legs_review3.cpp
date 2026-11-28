// Path-terminator regressions from code review 3 (docs/reviews, sections 3.1-3.7
// and the leg-type gaps of 5.3): FC and PI after arbitrary arrivals, published
// turn directions, intercepts past a CF fix, near-station radials and grazing
// DME circles, the two-sided termination margin and the planned-fuel ordering,
// AIRAC fix roles and navaid choice, inline-leg fixes and magnetic conventions,
// short merged legs before holds, DME-arc joins, and short heading legs.

#include <algorithm>
#include <filesystem>

#include "strangetide/airac.hpp"
#include "strangetide/route.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

const geo::LatLon kO{10.0, 106.0};
const geo::LocalTangentPlane kLtp(kO);

geo::LatLon at(double e, double n) { return kLtp.reverse(e * units::nm, n * units::nm); }

PlanLeg leg(LegType t, const std::string& ident = "", geo::LatLon fix = {}) {
    PlanLeg l;
    l.type = t;
    l.fix_ident = ident;
    l.fix = fix;
    l.id = std::string(to_string(t)) + " " + ident;
    l.design_ground_speed = 200 * units::kt;
    return l;
}

void check_continuity(const CompiledRoute& r) {
    for (std::size_t i = 1; i < r.segments().size(); ++i) {
        const double s = r.segments()[i].s_start;
        const PathPoint a = r.point_at(s - 0.01);
        const PathPoint b = r.point_at(s + 0.01);
        INFO("joint " << i << " (" << r.segments()[i - 1].role << " -> " << r.segments()[i].role << ")");
        CHECK(geo::inverse(a.position, b.position).distance < 1.0);
        CHECK(std::abs(geo::wrap180(a.azimuth_deg - b.azimuth_deg)) < 0.2);
    }
}

std::optional<CompiledRoute> compile(const std::vector<PlanLeg>& legs, Diagnostics& d) {
    FlightPlan plan;
    plan.legs = legs;
    auto r = compile_plan(plan, CompileOptions{}, d);
    INFO(d.to_string());
    return r;
}

const RouteCrossing* crossing_of(const CompiledRoute& r, int leg) {
    for (const auto& c : r.crossings()) {
        if (c.leg_index == leg) return &c;
    }
    return nullptr;
}

}  // namespace

TEST_CASE("Review 3.1: an FC after a fly-over turn is flown on its course from the fix", "[legs][review3]") {
    struct Case {
        double from_e, from_n, distance_nm;
    };
    // Arriving northbound (a 90-degree turn onto 090) and westbound (a reversal).
    for (const Case& c : {Case{0, -10, 6}, Case{10, 0, 12}}) {
        PlanLeg x = leg(LegType::IF, "X", at(c.from_e, c.from_n));
        PlanLeg a = leg(LegType::TF, "A", kO);
        a.fly_over = true;
        PlanLeg fc = leg(LegType::FC, "A", kO);
        fc.path.course_deg = 90.0;
        fc.path.leg_distance = c.distance_nm * units::nm;
        Diagnostics d;
        const auto r = compile({x, a, fc}, d);
        REQUIRE(r);
        check_continuity(*r);
        // The whole straight part is on course 090 (it used to be 34 deg off,
        // aimed back at the published line), and the leg ends at the published
        // distance along the course from the fix.
        const RouteSegment& s = r->segments().back();
        CHECK(s.role == "leg");
        CHECK_THAT(geo::wrap180(r->point_at(s.s_start + 1.0).azimuth_deg - 90.0), WithinAbs(0.0, 0.05));
        CHECK_THAT(geo::wrap180(r->point_at(s.s_end).azimuth_deg - 90.0), WithinAbs(0.0, 0.05));
        const geo::GeodesicPath line = geo::GeodesicPath::between(at(-20, 0), at(40, 0));
        double along = 0, cross = 0;
        line.project(r->point_at(r->length()).position, along, cross, 20 * units::nm);
        CHECK_THAT(along - geo::inverse(at(-20, 0), kO).distance, WithinAbs(c.distance_nm * units::nm, 5.0));
        CHECK(std::abs(cross) < 2.2 * 1.59 * units::nm);  // displaced by the turn only
    }
}

TEST_CASE("Review 3.2: a PI from any arrival direction stays on its side and intercepts before the fix", "[legs][review3]") {
    // Outbound 180, 45-degree leg 225 (to the west, x < 0), 180-degree turn left,
    // then the inbound course 000 to F. Arrivals: aligned, a reversal, from the
    // west (the manoeuvring side) and from the east.
    for (double from : {0.0, 180.0, 270.0, 90.0}) {
        INFO("arriving from " << from);
        PlanLeg x = leg(LegType::IF, "X", geo::direct(kO, from, 12 * units::nm).point);
        PlanLeg tf = leg(LegType::TF, "F", kO);
        PlanLeg pi = leg(LegType::PI, "F", kO);
        pi.turn = TurnDirection::Left;
        pi.path.course_deg = 180.0;
        pi.path.pt_course_deg = 225.0;
        pi.path.pt_limit = 10.0 * units::nm;
        pi.path.leg_distance = 4.0 * units::nm;
        pi.design_ground_speed = 180 * units::kt;
        PlanLeg cf = leg(LegType::CF, "F", kO);
        cf.path.course_deg = 0.0;
        Diagnostics d;
        const auto r = compile({x, tf, pi, cf}, d);
        REQUIRE(r);
        check_continuity(*r);
        CHECK_FALSE(d.contains("plan.intercept_heading"));
        CHECK_FALSE(d.contains("plan.intercept_past_fix"));
        const RouteCrossing* end = crossing_of(*r, 2);
        REQUIRE(end);
        CHECK(end->fix_ident == "(INTC)");
        const auto e = kLtp.forward(end->position);
        CHECK(std::abs(e[0]) < 30.0);       // on the inbound course
        CHECK(e[1] < -0.5 * units::nm);     // upstream of the fix
        // After the outbound turn the procedure stays on the manoeuvring side.
        const double s0 = r->crossing_for_leg(1)->station + 6.0 * units::nm;
        double east = -kInf;
        for (double s = s0; s < end->station; s += 50.0) east = std::max(east, kLtp.forward(r->point_at(s).position)[0]);
        CHECK(east < 0.3 * units::nm);
        CHECK(geo::inverse(r->point_at(r->length()).position, kO).distance < 1.0);
    }
}

TEST_CASE("Review 3.4: a published turn direction is flown the long way on TF and aligned CF", "[legs][review3]") {
    for (LegType t : {LegType::TF, LegType::CF}) {
        PlanLeg a = leg(LegType::IF, "A", kO);
        PlanLeg b = leg(LegType::TF, "B", at(0, 10));
        PlanLeg c = leg(t, "C", at(-5, 15));  // a 45-degree left turn the short way
        c.turn = TurnDirection::Right;
        if (t == LegType::CF) c.path.course_deg = geo::inverse(at(0, 10), at(-5, 15)).azi2_deg;
        Diagnostics d;
        const auto r = compile({a, b, c}, d);
        REQUIRE(r);
        check_continuity(*r);
        double right = 0;
        for (const RouteSegment& s : r->segments()) {
            if (s.kind == SegmentKind::Arc && s.leg_index == 2 && s.sweep_deg > 0) right += s.sweep_deg;
        }
        CHECK(right > 300.0);  // 315 deg right, not 45 deg left
        CHECK(d.contains("plan.published_turn"));
    }
}

TEST_CASE("Review 3.4: a VI that would intercept past the CF fix ends early and the CF joins its course", "[legs][review3]") {
    PlanLeg a = leg(LegType::IF, "A", kO);
    a.path.course_deg = 45.0;
    PlanLeg vi = leg(LegType::VI);
    vi.path.course_deg = 45.0;
    PlanLeg cf = leg(LegType::CF, "B", at(0.5, 1.0));  // course 090: the VI meets it past B
    cf.path.course_deg = 90.0;
    Diagnostics d;
    const auto r = compile({a, vi, cf}, d);
    REQUIRE(r);
    check_continuity(*r);
    CHECK(d.contains("plan.intercept_past_fix"));
    CHECK(crossing_of(*r, 1)->station < 0.25 * units::nm);
    const PathPoint end = r->point_at(r->length());
    CHECK(geo::inverse(end.position, at(0.5, 1.0)).distance < 1.0);
    CHECK_THAT(geo::wrap180(end.azimuth_deg - 90.0), WithinAbs(0.0, 0.5));
}

TEST_CASE("Review 3.4: radials passing close to the station and grazing DME circles are found", "[legs][review3]") {
    // The 0.1 NM march samples s = 1 + 185.2 k m; both stations sit half a step
    // past a sample so that no sample falls inside the feature.
    const double half_step = 1.0 + 185.2 * 50 + 92.6;
    {  // course 090 passing 50 m north of the VOR: the 020 radial is crossed 18 m past it
        PlanLeg a = leg(LegType::IF, "A", kO);
        a.path.course_deg = 90.0;
        PlanLeg cr = leg(LegType::CR);
        cr.path.course_deg = 90.0;
        const geo::LatLon vor = kLtp.reverse(half_step, -50.0);
        cr.path.navaid = vor;
        cr.path.navaid_ident = "VOR";
        cr.path.radial_deg = 20.0;
        Diagnostics d;
        const auto r = compile({a, cr}, d);
        REQUIRE(r);  // was plan.termination_unreachable
        const geo::LatLon end = r->crossings().back().position;
        CHECK_THAT(geo::inverse(vor, end).azi1_deg, WithinAbs(20.0, 0.05));
        CHECK(geo::inverse(vor, end).distance < 100.0);
    }
    {  // a chord of 164 m through a 0.981 NM DME circle whose centre is 0.98 NM off the course
        PlanLeg a = leg(LegType::IF, "A", kO);
        a.path.course_deg = 90.0;
        PlanLeg cd = leg(LegType::CD);
        cd.path.course_deg = 90.0;
        const geo::LatLon dme = kLtp.reverse(half_step, 0.98 * units::nm);
        cd.path.navaid = dme;
        cd.path.navaid_ident = "DME";
        cd.path.dme_distance = 0.981 * units::nm;
        Diagnostics d;
        const auto r = compile({a, cd}, d);
        REQUIRE(r);
        CHECK_THAT(geo::inverse(dme, r->crossings().back().position).distance, WithinAbs(0.981 * units::nm, 0.05));
    }
}

TEST_CASE("Review 3.6: a short CF/DF merged into the previous fix keeps the hold that follows", "[legs][review3]") {
    PlanLeg a = leg(LegType::IF, "A", kO);
    a.path.course_deg = 90.0;
    PlanLeg ca = leg(LegType::CA);
    ca.path.course_deg = 90.0;
    ca.path.resolved_length = 2.0 * units::nm;
    AltitudeWindow w;
    w.lower = 3000 * units::ft;
    ca.altitude = w;
    const geo::LatLon b_pos = geo::direct(kO, 90.0, 2.0 * units::nm + 80.0).point;
    PlanLeg df = leg(LegType::DF, "B", b_pos);
    PlanLeg hm = leg(LegType::HM, "B", b_pos);
    HoldSpec h;
    h.inbound_course_deg = 270.0;
    hm.hold = h;
    Diagnostics d;
    const auto r = compile({a, ca, df, hm}, d);
    REQUIRE(r);  // was plan.hold_fix
    CHECK(d.contains("plan.zero_length"));
    CHECK(d.contains("plan.hold_fix_moved"));
    check_continuity(*r);
}

TEST_CASE("Review 3.6: a DME arc after a hold is reported as an arc join, a left arc and a CI onto an arc compile",
          "[legs][review3]") {
    PlanLeg x = leg(LegType::IF, "X", at(0, 20));
    PlanLeg n12 = leg(LegType::TF, "N12", at(0, 12));
    PlanLeg hm = leg(LegType::HM, "N12", at(0, 12));
    HoldSpec h;
    h.inbound_course_deg = 180.0;
    hm.hold = h;
    PlanLeg af = leg(LegType::AF, "W12", at(-12, 0));
    af.turn = TurnDirection::Left;
    af.path.navaid = kO;
    af.path.navaid_ident = "NAV";
    {
        Diagnostics d;
        CHECK_FALSE(compile({x, n12, hm, af}, d));
        REQUIRE(d.first_error());
        CHECK(d.first_error()->code == "plan.af_join");
    }
    {  // without the hold: a left (counter-clockwise) arc from R000 to R270
        Diagnostics d;
        const auto r = compile({x, n12, af}, d);
        REQUIRE(r);
        check_continuity(*r);
        bool ccw = false;
        for (const RouteSegment& s : r->segments()) ccw = ccw || (s.role == "arc" && s.sweep_deg < -80.0);
        CHECK(ccw);
    }
    {  // CI inbound on R045 from 16 NM, onto the 12 NM arc, left to R000
        PlanLeg s = leg(LegType::IF, "S", geo::direct(kO, 45.0, 16 * units::nm).point);
        PlanLeg ci = leg(LegType::CI);
        ci.path.course_deg = 225.0;
        PlanLeg arc = leg(LegType::AF, "N12", at(0, 12));
        arc.turn = TurnDirection::Left;
        arc.path.navaid = kO;
        arc.path.navaid_ident = "NAV";
        Diagnostics d;
        const auto r = compile({s, ci, arc}, d);
        REQUIRE(r);
        check_continuity(*r);
        const RouteCrossing* icpt = crossing_of(*r, 1);
        REQUIRE(icpt);
        CHECK_THAT(geo::inverse(kO, icpt->position).distance, WithinAbs(12 * units::nm, 1.0));
        CHECK(icpt->kind == CrossingKind::FlyByBisector);
    }
}

TEST_CASE("Review 3.6: a turn-straight-turn arrival on course closes on the fix", "[legs][review3]") {
    // FD 270 to 10 DME, then a left turn back onto 090 to a fix 2 NM away: a Dubins path.
    PlanLeg a = leg(LegType::IF, "A", kO);
    a.path.course_deg = 270.0;
    PlanLeg fd = leg(LegType::FD, "A", kO);
    fd.path.course_deg = 270.0;
    fd.path.navaid = kO;
    fd.path.dme_distance = 10.0 * units::nm;
    PlanLeg cf = leg(LegType::CF, "B", at(-9, -1));
    cf.turn = TurnDirection::Left;
    cf.path.course_deg = 75.0;
    Diagnostics d;
    const auto r = compile({a, fd, cf}, d);
    REQUIRE(r);
    check_continuity(*r);
    CHECK_FALSE(d.contains("plan.heading_jump"));
    const RouteSegment& last = r->segments().back();
    CHECK(geo::inverse(r->point_at(last.s_end).position, at(-9, -1)).distance < 0.05);
}

TEST_CASE("Review 3.5: RF missed-approach points, VORs over co-located DMEs, remote airports, every leg layout",
          "[legs][review3][airac]") {
    Diagnostics d;
    const auto db = airac::Database::load(STRANGETIDE_TEST_DATA_DIR "/airac_mini", d);
    REQUIRE(db);
    {  // FINAL R27 ends on an RF whose fix role is 3 (field 14)
        airac::RouteRequest req;
        req.route = "ECHOO";
        req.arrival_airport = "ZZTT";
        req.runway = "27";
        req.approach = "R27";
        Diagnostics dp;
        auto plan = airac::build_flight_plan(*db, req, dp);
        INFO(dp.to_string());
        REQUIRE(plan);
        CHECK(plan->legs.back().type == LegType::RF);
        CHECK(dp.contains("airac.missed_approach"));
        req.missed_approach = true;
        auto with_ma = airac::build_flight_plan(*db, req, dp);
        REQUIRE(with_ma);
        CHECK(with_ma->legs.back().type == LegType::DF);
    }
    {  // CF ECHOO names TST: the DME-only TST record 22 m nearer must not hide the VOR (declination 0)
        airac::RouteRequest req;
        req.departure_airport = "ZZTT";
        req.departure_runway = "09";
        req.sid = "TEST1E";
        Diagnostics dp;
        auto plan = airac::build_flight_plan(*db, req, dp);
        REQUIRE(plan);
        REQUIRE(plan->legs[3].path.course_deg);
        CHECK_THAT(*plan->legs[3].path.course_deg, WithinAbs(90.0, 1e-9));
    }
    {  // a remote airport: the nearest VOR is thousands of NM away
        airac::RouteRequest req;
        req.departure_airport = "ZZFR";
        req.departure_runway = "09";
        req.sid = "FAR1";
        Diagnostics dp;
        auto plan = airac::build_flight_plan(*db, req, dp);
        REQUIRE(plan);
        CHECK(dp.contains("airac.magnetic_variation"));
    }
    {  // every non-fix layout parses into the plan: FD, CD, CR, VR, AF, PI, FM, VM
        airac::RouteRequest req;
        req.route = "ECHOO";
        req.arrival_airport = "ZZTT";
        req.runway = "09";
        req.approach = "V09";
        req.approach_transition = "MIXED";
        Diagnostics dp;
        auto plan = airac::build_flight_plan(*db, req, dp);
        INFO(dp.to_string());
        REQUIRE(plan);
        auto find = [&](LegType t) -> const PlanLeg* {
            for (const PlanLeg& l : plan->legs) {
                if (l.type == t) return &l;
            }
            return nullptr;
        };
        const PlanLeg* fd = find(LegType::FD);
        REQUIRE(fd);
        CHECK_THAT(*fd->path.dme_distance, WithinAbs(5.0 * units::nm, 1e-6));
        CHECK(fd->path.navaid_ident == "TST");
        const PlanLeg* cd = find(LegType::CD);
        REQUIRE(cd);
        CHECK_THAT(*cd->path.dme_distance, WithinAbs(3.0 * units::nm, 1e-6));
        const PlanLeg* cr = find(LegType::CR);
        REQUIRE(cr);
        CHECK_THAT(*cr->path.radial_deg, WithinAbs(200.0, 1e-9));
        CHECK_THAT(*cr->path.course_deg, WithinAbs(270.0, 1e-9));
        const PlanLeg* vr = find(LegType::VR);
        REQUIRE(vr);
        CHECK(vr->turn == TurnDirection::Left);
        CHECK_THAT(*vr->path.radial_deg, WithinAbs(300.0, 1e-9));
        CHECK_THAT(*vr->path.course_deg, WithinAbs(200.0, 1e-9));
        const PlanLeg* af = find(LegType::AF);
        REQUIRE(af);
        CHECK(af->turn == TurnDirection::Left);
        CHECK_THAT(*af->path.radial_deg, WithinAbs(300.0, 1e-9));
        CHECK_THAT(*af->path.dme_distance, WithinAbs(3.4 * units::nm, 1e-6));
        const PlanLeg* pi = find(LegType::PI);
        REQUIRE(pi);
        CHECK_THAT(*pi->path.course_deg, WithinAbs(286.0, 1e-9));
        CHECK_THAT(*pi->path.pt_course_deg, WithinAbs(241.0, 1e-9));
        CHECK_THAT(*pi->path.pt_limit, WithinAbs(10.0 * units::nm, 1e-6));
        CHECK_THAT(*pi->path.leg_distance, WithinAbs(5.0 * units::nm, 1e-6));
        const PlanLeg* fm = find(LegType::FM);
        REQUIRE(fm);
        CHECK_THAT(*fm->path.course_deg, WithinAbs(90.0, 1e-9));
        const PlanLeg* vm = find(LegType::VM);
        REQUIRE(vm);
        CHECK_THAT(*vm->path.course_deg, WithinAbs(177.0, 1e-9));  // no navaid: the airport's VOR (MGV, 3 W)
    }
}

namespace {

std::string departure(const std::string& legs, const std::string& extra, const std::string& initial) {
    return R"({
  "schema": "strangetide.scenario/1",
  "name": "review 3",
  "epoch": "2026-11-28T06:00:00Z",
  "aircraft": "synthetic",
  "qnh": "1013 hPa",
  "weather": {"wind": [{"altitude": "0 ft", "from": "360", "speed": "30 kt"},
                       {"altitude": "40000 ft", "from": "360", "speed": "30 kt"}]},
  )" + extra + R"(
  "route": {"legs": [)" + legs + R"(]},
  "initial": )" + initial + R"(,
  "profile": {"cruise_altitude": "FL090", "climb_cas": "220 kt"},
  "end": "WPT"
})";
}

const char* kLegs = R"(
     {"fix": "DEP", "position": "10.0, 106.0", "course": "090T"},
     {"heading": "092", "until": "at or above 4000 ft"},
     {"heading": "092", "dme": "15 NM", "navaid": "DEP"},
     {"fix": "WPT", "position": "10.0, 106.6", "direct": true})";

}  // namespace

TEST_CASE("Review 3.3: terminations resolved at the planned fuel; the termination margin is two-sided",
          "[legs][review3][scenario]") {
    // No fuel given: the terminations must be resolved at the planned mass,
    // not at the provisional half tank.
    Diagnostics d;
    auto sc = parse_scenario_json(
        departure(kLegs, R"("magnetic_variation": "2W",)",
                  R"({"position": "DEP", "altitude": "1000 ft", "speed": "220 kt", "flap": "0",
                     "zero_fuel_mass": "50000 kg"})"),
        ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    CHECK(d.contains("initial.planned_fuel"));
    CHECK_FALSE(d.contains("compile.termination_not_converged"));
    const Trajectory t = simulate(sc->problem, sc->baseline, sc->optimizer.rollout);
    REQUIRE(t.reached_gate());
    const CrossingRecord* va = nullptr;
    for (const auto& c : t.crossings) {
        if (c.leg_index == 1) va = &c;
    }
    REQUIRE(va);
    CHECK(std::abs(va->termination_offset) <= 0.1 * units::nm + 1.0);
    const std::string id = "leg.termination." + sc->problem.route.plan().legs[1].id;
    REQUIRE(t.margin(id));
    CHECK(t.margin(id)->met());
    // Starting 1000 ft higher reaches 4000 ft earlier along the route: a real VA
    // would already have turned, so the static route no longer holds and the
    // margin fails (two-sided; it used to accept any early termination).
    Problem early = sc->problem;
    early.initial.altitude += 1000 * units::ft;
    const Trajectory tl = simulate(early, sc->baseline, sc->optimizer.rollout);
    INFO(to_string(tl.status) << " " << tl.status_detail);
    const MarginRecord* m = tl.margin(id);
    REQUIRE(m);
    for (const auto& c : tl.crossings) {
        if (c.leg_index == 1) CHECK(c.termination_offset > 0.1 * units::nm);  // early
    }
    CHECK_FALSE(m->satisfied());
    CHECK_FALSE(tl.feasible());
}

TEST_CASE("Review 3.5: inline fixes by identifier, consistent magnetic courses, inferred AF/PI/FM", "[legs][review3][scenario]") {
    const std::string initial =
        R"({"position": "DEP", "altitude": "1000 ft", "speed": "220 kt", "flap": "0", "heading": "040",
            "zero_fuel_mass": "50000 kg", "fuel": "5000 kg"})";
    {  // FC from DEP without repeating its position; a hold and the initial heading in the same variation
        const std::string legs = R"(
     {"fix": "DEP", "position": "10.0, 106.0", "course": "090T"},
     {"fix": "DEP", "course": "040", "distance": "5 NM"},
     {"fix": "WPT", "position": "10.2, 106.3", "direct": true, "hold": {"inbound_course": "040"}})";
        Diagnostics d;
        auto sc = parse_scenario_json(departure(legs, R"("magnetic_variation": "13W",)", initial), ".", d);
        INFO(d.to_string());
        REQUIRE(sc);
        const auto& pl = sc->problem.route.plan().legs;
        CHECK(pl[1].type == LegType::FC);
        CHECK_THAT(pl[1].fix.lat_deg, WithinAbs(10.0, 1e-12));  // not 0,0
        CHECK_THAT(*pl[1].path.course_deg, WithinAbs(27.0, 1e-9));
        REQUIRE(pl.back().hold);
        CHECK_THAT(pl.back().hold->inbound_course_deg, WithinAbs(27.0, 1e-9));
        REQUIRE(sc->problem.initial.heading_deg);
        CHECK_THAT(*sc->problem.initial.heading_deg, WithinAbs(27.0, 1e-9));
    }
    {  // without a declared variation, the hold and initial heading stay true; "M" asks for one
        const std::string legs = R"(
     {"fix": "DEP", "position": "10.0, 106.0", "course": "090T"},
     {"fix": "WPT", "position": "10.2, 106.3", "hold": {"inbound_course": "040"}})";
        Diagnostics d;
        auto sc = parse_scenario_json(departure(legs, "", initial), ".", d);
        REQUIRE(sc);
        CHECK_THAT(sc->problem.route.plan().legs.back().hold->inbound_course_deg, WithinAbs(40.0, 1e-9));
        CHECK_THAT(*sc->problem.initial.heading_deg, WithinAbs(40.0, 1e-9));
    }
    {  // an unknown fix without a position is an error, not Null Island
        const std::string legs = R"(
     {"fix": "DEP", "position": "10.0, 106.0", "course": "090T"},
     {"fix": "NOWHERE", "course": "040", "distance": "5 NM"},
     {"fix": "WPT", "position": "10.2, 106.3"})";
        Diagnostics d;
        CHECK_FALSE(parse_scenario_json(departure(legs, "", initial), ".", d));
        CHECK(d.contains("schema.position"));
    }
    {  // inferred types: an arc (radius), a procedure turn (pt_course), a course to a manual end (FM)
        const std::string legs = R"(
     {"fix": "DEP", "position": "10.0, 106.0", "course": "090T"},
     {"fix": "WPT", "position": "10.2, 106.3", "course": "045T", "manual": "3 NM"},
     {"fix": "ARC", "position": "10.3, 106.3", "radius": "6 NM", "navaid": "DEP", "turn": "L"},
     {"fix": "ARC", "course": "180T", "pt_course": "225T", "turn": "L"})";
        Diagnostics d;
        auto sc = parse_scenario_json(departure(legs, "", initial), ".", d);
        // the geometry need not compile; the types must be inferred
        for (const auto& x : d.items()) {
            if (x.code == "schema.leg_type") FAIL("leg type not inferred: " << x.message);
        }
        (void)sc;
    }
}

TEST_CASE("Review 3.7: a heading leg too short to measure reports it instead of skipping silently",
          "[legs][review3][scenario]") {
    const std::string legs = R"(
     {"fix": "DEP", "position": "10.0, 106.0", "course": "090T"},
     {"heading": "092", "until": "at or above 1050 ft"},
     {"fix": "WPT", "position": "10.3, 106.1", "direct": true})";
    Diagnostics d;
    auto sc = parse_scenario_json(
        departure(legs, R"("magnetic_variation": "2W",)",
                  R"({"position": "DEP", "altitude": "1000 ft", "speed": "220 kt", "flap": "0",
                     "zero_fuel_mass": "50000 kg", "fuel": "5000 kg"})"),
        ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    const Trajectory t = simulate(sc->problem, sc->baseline, sc->optimizer.rollout);
    const std::string id = sc->problem.route.plan().legs[1].id;
    CHECK((t.margin("leg.heading." + id) != nullptr || t.diagnostics.contains("leg.heading_unmeasured")));
}
