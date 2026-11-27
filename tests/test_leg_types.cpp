// Path terminators beyond TF/RF: CF, DF, FA, FC, FD, FM, CA, CD, CI, CR, VA,
// VD, VI, VM, VR, AF and PI. Geometry fixtures (end points, lengths, tangency,
// arc radius, intercept angle, DME distance), the heading-leg drift in a
// constant crosswind, the altitude-termination fixed point, the termination
// margin, magnetic variation, and VVTS SIDs and approaches on the real cycle.

#include <algorithm>
#include <filesystem>

#include "strangetide/airac.hpp"
#include "strangetide/friendly.hpp"
#include "strangetide/route.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

const geo::LatLon kO{10.0, 106.0};
const geo::LocalTangentPlane kLtp(kO);

// A point `e` NM east and `n` NM north of the origin.
geo::LatLon at(double e, double n) { return kLtp.reverse(e * units::nm, n * units::nm); }

PlanLeg leg(LegType t, const std::string& ident = "", geo::LatLon fix = {}) {
    PlanLeg l;
    l.type = t;
    l.fix_ident = ident;
    l.fix = fix;
    l.id = std::string(to_string(t)) + " " + ident;
    l.design_ground_speed = 200 * units::kt;  // 1.59 NM turns at 25 deg bank
    return l;
}

PlanLeg start(double course_deg, bool fly_over = true) {
    PlanLeg l = leg(LegType::IF, "A", kO);
    l.path.course_deg = course_deg;
    l.fly_over = fly_over;
    return l;
}

AltitudeWindow at_or_above(double ft) {
    AltitudeWindow w;
    w.lower = ft * units::ft;
    w.published = "at or above " + std::to_string(static_cast<int>(ft)) + " ft";
    return w;
}

// Position and course are continuous at every joint (fly-by and fly-over arcs,
// constructed turns, intercepts and DME-arc fillets are all tangent).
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

const RouteSegment* first_with_role(const CompiledRoute& r, int leg_index, const std::string& role) {
    for (const RouteSegment& s : r.segments()) {
        if (s.leg_index == leg_index && s.role == role) return &s;
    }
    return nullptr;
}

std::optional<CompiledRoute> compile(const std::vector<PlanLeg>& legs, Diagnostics& d,
                                     const CompileOptions& o = CompileOptions{}) {
    FlightPlan plan;
    plan.legs = legs;
    auto r = compile_plan(plan, o, d);
    INFO(d.to_string());
    return r;
}

}  // namespace

TEST_CASE("CF: fix to fix on course, otherwise a 45-degree intercept, then the course to the fix", "[legs]") {
    {  // the start lies on the course
        PlanLeg cf = leg(LegType::CF, "B", at(10, 0));
        cf.path.course_deg = geo::inverse(kO, at(10, 0)).azi2_deg;
        Diagnostics d;
        const auto r = compile({start(90.0, false), cf}, d);
        REQUIRE(r);
        CHECK(r->segments().size() == 1);
        CHECK_THAT(r->length(), WithinAbs(geo::inverse(kO, at(10, 0)).distance, 1e-6));
    }
    // The start (flown over, heading 090) is 3 NM south of the 090 course into B.
    PlanLeg a = start(90.0);
    a.fix = at(0, -3);
    PlanLeg cf = leg(LegType::CF, "B", at(12, 0));
    cf.path.course_deg = 90.0;
    Diagnostics d;
    const auto r = compile({a, cf}, d);
    REQUIRE(r);
    check_continuity(*r);
    const RouteSegment* turn = first_with_role(*r, 1, "turn");
    const RouteSegment* icpt = first_with_role(*r, 1, "intercept");
    REQUIRE(turn);
    REQUIRE(icpt);
    CHECK(turn->sweep_deg < 0);  // left, toward the course
    const PathPoint p = r->point_at(0.5 * (icpt->s_start + icpt->s_end));
    CHECK_THAT(geo::wrap180(p.azimuth_deg - 90.0), WithinAbs(-45.0, 0.5));  // 45-degree intercept
    // The intercept point lies on the course line; the route ends at B on course 090.
    const geo::GeodesicPath line = geo::GeodesicPath::between(at(-20, 0), at(20, 0));
    double along = 0, cross = 0;
    line.project(icpt->path.end(), along, cross, 20 * units::nm);  // the untrimmed intercept point
    CHECK(std::abs(cross) < 30.0);
    const PathPoint end = r->point_at(r->length());
    CHECK(geo::inverse(end.position, at(12, 0)).distance < 1.0);
    CHECK_THAT(geo::wrap180(end.azimuth_deg - 90.0), WithinAbs(0.0, 0.2));
}

TEST_CASE("DF after a fly-over: a turn, then the tangent course direct to the fix", "[legs]") {
    for (TurnDirection turn : {TurnDirection::None, TurnDirection::Left}) {
        PlanLeg df = leg(LegType::DF, "B", at(5, 2));
        df.turn = turn;
        Diagnostics d;
        const auto r = compile({start(0.0), df}, d);
        REQUIRE(r);
        check_continuity(*r);
        const RouteSegment& t = r->segments().front();
        CHECK(t.role == "turn");
        CHECK((turn == TurnDirection::Left ? t.sweep_deg < -180.0 : t.sweep_deg > 0.0));
        const PathPoint end = r->point_at(r->length());
        CHECK(geo::inverse(end.position, at(5, 2)).distance < 1.0);
        // The straight part points at the fix.
        const RouteSegment& s = r->segments().back();
        CHECK(s.role == "leg");
        CHECK(std::abs(geo::wrap180(r->point_at(s.s_start).azimuth_deg -
                                    geo::inverse(r->point_at(s.s_start).position, at(5, 2)).azi1_deg)) < 0.1);
    }
}

TEST_CASE("CA, VA and FA end at their placed distance; the first placement uses the climb gradient", "[legs]") {
    PlanLeg ca = leg(LegType::CA);
    ca.path.course_deg = 90.0;
    Diagnostics dw;
    REQUIRE(add_altitude_window(ca, at_or_above(3000), dw));
    CompileOptions o;
    o.start_altitude_estimate = 200 * units::ft;
    Diagnostics d;
    auto r = compile({start(90.0, false), ca}, d, o);
    REQUIRE(r);
    const double expect = (2800 * units::ft) / o.climb_gradient_estimate;
    CHECK_THAT(r->length(), WithinAbs(expect, 1.0));
    CHECK(r->crossings().back().fix_ident == "(3000)");
    REQUIRE(r->plan().legs[1].path.resolved_length);  // the compiled plan records the placement
    CHECK_THAT(*r->plan().legs[1].path.resolved_length, WithinAbs(expect, 1.0));

    ca.path.resolved_length = 2.5 * units::nm;
    Diagnostics d2;
    r = compile({start(90.0, false), ca}, d2, o);
    REQUIRE(r);
    CHECK_THAT(r->length(), WithinAbs(2.5 * units::nm, 0.01));

    // A heading leg is flown as heading + predicted drift.
    PlanLeg va = ca;
    va.type = LegType::VA;
    va.path.drift_deg = 5.0;
    Diagnostics d3;
    r = compile({start(95.0, false), va}, d3, o);
    REQUIRE(r);
    CHECK_THAT(geo::inverse(kO, r->crossings().back().position).azi1_deg, WithinAbs(95.0, 0.01));

    // FA: from its fix along the course.
    PlanLeg fa = leg(LegType::FA, "A", kO);
    fa.path.course_deg = 180.0;
    fa.path.resolved_length = 3.0 * units::nm;
    REQUIRE(add_altitude_window(fa, at_or_above(2000), d3));
    Diagnostics d4;
    r = compile({start(180.0, false), fa}, d4);
    REQUIRE(r);
    CHECK_THAT(geo::inverse(kO, r->crossings().back().position).distance, WithinAbs(3.0 * units::nm, 0.01));
    CHECK_THAT(geo::inverse(kO, r->crossings().back().position).azi1_deg, WithinAbs(180.0, 0.01));

    // Without an altitude to reach, a CA is rejected.
    PlanLeg bad = leg(LegType::CA);
    bad.path.course_deg = 90.0;
    Diagnostics d5;
    CHECK_FALSE(compile({start(90.0), bad}, d5));
    CHECK(d5.contains("plan.termination_altitude"));
}

TEST_CASE("FC, FD, CD and VD end at the distance or the DME distance", "[legs]") {
    {
        PlanLeg fc = leg(LegType::FC, "A", kO);
        fc.path.course_deg = 90.0;
        fc.path.leg_distance = 4.4 * units::nm;
        Diagnostics d;
        const auto r = compile({start(90.0, false), fc}, d);
        REQUIRE(r);
        CHECK_THAT(r->length(), WithinAbs(4.4 * units::nm, 0.01));
    }
    {  // CD: course 090 until 6 DME from a station 3 NM north of the course
        PlanLeg cd = leg(LegType::CD);
        cd.path.course_deg = 90.0;
        cd.path.navaid = at(0, 3);
        cd.path.navaid_ident = "NAV";
        cd.path.dme_distance = 6.0 * units::nm;
        Diagnostics d;
        const auto r = compile({start(90.0, false), cd}, d);
        REQUIRE(r);
        const geo::LatLon end = r->crossings().back().position;
        CHECK_THAT(geo::inverse(at(0, 3), end).distance, WithinAbs(6.0 * units::nm, 0.05));
        CHECK_THAT(r->length(), WithinAbs(std::sqrt(27.0) * units::nm, 20.0));
        CHECK(r->crossings().back().fix_ident == "(NAV D6.0)");
    }
    {  // FD from the station outbound, and VD on a heading with drift
        PlanLeg fd = leg(LegType::FD, "A", kO);
        fd.path.course_deg = 270.0;
        fd.path.navaid = kO;
        fd.path.dme_distance = 10.0 * units::nm;
        PlanLeg vd = leg(LegType::VD);
        vd.path.course_deg = 0.0;
        vd.path.drift_deg = -3.0;
        vd.path.navaid = kO;
        vd.path.dme_distance = 14.0 * units::nm;
        Diagnostics d;
        const auto r = compile({start(270.0, false), fd, vd}, d);
        REQUIRE(r);
        check_continuity(*r);
        CHECK_THAT(geo::inverse(kO, r->crossings()[1].position).distance, WithinAbs(10.0 * units::nm, 0.05));
        CHECK_THAT(geo::inverse(kO, r->crossings()[2].position).distance, WithinAbs(14.0 * units::nm, 0.05));
        // The heading leg's straight part is the track 357 (heading 000 with -3 deg drift).
        const RouteSegment* s = first_with_role(*r, 2, "leg");
        REQUIRE(s);
        CHECK_THAT(geo::wrap180(r->point_at(0.5 * (s->s_start + s->s_end)).azimuth_deg - 357.0), WithinAbs(0.0, 0.05));
    }
}

TEST_CASE("CR and VR end on the radial", "[legs]") {
    PlanLeg cr = leg(LegType::CR);
    cr.path.course_deg = 90.0;
    cr.path.navaid = at(5, -5);
    cr.path.navaid_ident = "NAV";
    cr.path.radial_deg = 45.0;
    Diagnostics d;
    auto r = compile({start(90.0, false), cr}, d);
    REQUIRE(r);
    const geo::LatLon end = r->crossings().back().position;
    CHECK_THAT(geo::inverse(at(5, -5), end).azi1_deg, WithinAbs(45.0, 0.01));
    CHECK(geo::inverse(end, at(10, 0)).distance < 0.02 * units::nm);
    PlanLeg vr = cr;
    vr.type = LegType::VR;
    vr.path.drift_deg = 2.0;
    Diagnostics d2;
    r = compile({start(92.0, false), vr}, d2);
    REQUIRE(r);
    CHECK_THAT(geo::inverse(at(5, -5), r->crossings().back().position).azi1_deg, WithinAbs(45.0, 0.01));
}

TEST_CASE("CI/VI intercept the next course with a fly-by; AF flies the DME arc with fillets", "[legs]") {
    {
        PlanLeg ci = leg(LegType::CI);
        ci.path.course_deg = 60.0;
        PlanLeg cf = leg(LegType::CF, "B", at(8, 12));
        cf.path.course_deg = 0.0;
        Diagnostics d;
        const auto r = compile({start(60.0, false), ci, cf}, d);
        REQUIRE(r);
        check_continuity(*r);
        const RouteCrossing& x = r->crossings()[1];
        CHECK(x.fix_ident == "(INTC)");
        CHECK(x.kind == CrossingKind::FlyByBisector);
        // On the course line x = 8 NM, at the 60-degree intercept.
        CHECK_THAT(kLtp.forward(x.position)[0], WithinAbs(8.0 * units::nm, 30.0));
        CHECK_THAT(kLtp.forward(x.position)[1], WithinAbs(8.0 / std::tan(60.0 * units::deg) * units::nm, 30.0));
    }
    // TF inbound to the 12 NM arc at R000, AF clockwise to R090, CF inbound to D6.
    PlanLeg a = leg(LegType::IF, "X", at(0, 20));
    PlanLeg tf = leg(LegType::TF, "N12", at(0, 12));
    PlanLeg af = leg(LegType::AF, "E12", at(12, 0));
    af.turn = TurnDirection::Right;
    af.path.navaid = kO;
    af.path.navaid_ident = "NAV";
    af.path.dme_distance = 12.0 * units::nm;
    PlanLeg cf = leg(LegType::CF, "E6", at(6, 0));
    cf.path.course_deg = 270.0;
    Diagnostics d;
    const auto r = compile({a, tf, af, cf}, d);
    REQUIRE(r);
    check_continuity(*r);
    const RouteSegment* arc = first_with_role(*r, 2, "arc");
    REQUIRE(arc);
    CHECK(arc->kind == SegmentKind::Arc);
    CHECK(geo::inverse(arc->center, kO).distance < 1e-6);
    CHECK_THAT(arc->radius, WithinAbs(geo::inverse(kO, at(12, 0)).distance, 1e-6));
    CHECK(arc->sweep_deg > 0.0);
    CHECK(r->crossings()[1].kind == CrossingKind::FlyByBisector);  // fillet onto the arc
    CHECK(r->crossings()[2].kind == CrossingKind::FlyByBisector);  // and off it
    CHECK(r->crossings().back().fix_ident == "E6");
}

TEST_CASE("PI: 45/180 procedure turn within its limit, back on the inbound course", "[legs]") {
    PlanLeg x = leg(LegType::IF, "X", at(0, 12));
    PlanLeg tf = leg(LegType::TF, "F", kO);
    PlanLeg pi = leg(LegType::PI, "F", kO);
    pi.turn = TurnDirection::Left;      // the 180-degree turn
    pi.path.course_deg = 180.0;         // outbound
    pi.path.pt_course_deg = 225.0;      // the 45-degree leg
    pi.path.pt_limit = 10.0 * units::nm;
    pi.path.leg_distance = 4.0 * units::nm;
    pi.design_ground_speed = 180 * units::kt;
    PlanLeg cf = leg(LegType::CF, "F", kO);
    cf.path.course_deg = 0.0;
    cf.fix_ident = "F";
    Diagnostics d;
    const auto r = compile({x, tf, pi, cf}, d);
    INFO(d.to_string());
    REQUIRE(r);
    check_continuity(*r);
    const RouteCrossing* end = r->crossing_for_leg(2);
    REQUIRE(end);
    CHECK(end->fix_ident == "(INTC)");
    CHECK(std::abs(kLtp.forward(end->position)[0]) < 30.0);  // on the inbound course (x = 0)
    double far = 0;
    for (double s = r->crossing_for_leg(1)->station; s < end->station; s += 50.0) {
        far = std::max(far, geo::inverse(kO, r->point_at(s).position).distance);
    }
    CHECK(far <= 10.05 * units::nm);
    CHECK(geo::inverse(r->point_at(r->length()).position, kO).distance < 1.0);
    CHECK_THAT(geo::wrap180(r->point_at(r->length()).azimuth_deg), WithinAbs(0.0, 0.2));
}

TEST_CASE("VM/FM end after the manual-termination distance, with a warning", "[legs]") {
    PlanLeg vm = leg(LegType::VM);
    vm.path.course_deg = 270.0;
    vm.path.manual_length = 3.0 * units::nm;
    PlanLeg df = leg(LegType::DF, "B", at(-10, 5));
    Diagnostics d;
    const auto r = compile({start(270.0, false), vm, df}, d);
    REQUIRE(r);
    check_continuity(*r);
    CHECK_THAT(r->crossings()[1].station, WithinAbs(3.0 * units::nm, 0.01));
    CHECK(r->crossings()[1].fix_ident == "(VECTORS)");
    CHECK(d.contains("plan.manual_termination"));
    // Without a given distance: the compile option.
    vm.path.manual_length.reset();
    CompileOptions o;
    o.manual_termination_distance = 2.0 * units::nm;
    Diagnostics d2;
    const auto r2 = compile({start(270.0, false), vm}, d2, o);
    REQUIRE(r2);
    CHECK_THAT(r2->length(), WithinAbs(2.0 * units::nm, 0.01));
}

namespace {

// A departure in a constant 30 kt northerly: VA 090 to 4000 ft, VD 090 to
// 15 DME, direct to WPT, from 1000 ft at 220 kt.
const char* kDeparture = R"({
  "schema": "strangetide.scenario/1",
  "name": "heading legs in a crosswind",
  "epoch": "2026-11-28T06:00:00Z",
  "aircraft": "synthetic",
  "qnh": "1013 hPa",
  "weather": {"wind": [{"altitude": "0 ft", "from": "360", "speed": "30 kt"},
                       {"altitude": "40000 ft", "from": "360", "speed": "30 kt"}]},
  "magnetic_variation": "2W",
  "route": {"legs": [
     {"fix": "DEP", "position": "10.0, 106.0", "course": "090T"},
     {"heading": "092", "until": "at or above 4000 ft"},
     {"heading": "092", "dme": "15 NM", "navaid": "DEP"},
     {"fix": "WPT", "position": "10.0, 106.6", "direct": true}
  ]},
  "initial": {"position": "DEP", "altitude": "1000 ft", "speed": "220 kt", "vertical_speed": "+1500 fpm",
              "flap": "0", "zero_fuel_mass": "50000 kg", "fuel": "5000 kg"},
  "profile": {"cruise_altitude": "FL100", "climb_cas": "220 kt"},
  "end": "WPT"
})";

}  // namespace

TEST_CASE("Heading legs drift in a constant crosswind; altitude terminations converge to a fixed point", "[legs][scenario]") {
    Diagnostics d;
    auto sc = parse_scenario_json(kDeparture, ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    const auto& legs = sc->problem.route.plan().legs;
    REQUIRE(legs.size() == 4);
    CHECK(legs[1].type == LegType::VA);
    CHECK(legs[2].type == LegType::VD);
    CHECK(legs[3].type == LegType::DF);
    CHECK_THAT(*legs[1].path.course_deg, WithinAbs(90.0, 1e-9));  // 092 magnetic, 2 deg west variation
    CHECK(d.contains("compile.termination"));
    CHECK_FALSE(d.contains("compile.termination_not_converged"));

    SimSettings s = sc->optimizer.rollout;
    s.record_samples = true;
    s.sample_interval = 1.0;
    const Trajectory t = simulate(sc->problem, sc->baseline, s);
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    CHECK(t.feasible());
    // The VA ends where 4000 ft is reached (within the 0.1 NM tolerance).
    const MarginRecord* term = t.margin("leg.termination." + legs[1].id);
    REQUIRE(term);
    CHECK(std::abs(term->margin) <= 0.1 + 1e-6);
    // Drift on the VD: the wind triangle, asin(30 kt / TAS), to the right.
    const CrossingRecord* vd = nullptr;
    for (const auto& c : t.crossings) {
        if (c.leg_index == 2) vd = &c;
    }
    REQUIRE(vd);
    double drift_sum = 0;
    int n = 0;
    const RouteCrossing* vd_end = sc->problem.route.crossing_for_leg(2);
    const double s0 = sc->problem.route.crossing_for_leg(1)->station;
    for (const auto& smp : t.samples) {
        if (smp.station > s0 + 2.0 * units::nm && smp.station < vd_end->station) {
            drift_sum += std::asin(30.0 * units::kt / smp.tas) / units::deg;
            ++n;
        }
    }
    REQUIRE(n > 10);
    CHECK_THAT(vd->mean_drift_deg, WithinAbs(drift_sum / n, 0.3));
    CHECK(vd->mean_drift_deg > 5.0);
    CHECK_THAT(legs[2].path.drift_deg, WithinAbs(vd->mean_drift_deg, 0.5));
    // So the heading flown is the published one.
    const MarginRecord* hdg = t.margin("leg.heading." + legs[2].id);
    REQUIRE(hdg);
    CHECK(hdg->margin > 5.0 - 0.5);

    // A different profile (accelerating to 250 kt) with a heavier aircraft climbs
    // more slowly: the static termination is passed below 4000 ft, which the
    // termination margin reports as infeasible.
    Problem heavy = sc->problem;
    heavy.initial.zero_fuel_mass += 8000.0;
    ProfileParams fast = sc->baseline;
    fast.climb_cas = 250 * units::kt;
    const Trajectory th = simulate(heavy, fast, sc->optimizer.rollout);
    INFO(to_string(th.status) << " " << th.status_detail);
    const MarginRecord* late = th.margin("leg.termination." + legs[1].id);
    REQUIRE(late);
    CHECK(late->margin < -late->tolerance);
    CHECK_FALSE(late->satisfied());
    CHECK_FALSE(th.feasible());
}

TEST_CASE("Course, heading and variation text forms", "[legs][friendly]") {
    Diagnostics d;
    CHECK(friendly::parse_course("095", d, "t")->magnetic);
    CHECK_FALSE(friendly::parse_course("095T", d, "t")->magnetic);
    CHECK_THAT(friendly::parse_course("R-340", d, "t")->deg, WithinAbs(340.0, 1e-12));
    CHECK_THAT(friendly::parse_course("113 deg M", d, "t")->deg, WithinAbs(113.0, 1e-12));
    CHECK_THAT(*friendly::parse_magnetic_variation("1.5W", d, "t"), WithinAbs(-1.5, 1e-12));
    CHECK_THAT(*friendly::parse_magnetic_variation("E2", d, "t"), WithinAbs(2.0, 1e-12));
    CHECK_THAT(*friendly::parse_magnetic_variation("-0.5", d, "t"), WithinAbs(-0.5, 1e-12));
    CHECK(d.empty());
    CHECK_FALSE(friendly::parse_course("east", d, "t"));
    CHECK(d.contains("friendly.course"));
}

TEST_CASE("AIRAC SIDs: departure end of the runway, courses true from the station declination", "[legs][airac]") {
    Diagnostics d;
    const auto db = airac::Database::load(STRANGETIDE_TEST_DATA_DIR "/airac_mini", d);
    REQUIRE(db);
    airac::RouteRequest req;
    req.departure_airport = "ZZTT";
    req.departure_runway = "09";
    req.sid = "TEST1D";
    auto plan = airac::build_flight_plan(*db, req, d);
    INFO(d.to_string());
    REQUIRE(plan);
    REQUIRE(plan->legs.size() == 3);
    CHECK(plan->legs[0].fix_ident == "DER09");
    CHECK(geo::inverse(plan->legs[0].fix, {10.65, 106.67}).distance < 1.0);  // the opposite threshold
    REQUIRE(plan->legs[0].path.course_deg);
    CHECK_THAT(*plan->legs[0].path.course_deg, WithinAbs(90.0, 0.05));
    CHECK(plan->legs[1].type == LegType::VA);
    // No navaid on the VA: the VOR nearest the airport (MGV, 3 deg W) gives the variation.
    CHECK_THAT(*plan->legs[1].path.course_deg, WithinAbs(87.0, 1e-9));
    CHECK_THAT(plan->legs[1].path.magnetic_variation_deg, WithinAbs(-3.0, 1e-12));
    CHECK(compile_plan(*plan, CompileOptions{}, d));

    // A leg that names a VOR uses its declination (TST: 0); an override wins.
    req.sid = "TEST1E";
    auto p2 = airac::build_flight_plan(*db, req, d);
    REQUIRE(p2);
    CHECK(p2->legs[2].type == LegType::CI);
    CHECK_THAT(*p2->legs[2].path.course_deg, WithinAbs(117.0, 1e-9));
    CHECK_THAT(*p2->legs[3].path.course_deg, WithinAbs(90.0, 1e-9));
    Diagnostics dc;
    const auto r2 = compile_plan(*p2, CompileOptions{}, dc);
    INFO(dc.to_string());
    REQUIRE(r2);
    CHECK(r2->crossing_for_leg(2)->fix_ident == "(INTC)");
    req.magnetic_variation_deg = 2.0;
    auto p3 = airac::build_flight_plan(*db, req, d);
    REQUIRE(p3);
    CHECK_THAT(*p3->legs[2].path.course_deg, WithinAbs(122.0, 1e-9));
}

TEST_CASE("Real AIRAC cycle: VVTS SIDs and approaches with VA, CA, VD, VI, DF, CI, AF and FD legs",
          "[legs][airac][real-data]") {
    if (!std::filesystem::exists(std::string(STRANGETIDE_AIRAC_DIR) + "/Waypoints.txt")) {
        SKIP("AIRAC data not present at " STRANGETIDE_AIRAC_DIR);
    }
    Diagnostics d;
    const auto db = airac::Database::load(STRANGETIDE_AIRAC_DIR, d);
    REQUIRE(db);
    struct Case {
        const char* rwy;
        const char* sid;
        std::vector<LegType> types;
    };
    for (const Case& c : {Case{"07R", "XOBA1P", {LegType::VA, LegType::DF, LegType::VI, LegType::CF}},
                          Case{"25L", "KADU2K", {LegType::CA, LegType::VI, LegType::CF}},
                          Case{"07R", "KADU1P", {LegType::VD, LegType::VI, LegType::CF}}}) {
        airac::RouteRequest req;
        req.departure_airport = "VVTS";
        req.departure_runway = c.rwy;
        req.sid = c.sid;
        Diagnostics dc;
        auto plan = airac::build_flight_plan(*db, req, dc);
        INFO(c.sid << ": " << dc.to_string());
        REQUIRE(plan);
        for (LegType t : c.types) {
            CHECK(std::any_of(plan->legs.begin(), plan->legs.end(), [&](const PlanLeg& l) { return l.type == t; }));
        }
        auto r = compile_plan(*plan, CompileOptions{}, dc);
        REQUIRE(r);
        check_continuity(*r);
    }
    struct App {
        const char* rwy;
        const char* approach;
        const char* transition;
        std::vector<LegType> types;
    };
    for (const App& a : {App{"07L", "D07L", "D129N", {LegType::CI, LegType::AF, LegType::CF}},
                         App{"07L", "D07L", "TSH", {LegType::FD, LegType::CF}},
                         App{"07R", "I07RY", "D295N", {LegType::CI, LegType::AF}}}) {
        airac::RouteRequest req;
        req.route = a.transition;
        req.arrival_airport = "VVTS";
        req.runway = a.rwy;
        req.approach = a.approach;
        req.approach_transition = a.transition;
        Diagnostics dc;
        auto plan = airac::build_flight_plan(*db, req, dc);
        INFO(a.approach << "." << a.transition << ": " << dc.to_string());
        REQUIRE(plan);
        for (LegType t : a.types) {
            CHECK(std::any_of(plan->legs.begin(), plan->legs.end(), [&](const PlanLeg& l) { return l.type == t; }));
        }
        auto r = compile_plan(*plan, CompileOptions{}, dc);
        REQUIRE(r);
        check_continuity(*r);
        CHECK(dc.contains("airac.missed_approach"));  // ends at the MAPt by default
    }
    // Flown: the XOBA1P scenario (VA, DF, TF, VI, CF) converges and stays feasible.
    Diagnostics ds;
    auto sc = load_scenario_file(std::string(STRANGETIDE_SOURCE_DIR) + "/data/scenarios/sid_vvts_xoba1p.json", ds);
    INFO(ds.to_string());
    REQUIRE(sc);
    CHECK(ds.contains("compile.termination"));
    CHECK_FALSE(ds.contains("compile.termination_not_converged"));
    const Trajectory t = simulate(sc->problem, sc->baseline, sc->optimizer.rollout);
    INFO(t.status_detail);
    CHECK(t.reached_gate());
    CHECK(t.feasible());
    REQUIRE(t.margin("leg.termination.SID XOBA1P[07R] #1"));
    CHECK(t.margin("leg.termination.SID XOBA1P[07R] #1")->met());
}
