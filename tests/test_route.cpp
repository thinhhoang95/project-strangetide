// Route compiler: TF geodesics, fly-by and fly-over transitions, RF arcs,
// unsupported legs and discontinuities, dateline crossing, projection.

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

void check_continuity(const CompiledRoute& r) {
    for (std::size_t i = 1; i < r.segments().size(); ++i) {
        const double s = r.segments()[i].s_start;
        const PathPoint a = r.point_at(s - 0.01);
        const PathPoint b = r.point_at(s + 0.01);
        INFO("joint " << i << " (" << r.segments()[i - 1].role << " -> " << r.segments()[i].role << ")");
        CHECK(geo::inverse(a.position, b.position).distance < 0.05);
        CHECK(std::abs(geo::wrap180(a.azimuth_deg - b.azimuth_deg)) < 0.05);
    }
}

}  // namespace

TEST_CASE("TF legs are WGS-84 geodesics", "[route]") {
    FlightPlan plan;
    plan.legs = {fix("A", 10, 100, LegType::IF), fix("B", 20, 110)};
    Diagnostics d;
    const auto r = compile_plan(plan, CompileOptions{}, d);
    REQUIRE(r);
    CHECK_THAT(r->length(), WithinAbs(geo::inverse({10, 100}, {20, 110}).distance, 1e-6));
    CHECK(r->crossings().back().kind == CrossingKind::RouteEnd);
    // Projection: a point 500 m right of the path.
    const PathPoint mid = r->point_at(0.5 * r->length());
    const geo::LatLon right = geo::direct(mid.position, mid.azimuth_deg + 90.0, 500.0).point;
    const PathProjection p = r->project(right, 0);
    CHECK_THAT(p.cross_track, WithinAbs(500.0, 0.05));
    CHECK_THAT(p.station, WithinAbs(0.5 * r->length(), 0.05));
}

TEST_CASE("Fly-by transition geometry and bisector crossing", "[route]") {
    FlightPlan plan;
    plan.legs = {fix("A", 13.4, 109.4, LegType::IF), fix("B", 11.4, 107.4), fix("C", 11.4, 104.6)};
    CompileOptions opt;
    opt.design_ground_speed = 400 * units::kt;
    opt.design_bank = 25 * units::deg;
    Diagnostics d;
    const auto r = compile_plan(plan, opt, d);
    REQUIRE(r);
    const double radius = opt.design_ground_speed * opt.design_ground_speed / (phys::g0 * std::tan(opt.design_bank));
    CHECK_THAT(r->transition_radius(), WithinRel(radius, 1e-12));
    REQUIRE(r->segments().size() == 3);
    const RouteSegment& arc = r->segments()[1];
    CHECK(arc.kind == SegmentKind::Arc);
    CHECK(arc.sweep_deg > 0);  // right turn
    const geo::GeodesicPath in = geo::GeodesicPath::between({13.4, 109.4}, {11.4, 107.4});
    const geo::GeodesicPath out = geo::GeodesicPath::between({11.4, 107.4}, {11.4, 104.6});
    const double turn = geo::wrap180(out.start_azimuth_deg() - in.end_azimuth_deg());
    CHECK_THAT(arc.sweep_deg, WithinAbs(turn, 0.01));
    CHECK_THAT(r->length(), WithinAbs(in.length() + out.length() - 2 * radius * std::tan(0.5 * turn * units::deg) +
                                          radius * turn * units::deg,
                                      0.5));
    // The crossing event is the bisector point, r (sec(turn/2) - 1) from the fix.
    const RouteCrossing* cb = r->crossing_for_leg(1);
    REQUIRE(cb);
    CHECK(cb->kind == CrossingKind::FlyByBisector);
    const double d_fix = geo::inverse(r->point_at(cb->station).position, {11.4, 107.4}).distance;
    CHECK_THAT(d_fix, WithinAbs(radius * (1.0 / std::cos(0.5 * turn * units::deg) - 1.0), 1.0));
    check_continuity(*r);
}

TEST_CASE("Fly-over transition passes the fix and rejoins the course", "[route]") {
    FlightPlan plan;
    PlanLeg b = fix("B", 11.4, 107.4);
    b.fly_over = true;
    plan.legs = {fix("A", 13.4, 109.4, LegType::IF), b, fix("C", 11.4, 104.6)};
    Diagnostics d;
    const auto r = compile_plan(plan, CompileOptions{}, d);
    INFO(d.to_string());
    REQUIRE(r);
    const RouteCrossing* cb = r->crossing_for_leg(1);
    REQUIRE(cb);
    CHECK(cb->kind == CrossingKind::FixPassage);
    CHECK(geo::inverse(r->point_at(cb->station).position, {11.4, 107.4}).distance < 0.5);
    check_continuity(*r);
    // After the second arc the path lies on the outbound geodesic.
    const geo::GeodesicPath out = geo::GeodesicPath::between({11.4, 107.4}, {11.4, 104.6});
    const RouteSegment& last = r->segments().back();
    double along = 0, cross = 0;
    out.project(r->point_at(last.s_start + 100.0).position, along, cross, 0.0);
    CHECK(std::abs(cross) < 0.5);
}

TEST_CASE("RF leg uses its published centre, radius and direction", "[route]") {
    const geo::LatLon c{10.0, 100.0};
    const double r = 5 * units::nm;
    const geo::LatLon p_start = geo::direct(c, 0.0, r).point;  // north of the centre
    const geo::LatLon p_end = geo::direct(c, 90.0, r).point;   // east of the centre
    const geo::LatLon before = geo::direct(p_start, 270.0, 10 * units::nm).point;
    const geo::LatLon after = geo::direct(p_end, 180.0, 10 * units::nm).point;
    FlightPlan plan;
    PlanLeg rf = fix("E", p_end.lat_deg, p_end.lon_deg, LegType::RF);
    rf.arc_center = c;
    rf.turn = TurnDirection::Right;
    plan.legs = {fix("W", before.lat_deg, before.lon_deg, LegType::IF), fix("N", p_start.lat_deg, p_start.lon_deg), rf,
                 fix("S", after.lat_deg, after.lon_deg)};
    Diagnostics d;
    const auto route = compile_plan(plan, CompileOptions{}, d);
    INFO(d.to_string());
    REQUIRE(route);
    const RouteSegment* arc = nullptr;
    for (const auto& s : route->segments()) {
        if (s.role == "rf") arc = &s;
    }
    REQUIRE(arc);
    CHECK_THAT(arc->radius, WithinAbs(r, 1.0));
    CHECK_THAT(arc->sweep_deg, WithinAbs(90.0, 0.05));
    const PathProjection p = route->project(geo::direct(c, 45.0, r).point, 1);
    CHECK_THAT(p.cross_track, WithinAbs(0.0, 0.5));
    check_continuity(*route);

    // A centre inconsistent with the fixes is rejected.
    plan.legs[2].arc_center = geo::direct(c, 0.0, 2000.0).point;
    Diagnostics d2;
    CHECK_FALSE(compile_plan(plan, CompileOptions{}, d2));
    CHECK(d2.contains("plan.rf_radius"));
}

TEST_CASE("Unsupported legs and discontinuities are diagnosed with their source id", "[route]") {
    {
        // Every ARINC 424 path terminator is compiled now (a CF without a course
        // flies fix to fix); a hold leg without a hold specification, or an
        // unknown terminator, is still the first unsupported leg.
        FlightPlan plan;
        plan.legs = {fix("A", 10, 100, LegType::IF), fix("B", 10.5, 100), fix("C", 11, 100, LegType::CF),
                     fix("D", 12, 100, LegType::HM)};
        Diagnostics d;
        CHECK_FALSE(compile_plan(plan, CompileOptions{}, d));
        REQUIRE(d.first_error());
        CHECK(d.first_error()->code == "plan.unsupported_leg");
        CHECK(d.first_error()->source_id == "T D");  // the first unsupported leg
        plan.legs[3].type = LegType::Unknown;
        Diagnostics d2;
        CHECK_FALSE(compile_plan(plan, CompileOptions{}, d2));
        REQUIRE(d2.first_error());
        CHECK(d2.first_error()->source_id == "T D");
    }
    {
        FlightPlan plan;
        plan.legs = {fix("A", 10, 100, LegType::IF), fix("B", 10.5, 100), fix("X", 12, 101, LegType::IF),
                     fix("Y", 12.5, 101)};
        Diagnostics d;
        CHECK_FALSE(compile_plan(plan, CompileOptions{}, d));
        CHECK(d.contains("plan.discontinuity"));
    }
    {
        FlightPlan plan;  // coincident IF joins two procedures without a discontinuity
        plan.legs = {fix("A", 10, 100, LegType::IF), fix("B", 10.5, 100), fix("B", 10.5, 100, LegType::IF),
                     fix("C", 11, 100)};
        Diagnostics d;
        CHECK(compile_plan(plan, CompileOptions{}, d));
    }
    {
        FlightPlan plan;
        plan.legs = {fix("A", 10, 100, LegType::IF), fix("B", 89.5, 100)};
        Diagnostics d;
        CHECK_FALSE(compile_plan(plan, CompileOptions{}, d));
        CHECK(d.contains("plan.polar"));
    }
}

TEST_CASE("Dateline crossing is continuous", "[route]") {
    FlightPlan plan;
    plan.legs = {fix("A", 10, 179.5, LegType::IF), fix("B", 10, -179.5)};
    Diagnostics d;
    const auto r = compile_plan(plan, CompileOptions{}, d);
    REQUIRE(r);
    CHECK_THAT(r->length(), WithinAbs(geo::inverse({10, 179.5}, {10, 180.5}).distance, 1e-6));
    CHECK(r->length() < 120000.0);
    const PathPoint mid = r->point_at(0.5 * r->length());
    CHECK_THAT(std::abs(geo::wrap180(mid.position.lon_deg)), WithinAbs(180.0, 1e-3));
    const PathProjection p = r->project({10.0, -179.9}, 0);
    CHECK(p.station > 0.5 * r->length());
    CHECK(std::abs(p.cross_track) < 1000.0);
}

TEST_CASE("RF published radius must agree with the fixes and centre", "[route]") {
    // Review 1: the source's radius was ignored.
    const geo::LatLon c{10.0, 100.0};
    const double r = 5 * units::nm;
    const geo::LatLon p_start = geo::direct(c, 0.0, r).point;
    const geo::LatLon p_end = geo::direct(c, 90.0, r).point;
    const geo::LatLon before = geo::direct(p_start, 270.0, 10 * units::nm).point;
    FlightPlan plan;
    PlanLeg rf = fix("E", p_end.lat_deg, p_end.lon_deg, LegType::RF);
    rf.arc_center = c;
    rf.turn = TurnDirection::Right;
    rf.arc_radius = r;
    plan.legs = {fix("W", before.lat_deg, before.lon_deg, LegType::IF), fix("N", p_start.lat_deg, p_start.lon_deg), rf};
    Diagnostics d;
    CHECK(compile_plan(plan, CompileOptions{}, d));
    plan.legs[2].arc_radius = 5.5 * units::nm;  // 10 % off
    Diagnostics d2;
    CHECK_FALSE(compile_plan(plan, CompileOptions{}, d2));
    CHECK(d2.contains("plan.rf_radius"));
}

TEST_CASE("Coincident procedure joins keep and intersect both restrictions", "[route][restrictions]") {
    // Review 1: a join dropped the second leg's mandatory restrictions.
    AltitudeWindow a;
    a.datum = AltitudeDatum::PressureAltitude;
    a.lower = 15000 * units::ft;
    a.upper = 19000 * units::ft;
    AltitudeWindow b = a;
    b.lower = 17000 * units::ft;
    b.upper = 23000 * units::ft;
    AltitudeWindow q;  // a different datum stays a separate check
    q.datum = AltitudeDatum::Qnh;
    q.altimeter_setting = 1008 * units::hpa;
    q.lower = 9000 * units::ft;
    SpeedWindow s;
    s.upper = 250 * units::kt;
    s.basis = airdata::SpeedBasis::IAS;

    PlanLeg into = fix("X", 10, 100);
    into.altitude = a;
    PlanLeg from = fix("X", 10, 100, LegType::IF);
    from.altitude = b;
    from.extra_altitudes.push_back(q);
    from.speed = s;
    Diagnostics d;
    REQUIRE(merge_restrictions(into, from, d));
    const auto alts = altitude_windows(into);
    REQUIRE(alts.size() == 2);
    CHECK_THAT(alts[0]->lower / units::ft, WithinAbs(17000, 1e-9));  // intersection
    CHECK_THAT(alts[0]->upper / units::ft, WithinAbs(19000, 1e-9));
    CHECK(alts[1]->datum == AltitudeDatum::Qnh);
    REQUIRE(into.speed);
    CHECK(into.speed->upper == s.upper);

    // Disjoint windows in one datum are a contradiction, not a silent choice.
    PlanLeg bad = fix("X", 10, 100, LegType::IF);
    AltitudeWindow c = a;
    c.lower = 25000 * units::ft;
    c.upper = 27000 * units::ft;
    bad.altitude = c;
    Diagnostics d2;
    CHECK_FALSE(merge_restrictions(into, bad, d2));
    CHECK(d2.contains("plan.contradictory_restrictions"));

    // The compiler merges a coincident IF into the previous leg.
    FlightPlan plan;
    PlanLeg y = fix("Y", 10, 101);
    y.altitude = a;
    PlanLeg y2 = fix("Y", 10, 101, LegType::IF);
    y2.altitude = b;
    plan.legs = {fix("W", 10, 100, LegType::IF), y, y2, fix("Z", 10, 102)};
    Diagnostics d3;
    const auto route = compile_plan(plan, CompileOptions{}, d3);
    INFO(d3.to_string());
    REQUIRE(route);
    const auto merged = altitude_windows(route->plan().legs[1]);
    REQUIRE(!merged.empty());
    CHECK_THAT(merged[0]->lower / units::ft, WithinAbs(17000, 1e-9));
    CHECK_THAT(merged[0]->upper / units::ft, WithinAbs(19000, 1e-9));
}
