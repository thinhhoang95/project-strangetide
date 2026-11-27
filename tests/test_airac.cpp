// AIRAC import: restriction codes, airway expansion, STAR/approach assembly,
// published bases, and the real cycle in airac/airac when it is present.

#include <filesystem>

#include "strangetide/airac.hpp"
#include "strangetide/route.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {
const std::string kMini = std::string(STRANGETIDE_TEST_DATA_DIR) + "/airac_mini";
}

TEST_CASE("Altitude restriction codes keep their published basis", "[airac]") {
    Diagnostics d;
    const double qnh = 1008 * units::hpa;
    const auto one = [&](int code, double a1, double a2) {
        const auto v = airac::altitude_windows_from_code(code, a1, a2, 11000, qnh, d, "x");
        REQUIRE(v.size() == 1);
        return v.front();
    };
    const auto at = one(1, 3000, 0);
    CHECK(at.datum == AltitudeDatum::Qnh);
    CHECK(at.altimeter_setting == qnh);
    CHECK(at.form() == ConstraintForm::At);
    CHECK_THAT(at.lower / units::ft, WithinAbs(3000, 1e-9));
    CHECK_THAT(at.upper / units::ft, WithinAbs(3000, 1e-9));
    CHECK_THAT(at.tolerance / units::ft, WithinAbs(100, 1e-9));
    const auto above = one(2, 4000, 0);
    CHECK(above.has_lower());
    CHECK_FALSE(above.has_upper());
    const auto below = one(3, 9000, 0);
    CHECK(below.has_upper());
    CHECK_FALSE(below.has_lower());
    const auto between = one(4, 19000, 15000);
    CHECK(between.datum == AltitudeDatum::PressureAltitude);  // flight levels above the transition altitude
    CHECK_THAT(between.upper / units::ft, WithinAbs(19000, 1e-9));
    CHECK_THAT(between.lower / units::ft, WithinAbs(15000, 1e-9));
    CHECK(between.published == "between FL150 and FL190");
    CHECK(airac::altitude_windows_from_code(0, 0, 0, 11000, qnh, d, "x").empty());
    CHECK_FALSE(d.has_errors());
}

TEST_CASE("A window straddling the transition altitude keeps one datum per bound", "[airac]") {
    Diagnostics d;
    const double qnh = 995 * units::hpa;
    const auto v = airac::altitude_windows_from_code(4, 15000, 9000, 11000, qnh, d, "x");
    REQUIRE(v.size() == 2);
    // Lower bound: 9000 ft on QNH; upper bound: FL150 on standard pressure.
    CHECK(v[0].datum == AltitudeDatum::Qnh);
    CHECK(v[0].altimeter_setting == qnh);
    CHECK(v[0].has_lower());
    CHECK_FALSE(v[0].has_upper());
    CHECK_THAT(v[0].lower / units::ft, WithinAbs(9000, 1e-9));
    CHECK(v[1].datum == AltitudeDatum::PressureAltitude);
    CHECK(v[1].has_upper());
    CHECK_FALSE(v[1].has_lower());
    CHECK_THAT(v[1].upper / units::ft, WithinAbs(15000, 1e-9));
    // An unknown code is an explicit error, never an unrestricted leg.
    CHECK(airac::altitude_windows_from_code(7, 5000, 0, 11000, qnh, d, "x").empty());
    CHECK(d.contains("airac.altitude_code"));
}

TEST_CASE("Procedure file parsing", "[airac]") {
    const std::string text =
        "A,ZZTT,TEST,10.0,106.0,33,0,0,0,0\n"
        "P,CTR1,10.100000,106.100000,0,0,\n\n"
        "STAR,S1,ALL,5\n"
        "IF,AAA,10.000000,107.000000, ,0.0,0.0,4,19000,15000,1,250,0,0,0, \n"
        "RF,BBB,10.100000,106.200000,2,CTR1,161.7,2.7,2,6000,0,0,0,0,0,0,0.1\n"
        "TF,CCC,10.200000,106.000000,0, ,0.0,0.0,0.0,0.0,3,5000,0,1,210,0,0,1, \n"
        "VA,0,70.0,2,540,0,0,0,0,0,0, \n";
    Diagnostics d;
    const auto ap = airac::parse_procedures("ZZTT", text, d);
    REQUIRE(ap.procedures.size() == 1);
    const auto& legs = ap.procedures[0].legs;
    REQUIRE(legs.size() == 4);
    CHECK(legs[0].type == LegType::IF);
    CHECK(legs[0].altitude_code == 4);
    CHECK(legs[0].altitude1_ft == 19000);
    CHECK(legs[0].altitude2_ft == 15000);
    CHECK(legs[0].speed_code == 1);
    CHECK(legs[0].speed_kt == 250);
    CHECK(legs[1].type == LegType::RF);
    CHECK(legs[1].turn == TurnDirection::Right);
    CHECK(legs[1].navaid == "CTR1");
    CHECK(legs[1].altitude_code == 2);
    CHECK(legs[2].fly_over);
    CHECK(legs[2].speed_kt == 210);
    CHECK(legs[3].type == LegType::VA);
    CHECK_FALSE(legs[3].position);
    CHECK(ap.terminal_points.count("CTR1") == 1);
}

TEST_CASE("Route builder: airways both directions, STAR, approach, gate", "[airac]") {
    Diagnostics d;
    const auto db = airac::Database::load(kMini, d);
    INFO(d.to_string());
    REQUIRE(db);
    CHECK(db->cycle().rfind("9901", 0) == 0);
    CHECK(db->fixes("BRAVO").size() == 2);  // ambiguous ident resolved by the airway

    airac::RouteRequest req;
    req.route = "ALPHA Z1 CHARL";
    req.arrival_airport = "ZZTT";
    req.star = "TEST1A";
    req.runway = "09";
    req.gate_fix = "FOXXX";
    req.qnh = 1008 * units::hpa;
    auto plan = airac::build_flight_plan(*db, req, d);
    INFO(d.to_string());
    REQUIRE(plan);
    std::vector<std::string> idents;
    for (const auto& l : plan->legs) idents.push_back(l.fix_ident);
    CHECK(idents == std::vector<std::string>{"ALPHA", "BRAVO", "CHARL", "DELTA", "ECHOO", "FOXXX"});
    CHECK(plan->legs[1].fix.lat_deg == 10.0);  // the airway's BRAVO, not the one at 45N
    // Restrictions in their published basis.
    REQUIRE(plan->legs[2].altitude);  // merged from the STAR IF at CHARL
    CHECK(plan->legs[2].altitude->datum == AltitudeDatum::PressureAltitude);
    REQUIRE(plan->legs[3].altitude);
    CHECK(plan->legs[3].altitude->published == "between FL150 and FL190");
    REQUIRE(plan->legs[3].speed);
    CHECK(plan->legs[3].speed->basis == airdata::SpeedBasis::IAS);
    REQUIRE(plan->legs[4].altitude);
    CHECK(plan->legs[4].altitude->datum == AltitudeDatum::Qnh);
    CHECK(plan->legs[4].altitude->altimeter_setting == req.qnh);
    CHECK(plan->legs[5].fly_over);
    auto route = compile_plan(*plan, CompileOptions{}, d);
    CHECK(route);

    // Against the direction of a one-record airway: refused unless the caller
    // states the airway is bidirectional.
    airac::RouteRequest rev;
    rev.route = "CHARL Z2 DELTA";
    Diagnostics d_rev;
    CHECK_FALSE(airac::build_flight_plan(*db, rev, d_rev));
    CHECK(d_rev.contains("airac.airway"));
    rev.allow_airway_reversal = true;
    auto p2 = airac::build_flight_plan(*db, rev, d);
    REQUIRE(p2);
    CHECK(p2->legs.back().fix_ident == "DELTA");

    // Continuing into the approach: its CF legs compile, and the FINAL ends at
    // its missed-approach point (fix role 3) unless the missed approach is asked for.
    req.gate_fix.clear();
    req.approach = "V09";
    req.approach_transition = "FOXXX";
    auto p3 = airac::build_flight_plan(*db, req, d);
    REQUIRE(p3);
    CHECK(p3->legs.back().fix_ident == "RW09");
    CHECK(p3->legs.back().type == LegType::CF);
    REQUIRE(p3->legs.back().path.course_deg);
    CHECK_THAT(*p3->legs.back().path.course_deg, WithinAbs(270.0, 1e-9));  // TST declination 0
    Diagnostics d3;
    CHECK(compile_plan(*p3, CompileOptions{}, d3));
    req.missed_approach = true;
    auto p4 = airac::build_flight_plan(*db, req, d);
    REQUIRE(p4);
    CHECK(p4->legs.back().type == LegType::HM);
    Diagnostics d4;  // this synthetic missed approach holds at TST without flying to it
    CHECK_FALSE(compile_plan(*p4, CompileOptions{}, d4));
    REQUIRE(d4.first_error());
    CHECK(d4.first_error()->code == "plan.hold_fix");
    CHECK(d4.first_error()->source_id.find("FINAL V09") != std::string::npos);
    req.missed_approach = false;

    // Errors are explicit.
    airac::RouteRequest bad;
    bad.route = "ALPHA Z1 ECHOO";
    Diagnostics db_err;
    CHECK_FALSE(airac::build_flight_plan(*db, bad, db_err));
    CHECK(db_err.contains("airac.airway"));
}

TEST_CASE("Real AIRAC cycle: N500 into VVTS via BAOM1S", "[airac][real-data]") {
    if (!std::filesystem::exists(std::string(STRANGETIDE_AIRAC_DIR) + "/Waypoints.txt")) {
        SKIP("AIRAC data not present at " STRANGETIDE_AIRAC_DIR);
    }
    Diagnostics d;
    const auto db = airac::Database::load(STRANGETIDE_AIRAC_DIR, d);
    REQUIRE(db);
    CHECK(db->fix_count() > 100000);
    airac::RouteRequest req;
    req.route = "PANDI N500 BAOMY";
    req.arrival_airport = "VVTS";
    req.star = "BAOM1S";
    req.runway = "07L";
    req.gate_fix = "TSH";
    auto plan = airac::build_flight_plan(*db, req, d);
    INFO(d.to_string());
    REQUIRE(plan);
    CHECK(plan->legs.front().fix_ident == "PANDI");
    CHECK(plan->legs.back().fix_ident == "TSH");
    REQUIRE(plan->legs.back().altitude);
    CHECK(plan->legs.back().altitude->published == "at or above 3000 ft");
    auto route = compile_plan(*plan, CompileOptions{}, d);
    INFO(d.to_string());
    REQUIRE(route);
    CHECK_THAT(route->length() / units::nm, WithinAbs(395.0 + 37.0, 10.0));

    // An RNAV approach whose final contains only IF/TF legs compiles end to end.
    req.star.clear();
    req.route = "SAMDU";
    req.approach = "R07L";
    req.approach_transition = "SAMDU";
    req.gate_fix = "TS524";
    auto appr = airac::build_flight_plan(*db, req, d);
    REQUIRE(appr);
    CHECK(compile_plan(*appr, CompileOptions{}, d));
}
