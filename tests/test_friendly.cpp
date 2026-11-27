// Friendly input forms: altitudes, speeds, vertical speeds, positions,
// durations, times, distances, turns, and altitude / speed restrictions, plus
// compact "<number> <unit>" quantities in JSON.

#include <nlohmann/json.hpp>

#include "strangetide/friendly.hpp"
#include "strangetide/quantity.hpp"
#include "test_helpers.hpp"

using namespace strangetide;
namespace fr = strangetide::friendly;

TEST_CASE("Friendly altitudes keep or infer their datum", "[friendly]") {
    Diagnostics d;
    const auto fl = fr::parse_altitude("FL350", d, "x");
    REQUIRE(fl);
    CHECK(fl->datum == AltitudeDatum::PressureAltitude);
    CHECK(fl->datum_explicit);
    CHECK_THAT(fl->value / units::ft, WithinAbs(35000, 1e-9));
    const auto qnh = fr::parse_altitude("5000 ft QNH", d, "x");
    REQUIRE(qnh);
    CHECK(qnh->datum == AltitudeDatum::Qnh);
    const auto msl = fr::parse_altitude("1500 m MSL", d, "x");
    REQUIRE(msl);
    CHECK(msl->datum == AltitudeDatum::Msl);
    CHECK_THAT(msl->value, WithinAbs(1500.0, 1e-9));
    // No datum written: the transition altitude decides.
    fr::DatumContext c;
    c.transition_altitude = 11000 * units::ft;
    c.qnh = 1005 * units::hpa;
    auto low = fr::parse_altitude("9000 ft", d, "x");
    auto high = fr::parse_altitude("12000", d, "x");
    REQUIRE(low);
    REQUIRE(high);
    CHECK_FALSE(low->datum_explicit);
    CHECK(fr::resolve_datum(*low, c) == c.qnh);
    CHECK(low->datum == AltitudeDatum::Qnh);
    CHECK(fr::resolve_datum(*high, c) == phys::p0);
    CHECK(high->datum == AltitudeDatum::PressureAltitude);
    CHECK_FALSE(d.has_errors());
    CHECK_FALSE(fr::parse_altitude("FL3x0", d, "x"));
    CHECK_FALSE(fr::parse_altitude("5000 ft AGL", d, "x"));
    CHECK(d.contains("friendly.altitude"));
}

TEST_CASE("Friendly speeds carry their basis", "[friendly]") {
    Diagnostics d;
    auto check = [&](const char* text, double value, airdata::SpeedBasis basis) {
        const auto s = fr::parse_speed(text, d, "x");
        INFO(text);
        REQUIRE(s);
        CHECK(s->basis == basis);
        CHECK_THAT(s->value, WithinAbs(value, 1e-9));
    };
    check("250 kt", 250 * units::kt, airdata::SpeedBasis::IAS);
    check("250 KCAS", 250 * units::kt, airdata::SpeedBasis::CAS);
    check("450 KTAS", 450 * units::kt, airdata::SpeedBasis::TAS);
    check("M0.78", 0.78, airdata::SpeedBasis::Mach);
    check(".78", 0.78, airdata::SpeedBasis::Mach);
    check("Mach 0.8", 0.8, airdata::SpeedBasis::Mach);
    check("130 m/s TAS", 130.0, airdata::SpeedBasis::TAS);
    check("480 kt GS", 480 * units::kt, airdata::SpeedBasis::GroundSpeed);
    CHECK_FALSE(d.has_errors());
    CHECK_FALSE(fr::parse_speed("fast", d, "x"));
    CHECK(d.contains("friendly.speed"));
}

TEST_CASE("Friendly vertical speeds, durations, times, distances and turns", "[friendly]") {
    Diagnostics d;
    CHECK_THAT(*fr::parse_vertical_speed("+2000 fpm", d, "x"), WithinAbs(2000 * units::fpm, 1e-12));
    CHECK_THAT(*fr::parse_vertical_speed("-1500 ft/min", d, "x"), WithinAbs(-1500 * units::fpm, 1e-12));
    CHECK_THAT(*fr::parse_vertical_speed("-8 m/s", d, "x"), WithinAbs(-8.0, 1e-12));
    CHECK_THAT(*fr::parse_duration("90 s", d, "x"), WithinAbs(90.0, 1e-12));
    CHECK_THAT(*fr::parse_duration("1.5 min", d, "x"), WithinAbs(90.0, 1e-12));
    CHECK_THAT(*fr::parse_duration("1:30", d, "x"), WithinAbs(90.0, 1e-12));
    const double epoch = parse_utc("2026-11-28T01:00:00Z");
    CHECK_THAT(*fr::parse_time("06:30Z", epoch, d, "x") - epoch, WithinAbs(5.5 * 3600.0, 1e-6));
    CHECK_THAT(*fr::parse_time("2026-11-28T01:20:00Z", epoch, d, "x") - epoch, WithinAbs(1200.0, 1e-6));
    CHECK_THAT(*fr::parse_distance("20 NM", d, "x"), WithinAbs(20 * units::nm, 1e-9));
    CHECK_THAT(*fr::parse_distance("5 km", d, "x"), WithinAbs(5000.0, 1e-9));
    CHECK(*fr::parse_turn("L", d, "x") == TurnDirection::Left);
    CHECK(*fr::parse_turn("right", d, "x") == TurnDirection::Right);
    CHECK_FALSE(d.has_errors());
    CHECK_FALSE(fr::parse_turn("up", d, "x"));
}

TEST_CASE("Friendly positions in decimal, degree-minute and ICAO forms", "[friendly]") {
    Diagnostics d;
    auto check = [&](const char* text, double lat, double lon) {
        const auto p = fr::parse_position(text, d, "x");
        INFO(text);
        REQUIRE(p);
        CHECK_THAT(p->lat_deg, WithinAbs(lat, 1e-6));
        CHECK_THAT(p->lon_deg, WithinAbs(lon, 1e-6));
    };
    check("10.8183,106.6506", 10.8183, 106.6506);
    check("10.8183N 106.6506E", 10.8183, 106.6506);
    check("N10 49.10 E106 39.03", 10 + 49.10 / 60, 106 + 39.03 / 60);
    check("N1049.1 E10639.0", 10 + 49.1 / 60, 106 + 39.0 / 60);
    check("104906N1063902E", 10 + 49 / 60.0 + 6 / 3600.0, 106 + 39 / 60.0 + 2 / 3600.0);
    check("-33.9, 151.2", -33.9, 151.2);
    check("S33 54.0 W070 30.0", -(33 + 54.0 / 60), -(70 + 30.0 / 60));
    CHECK_FALSE(d.has_errors());
    CHECK_FALSE(fr::parse_position("95.0, 10.0", d, "x"));
    CHECK_FALSE(fr::parse_position("somewhere", d, "x"));
}

TEST_CASE("Friendly altitude restrictions, one window per datum", "[friendly][restrictions]") {
    Diagnostics d;
    fr::DatumContext c;
    c.transition_altitude = 11000 * units::ft;
    c.qnh = 1008 * units::hpa;
    auto one = [&](const char* text) {
        const auto v = fr::parse_altitude_window(text, c, d, "x");
        INFO(text);
        REQUIRE(v);
        REQUIRE(v->size() == 1);
        return v->front();
    };
    const AltitudeWindow at = one("FL100");  // below the TA but written as a flight level
    CHECK(at.datum == AltitudeDatum::PressureAltitude);
    CHECK(at.form() == ConstraintForm::At);  // the box collapses to h*, met within +/- 100 ft
    CHECK_THAT(at.lower / units::ft, WithinAbs(10000, 1e-9));
    CHECK_THAT(at.upper / units::ft, WithinAbs(10000, 1e-9));
    CHECK_THAT(at.tolerance / units::ft, WithinAbs(100, 1e-9));
    const AltitudeWindow above = one("at or above 5000 ft");
    CHECK(above.datum == AltitudeDatum::Qnh);
    CHECK(above.altimeter_setting == c.qnh);
    CHECK_THAT(above.lower / units::ft, WithinAbs(5000, 1e-9));
    CHECK_FALSE(above.has_upper());
    CHECK(one("5000A").has_lower());
    CHECK(one("FL150B").has_upper());
    CHECK_FALSE(one("FL150B").has_lower());
    const AltitudeWindow below = one("below FL150");
    CHECK_THAT(below.upper / units::ft, WithinAbs(15000, 1e-9));
    const AltitudeWindow box = one("between FL150 and FL190");
    CHECK_THAT(box.lower / units::ft, WithinAbs(15000, 1e-9));
    CHECK_THAT(box.upper / units::ft, WithinAbs(19000, 1e-9));
    const AltitudeWindow ft_range = one("2700-3300 ft");
    CHECK(ft_range.datum == AltitudeDatum::Qnh);
    CHECK_THAT(ft_range.lower / units::ft, WithinAbs(2700, 1e-9));
    // Straddling the transition altitude: a QNH floor and a flight-level ceiling.
    const auto mixed = fr::parse_altitude_window("between 9000 ft and FL150", c, d, "x");
    REQUIRE(mixed);
    REQUIRE(mixed->size() == 2);
    CHECK((*mixed)[0].datum == AltitudeDatum::Qnh);
    CHECK((*mixed)[0].has_lower());
    CHECK((*mixed)[1].datum == AltitudeDatum::PressureAltitude);
    CHECK((*mixed)[1].has_upper());
    CHECK_FALSE(d.has_errors());
    CHECK_FALSE(fr::parse_altitude_window("between FL150", c, d, "x"));
}

TEST_CASE("Friendly speed restrictions", "[friendly][restrictions]") {
    Diagnostics d;
    auto w = [&](const char* text) {
        const auto v = fr::parse_speed_window(text, d, "x");
        INFO(text);
        REQUIRE(v);
        return *v;
    };
    const SpeedWindow bare = w("250 kt");  // the FMS default: at or below
    CHECK(bare.basis == airdata::SpeedBasis::IAS);
    CHECK_THAT(bare.upper / units::kt, WithinAbs(250, 1e-9));
    CHECK_FALSE(bare.has_lower());
    CHECK(w("at or above 200 kt").has_lower());
    CHECK_FALSE(w("min 200 kt").has_upper());
    const SpeedWindow at = w("at 250 kt");
    CHECK(at.form() == ConstraintForm::At);
    CHECK_THAT(at.lower / units::kt, WithinAbs(250, 1e-9));
    CHECK_THAT(at.upper / units::kt, WithinAbs(250, 1e-9));
    CHECK_THAT(at.tolerance / units::kt, WithinAbs(5, 1e-9));
    const SpeedWindow range = w("130-155 kt");
    CHECK_THAT(range.lower / units::kt, WithinAbs(130, 1e-9));
    CHECK_THAT(range.upper / units::kt, WithinAbs(155, 1e-9));
    const SpeedWindow mach = w("at or below M0.78");
    CHECK(mach.basis == airdata::SpeedBasis::Mach);
    CHECK_THAT(mach.upper, WithinAbs(0.78, 1e-12));
    const SpeedWindow between = w("between 200 and 250 KCAS");
    CHECK(between.basis == airdata::SpeedBasis::CAS);
    CHECK_THAT(between.lower / units::kt, WithinAbs(200, 1e-9));
    CHECK_FALSE(d.has_errors());
    CHECK_FALSE(fr::parse_speed_window("between 250 kt and M0.78", d, "x"));
}

TEST_CASE("JSON quantities accept a compact '<number> <unit>' string", "[friendly][units]") {
    Diagnostics d;
    const nlohmann::json j = {{"a", "20 NM"}, {"b", "1015 hPa"}, {"c", {{"value", 3}, {"unit", "min"}}}, {"e", "12"}};
    CHECK_THAT(*read_quantity(j, "a", Dimension::Length, d, "x"), WithinAbs(20 * units::nm, 1e-9));
    CHECK_THAT(*read_quantity(j, "b", Dimension::Pressure, d, "x"), WithinAbs(101500.0, 1e-9));
    CHECK_THAT(*read_quantity(j, "c", Dimension::Time, d, "x"), WithinAbs(180.0, 1e-12));
    CHECK_FALSE(d.has_errors());
    CHECK_FALSE(read_quantity(j, "e", Dimension::Length, d, "x"));  // a unit is still required
    CHECK(d.contains("units.malformed"));
    CHECK_FALSE(read_quantity(j, "a", Dimension::Mass, d, "x"));
    CHECK(d.contains("units.wrong_dimension"));
}
