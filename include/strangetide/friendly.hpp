#pragma once

// Human-friendly text forms for scenario input, converted to SI with their
// basis kept explicit:
//   altitude        "FL350", "5000 ft", "5000ft QNH", "1500 m MSL", "3000 ft AMSL"
//   speed           "250 kt" (IAS), "250 KCAS", "450 KTAS", "M0.78", ".78", "130 m/s TAS"
//   vertical speed  "+2000 fpm", "-1500 ft/min", "-8 m/s"
//   position        "10.8183,106.6506", "10.8183N 106.6506E", "N10 49.10 E106 39.03",
//                   "N1049.1 E10639.0", "104906N1063902E" (ICAO), or "-33.9,151.2"
//   duration        "90 s", "1.5 min", "1:30" (m:ss), "1 min"
//   time            "06:30:00Z" (on the epoch's date) or "2026-11-28T06:30:00Z"
//   angle/course    "266", "266 deg", "266T"
// A failed parse returns nullopt and adds a "friendly.*" diagnostic.

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "strangetide/airdata.hpp"
#include "strangetide/diagnostics.hpp"
#include "strangetide/flight_plan.hpp"
#include "strangetide/geodesy.hpp"
#include "strangetide/units.hpp"

namespace strangetide::friendly {

struct Altitude {
    double value = 0;  // m in `datum`
    AltitudeDatum datum = AltitudeDatum::Qnh;
    bool datum_explicit = false;  // false: caller may infer FL vs QNH from the transition altitude
};

struct Speed {
    double value = 0;  // m/s, or Mach number when basis == Mach
    airdata::SpeedBasis basis = airdata::SpeedBasis::IAS;
};

std::optional<Altitude> parse_altitude(std::string_view text, Diagnostics& diags, std::string_view where);
std::optional<Speed> parse_speed(std::string_view text, Diagnostics& diags, std::string_view where);
std::optional<double> parse_vertical_speed(std::string_view text, Diagnostics& diags, std::string_view where);
std::optional<geo::LatLon> parse_position(std::string_view text, Diagnostics& diags, std::string_view where);
std::optional<double> parse_duration(std::string_view text, Diagnostics& diags, std::string_view where);
std::optional<double> parse_angle_deg(std::string_view text, Diagnostics& diags, std::string_view where);
// Absolute time (s since 1970) from "HH:MM[:SS]Z" on the epoch's UTC date, or a full ISO 8601 stamp.
std::optional<double> parse_time(std::string_view text, double epoch_unix, Diagnostics& diags, std::string_view where);

// Distance: "20 NM", "5 km", "1500 m", "3000 ft".
std::optional<double> parse_distance(std::string_view text, Diagnostics& diags, std::string_view where);
// Turn direction: "L", "LEFT", "R", "RIGHT".
std::optional<TurnDirection> parse_turn(std::string_view text, Diagnostics& diags, std::string_view where);

// A course, heading or radial as published: magnetic unless marked true.
// "095", "095M", "095 MAG", "095 deg M" (magnetic); "095T", "095 TRUE" (true);
// radials may be written "R095" or "R-095".
struct Course {
    double deg = 0;
    bool magnetic = true;
};
std::optional<Course> parse_course(std::string_view text, Diagnostics& diags, std::string_view where);
// Magnetic variation (declination), east positive: "1.5W", "W1.5", "-1.5", "2E", "2 deg E".
std::optional<double> parse_magnetic_variation(std::string_view text, Diagnostics& diags, std::string_view where);

// How an altitude without an explicit datum is read: a flight level at or above
// the transition altitude, a QNH altitude (with `qnh`) below it.
struct DatumContext {
    double transition_altitude = 11000 * units::ft;
    double qnh = 101325.0;
    double at_tolerance = 100 * units::ft;  // an AT altitude is met within +/- this
};
// Fill in the datum of an altitude whose datum was not written; returns the
// altimeter setting that goes with the datum.
double resolve_datum(Altitude& altitude, const DatumContext& context);

// Altitude restriction, one window per datum (a "between" can straddle the
// transition altitude):
//   "FL100", "at 5000 ft" (+/-100 ft), "at or above 5000 ft", "above 5000", "5000A",
//   "at or below FL100", "below FL100", "FL100B", "between FL150 and FL190", "FL150-FL190"
std::optional<std::vector<AltitudeWindow>> parse_altitude_window(std::string_view text, const DatumContext& context,
                                                                 Diagnostics& diags, std::string_view where);
// Speed restriction in its published basis:
//   "250 kt" or "at or below 250 kt" (the FMS default), "below 250 kt", "max 250 kt",
//   "at or above 200 kt", "above 200 kt", "min 200 kt", "at 250 kt" (+/-5 kt, +/-0.01 Mach),
//   "between 200 and 250 kt", "200-250 kt", "at or below M0.78"
std::optional<SpeedWindow> parse_speed_window(std::string_view text, Diagnostics& diags, std::string_view where);
// Required time of arrival in the four FMS forms (elapsed seconds from the epoch):
//   "at 06:30Z" (+/- at_tolerance), "at 06:30:00Z +/- 15 s", "at or after 06:28Z" /
//   "not before", "at or before 06:32Z" / "not after", "between 06:28Z and 06:32Z";
//   times of day, ISO 8601 stamps, or elapsed durations ("1380 s").
std::optional<TimeWindow> parse_time_window(std::string_view text, double epoch_unix, double at_tolerance,
                                            Diagnostics& diags, std::string_view where);

}  // namespace strangetide::friendly
