#pragma once

// Typed flight-plan contract. Every leg keeps its original source id, its
// termination type and crossing semantics, and its restrictions in their
// *published* basis (altitude datum, speed basis). Nothing is converted to a
// common basis here; constraint checks convert the aircraft state into each
// restriction's own basis at the crossing event.

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "strangetide/airdata.hpp"
#include "strangetide/diagnostics.hpp"
#include "strangetide/geodesy.hpp"
#include "strangetide/units.hpp"

namespace strangetide {

// ARINC 424 path terminators.
enum class LegType { IF, TF, RF, CF, DF, FA, FC, FD, FM, CA, CD, CI, CR, VA, VD, VI, VM, VR, AF, HA, HF, HM, PI, Unknown };
std::string_view to_string(LegType type);
LegType parse_leg_type(std::string_view text);

enum class AltitudeDatum {
    PressureAltitude,  // flight level: standard altimeter setting
    Qnh,               // barometric altitude with a stated altimeter setting
    Msl,               // orthometric height
    Ellipsoidal,       // WGS-84 ellipsoidal height
};
std::string_view to_string(AltitudeDatum datum);

enum class TurnDirection { None, Left, Right };

struct AltitudeWindow {
    double lower = -kInf;  // m in `datum`
    double upper = kInf;   // m in `datum`
    AltitudeDatum datum = AltitudeDatum::Qnh;
    double altimeter_setting = 101325.0;  // Pa; meaningful for Qnh
    std::string published;                // e.g. "at or above 3000 ft"

    [[nodiscard]] bool has_lower() const { return lower > -1e100; }
    [[nodiscard]] bool has_upper() const { return upper < 1e100; }
};

struct SpeedWindow {
    double lower = -kInf;  // m/s, or Mach when basis == Mach
    double upper = kInf;
    airdata::SpeedBasis basis = airdata::SpeedBasis::IAS;
    std::string published;

    [[nodiscard]] bool has_lower() const { return lower > -1e100; }
    [[nodiscard]] bool has_upper() const { return upper < 1e100; }
};

struct TimeWindow {
    double earliest = -kInf;  // s elapsed from the plan epoch
    double latest = kInf;
    [[nodiscard]] bool has_earliest() const { return earliest > -1e100; }
    [[nodiscard]] bool has_latest() const { return latest < 1e100; }
};

// A holding pattern at the leg's fix (path terminators HM, HA, HF), flown like an
// FMS hold: entry from the arrival direction, racetrack of `turn` circuits with
// 180-degree turns, inbound course to the fix, exit at a fix passage.
struct HoldSpec {
    enum class Exit {
        Laps,      // manual termination after `laps` circuits (HM); HF is one circuit
        Time,      // leave at the first fix passage at or after `exit_time` (expected further clearance)
        Altitude,  // HA: leave at the first fix passage with the leg's altitude restriction met
    };
    double inbound_course_deg = 0;       // true course to the fix
    TurnDirection turn = TurnDirection::Right;
    std::optional<double> leg_distance;  // m (RNAV holds)
    std::optional<double> leg_time;      // s, outbound leg time (default 60 s <= 14,000 ft, 90 s above)
    Exit exit = Exit::Laps;
    int laps = 1;
    double exit_time = 0;                // s elapsed from the epoch (Exit::Time)
    int max_laps = 8;                    // circuits compiled for open-ended exits
    std::optional<double> speed_limit;   // IAS m/s; default: ICAO maximum holding speed at the hold altitude
};

struct PlanLeg {
    std::string id;  // stable source id carried into every result
    LegType type = LegType::TF;
    std::string fix_ident;
    geo::LatLon fix;
    bool fly_over = false;
    TurnDirection turn = TurnDirection::None;
    std::string arc_center_ident;           // RF
    std::optional<geo::LatLon> arc_center;  // RF
    std::optional<AltitudeWindow> altitude;
    std::optional<SpeedWindow> speed;
    std::optional<TimeWindow> rta;
    // Further restrictions at the same crossing that could not be intersected with
    // the primary one (different datum/basis), e.g. from a procedure join.
    std::vector<AltitudeWindow> extra_altitudes;
    std::vector<SpeedWindow> extra_speeds;
    std::optional<double> arc_radius;       // RF: published radius (m), when the source gives one
    std::optional<HoldSpec> hold;           // HM/HA/HF: holding at this leg's fix (= the previous fix)
    double corridor_half_width = 1852.0;  // m (RNP 1 default)
    std::optional<double> design_ground_speed;  // m/s: sizes the transition at this leg's fix (default: compile option)
    std::string source;                   // "airway W1", "STAR BAOM1S", "user", ...
};

struct FlightPlan {
    std::string id;
    std::vector<PlanLeg> legs;  // legs[0] is the initial fix (IF)
};

// Every altitude / speed window that applies at the leg's crossing (primary first).
std::vector<const AltitudeWindow*> altitude_windows(const PlanLeg& leg);
std::vector<const SpeedWindow*> speed_windows(const PlanLeg& leg);

// Add a restriction to a leg: intersected with an existing window of the same
// datum (and setting) or basis, otherwise kept as a separate check. An empty
// intersection is a contradiction: returns false and reports it.
bool add_altitude_window(PlanLeg& leg, const AltitudeWindow& w, Diagnostics& diags);
bool add_speed_window(PlanLeg& leg, const SpeedWindow& w, Diagnostics& diags);
// Merge every restriction of `from` (the same fix) into `into`.
bool merge_restrictions(PlanLeg& into, const PlanLeg& from, Diagnostics& diags);

}  // namespace strangetide
