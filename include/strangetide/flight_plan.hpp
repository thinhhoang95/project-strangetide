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
    double corridor_half_width = 1852.0;  // m (RNP 1 default)
    std::optional<double> design_ground_speed;  // m/s: sizes the transition at this leg's fix (default: compile option)
    std::string source;                   // "airway W1", "STAR BAOM1S", "user", ...
};

struct FlightPlan {
    std::string id;
    std::vector<PlanLeg> legs;  // legs[0] is the initial fix (IF)
};

}  // namespace strangetide
