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

// The four FMS / ARINC 424 constraint descriptors, all encoded as one box
// lower <= x <= upper. AT has lower == upper and is met within +/- tolerance.
// For an RTA, AtOrAbove reads AT OR AFTER (not before) and AtOrBelow reads AT
// OR BEFORE (not after).
enum class ConstraintForm { At, AtOrAbove, AtOrBelow, Between };
std::string_view to_string(ConstraintForm form);
template <typename W>
ConstraintForm form_of(const W& w) {
    if (w.has_lower() && w.has_upper()) return w.lower == w.upper ? ConstraintForm::At : ConstraintForm::Between;
    return w.has_lower() ? ConstraintForm::AtOrAbove : ConstraintForm::AtOrBelow;
}

struct AltitudeWindow {
    double lower = -kInf;  // m in `datum`
    double upper = kInf;   // m in `datum`
    AltitudeDatum datum = AltitudeDatum::Qnh;
    double altimeter_setting = 101325.0;  // Pa; meaningful for Qnh
    double tolerance = 0;                 // m: met when within the box +/- tolerance (AT: lower = upper = h*)
    std::string published;                // e.g. "at or above 3000 ft"

    [[nodiscard]] bool has_lower() const { return lower > -1e100; }
    [[nodiscard]] bool has_upper() const { return upper < 1e100; }
    [[nodiscard]] ConstraintForm form() const { return form_of(*this); }
};

// A speed bound in its own basis.
struct SpeedBound {
    double value = 0;  // m/s, or Mach
    airdata::SpeedBasis basis = airdata::SpeedBasis::IAS;
};

// Static pressure (Pa) at which `cas` and `mach` are the same speed: below this
// pressure (above the crossover altitude) a CAS/Mach restriction is a Mach one.
double crossover_pressure(double cas, double mach);

struct SpeedWindow {
    double lower = -kInf;  // m/s, or Mach when basis == Mach
    double upper = kInf;
    airdata::SpeedBasis basis = airdata::SpeedBasis::IAS;
    // Published as a CAS/Mach pair ("280/.76"): each Mach bound applies above
    // its pair's crossover altitude, the CAS/IAS bound below it.
    double mach_lower = -kInf;
    double mach_upper = kInf;
    double tolerance = 0;       // in `basis` units: met within the box +/- tolerance (AT: lower = upper)
    double mach_tolerance = 0;  // for the Mach bounds of a pair
    std::string published;

    [[nodiscard]] bool has_lower() const { return lower > -1e100; }
    [[nodiscard]] bool has_upper() const { return upper < 1e100; }
    [[nodiscard]] bool has_mach_lower() const { return mach_lower > -1e100; }
    [[nodiscard]] bool has_mach_upper() const { return mach_upper < 1e100; }
    [[nodiscard]] ConstraintForm form() const { return form_of(*this); }
    // The bound in force at static pressure p (the crossover rule).
    [[nodiscard]] std::optional<SpeedBound> lower_at(double p) const;
    [[nodiscard]] std::optional<SpeedBound> upper_at(double p) const;
    [[nodiscard]] double tolerance_for(airdata::SpeedBasis b) const {
        return b == airdata::SpeedBasis::Mach && basis != airdata::SpeedBasis::Mach ? mach_tolerance : tolerance;
    }
};

struct TimeWindow {
    double earliest = -kInf;  // s elapsed from the plan epoch
    double latest = kInf;
    double tolerance = 0;     // s: AT (earliest == latest == t*) is met within +/- tolerance
    std::string published;
    [[nodiscard]] bool has_earliest() const { return earliest > -1e100; }
    [[nodiscard]] bool has_latest() const { return latest < 1e100; }
    [[nodiscard]] ConstraintForm form() const {
        if (has_earliest() && has_latest()) return earliest == latest ? ConstraintForm::At : ConstraintForm::Between;
        return has_earliest() ? ConstraintForm::AtOrAbove : ConstraintForm::AtOrBelow;
    }
    // The window as met, tolerance included.
    [[nodiscard]] double earliest_met() const { return earliest - tolerance; }
    [[nodiscard]] double latest_met() const { return latest + tolerance; }
    // Aim point: the AT time, a window's centre, or the open bound.
    [[nodiscard]] double target() const {
        if (has_earliest() && has_latest()) return 0.5 * (earliest + latest);
        return has_earliest() ? earliest : latest;
    }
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

// Course, heading, DME, radial, arc and procedure-turn data of the path
// terminators that are not fix to fix (ARINC 424 CF, DF, FA, FC, FD, FM, CA,
// CD, CI, CR, VA, VD, VI, VM, VR, AF, PI). Angles are TRUE degrees: the AIRAC
// builder and the scenario loader convert published magnetic values with
// `magnetic_variation_deg` and keep the published value for reports.
//
// Fix semantics by type (PlanLeg::fix): CF/DF/TF/AF end at the fix; FA, FC, FD
// and FM start at it (the course origin) and end at their termination; CA, CD,
// CI, CR, VA, VD, VI, VM and VR have no fix. The compiled route records where
// every leg actually ends (RouteCrossing::position).
struct LegPathSpec {
    std::optional<double> course_deg;            // true course; V* legs: true heading; PI: outbound course; IF: initial course
    std::optional<double> published_course_deg;  // as published (magnetic for procedures)
    double magnetic_variation_deg = 0;           // east positive: true = magnetic + variation
    std::string navaid_ident;                    // recommended navaid: DME, radial or arc station
    std::optional<geo::LatLon> navaid;
    std::optional<double> dme_distance;          // m: FD/CD/VD termination; AF arc radius
    std::optional<double> radial_deg;            // true: CR/VR termination radial; AF boundary (start) radial
    std::optional<double> leg_distance;          // m: FC distance along the course; PI outbound distance before the turn
    std::optional<double> pt_course_deg;         // PI: true course of the 45-degree leg
    std::optional<double> pt_limit;              // m: PI "remain within" distance from the fix
    // Performance-dependent terminations. CA/FA/VA end where the leg's altitude
    // window is reached and FM/VM at a manual termination; the compiled route
    // places them at a predicted distance along the leg's straight part, which
    // the scenario loader refines with prediction rollouts (fixed point). The
    // compiler writes the length it used back into its copy of the plan.
    std::optional<double> resolved_length;       // m: predicted distance to the altitude (CA/FA/VA)
    std::optional<double> manual_length;         // m: FM/VM distance flown before joining the next leg
    std::optional<double> manual_time;           // s: FM/VM time on the vector (at the design ground speed)
    // Heading legs (VA/VD/VI/VM/VR) are flown as the ground track heading +
    // drift (exact in a constant wind); the drift is predicted, then refined.
    double drift_deg = 0;
    double termination_tolerance = 0.1 * units::nm;  // m: an altitude termination may be met this much late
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
    LegPathSpec path;                       // course/heading/DME/radial/arc/procedure-turn legs
    double corridor_half_width = 1852.0;  // m (RNP 1 default)
    std::optional<double> design_ground_speed;  // m/s: sizes the transition at this leg's fix (default: compile option)
    bool clears_speed_limits = false;  // persisting speed limits end at this fix ("until cleared")
    bool speed_persists = false;       // this leg's maximum speed persists even outside a procedure
    std::string source;                   // "airway W1", "STAR BAOM1S", "user", ...
    // Published vertical path angle (rad, positive = descending, e.g. 3 deg) of a
    // final-approach leg: the VNAV path descends at this angle along the leg down
    // to its fix (ARINC 424 VPA, or the runway glidepath).
    std::optional<double> vertical_angle;
};

struct FlightPlan {
    std::string id;
    std::vector<PlanLeg> legs;  // legs[0] is the initial fix (IF)
};

// Path-terminator classes.
bool is_heading_leg(LegType type);             // VA, VD, VI, VM, VR
bool has_altitude_termination(LegType type);   // CA, FA, VA: end where the altitude window is reached
bool has_manual_termination(LegType type);     // FM, VM
bool starts_at_fix(LegType type);              // FA, FC, FD, FM: the fix is the course origin
bool ends_at_fix(LegType type);                // IF, TF, RF, CF, DF, AF (and holds at their fix)
// The altitude that ends a CA/FA/VA leg: the lower bound of its primary window
// (the AT value for an AT window); nullptr when the leg has no lower bound.
const AltitudeWindow* termination_window(const PlanLeg& leg);

// Every altitude / speed window that applies at the leg's crossing (primary first).
std::vector<const AltitudeWindow*> altitude_windows(const PlanLeg& leg);
std::vector<const SpeedWindow*> speed_windows(const PlanLeg& leg);

// Add a restriction to a leg: intersected with an existing window of the same
// datum (and setting) or basis, otherwise kept as a separate check. An empty
// intersection is a contradiction: returns false and reports it.
bool add_altitude_window(PlanLeg& leg, const AltitudeWindow& w, Diagnostics& diags);
bool add_speed_window(PlanLeg& leg, const SpeedWindow& w, Diagnostics& diags);
// Add an RTA: intersected with an existing one on their effective intervals
// (tolerances included); an empty intersection is a contradiction.
bool add_time_window(PlanLeg& leg, const TimeWindow& w, Diagnostics& diags);
// Merge every restriction of `from` (the same fix) into `into`.
bool merge_restrictions(PlanLeg& into, const PlanLeg& from, Diagnostics& diags);

}  // namespace strangetide
