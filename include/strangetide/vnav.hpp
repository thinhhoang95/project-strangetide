#pragma once

// VNAV PATH: the FMS vertical path of a descent (Boeing VNAV PATH, Airbus
// managed DES), built backward from the end condition as an FMS builds it.
//
// Vertical reference. The path is a piecewise-linear function of the route
// station in pressure altitude H(s). Each restriction keeps its own datum and is
// converted into that coordinate at its fix: a flight level directly, a QNH
// altitude through its own altimeter setting (both are functions of static
// pressure only, so the conversion is exact and independent of temperature), an
// MSL or ellipsoidal height through the predicted weather at the fix. A segment
// that spans the transition altitude is therefore one straight line in pressure
// altitude; its slope in QNH altitude differs only by the ratio of standard
// temperatures at the two readings (well below 1 %), and both ends meet their
// restrictions exactly in their own datums. A segment's path angle is the
// barometric one (what an FMS displays and a baro-VNAV approach flies); the
// geometric angle differs by T / T_ISA, and the guidance flies the geometric
// vertical speed dz/dt = (dH/ds) ds/dt / (dH/dz).
//
// Construction, backward from the end (energy-exact, with predicted wind,
// temperature, mass and idle thrust from the aircraft model):
//   - the end: the end window's centre (one-sided: 50 ft inside its bound);
//   - approach deceleration (when the end needs a configuration): a short level
//     stretch at the approach speed, then the deceleration from the descent
//     schedule speed at the planned rate in the configuration each speed has;
//     where it starts is the deceleration point (DECEL);
//   - idle segments at the descent speed schedule (CAS/Mach, the 250 kt limit
//     below 10,000 ft, restrictions and persisting caps: the guidance's own
//     speed target evaluated along the path);
//   - deceleration segments where the schedule drops (10,000 ft limit,
//     restrictions): idle at the planned rate, shallower, level when needed;
//   - published final-approach angles (PlanLeg::vertical_angle) on their legs;
//   - holds are level;
//   - wherever the idle path would violate a restriction, the restriction is
//     pinned (50 ft inside a one-sided bound, the value of an AT, the centre of
//     a narrow window) and the stretch to the previous pin becomes a geometric
//     segment (constant angle; level holds and final-approach angles kept);
//   - the top of descent is where the path reaches the cruise level;
//   - an "at or below" window below the cruise level upstream of that TOD (but
//     after the top of climb) is a descent constraint too: the path never climbs,
//     so it is level at the pinned value from that fix until the descent below,
//     and the TOD moves before the fix. Before the top of climb such windows are
//     climb constraints, as in speed mode;
//   - a cruise speed above the path's speed at the TOD is decelerated on the
//     path: a second pass plans that deceleration from the first TOD.

#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "strangetide/aircraft.hpp"
#include "strangetide/dynamics.hpp"
#include "strangetide/flight_plan.hpp"
#include "strangetide/route.hpp"
#include "strangetide/weather.hpp"

namespace strangetide {

struct ProfileParams;
struct ConfigStep;

// Reference band of the informational margin vnav.path_deviation: the margin is
// this band less |deviation| while the path is tracked (Path mode), so the largest
// tracking deviation is kPathDeviationReference - margin.
inline constexpr double kPathDeviationReference = 200 * units::ft;

// Air-relative flight-path angle (rad) that flies a ground-referenced path angle
// `path_angle` (rad, negative descending) at TAS `tas` with along-track wind
// `wind_along` and vertical wind `wind_up`: solves
//   h_dot = V_g,along tan(path_angle),  V_g,along = V cos(gamma) + wind_along,
//   sin(gamma) = (h_dot - wind_up) / V
// for gamma (the plan's section 5 fixture).
double required_air_gamma(double path_angle, double tas, double wind_along, double wind_up = 0.0);

struct VerticalPath {
    enum class Kind { Cruise, Idle, Geometric, Deceleration, Level, Final };
    struct Point {
        double station = 0;      // m along the route
        double altitude = 0;     // pressure altitude, m
        double cas = 0;          // planned CAS, m/s
        Kind kind = Kind::Idle;  // of the interval ending at this point (points[0]: the first interval's)
        // Autothrust at idle on that interval: idle and deceleration segments, and
        // geometric ones steeper than the idle path (drag required); otherwise the
        // autothrust holds the speed.
        bool idle = false;
    };
    // Consecutive intervals of one kind.
    struct Segment {
        Kind kind = Kind::Idle;
        double s_start = 0, s_end = 0;
        double h_start = 0, h_end = 0;  // pressure altitude, m
        double cas_start = 0, cas_end = 0;
        double angle = 0;            // rad, mean barometric path angle (positive = descending)
        double geometric_angle = 0;  // rad, at the segment's middle (temperature corrected)
    };
    struct Constraint {
        int leg_index = -1;
        std::string fix;
        double station = 0;
        double lower = -kInf, upper = kInf;  // pressure altitude, m (all windows at the fix)
        double path_altitude = 0;            // where the path crosses the fix
        bool pinned = false;                 // the path was laid through this restriction
        std::string published;
    };
    struct Marker {
        std::string kind;  // "T/D", "DECEL", "SPD", "E/D"
        double station = 0;
        double altitude = 0;
        double cas = 0;
        std::string detail;
    };

    std::vector<Point> points;  // increasing station, from the TOD (or the build station) to the end
    std::vector<Segment> segments;
    std::vector<Constraint> constraints;
    std::vector<Marker> markers;
    double cruise_altitude = 0;   // pressure altitude, m
    double tod_station = kInf;    // top of descent; <= built_station: descend now; kInf: no descent
    double decel_station = kInf;  // approach deceleration point (kInf: no configuration needed)
    double end_station = 0, end_altitude = 0;
    double built_t = 0, built_station = 0, built_mass = 0;
    std::string reason;              // "start", "update before T/D", "hold exit"
    std::vector<std::string> notes;  // restrictions the path cannot meet, contradictions

    [[nodiscard]] bool valid() const { return points.size() >= 2; }
    [[nodiscard]] bool descends() const { return valid() && tod_station < 1e100; }
    // Pressure altitude of the path at station s (the cruise level before the TOD).
    [[nodiscard]] double altitude_at(double s) const;
    // dH/ds of the interval containing s (pressure altitude per metre, negative descending).
    [[nodiscard]] double gradient_at(double s) const;
    // Planned CAS (m/s) at station s.
    [[nodiscard]] double cas_at(double s) const;
    [[nodiscard]] Kind kind_at(double s) const;
    [[nodiscard]] bool idle_at(double s) const;
    // Next pinned restriction or the end, after station s.
    [[nodiscard]] double next_pin_after(double s) const;
};
std::string_view to_string(VerticalPath::Kind kind);

// What the builder needs: the aircraft and route, weather and frame options,
// the end, the profile and configuration sequence, the state at build time and
// the guidance's own (clean) descent speed target along the route.
struct PathBuildContext {
    const AircraftModel* aircraft = nullptr;
    const CompiledRoute* route = nullptr;
    const WeatherModel* weather = nullptr;
    ModelOptions model;
    double epoch_unix = 0;
    const ProfileParams* profile = nullptr;
    const std::vector<ConfigStep>* sequence = nullptr;  // null: none
    double cruise_altitude = 0;  // pressure altitude the path starts from (the cruise level; once
                                 // descending, at most the present altitude)
    double end_station = 0;
    int end_leg = -1;
    std::vector<AltitudeWindow> end_windows;  // the gate window and the end leg's own windows
    std::vector<SpeedWindow> end_speeds;      // the gate speed window
    bool configure = false;                   // the end needs a flap detent or the gear
    double decel_rate = 0.2;                  // m/s^2 (TAS), planned deceleration
    // State at build time.
    double t = 0;             // s from the epoch
    double station = 0;       // m
    double mass = 0;          // kg
    double ground_speed = 0;  // m/s (for the predicted time along the path)
    // Estimated top of climb (the build station when not climbing): "at or below"
    // windows before it are climb constraints; after it, one below the cruise level
    // is a descent constraint even upstream of the idle TOD (the path never climbs).
    double top_of_climb = 0;
    // Pressure altitude at build time (NaN: unknown). Below the cruise level, an
    // "at or below" window at or above it is a climb constraint the climb levels
    // under, never a reason by itself to plan a descent.
    double present_altitude = kNaN;
    // Clean descent speed target (CAS) at a predicted state: the guidance's own
    // speed_target_cas with the restrictions ahead of `station` and the speed
    // limits persisting there; `schedule_cas` > 0 replaces the descent CAS/Mach
    // schedule term (the caps still apply).
    std::function<double(const StageContext&, double station, double schedule_cas)> speed_schedule;
    // Cruise speed target (CAS) at a predicted state before the TOD (empty: not
    // planned). When faster than the descent speed at the TOD, the builder plans
    // the deceleration into the top of the descent.
    std::function<double(const StageContext&, double station)> cruise_speed;
};

VerticalPath build_vertical_path(const PathBuildContext& context, const std::string& reason);

}  // namespace strangetide
