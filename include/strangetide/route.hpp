#pragma once

// Route compiler: turns a typed FlightPlan into an immutable, continuous
// lateral path parameterized by station s (m along the path).
//
// Supported: IF, TF and RF legs; fly-by transitions (tangent arc of a declared
// design radius, crossing event at the bisector); fly-over transitions (overfly
// the fix, turn past the outbound course, intercept geodesic, turn back onto
// the course); holding patterns (HM/HA/HF with a HoldSpec): a minimum-length
// Dubins entry from the arrival direction to the outbound leg - which reproduces
// direct, teardrop- and parallel-like entries - then unrolled racetrack circuits
// with a HoldPassage crossing at every fix passage. Anything else - vectors,
// course/heading legs, unresolved discontinuities - is reported as the first
// unsupported leg with its source id.
//
// Geodesic legs are WGS-84 geodesics; arcs are geodesic circles (constant
// geodesic distance from a centre), matching RF leg definitions.

#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "strangetide/diagnostics.hpp"
#include "strangetide/flight_plan.hpp"
#include "strangetide/geodesy.hpp"

namespace strangetide {

enum class SegmentKind { Geodesic, Arc };

struct RouteSegment {
    SegmentKind kind = SegmentKind::Geodesic;
    double s_start = 0, s_end = 0;  // stations, m
    int leg_index = -1;             // plan leg this segment leads toward
    std::string role;               // "leg", "rf", "fly-by", "fly-over", "intercept"
    double corridor_half_width = 1852.0;
    double speed_limit_ias = kInf;  // m/s: procedure speed limit on this segment (holding speed)
    // Geodesic: [offset0, offset1] along `path`
    geo::GeodesicPath path;
    double offset0 = 0, offset1 = 0;
    // Arc: geodesic circle of `radius` around `center`, starting at azimuth
    // theta0 (from the centre) and sweeping `sweep_deg` (+ clockwise = right turn).
    geo::LatLon center;
    double radius = 0;
    double theta0_deg = 0;
    double sweep_deg = 0;

    [[nodiscard]] double length() const { return s_end - s_start; }
    [[nodiscard]] double curvature() const;  // signed 1/m, + right turn
};

enum class CrossingKind { FixPassage, FlyByBisector, RouteEnd, HoldPassage };

struct RouteCrossing {
    int leg_index = -1;
    std::string fix_ident;
    std::string leg_id;
    double station = 0;
    CrossingKind kind = CrossingKind::FixPassage;
    int hold_lap = 0;   // HoldPassage: circuit number (1-based)
    int hold_laps = 0;  // HoldPassage: circuits compiled for this hold
};

struct PathPoint {
    geo::LatLon position;
    double azimuth_deg = 0;
    double curvature = 0;
};

struct PathProjection {
    int segment = 0;
    double station = 0;
    double cross_track = 0;  // m, + right of the path
    double azimuth = 0;      // path azimuth at the foot point, rad
    double curvature = 0;    // 1/m, + right
};

struct CompileOptions {
    double design_ground_speed = 260 * units::kt;  // sets fly-by / fly-over radii
    double design_bank = 25 * units::deg;
    double flyover_intercept = 45 * units::deg;
    double min_turn_deg = 0.5;        // smaller course changes need no transition arc
    double max_flyby_turn_deg = 120;  // larger turns must be coded fly-over
    double rf_radius_tolerance = 0.002;     // fraction of radius (and >= 20 m): radial mismatch of the two fixes
    double joint_tolerance = 25.0;          // m: largest gap allowed between consecutive generated segments
    double rf_tangent_tolerance_deg = 5.0;  // RF joins must be tangent
};

class CompiledRoute {
public:
    [[nodiscard]] const FlightPlan& plan() const { return plan_; }
    [[nodiscard]] const std::vector<RouteSegment>& segments() const { return segments_; }
    [[nodiscard]] const std::vector<RouteCrossing>& crossings() const { return crossings_; }
    [[nodiscard]] double length() const { return segments_.empty() ? 0.0 : segments_.back().s_end; }
    [[nodiscard]] double transition_radius() const { return radius_; }

    [[nodiscard]] int segment_at(double station) const;
    [[nodiscard]] PathPoint point_at(double station) const;
    // Project a position onto the path, starting the search at segment `hint`.
    // `station_guess` (NaN = none) warm-starts the geodesic foot-point iteration.
    [[nodiscard]] PathProjection project(geo::LatLon p, int hint, double station_guess = kNaN) const;
    // Global nearest point of the whole path (every segment examined): where a
    // free position, such as a mid-route start, lies along the route.
    [[nodiscard]] PathProjection nearest(geo::LatLon p) const;

    // Crossing record for a plan leg's terminating fix (nullptr if none).
    [[nodiscard]] const RouteCrossing* crossing_for_leg(int leg_index) const;

private:
    friend std::optional<CompiledRoute> compile_plan(const FlightPlan&, const CompileOptions&, Diagnostics&);
    FlightPlan plan_;
    std::vector<RouteSegment> segments_;
    std::vector<RouteCrossing> crossings_;
    double radius_ = 0;
};

std::optional<CompiledRoute> compile_plan(const FlightPlan& plan, const CompileOptions& options, Diagnostics& diags);

// The plan ended at a point along the compiled route: the legs up to the one
// containing the point's nearest route position, that leg ending there (a TF or
// RF leg to a new fix `ident`). A point on a transition or holding segment snaps
// to that segment's fix (info diagnostic). `off_track` receives the point's
// distance from the route.
std::optional<FlightPlan> truncate_plan_at(const CompiledRoute& route, geo::LatLon point, const std::string& ident,
                                           Diagnostics& diags, double* off_track = nullptr);
// The plan ended at leg `leg_index` (its fix becomes the route end).
FlightPlan truncate_plan_after(const FlightPlan& plan, int leg_index);

}  // namespace strangetide
