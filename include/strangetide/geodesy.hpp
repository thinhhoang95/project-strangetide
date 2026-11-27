#pragma once

// WGS-84 geometry. Ellipsoidal geodesics come from GeographicLib (Karney's
// algorithms); GeographicLib types never appear in this header.
//
// Conventions: latitude/longitude in degrees in LatLon (route and I/O types);
// radians in the integrated state. Azimuths are clockwise from true north.
// Longitude is unwrapped internally and wrapped only at I/O (wrap180).

#include <array>
#include <memory>

namespace GeographicLib {
class GeodesicLine;
class LocalCartesian;
}  // namespace GeographicLib

namespace strangetide::geo {

struct LatLon {
    double lat_deg = 0;
    double lon_deg = 0;
};

inline constexpr double kWgs84A = 6378137.0;
inline constexpr double kWgs84F = 1.0 / 298.257223563;
inline constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);

double wrap180(double deg);          // to [-180, 180)
double wrap360(double deg);          // to [0, 360)
double wrap_pi(double rad);          // to [-pi, pi)

double meridian_radius(double lat_rad);  // M
double normal_radius(double lat_rad);    // N (prime vertical)

struct InverseResult {
    double distance;  // m
    double azi1_deg;  // at the first point
    double azi2_deg;  // at the second point (forward direction)
};
InverseResult inverse(LatLon a, LatLon b);

struct DirectResult {
    LatLon point;
    double azi2_deg;  // forward azimuth at the end point
};
DirectResult direct(LatLon a, double azi1_deg, double distance);

// A geodesic between two points, cheap to query at any distance along it.
class GeodesicPath {
public:
    GeodesicPath() = default;
    static GeodesicPath between(LatLon a, LatLon b);

    [[nodiscard]] LatLon start() const { return start_; }
    [[nodiscard]] LatLon end() const { return end_; }
    [[nodiscard]] double length() const { return length_; }
    [[nodiscard]] double start_azimuth_deg() const { return azi_start_; }
    [[nodiscard]] double end_azimuth_deg() const { return azi_end_; }

    // Position and forward azimuth at distance s from start (s may lie outside [0, length]).
    [[nodiscard]] LatLon position(double s, double* azimuth_deg = nullptr) const;

    // Signed along-track distance from start and cross-track distance (+ right of
    // the direction of travel) of point p. Iterates the "intercept" problem.
    // Foot point of p: arc length `along` and signed cross-track `cross`; the path
    // azimuth at the foot point (deg) when requested.
    void project(LatLon p, double& along, double& cross, double along_guess, double* azimuth_deg = nullptr) const;

private:
    LatLon start_{}, end_{};
    double length_ = 0, azi_start_ = 0, azi_end_ = 0;
    std::shared_ptr<const GeographicLib::GeodesicLine> line_;
};

// Local east/north/up tangent plane at an origin (for short-range geometry).
class LocalTangentPlane {
public:
    LocalTangentPlane() = default;
    explicit LocalTangentPlane(LatLon origin);
    [[nodiscard]] std::array<double, 2> forward(LatLon p) const;  // {east, north} m
    [[nodiscard]] LatLon reverse(double east, double north) const;
    [[nodiscard]] LatLon origin() const { return origin_; }

private:
    LatLon origin_{};
    std::shared_ptr<const GeographicLib::LocalCartesian> lc_;
};

}  // namespace strangetide::geo
