#include "strangetide/geodesy.hpp"

#include <GeographicLib/Geodesic.hpp>
#include <GeographicLib/GeodesicLine.hpp>
#include <GeographicLib/LocalCartesian.hpp>

#include <cmath>

#include "strangetide/units.hpp"

namespace strangetide::geo {

namespace {
const GeographicLib::Geodesic& wgs84() { return GeographicLib::Geodesic::WGS84(); }
}  // namespace

double wrap180(double deg) {
    double r = std::fmod(deg + 180.0, 360.0);
    if (r < 0) r += 360.0;
    return r - 180.0;
}

double wrap360(double deg) {
    double r = std::fmod(deg, 360.0);
    if (r < 0) r += 360.0;
    return r;
}

double wrap_pi(double rad) {
    double r = std::fmod(rad + units::pi, 2.0 * units::pi);
    if (r < 0) r += 2.0 * units::pi;
    return r - units::pi;
}

double meridian_radius(double lat_rad) {
    const double s = std::sin(lat_rad);
    const double w2 = 1.0 - kWgs84E2 * s * s;
    return kWgs84A * (1.0 - kWgs84E2) / (w2 * std::sqrt(w2));
}

double normal_radius(double lat_rad) {
    const double s = std::sin(lat_rad);
    return kWgs84A / std::sqrt(1.0 - kWgs84E2 * s * s);
}

InverseResult inverse(LatLon a, LatLon b) {
    InverseResult r{};
    wgs84().Inverse(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg, r.distance, r.azi1_deg, r.azi2_deg);
    return r;
}

DirectResult direct(LatLon a, double azi1_deg, double distance) {
    DirectResult r{};
    wgs84().Direct(a.lat_deg, a.lon_deg, azi1_deg, distance, r.point.lat_deg, r.point.lon_deg, r.azi2_deg);
    return r;
}

GeodesicPath GeodesicPath::between(LatLon a, LatLon b) {
    GeodesicPath g;
    const InverseResult inv = inverse(a, b);
    g.start_ = a;
    g.end_ = b;
    g.length_ = inv.distance;
    g.azi_start_ = inv.azi1_deg;
    g.azi_end_ = inv.azi2_deg;
    g.line_ = std::make_shared<const GeographicLib::GeodesicLine>(
        wgs84().Line(a.lat_deg, a.lon_deg, inv.azi1_deg,
                     GeographicLib::Geodesic::LATITUDE | GeographicLib::Geodesic::LONGITUDE |
                         GeographicLib::Geodesic::AZIMUTH | GeographicLib::Geodesic::DISTANCE_IN |
                         GeographicLib::Geodesic::LONG_UNROLL));
    return g;
}

LatLon GeodesicPath::position(double s, double* azimuth_deg) const {
    LatLon p{};
    double azi = 0;
    line_->Position(s, p.lat_deg, p.lon_deg, azi);
    if (azimuth_deg) *azimuth_deg = azi;
    return p;
}

void GeodesicPath::project(LatLon p, double& along, double& cross, double along_guess, double* azimuth_deg) const {
    // Iterate: from the foot point P(s), the inverse to p gives distance d and
    // azimuth b; the along-track error is d cos(b - a(s)). Converges in a few
    // steps for points within a few hundred km of the geodesic.
    double s = along_guess;
    double d = 0, rel = 0, azi = 0;
    for (int i = 0; i < 8; ++i) {
        const LatLon foot = position(s, &azi);
        const InverseResult inv = inverse(foot, p);
        d = inv.distance;
        rel = (inv.azi1_deg - azi) * units::deg;
        const double ds = d * std::cos(rel);
        s += ds;
        if (std::abs(ds) < 1e-4) break;
    }
    along = s;
    cross = d * std::sin(rel);
    // The azimuth of the last foot point (within the 0.1 mm convergence step).
    if (azimuth_deg) *azimuth_deg = azi;
}

LocalTangentPlane::LocalTangentPlane(LatLon origin)
    : origin_(origin),
      lc_(std::make_shared<const GeographicLib::LocalCartesian>(origin.lat_deg, origin.lon_deg, 0.0)) {}

std::array<double, 2> LocalTangentPlane::forward(LatLon p) const {
    double x = 0, y = 0, z = 0;
    lc_->Forward(p.lat_deg, p.lon_deg, 0.0, x, y, z);
    return {x, y};
}

LatLon LocalTangentPlane::reverse(double east, double north) const {
    // Find the surface point whose tangent-plane projection is (east, north):
    // reverse at z = 0 gives a point slightly below the surface; iterate on the
    // ellipsoid height so the result lies on the ellipsoid.
    double lat = 0, lon = 0, h = 0;
    double z = 0;
    for (int i = 0; i < 4; ++i) {
        lc_->Reverse(east, north, z, lat, lon, h);
        z -= h;
    }
    lc_->Reverse(east, north, z, lat, lon, h);
    return {lat, lon};
}

}  // namespace strangetide::geo
