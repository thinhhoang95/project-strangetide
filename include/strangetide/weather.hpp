#pragma once

// Weather interface. A sample returns ambient (p, T), the kinematic wind in
// local east/north/up components, and the wind's partial derivatives so the
// dynamics can form the material derivative A_W = dW/dt + (v_g . grad) W.
//
// Gridded forecast decoding (GRIB) is out of scope for the first release; the
// provided models are a horizontally uniform hydrostatic column with a wind
// profile in height, plus an optional analytic linear shear field for tests.

#include <array>
#include <string>
#include <vector>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"

namespace GeographicLib {
class LocalCartesian;
}

namespace strangetide {

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<Vec3, 3>;  // m[i][j] = d w_i / d x_j

struct WeatherSample {
    atmosphere::Ambient ambient;
    double isa_deviation = 0;     // K relative to ISA at the same pressure altitude (diagnostic)
    Vec3 wind{};                  // m/s, east/north/up
    Vec3 dwind_dt{};              // m/s^2, local partial time derivative
    Mat3 dwind_dx{};              // 1/s, gradient w.r.t. local east/north/up metres
    double geoid_undulation = 0;  // N: ellipsoidal minus orthometric height, m
    double h_msl = 0;             // geometric height above MSL, m
};

class WeatherModel {
public:
    virtual ~WeatherModel() = default;
    // t_unix: absolute time (s since 1970-01-01T00:00:00Z); lat/lon in rad; h_ell in m.
    virtual void sample(double t_unix, double lat, double lon, double h_ell, WeatherSample& out) const = 0;
    [[nodiscard]] virtual std::string version() const = 0;
};

// Wind at a height above MSL (linear interpolation between layers, constant
// outside). Wind is given as the vector it blows *toward* in east/north.
struct WindLayer {
    double h_msl = 0;  // m
    double east = 0;   // m/s
    double north = 0;  // m/s
};

// Wind from meteorological direction (degrees the wind blows FROM) and speed.
WindLayer wind_from(double h_msl, double from_deg, double speed);

class ColumnWeather final : public WeatherModel {
public:
    ColumnWeather() = default;
    ColumnWeather(atmosphere::AtmosphereColumn column, std::vector<WindLayer> profile, double geoid_undulation = 0.0);

    // Optional analytic linear field added to the profile:
    // W += gradient * (x - x_ref) + rate * (t - t_ref), with x the local ENU
    // offset (m) from reference_point at zero height.
    void set_linear_field(geo::LatLon reference_point, double t_ref, const Mat3& gradient, const Vec3& rate);
    void set_version(std::string v) { version_ = std::move(v); }

    void sample(double t_unix, double lat, double lon, double h_ell, WeatherSample& out) const override;
    [[nodiscard]] std::string version() const override { return version_; }

    [[nodiscard]] const atmosphere::AtmosphereColumn& column() const { return column_; }
    [[nodiscard]] bool has_linear_field() const { return linear_; }
    [[nodiscard]] const std::vector<WindLayer>& profile() const { return profile_; }
    [[nodiscard]] double geoid_undulation() const { return geoid_; }

private:
    atmosphere::AtmosphereColumn column_{};
    std::vector<WindLayer> profile_;
    double geoid_ = 0;
    bool linear_ = false;
    geo::LatLon ref_{};
    double t_ref_ = 0;
    Mat3 grad_{};
    Vec3 rate_{};
    std::string version_ = "column-weather/1";
    std::shared_ptr<const GeographicLib::LocalCartesian> lc_;
};

}  // namespace strangetide
