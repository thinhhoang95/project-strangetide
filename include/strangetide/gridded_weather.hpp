#pragma once

// Forecast weather on a regular lat/lon grid of isobaric levels, at one or
// more valid times (e.g. GFS or ECMWF GRIB2 files, see grib2.hpp).
//
// Each grid column is a profile of isobaric levels with geopotential height
// Z_k (gpm), temperature, u/v wind and optionally vertical velocity. A sample
// at (t, lat, lon, h_ell):
//  * converts h_ell to geopotential altitude above MSL (geoid undulation, then
//    H = r0 z / (r0 + z));
//  * evaluates the four surrounding columns at H: within a layer ln p, T and
//    the winds are linear in Z (log-pressure interpolation); below the lowest
//    level the temperature follows the standard lapse rate and p the matching
//    hydrostatic law, above the top level the layer is isothermal; winds are
//    held constant outside the levels;
//  * combines the columns bilinearly in (lon, lat) and linearly in time;
//  * returns the derivatives of that same interpolant: the wind gradient in
//    local east/north/up metres and the local time derivative, so the
//    dynamics' material derivative is consistent with the sampled wind.
// Vertical velocity: omega (Pa/s) becomes w = -omega / (rho g) at each level
// when `vertical_wind` is on; a geometric vertical velocity ("wz", m/s) is
// used as is (per time and level, wz first). It is used only when every level
// at every time carries one; else it is zero everywhere (warning). Off (the
// default) samples zero vertical wind.
// Edges: outside the grid or the forecast times a sample is clamped to the
// nearest edge (zero derivative across it) and counted (`clamped_samples`); a
// single valid time is a steady field and never clamps in time. The scenario
// loader checks the route's and the predicted flight's coverage up front. A
// periodic grid wraps across the antimeridian and the 0/360 seam.

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "strangetide/diagnostics.hpp"
#include "strangetide/grib2.hpp"
#include "strangetide/weather.hpp"

namespace strangetide {

struct GriddedWeatherOptions {
    bool vertical_wind = false;
    double geoid_undulation = 0.0;    // m, N = h_ell - h_msl (constant)
    std::optional<grib2::Box> region;  // crop while reading (deg); empty = whole grid
};

class GriddedWeather final : public WeatherModel {
public:
    // From decoded fields: isobaric (level type 100) "gh" (or "z"), "t", "u",
    // "v", optionally "w"/"wz", on one grid, at one or more valid times. Levels
    // present for every variable and time are used (others are reported);
    // layers (a second fixed surface) and missing levels are ignored (warning).
    static std::shared_ptr<GriddedWeather> build(const std::vector<grib2::Field>& fields,
                                                 const GriddedWeatherOptions& options, Diagnostics& diags);
    // Read and build from GRIB2 files (fields may be spread over files).
    static std::shared_ptr<GriddedWeather> load(const std::vector<std::string>& files,
                                                const GriddedWeatherOptions& options, Diagnostics& diags);

    void sample(double t_unix, double lat, double lon, double h_ell, WeatherSample& out) const override;
    [[nodiscard]] std::string version() const override { return version_; }

    struct Coverage {
        double t_first = 0, t_last = 0;  // unix s
        grib2::LatLonGrid grid;
        double p_bottom = 0, p_top = 0;  // Pa, the extreme levels
        int levels = 0, times = 0;
        bool vertical_wind = false;
    };
    [[nodiscard]] const Coverage& coverage() const { return coverage_; }
    // The point lies inside the grid (no clamping); longitude wraps.
    [[nodiscard]] bool covers(double lat_deg, double lon_deg) const;
    [[nodiscard]] bool covers_time(double t_unix) const {
        return t_unix >= coverage_.t_first - 1e-6 && t_unix <= coverage_.t_last + 1e-6;
    }
    // Bounds over every node (certified: interpolation is a convex combination).
    [[nodiscard]] double max_wind_speed() const { return max_wind_; }       // horizontal, m/s
    [[nodiscard]] double max_temperature() const { return max_temperature_; }  // K, at the levels
    // Largest temperature (K) a sample at or above h_msl_min (m) can return: the
    // node temperatures and the standard-lapse warming below each column's
    // lowest level (certified the same way).
    [[nodiscard]] double max_temperature_above(double h_msl_min) const;
    [[nodiscard]] long long clamped_samples() const { return clamped_.load(std::memory_order_relaxed); }

    GriddedWeather(const GriddedWeather&) = delete;
    GriddedWeather& operator=(const GriddedWeather&) = delete;
    GriddedWeather() = default;

private:
    // Stored per node and level: geopotential height (gpm), T, u, v, w.
    static constexpr int kStored = 5;
    // Interpolated quantities: ln p, T, u, v, w.
    static constexpr int kOut = 5;
    struct ColumnValue {
        double v[kOut];   // value at H
        double dH[kOut];  // derivative with respect to H
    };
    // `layer`: the layer found by a previous column at the same H (a hint; -1 =
    // none), updated to this column's.
    void column(std::size_t t, int i, int j, double H, int& layer, ColumnValue& out) const;
    [[nodiscard]] const float* node(std::size_t t, int i, int j) const;

    Coverage coverage_;
    std::vector<double> times_;     // valid times, unix s, ascending
    std::vector<double> ln_p_;      // ln(Pa) per level, descending (rising Z)
    std::vector<float> data_;       // [time][j][i][level][stored]
    int levels_ = 0;
    double geoid_ = 0;
    double max_wind_ = 0, max_temperature_ = 0;
    double max_bottom_ = 0;         // K: max over columns of T(0) + lapse * Z(0)
    std::string version_ = "gridded-weather/1";
    mutable std::atomic<long long> clamped_{0};
};

}  // namespace strangetide
