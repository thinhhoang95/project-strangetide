#include "strangetide/weather.hpp"

#include <algorithm>
#include <cmath>

#include "strangetide/units.hpp"

namespace strangetide {

WindLayer wind_from(double h_msl, double from_deg, double speed) {
    // A wind FROM direction d blows toward d + 180.
    const double to = (from_deg + 180.0) * units::deg;
    return {h_msl, speed * std::sin(to), speed * std::cos(to)};
}

ColumnWeather::ColumnWeather(atmosphere::AtmosphereColumn column, std::vector<WindLayer> profile,
                             double geoid_undulation)
    : column_(column), profile_(std::move(profile)), geoid_(geoid_undulation) {
    std::sort(profile_.begin(), profile_.end(), [](const WindLayer& a, const WindLayer& b) { return a.h_msl < b.h_msl; });
}

void ColumnWeather::set_linear_field(geo::LatLon reference_point, double t_ref, const Mat3& gradient,
                                     const Vec3& rate) {
    linear_ = true;
    ref_ = reference_point;
    t_ref_ = t_ref;
    grad_ = gradient;
    rate_ = rate;
}

void ColumnWeather::sample(double t_unix, double lat, double lon, double h_ell, WeatherSample& out) const {
    out.geoid_undulation = geoid_;
    out.h_msl = h_ell - geoid_;
    out.ambient = column_.at_geometric(out.h_msl);
    out.isa_deviation = out.ambient.T - atmosphere::isa_temperature(atmosphere::pressure_altitude(out.ambient.p));

    out.wind = {0, 0, 0};
    out.dwind_dt = {0, 0, 0};
    out.dwind_dx = {};

    // Vertical profile: piecewise linear in geometric height (constant outside).
    if (!profile_.empty()) {
        const double h = out.h_msl;
        if (h <= profile_.front().h_msl || profile_.size() == 1) {
            out.wind[0] = profile_.front().east;
            out.wind[1] = profile_.front().north;
        } else if (h >= profile_.back().h_msl) {
            out.wind[0] = profile_.back().east;
            out.wind[1] = profile_.back().north;
        } else {
            std::size_t i = 0;
            while (h > profile_[i + 1].h_msl) ++i;
            const WindLayer& a = profile_[i];
            const WindLayer& b = profile_[i + 1];
            const double dh = b.h_msl - a.h_msl;
            const double f = (h - a.h_msl) / dh;
            out.wind[0] = a.east + f * (b.east - a.east);
            out.wind[1] = a.north + f * (b.north - a.north);
            out.dwind_dx[0][2] = (b.east - a.east) / dh;
            out.dwind_dx[1][2] = (b.north - a.north) / dh;
        }
    }

    if (linear_) {
        // Local ENU offset from the reference point (small-area approximation,
        // adequate for an analytic test field).
        const double lat0 = ref_.lat_deg * units::deg;
        const double lon0 = ref_.lon_deg * units::deg;
        const double x_e = (lon - lon0) * (geo::normal_radius(lat0)) * std::cos(lat0);
        const double x_n = (lat - lat0) * geo::meridian_radius(lat0);
        const double x_u = out.h_msl;
        const double x[3] = {x_e, x_n, x_u};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                out.wind[static_cast<std::size_t>(i)] += grad_[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] * x[j];
                out.dwind_dx[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] +=
                    grad_[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
            }
            out.wind[static_cast<std::size_t>(i)] += rate_[static_cast<std::size_t>(i)] * (t_unix - t_ref_);
            out.dwind_dt[static_cast<std::size_t>(i)] += rate_[static_cast<std::size_t>(i)];
        }
    }
}

}  // namespace strangetide
