#include "strangetide/weather.hpp"

#include <GeographicLib/LocalCartesian.hpp>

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
    lc_ = std::make_shared<const GeographicLib::LocalCartesian>(reference_point.lat_deg, reference_point.lon_deg, 0.0);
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
        // The field is linear in the reference point's local tangent (ENU) frame:
        // W_ref = G x_ref + rate (t - t_ref). M maps local ENU vectors at the
        // aircraft into that frame, so W_local = M^T W_ref, dW/dx_local = M^T G M
        // and dW/dt_local = M^T rate (consistent anywhere, across the dateline too).
        double xr[3] = {0, 0, 0};
        std::vector<double> m(9);
        lc_->Forward(lat / units::deg, lon / units::deg, out.h_msl, xr[0], xr[1], xr[2], m);
        auto M = [&](std::size_t i, std::size_t j) { return m[3 * i + j]; };
        Vec3 w_ref{};
        Mat3 gm{};  // G M
        for (std::size_t i = 0; i < 3; ++i) {
            w_ref[i] = rate_[i] * (t_unix - t_ref_);
            for (std::size_t j = 0; j < 3; ++j) w_ref[i] += grad_[i][j] * xr[j];
            for (std::size_t j = 0; j < 3; ++j) {
                double s = 0;
                for (std::size_t k = 0; k < 3; ++k) s += grad_[i][k] * M(k, j);
                gm[i][j] = s;
            }
        }

        for (std::size_t i = 0; i < 3; ++i) {
            double w = 0, r = 0;
            for (std::size_t k = 0; k < 3; ++k) {
                w += M(k, i) * w_ref[k];
                r += M(k, i) * rate_[k];
            }
            out.wind[i] += w;
            out.dwind_dt[i] += r;
            for (std::size_t j = 0; j < 3; ++j) {
                double s = 0;
                for (std::size_t k = 0; k < 3; ++k) s += M(k, i) * gm[k][j];
                out.dwind_dx[i][j] += s;
            }
        }
    }
}

}  // namespace strangetide
