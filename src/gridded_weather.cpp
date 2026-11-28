#include "strangetide/gridded_weather.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <set>
#include <sstream>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"
#include "strangetide/units.hpp"

namespace strangetide {

namespace {

constexpr double kG0 = 9.80665;          // m/s^2, standard gravity (gpm definition)
constexpr double kRd = 287.05287;        // J/(kg K), as in the atmosphere module
constexpr double kR0 = 6356766.0;        // m, the geopotential-altitude radius
constexpr double kLapse = 0.0065;        // K/m, standard lapse below the lowest level

double wrap360d(double x) {
    double r = std::fmod(x, 360.0);
    if (r < 0) r += 360.0;
    if (r >= 360.0) r -= 360.0;
    return r;
}

std::string utc(double t_unix) {
    const auto t = static_cast<long long>(std::floor(t_unix));
    long long days = t / 86400;
    long long sec = t % 86400;
    if (sec < 0) {
        sec += 86400;
        --days;
    }
    // civil_from_days (H. Hinnant)
    days += 719468;
    const long long era = (days >= 0 ? days : days - 146096) / 146097;
    const long long doe = days - era * 146097;
    const long long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    long long y = yoe + era * 400;
    const long long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const long long mp = (5 * doy + 2) / 153;
    const long long d = doy - (153 * mp + 2) / 5 + 1;
    const long long m = mp < 10 ? mp + 3 : mp - 9;
    if (m <= 2) ++y;
    char buf[32];
    std::snprintf(buf, sizeof buf, "%04lld-%02lld-%02lldT%02lld:%02lldZ", y, m, d, sec / 3600, (sec / 60) % 60);
    return buf;
}

std::string centre_name(int c) {
    switch (c) {
        case 7: return "NCEP";
        case 98: return "ECMWF";
        default: return "centre " + std::to_string(c);
    }
}

}  // namespace

std::shared_ptr<GriddedWeather> GriddedWeather::build(const std::vector<grib2::Field>& fields,
                                                      const GriddedWeatherOptions& options, Diagnostics& diags) {
    const std::string where = "weather.grib";
    // (valid time) -> (name) -> (level Pa) -> field
    std::map<std::int64_t, std::map<std::string, std::map<double, const grib2::Field*>>> by_time;
    const grib2::LatLonGrid* grid = nullptr;
    std::set<std::int64_t> references;
    int centre = -1;
    bool duplicate_reported = false, layer_reported = false, level_reported = false;
    for (const grib2::Field& f : fields) {
        if (f.level_type != 100) continue;
        static const std::set<std::string> wanted{"gh", "z", "t", "u", "v", "w", "wz"};
        if (!wanted.count(f.name)) continue;
        if (f.level_type2 != 255) {  // a layer (e.g. 1000-500 hPa), not an isobaric level
            if (!layer_reported) {
                diags.warning("weather.layer", "field " + f.name + " is a layer between two fixed surfaces (types 100 and " +
                                                   std::to_string(f.level_type2) + "), not an isobaric level: ignored",
                              f.source);
                layer_reported = true;
            }
            continue;
        }
        if (!(std::isfinite(f.level) && f.level > 0.0)) {
            if (!level_reported) {
                diags.warning("weather.level", "field " + f.name + " has a missing or non-positive isobaric level: ignored",
                              f.source);
                level_reported = true;
            }
            continue;
        }
        if (!grid) {
            grid = &f.grid;
        } else if (!f.grid.same_as(*grid)) {
            diags.error("weather.grid_mismatch",
                        "field " + f.name + " at " + std::to_string(f.level / 100.0) + " hPa is on a different grid (" +
                            std::to_string(f.grid.ni) + "x" + std::to_string(f.grid.nj) + ") from the first field (" +
                            std::to_string(grid->ni) + "x" + std::to_string(grid->nj) + ")",
                        f.source);
            return nullptr;
        }
        auto& slot = by_time[f.valid_time()][f.name][f.level];
        if (slot) {
            if (!duplicate_reported) {
                diags.warning("weather.duplicate", "several fields for " + f.name + " at " +
                                                       std::to_string(f.level / 100.0) +
                                                       " hPa and one valid time (ensemble members or repeated files): the first is used",
                              f.source);
                duplicate_reported = true;
            }
            continue;
        }
        slot = &f;
        references.insert(f.reference_time);
        centre = f.centre;
    }
    if (!grid || by_time.empty()) {
        diags.error("weather.no_fields", "no isobaric gh/z, t, u, v fields on a regular lat/lon grid", where);
        return nullptr;
    }
    if (references.size() > 1) {
        diags.warning("weather.mixed_runs", "fields come from " + std::to_string(references.size()) +
                                                " different forecast runs (reference times)",
                      where);
    }

    // Levels present for every required variable at every time.
    const std::vector<std::string> base{"t", "u", "v"};
    std::set<double> levels;
    bool first = true;
    for (auto& [t, vars] : by_time) {
        const std::string hname = vars.count("gh") ? "gh" : (vars.count("z") ? "z" : "");
        if (hname.empty()) {
            diags.error("weather.missing_variable", "no geopotential height (gh or z) at " + utc(static_cast<double>(t)),
                        where);
            return nullptr;
        }
        std::set<double> here;
        for (const auto& [lev, f] : vars[hname]) here.insert(lev);
        for (const std::string& n : base) {
            std::set<double> have;
            if (vars.count(n)) {
                for (const auto& [lev, f] : vars[n]) have.insert(lev);
            }
            std::set<double> keep;
            std::set_intersection(here.begin(), here.end(), have.begin(), have.end(), std::inserter(keep, keep.end()));
            here = keep;
        }
        if (first) {
            levels = here;
            first = false;
        } else {
            std::set<double> keep;
            std::set_intersection(levels.begin(), levels.end(), here.begin(), here.end(),
                                  std::inserter(keep, keep.end()));
            levels = keep;
        }
    }
    if (levels.size() < 2) {
        diags.error("weather.levels", "fewer than two isobaric levels carry gh/z, t, u and v at every time", where);
        return nullptr;
    }
    // Vertical velocity per time and level: wz (m/s) where present, else omega.
    // It must cover every level used at every time, else it is left out
    // entirely (a level without it would make a spurious shear).
    auto vertical_field = [](const auto& vars, double p) -> std::pair<const grib2::Field*, bool> {
        for (const bool geometric : {true, false}) {  // .second: geometric (wz), else omega (w)
            const auto it = vars.find(geometric ? "wz" : "w");
            if (it == vars.end()) continue;
            const auto at = it->second.find(p);
            if (at != it->second.end()) return {at->second, geometric};
        }
        return {nullptr, false};
    };
    bool use_vertical = options.vertical_wind;
    if (use_vertical) {
        int missing = 0;
        std::string first_missing;
        for (const auto& [t, vars] : by_time) {
            for (double p : levels) {
                if (vertical_field(vars, p).first) continue;
                if (missing++ == 0) first_missing = std::to_string(p / 100.0) + " hPa at " + utc(static_cast<double>(t));
            }
        }
        if (missing > 0) {
            use_vertical = false;
            diags.warning("weather.no_vertical_velocity",
                          "vertical wind requested but vertical velocity (w or wz) is missing at " +
                              std::to_string(missing) + " of " + std::to_string(levels.size() * by_time.size()) +
                              " levels and times (first " + first_missing + "); it is zero everywhere",
                          where);
        }
    }

    auto w = std::make_shared<GriddedWeather>();
    w->geoid_ = options.geoid_undulation;
    w->levels_ = static_cast<int>(levels.size());
    w->coverage_.grid = *grid;  // node() indexes with it, from the checks below on
    std::vector<double> pressures(levels.rbegin(), levels.rend());  // descending pressure
    for (double p : pressures) w->ln_p_.push_back(std::log(p));
    const int ni = grid->ni, nj = grid->nj;
    const std::size_t per_node = static_cast<std::size_t>(w->levels_) * kStored;
    w->data_.assign(by_time.size() * static_cast<std::size_t>(ni) * static_cast<std::size_t>(nj) * per_node, 0.0f);

    std::size_t ti = 0;
    for (auto& [t, vars] : by_time) {
        w->times_.push_back(static_cast<double>(t));
        const bool geopotential = !vars.count("gh");
        const auto& hz = vars[geopotential ? "z" : "gh"];
        for (int k = 0; k < w->levels_; ++k) {
            const double p = pressures[static_cast<std::size_t>(k)];
            const grib2::Field* fz = hz.at(p);
            const grib2::Field* ft = vars["t"].at(p);
            const grib2::Field* fu = vars["u"].at(p);
            const grib2::Field* fv = vars["v"].at(p);
            const auto [fw, geometric_w] = use_vertical ? vertical_field(vars, p) : std::pair<const grib2::Field*, bool>{};
            for (int j = 0; j < nj; ++j) {
                for (int i = 0; i < ni; ++i) {
                    float* c = w->data_.data() + ((ti * static_cast<std::size_t>(nj) + static_cast<std::size_t>(j)) *
                                                      static_cast<std::size_t>(ni) +
                                                  static_cast<std::size_t>(i)) *
                                                     per_node +
                               static_cast<std::size_t>(k) * kStored;
                    const double z = fz->at(i, j) / (geopotential ? kG0 : 1.0);
                    const double T = ft->at(i, j);
                    const double u = fu->at(i, j);
                    const double v = fv->at(i, j);
                    double wz = 0.0;
                    if (fw) {
                        const double raw = fw->at(i, j);
                        wz = geometric_w ? raw : -raw * kRd * T / (p * kG0);  // omega -> w
                    }
                    if (!std::isfinite(z) || !std::isfinite(T) || !std::isfinite(u) || !std::isfinite(v) ||
                        !std::isfinite(wz)) {
                        diags.error("weather.missing_data",
                                    "missing values at " + std::to_string(p / 100.0) + " hPa, " + utc(static_cast<double>(t)) +
                                        " (grid point " + std::to_string(i) + "," + std::to_string(j) +
                                        "): masked data is not supported",
                                    where);
                        return nullptr;
                    }
                    if (!(T > 0.0)) {
                        diags.error("weather.bad_data", "temperature " + std::to_string(T) + " K at " +
                                                            std::to_string(p / 100.0) + " hPa, " +
                                                            utc(static_cast<double>(t)) + " (grid point " +
                                                            std::to_string(i) + "," + std::to_string(j) +
                                                            ") is not positive",
                                    where);
                        return nullptr;
                    }
                    c[0] = static_cast<float>(z);
                    c[1] = static_cast<float>(T);
                    c[2] = static_cast<float>(u);
                    c[3] = static_cast<float>(v);
                    c[4] = static_cast<float>(wz);
                    w->max_wind_ = std::max(w->max_wind_, std::hypot(u, v));
                    w->max_temperature_ = std::max(w->max_temperature_, T);
                }
            }
        }
        ++ti;
    }

    // Every column must rise with falling pressure. Per column, the warmest
    // standard-lapse extrapolation below the lowest level: T(0) + lapse Z(0) -
    // lapse H.
    w->max_bottom_ = -std::numeric_limits<double>::infinity();
    for (std::size_t t = 0; t < w->times_.size(); ++t) {
        for (int j = 0; j < nj; ++j) {
            for (int i = 0; i < ni; ++i) {
                const float* c = w->node(t, i, j);
                for (int k = 1; k < w->levels_; ++k) {
                    if (!(c[k * kStored] > c[(k - 1) * kStored])) {
                        diags.error("weather.column", "geopotential height does not increase with height at grid point " +
                                                          std::to_string(i) + "," + std::to_string(j) + ", " +
                                                          utc(w->times_[t]),
                                    where);
                        return nullptr;
                    }
                }
                w->max_bottom_ = std::max(w->max_bottom_, static_cast<double>(c[1]) + kLapse * static_cast<double>(c[0]));
            }
        }
    }

    Coverage& cov = w->coverage_;
    cov.t_first = w->times_.front();
    cov.t_last = w->times_.back();
    cov.p_bottom = pressures.front();
    cov.p_top = pressures.back();
    cov.levels = w->levels_;
    cov.times = static_cast<int>(w->times_.size());
    cov.vertical_wind = use_vertical;

    std::ostringstream vs;
    vs << "gridded-weather/1 " << centre_name(centre) << " run " << utc(static_cast<double>(*references.begin()))
       << " valid " << utc(cov.t_first);
    if (cov.times > 1) vs << ".." << utc(cov.t_last) << " (" << cov.times << " times)";
    vs << " " << cov.levels << " levels " << cov.p_bottom / 100.0 << "-" << cov.p_top / 100.0 << " hPa grid " << grid->ni
       << "x" << grid->nj << " @" << grid->di << "deg";
    if (use_vertical) vs << " +w";
    w->version_ = vs.str();
    diags.info("weather.gridded", w->version_, where);
    return w;
}

std::shared_ptr<GriddedWeather> GriddedWeather::load(const std::vector<std::string>& files,
                                                     const GriddedWeatherOptions& options, Diagnostics& diags) {
    grib2::ReadOptions ro;
    ro.names = {"gh", "z", "t", "u", "v", "w", "wz"};
    ro.level_types = {100};
    ro.region = options.region;
    std::vector<grib2::Field> all;
    for (const std::string& f : files) {
        auto got = grib2::read_file(f, ro, diags);
        if (!got) return nullptr;
        for (auto& x : *got) all.push_back(std::move(x));
    }
    return build(all, options, diags);
}

const float* GriddedWeather::node(std::size_t t, int i, int j) const {
    const auto ni = static_cast<std::size_t>(coverage_.grid.ni);
    const auto nj = static_cast<std::size_t>(coverage_.grid.nj);
    return data_.data() + ((t * nj + static_cast<std::size_t>(j)) * ni + static_cast<std::size_t>(i)) *
                              static_cast<std::size_t>(levels_) * kStored;
}

double GriddedWeather::max_temperature_above(double h_msl_min) const {
    // Below a column's lowest level T = T(0) - lapse (H - Z(0)), largest at the
    // lowest H; a column whose lowest level lies below H_min stays under its
    // node temperature. The 1e-6 K covers rounding.
    const double H_min = atmosphere::geopotential_from_geometric(h_msl_min);
    return std::max(max_temperature_, max_bottom_ - kLapse * H_min) + 1e-6;
}

void GriddedWeather::column(std::size_t t, int i, int j, double H, int& layer, ColumnValue& out) const {
    const float* c = node(t, i, j);
    const int n = levels_;
    auto Z = [&](int k) { return static_cast<double>(c[k * kStored]); };
    auto X = [&](int k, int var) { return static_cast<double>(c[k * kStored + var]); };  // 1 T, 2 u, 3 v, 4 w
    if (H <= Z(0)) {  // below the lowest level: standard lapse, hydrostatic pressure
        const double T0 = X(0, 1);
        const double T = std::max(T0 - kLapse * (H - Z(0)), 1.0);
        out.v[0] = ln_p_[0] + (kG0 / (kRd * kLapse)) * std::log(T / T0);
        out.dH[0] = -kG0 / (kRd * T);
        out.v[1] = T;
        out.dH[1] = -kLapse;
        for (int q = 2; q < kOut; ++q) {
            out.v[q] = X(0, q);
            out.dH[q] = 0.0;
        }
        return;
    }
    if (H >= Z(n - 1)) {  // above the top level: isothermal
        const double Tt = X(n - 1, 1);
        out.v[0] = ln_p_[static_cast<std::size_t>(n - 1)] - kG0 * (H - Z(n - 1)) / (kRd * Tt);
        out.dH[0] = -kG0 / (kRd * Tt);
        out.v[1] = Tt;
        out.dH[1] = 0.0;
        for (int q = 2; q < kOut; ++q) {
            out.v[q] = X(n - 1, q);
            out.dH[q] = 0.0;
        }
        return;
    }
    // Z(lo) <= H < Z(hi = lo + 1), a unique layer: the neighbouring column's
    // usually holds; else a binary search.
    int lo = layer, hi = layer + 1;
    if (lo < 0 || hi >= n || !(Z(lo) <= H && H < Z(hi))) {
        lo = 0;
        hi = n - 1;
        while (hi - lo > 1) {
            const int mid = (lo + hi) / 2;
            if (Z(mid) <= H) lo = mid;
            else hi = mid;
        }
    }
    layer = lo;
    const double inv = 1.0 / (Z(hi) - Z(lo));
    const double f = (H - Z(lo)) * inv;
    for (int q = 1; q < kOut; ++q) {
        const double a = X(lo, q), b = X(hi, q);
        out.v[q] = a + f * (b - a);
        out.dH[q] = (b - a) * inv;
    }
    // Hypsometric pressure: hydrostatic balance with T linear in Z gives
    // ln p(H) - ln p_lo proportional to I(H) = int_{Z_lo}^{H} dZ / T(Z); scaling by
    // I(Z_hi) makes both levels exact (exact for a layer that is truly linear).
    const double T0 = X(lo, 1);
    const double gamma = (X(hi, 1) - T0) * inv;
    auto integral = [&](double dz) {
        const double x = gamma * dz / T0;
        return std::abs(x) < 1e-9 ? dz / T0 : std::log1p(x) / gamma;
    };
    const double lp0 = ln_p_[static_cast<std::size_t>(lo)], lp1 = ln_p_[static_cast<std::size_t>(hi)];
    const double scale = (lp1 - lp0) / integral(Z(hi) - Z(lo));
    out.v[0] = lp0 + scale * integral(H - Z(lo));
    out.dH[0] = scale / out.v[1];
}

bool GriddedWeather::covers(double lat_deg, double lon_deg) const {
    const grib2::LatLonGrid& g = coverage_.grid;
    if (lat_deg < g.lat_south - 1e-9 || lat_deg > g.lat_north() + 1e-9) return false;
    if (g.periodic()) return true;
    return wrap360d(lon_deg - g.lon_west) <= (g.ni - 1) * g.di + 1e-9;
}

void GriddedWeather::sample(double t_unix, double lat, double lon, double h_ell, WeatherSample& out) const {
    const grib2::LatLonGrid& g = coverage_.grid;
    bool clamped = false;

    out.geoid_undulation = geoid_;
    out.h_msl = h_ell - geoid_;
    const double z = out.h_msl;
    const double H = atmosphere::geopotential_from_geometric(z);
    const double dH_dz = (kR0 / (kR0 + z)) * (kR0 / (kR0 + z));

    // Time weights.
    const std::size_t nt = times_.size();
    std::size_t it = 0;
    double a = 0.0, da = 0.0;  // weight of slice it + 1 and its time derivative
    if (nt > 1) {
        if (t_unix <= times_.front()) {
            clamped = clamped || t_unix < times_.front() - 1e-6;
        } else if (t_unix >= times_.back()) {
            it = nt - 2;
            a = 1.0;
            clamped = clamped || t_unix > times_.back() + 1e-6;
        } else {
            it = static_cast<std::size_t>(std::upper_bound(times_.begin(), times_.end(), t_unix) - times_.begin()) - 1;
            const double span = times_[it + 1] - times_[it];
            a = (t_unix - times_[it]) / span;
            da = 1.0 / span;
        }
    }  // a single time is a steady field: never clamped in time

    // Horizontal cell and weights.
    const double lat_deg = lat / units::deg;
    const double lon_deg = lon / units::deg;
    double y = (lat_deg - g.lat_south) / g.dj;
    double dfy = 1.0 / g.dj;  // d(fy) / d(lat deg)
    if (y < 0.0) {
        y = 0.0;
        dfy = 0.0;
        clamped = true;
    } else if (y > g.nj - 1) {
        y = g.nj - 1;
        dfy = 0.0;
        clamped = true;
    }
    const int j0 = std::min(static_cast<int>(std::floor(y)), g.nj - 2);
    const double fy = y - j0;

    double x = wrap360d(lon_deg - g.lon_west) / g.di;
    double dfx = 1.0 / g.di;
    int i0 = 0, i1 = 1;
    double fx = 0.0;
    if (g.periodic()) {
        const double fl = std::floor(x);
        i0 = static_cast<int>(fl) % g.ni;
        i1 = (i0 + 1) % g.ni;
        fx = x - fl;
    } else {
        const double around = 360.0 / g.di;
        if (x > (g.ni - 1) + 0.5 * (around - (g.ni - 1))) x -= around;  // west of the grid
        if (x < 0.0) {
            x = 0.0;
            dfx = 0.0;
            clamped = true;
        } else if (x > g.ni - 1) {
            x = g.ni - 1;
            dfx = 0.0;
            clamped = true;
        }
        i0 = std::min(static_cast<int>(std::floor(x)), g.ni - 2);
        i1 = i0 + 1;
        fx = x - i0;
    }

    double val[kOut] = {}, dval_dH[kOut] = {}, dval_dfx[kOut] = {}, dval_dfy[kOut] = {}, dval_dt[kOut] = {};
    const int corner_i[4] = {i0, i1, i0, i1};
    const int corner_j[4] = {j0, j0, j0 + 1, j0 + 1};
    const double b[4] = {(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy};
    const double bx[4] = {-(1 - fy), (1 - fy), -fy, fy};  // d b / d fx
    const double by[4] = {-(1 - fx), -fx, (1 - fx), fx};  // d b / d fy
    ColumnValue cv{};
    int layer = -1;  // shared by the columns around one point
    const std::size_t slices = nt > 1 ? 2 : 1;
    for (std::size_t s = 0; s < slices; ++s) {
        const double wt = nt > 1 ? (s == 0 ? 1.0 - a : a) : 1.0;
        const double dwt = nt > 1 ? (s == 0 ? -da : da) : 0.0;
        if (wt == 0.0 && dwt == 0.0) continue;
        for (int c = 0; c < 4; ++c) {
            column(it + s, corner_i[c], corner_j[c], H, layer, cv);
            for (int q = 0; q < kOut; ++q) {
                val[q] += wt * b[c] * cv.v[q];
                dval_dH[q] += wt * b[c] * cv.dH[q];
                dval_dfx[q] += wt * bx[c] * cv.v[q];
                dval_dfy[q] += wt * by[c] * cv.v[q];
                dval_dt[q] += dwt * b[c] * cv.v[q];
            }
        }
    }

    const double p = std::exp(val[0]);
    const double T = val[1];
    out.ambient = atmosphere::ambient_from_pT(p, T);
    out.isa_deviation = T - atmosphere::isa_temperature(atmosphere::pressure_altitude(p));

    // Metres per degree along east and north at this latitude and height.
    const double cos_lat = std::max(std::cos(lat), 1e-6);
    const double m_east = (geo::normal_radius(lat) + h_ell) * cos_lat * units::deg;
    const double m_north = (geo::meridian_radius(lat) + h_ell) * units::deg;
    for (int q = 0; q < 3; ++q) {
        const int v = 2 + q;  // u, v, w
        out.wind[static_cast<std::size_t>(q)] = val[v];
        out.dwind_dt[static_cast<std::size_t>(q)] = dval_dt[v];
        out.dwind_dx[static_cast<std::size_t>(q)][0] = dval_dfx[v] * dfx / m_east;
        out.dwind_dx[static_cast<std::size_t>(q)][1] = dval_dfy[v] * dfy / m_north;
        out.dwind_dx[static_cast<std::size_t>(q)][2] = dval_dH[v] * dH_dz;
    }
    if (clamped) clamped_.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace strangetide
