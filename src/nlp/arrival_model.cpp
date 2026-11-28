#include "strangetide/nlp/arrival_model.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"

namespace strangetide::nlp {

PhaseConfig make_phase_config(const AircraftModel& ac, double flap_a, double flap_b, double gear_a, double gear_b) {
    PhaseConfig p;
    p.flap_a = flap_a;
    p.flap_b = flap_b;
    p.gear_a = gear_a;
    p.gear_b = gear_b;
    p.transit = flap_a != flap_b || gear_a != gear_b;
    const AircraftModel::AeroCoeffs a = ac.aero_at(flap_a);
    const AircraftModel::AeroCoeffs b = ac.aero_at(flap_b);
    p.c = {a.cd_min, b.cd_min, a.cl_at_cd_min, b.cl_at_cd_min, a.k_induced, b.k_induced,
           gear_a,   gear_b,   a.cl_max,       b.cl_max,       a.min_speed_ratio, b.min_speed_ratio};
    return p;
}

ModelConstants make_model_constants(const AircraftModel& ac, const ModelOptions& options) {
    ModelConstants k;
    k.earth_frame_terms = options.earth_frame_terms;
    k.gravity_varies_with_height = options.gravity_varies_with_height;
    k.clean_cl_max = ac.aero_at(0.0).cl_max;
    k.clean_min_speed_ratio = ac.flaps.empty() ? 1.0 : ac.flaps.front().min_speed_ratio;
    k.wing_area = ac.wing_area;
    k.engines = ac.engines.count;
    k.cd_gear = ac.cd_gear;
    k.cd_speedbrake = ac.cd_speedbrake;
    k.cl_speedbrake = ac.cl_speedbrake;
    k.mcrit_0 = ac.mcrit_0;
    k.mcrit_cl_slope = ac.mcrit_cl_slope;
    k.wave_drag_factor = ac.wave_drag_factor;
    return k;
}

namespace {

// Normal-section radius of the ellipsoid in azimuth az (Euler).
double direction_radius(double lat, double az) {
    const double M = geo::meridian_radius(lat), N = geo::normal_radius(lat);
    const double c = std::cos(az), s = std::sin(az);
    return 1.0 / (c * c / M + s * s / N);
}

// Station grid: `ds` on straight legs, `ds_turn` on arcs and holds (plus 2 NM),
// spacing growing linearly away from the fine regions. Every arc start and end
// is a grid point (the path curvature jumps there) and every arc gets at least
// four intervals, so a short fly-by arc is resolved however small it is.
std::vector<double> station_grid(const CompiledRoute& route, double s_lo, double s_hi, const SurrogateOptions& o) {
    std::vector<std::pair<double, double>> fine;
    std::vector<double> required{s_lo, s_hi};
    for (const RouteSegment& seg : route.segments()) {
        if (seg.kind == SegmentKind::Arc || seg.role.rfind("hold", 0) == 0) {
            fine.emplace_back(seg.s_start - 2 * units::nm, seg.s_end + 2 * units::nm);
        }
        if (seg.kind == SegmentKind::Arc && seg.s_end > s_lo && seg.s_start < s_hi) {
            const double a = std::max(seg.s_start, s_lo), b = std::min(seg.s_end, s_hi);
            const int n = std::max(4, static_cast<int>(std::ceil((b - a) / o.ds_turn)));
            for (int i = 0; i <= n; ++i) required.push_back(a + (b - a) * i / n);
        }
    }
    std::sort(required.begin(), required.end());
    std::vector<double> req;
    for (double r : required) {
        if (req.empty() || r - req.back() > 1.0) req.push_back(r);
    }
    req.back() = s_hi;
    auto spacing = [&](double s) {
        double dist = 1e300;
        for (const auto& [a, b] : fine) {
            if (s >= a && s <= b) return o.ds_turn;
            dist = std::min(dist, s < a ? a - s : s - b);
        }
        return std::min(o.ds, o.ds_turn + 0.5 * dist);
    };
    std::vector<double> g{req.front()};
    for (std::size_t k = 1; k < req.size(); ++k) {
        const double b = req[k];
        while (g.back() < b) {
            const double h = spacing(g.back());
            const double next = g.back() + h;
            if (next >= b - 0.3 * h) {
                g.push_back(b);
                break;
            }
            g.push_back(next);
        }
    }
    if (g.size() < 4) {  // short span: four equal points
        g = {s_lo, s_lo + (s_hi - s_lo) / 3, s_lo + 2 * (s_hi - s_lo) / 3, s_hi};
    }
    return g;
}

std::vector<double> uniform_grid(double lo, double hi, double step, std::size_t min_points) {
    const auto n = std::max<std::size_t>(min_points, static_cast<std::size_t>(std::ceil((hi - lo) / step)) + 1);
    std::vector<double> g(n);
    for (std::size_t i = 0; i < n; ++i) g[i] = lo + (hi - lo) * static_cast<double>(i) / static_cast<double>(n - 1);
    return g;
}

struct WeatherPoint {
    double f[kWeatherFields];
    double geoid;
};

WeatherPoint sample_weather(const Problem& P, const PathPoint& pp, double h, double t) {
    WeatherSample ws;
    const double lat = pp.position.lat_deg * units::deg, lon = pp.position.lon_deg * units::deg;
    P.weather->sample(P.epoch_unix + t, lat, lon, h, ws);
    WeatherPoint w{};
    const double p = ws.ambient.p, T = ws.ambient.T;
    const double hp = atmosphere::pressure_altitude(p);
    w.f[kLnP] = std::log(p);
    w.f[kTemp] = T;
    w.f[kHp] = hp;
    w.f[kWEast] = ws.wind[0];
    w.f[kWNorth] = ws.wind[1];
    w.f[kWUp] = ws.wind[2];
    w.f[kFfRatio] = std::sqrt(T / atmosphere::isa_temperature(hp));
    const EngineModel& e = P.aircraft.engines;
    const double hot = std::max(0.0, ws.isa_deviation - e.flat_rating_isa_dev);
    w.f[kLapse] = std::max(0.0, 1.0 - e.thrust_lapse_per_K * hot);
    w.geoid = ws.geoid_undulation;
    return w;
}

// Height grid: uniform `dh`, plus clusters of points around every height where a
// weather field has a slope kink (weather_kink_heights). A cubic interpolant
// rings across a kink with an amplitude proportional to the point spacing
// there; the clusters (+-25, 60, 125 m) confine it to the kink's neighbourhood.
std::vector<double> height_grid(const Problem& P, const std::vector<double>& sgrid, const std::vector<double>& tgrid,
                                const SurrogateOptions& o, int* kinks_found) {
    std::vector<double> g = uniform_grid(o.h_lo, o.h_hi, o.dh, 4);
    if (kinks_found) *kinks_found = 0;
    if (!o.cluster_kinks) return g;
    const std::size_t ns = sgrid.size();
    std::vector<double> stations;
    for (std::size_t q = 0; q < 5; ++q) stations.push_back(sgrid[std::min(ns - 1, q * (ns - 1) / 4)]);
    std::vector<double> times{tgrid.front()};
    if (tgrid.size() > 2) times.push_back(tgrid[tgrid.size() / 2]);
    const std::vector<double> merged = weather_kink_heights(P, stations, times, o);
    if (kinks_found) *kinks_found = static_cast<int>(merged.size());
    for (double k : merged) {
        for (double d : {-125.0, -60.0, -25.0, 0.0, 25.0, 60.0, 125.0}) {
            const double h = k + d;
            if (h > o.h_lo + 1.0 && h < o.h_hi - 1.0) g.push_back(h);
        }
    }
    std::sort(g.begin(), g.end());
    std::vector<double> out;
    for (double h : g) {
        if (out.empty() || h - out.back() > 12.0) out.push_back(h);
    }
    out.back() = o.h_hi;
    return out;
}

// The smallest k >= base sharing no factor with `with`: check samples then never
// fall on the dense interpolation nodes of a subdivided table.
int coprime_at_least(int base, int with) {
    auto gcd = [](int a, int b) {
        while (b != 0) {
            const int r = a % b;
            a = b;
            b = r;
        }
        return a;
    };
    int k = std::max(2, base);
    while (gcd(k, std::max(with, 1)) != 1) ++k;
    return k;
}

}  // namespace

std::vector<double> weather_kink_heights(const Problem& P, const std::vector<double>& stations,
                                         const std::vector<double>& times, const SurrogateOptions& o) {
    constexpr double step = 25.0;
    const auto n = static_cast<std::size_t>(std::floor((o.h_hi - o.h_lo) / step)) + 1;
    struct Kink {
        double h = 0;
        double score = 0;
    };
    std::vector<Kink> kinks;
    const std::size_t fields[] = {kTemp, kWEast, kWNorth, kLapse};
    const double floor_of[] = {0.01, 0.02, 0.02, 1e-4};  // K, m/s, m/s, - (second difference on 25 m)
    std::vector<std::array<double, 4>> col(n);
    for (const double s : stations) {
        const PathPoint pp = P.route.point_at(s);
        for (const double t : times) {
            for (std::size_t j = 0; j < n; ++j) {
                const WeatherPoint w = sample_weather(P, pp, o.h_lo + step * static_cast<double>(j), t);
                for (std::size_t f = 0; f < 4; ++f) col[j][f] = w.f[fields[f]];
            }
            for (std::size_t f = 0; f < 4; ++f) {
                std::vector<double> d2(n, 0.0);
                for (std::size_t j = 1; j + 1 < n; ++j) d2[j] = std::abs(col[j - 1][f] - 2 * col[j][f] + col[j + 1][f]);
                for (std::size_t j = 2; j + 2 < n; ++j) {
                    const double a = d2[j];
                    if (a < floor_of[f] || a < d2[j - 1] || a < d2[j + 1]) continue;
                    // A kink between two samples spreads over two second differences.
                    const double pair = a + std::max(d2[j - 1], d2[j + 1]);
                    const double background = std::max(d2[j - 2], d2[j + 2]);
                    if (pair < 4.0 * background + floor_of[f]) continue;
                    const double off = d2[j + 1] >= d2[j - 1] ? step * d2[j + 1] / pair : -step * d2[j - 1] / pair;
                    kinks.push_back({o.h_lo + step * static_cast<double>(j) + off, pair / floor_of[f]});
                }
            }
        }
    }
    std::sort(kinks.begin(), kinks.end(), [](const Kink& a, const Kink& b) { return a.h < b.h; });
    std::vector<Kink> merged;
    for (const Kink& k : kinks) {
        if (merged.empty() || k.h - merged.back().h > 100.0) {
            merged.push_back(k);
        } else if (k.score > merged.back().score) {
            merged.back() = k;
        }
    }
    if (o.max_kinks > 0 && static_cast<int>(merged.size()) > o.max_kinks) {
        std::sort(merged.begin(), merged.end(), [](const Kink& a, const Kink& b) { return a.score > b.score; });
        merged.resize(static_cast<std::size_t>(o.max_kinks));
        std::sort(merged.begin(), merged.end(), [](const Kink& a, const Kink& b) { return a.h < b.h; });
    }
    std::vector<double> out;
    out.reserve(merged.size());
    for (const Kink& k : merged) out.push_back(k.h);
    return out;
}

Surrogates build_surrogates(const Problem& P, double s_lo, double s_hi, double t_lo, double t_hi,
                            const SurrogateOptions& o, Diagnostics& diags) {
    Surrogates sg;
    const double L = P.route.length();
    s_lo = std::max(0.0, s_lo);
    s_hi = std::min(L, s_hi);
    const std::vector<double> sgrid = station_grid(P.route, s_lo, s_hi, o);
    const std::vector<double> tgrid = uniform_grid(t_lo, t_hi, o.dt, 2);
    // Cheap probes for time-invariance and time-affinity before sampling the full
    // grid: 2D (s, h) surrogates (time-invariant or affine-in-time) keep the
    // turn-resolved `sgrid` so wind derivatives stay smooth across arcs, while
    // full 3D (s, h, t) surrogates use the coarser synoptic spacing `ds_weather`.
    bool probe_ti = true;
    bool probe_aff = false;
    const bool custom_fit = std::isfinite(o.t_fit_lo) && std::isfinite(o.t_fit_hi) && o.t_fit_hi > o.t_fit_lo;
    std::vector<double> tfit;
    {
        for (int qs = 0; qs < 5 && probe_ti; ++qs) {
            const double s = sgrid[static_cast<std::size_t>(qs) * (sgrid.size() - 1) / 4];
            const PathPoint pp = P.route.point_at(s);
            for (int qh = 0; qh < 5 && probe_ti; ++qh) {
                const double h = o.h_lo + (o.h_hi - o.h_lo) * (qh / 4.0);
                const WeatherPoint w0 = sample_weather(P, pp, h, tgrid.front());
                for (std::size_t jt = 1; jt < tgrid.size() && probe_ti; ++jt) {
                    const WeatherPoint wt = sample_weather(P, pp, h, tgrid[jt]);
                    for (std::size_t f = 0; f < kWeatherFields; ++f) {
                        if (wt.f[f] != w0.f[f]) {
                            probe_ti = false;
                            break;
                        }
                    }
                }
            }
        }
        if (!probe_ti && o.time_affine_wind_tol > 0) {
            tfit = custom_fit ? uniform_grid(o.t_fit_lo, o.t_fit_hi, o.dt, 3) : tgrid;
            const std::size_t ntf = tfit.size();
            double t_mean = 0.0;
            for (double t : tfit) t_mean += t;
            t_mean /= static_cast<double>(ntf);
            double s_tt = 0.0;
            for (double t : tfit) s_tt += (t - t_mean) * (t - t_mean);
            if (s_tt > 0.0) {
                double rw = 0, rT = 0, rhp = 0;
                std::vector<WeatherPoint> col(ntf);
                for (int qs = 0; qs < 5; ++qs) {
                    const double s = sgrid[static_cast<std::size_t>(qs) * (sgrid.size() - 1) / 4];
                    const PathPoint pp = P.route.point_at(s);
                    for (int qh = 0; qh < 9; ++qh) {
                        const double h = o.h_lo + (o.h_hi - o.h_lo) * (qh / 8.0);
                        double w0[kWeatherFields] = {}, wt[kWeatherFields] = {};
                        for (std::size_t j = 0; j < ntf; ++j) {
                            col[j] = sample_weather(P, pp, h, tfit[j]);
                            const double dtj = tfit[j] - t_mean;
                            for (std::size_t f = 0; f < kWeatherFields; ++f) {
                                w0[f] += col[j].f[f];
                                wt[f] += dtj * col[j].f[f];
                            }
                        }
                        for (std::size_t f = 0; f < kWeatherFields; ++f) {
                            w0[f] /= static_cast<double>(ntf);
                            wt[f] /= s_tt;
                        }
                        for (std::size_t j = 0; j < ntf; ++j) {
                            const double dtj = tfit[j] - t_mean;
                            for (std::size_t f : {kWEast, kWNorth, kWUp}) {
                                rw = std::max(rw, std::abs(col[j].f[f] - (w0[f] + dtj * wt[f])));
                            }
                            rT = std::max(rT, std::abs(col[j].f[kTemp] - (w0[kTemp] + dtj * wt[kTemp])));
                            rhp = std::max(rhp, std::abs(col[j].f[kHp] - (w0[kHp] + dtj * wt[kHp])));
                        }
                    }
                }
                probe_aff = rw <= o.time_affine_wind_tol && rT <= o.time_affine_temp_tol && rhp <= o.time_affine_hp_tol;
            }
        }
    }
    std::vector<double> wsgrid;
    if (probe_ti) {
        wsgrid = sgrid;
    } else if (probe_aff) {
        // Gridded weather (e.g. 0.25 deg ~ 15 NM GFS) has spatial slope kinks at
        // cell boundaries; 5 NM spacing along straight legs resolves them cleanly
        // in the 2D (s, h) B-spline at negligible evaluation cost.
        SurrogateOptions o_aff = o;
        o_aff.ds = std::min(o.ds, 5.0 * units::nm);
        wsgrid = station_grid(P.route, s_lo, s_hi, o_aff);
    } else {
        wsgrid = uniform_grid(s_lo, s_hi, o.ds_weather > 0 ? o.ds_weather : o.ds, 4);
    }
    int kinks = 0;
    const std::vector<double> hgrid = height_grid(P, wsgrid, tgrid, o, &kinks);
    sg.s_lo = sgrid.front();
    sg.s_hi = sgrid.back();
    sg.s_grid = sgrid;
    sg.h_lo = hgrid.front();
    sg.h_hi = hgrid.back();
    sg.t_lo = tgrid.front();
    sg.t_hi = tgrid.back();

    std::vector<double> rv;
    rv.reserve(sgrid.size() * kRouteFields);
    for (double s : sgrid) {
        const PathPoint pp = P.route.point_at(s);
        const WeatherPoint w0 = sample_weather(P, pp, 0.0, tgrid.front());
        rv.push_back(w0.geoid);
        rv.push_back(direction_radius(pp.position.lat_deg * units::deg, pp.azimuth_deg * units::deg));
        rv.push_back(pp.azimuth_deg * units::deg);
        const double lat = pp.position.lat_deg * units::deg;
        rv.push_back(geo::meridian_radius(lat));
        rv.push_back(geo::normal_radius(lat));
        rv.push_back(std::tan(lat));
    }
    // Azimuth unwrapped along the route (continuous through every turn).
    for (std::size_t i = 1; i < sgrid.size(); ++i) {
        double& az = rv[i * kRouteFields + kAzimuth];
        const double prev = rv[(i - 1) * kRouteFields + kAzimuth];
        az = prev + geo::wrap_pi(az - prev);
    }

    // Weather sampling & temporal reduction:
    //  1) time-invariant: 2D (sgrid, hgrid) sampled once (fast, exact on turns);
    //  2) time-affine over [t_fit_lo, t_fit_hi]: 2D (wsgrid, hgrid) with 2x outputs [w(t_ref), dw/dt];
    //  3) general time-varying: 3D (wsgrid, hgrid, tgrid) with degree (3, 3, time_degree).
    std::vector<double> wv;
    double affine_res_w = 0, affine_res_T = 0, affine_res_hp = 0;
    auto sample_grid = [&](const std::vector<double>& sg_, const std::vector<double>& tg_) {
        std::vector<double> out;
        out.reserve(sg_.size() * hgrid.size() * tg_.size() * kWeatherFields);
        for (double s : sg_) {
            const PathPoint pp = P.route.point_at(s);
            for (double h : hgrid) {
                for (double t : tg_) {
                    const WeatherPoint w = sample_weather(P, pp, h, t);
                    out.insert(out.end(), w.f, w.f + kWeatherFields);
                }
            }
        }
        return out;
    };
    if (probe_ti) {
        sg.time_invariant = true;
        wv = sample_grid(wsgrid, {tgrid.front()});
    } else {
        if (probe_aff && !tfit.empty()) {
            const std::size_t ntf = tfit.size();
            const std::vector<double> wfit = sample_grid(wsgrid, tfit);
            double t_mean = 0.0;
            for (double t : tfit) t_mean += t;
            t_mean /= static_cast<double>(ntf);
            double s_tt = 0.0;
            for (double t : tfit) s_tt += (t - t_mean) * (t - t_mean);
            if (s_tt > 0.0) {
                const std::size_t nsh = wsgrid.size() * hgrid.size();
                std::vector<double> wa;
                wa.reserve(nsh * 2 * kWeatherFields);
                for (std::size_t p = 0; p < nsh; ++p) {
                    const std::size_t base = p * ntf * kWeatherFields;
                    double w0[kWeatherFields] = {}, wt[kWeatherFields] = {};
                    for (std::size_t j = 0; j < ntf; ++j) {
                        const double dtj = tfit[j] - t_mean;
                        for (std::size_t f = 0; f < kWeatherFields; ++f) {
                            const double v = wfit[base + j * kWeatherFields + f];
                            w0[f] += v;
                            wt[f] += dtj * v;
                        }
                    }
                    for (std::size_t f = 0; f < kWeatherFields; ++f) {
                        w0[f] /= static_cast<double>(ntf);
                        wt[f] /= s_tt;
                    }
                    for (std::size_t j = 0; j < ntf; ++j) {
                        const double dtj = tfit[j] - t_mean;
                        for (std::size_t f : {kWEast, kWNorth, kWUp}) {
                            const double e = std::abs(wfit[base + j * kWeatherFields + f] - (w0[f] + dtj * wt[f]));
                            affine_res_w = std::max(affine_res_w, e);
                        }
                        affine_res_T = std::max(affine_res_T,
                                                std::abs(wfit[base + j * kWeatherFields + kTemp] - (w0[kTemp] + dtj * wt[kTemp])));
                        affine_res_hp = std::max(affine_res_hp,
                                                 std::abs(wfit[base + j * kWeatherFields + kHp] - (w0[kHp] + dtj * wt[kHp])));
                    }
                    wa.insert(wa.end(), w0, w0 + kWeatherFields);
                    wa.insert(wa.end(), wt, wt + kWeatherFields);
                }
                if (affine_res_w <= o.time_affine_wind_tol && affine_res_T <= o.time_affine_temp_tol &&
                    affine_res_hp <= o.time_affine_hp_tol) {
                    sg.time_affine = true;
                    sg.t_ref = t_mean;
                    wv = std::move(wa);
                } else {
                    wsgrid = uniform_grid(s_lo, s_hi, o.ds_weather > 0 ? o.ds_weather : o.ds, 4);
                }
            }
        }
        if (!sg.time_affine && wv.empty()) {
            wv = sample_grid(wsgrid, tgrid);
        }
    }
    const std::vector<int> wind = {static_cast<int>(kWEast), static_cast<int>(kWNorth), static_cast<int>(kWUp)};
    if (sg.time_invariant) {
        sg.weather = SmoothTable::fit("weather", {wsgrid, hgrid}, wv, static_cast<int>(kWeatherFields));
        sg.weather_ds = sg.weather.derivative(0).select_outputs(wind);
        sg.weather_dh = sg.weather.derivative(1).select_outputs(wind);
    } else if (sg.time_affine) {
        const std::vector<int> wind_aff = {static_cast<int>(kWEast),
                                           static_cast<int>(kWNorth),
                                           static_cast<int>(kWUp),
                                           static_cast<int>(kWeatherFields + kWEast),
                                           static_cast<int>(kWeatherFields + kWNorth),
                                           static_cast<int>(kWeatherFields + kWUp)};
        sg.weather = SmoothTable::fit("weather", {wsgrid, hgrid}, wv, static_cast<int>(2 * kWeatherFields));
        sg.weather_ds = sg.weather.derivative(0).select_outputs(wind_aff);
        sg.weather_dh = sg.weather.derivative(1).select_outputs(wind_aff);
    } else {
        const std::vector<int> deg = {3, 3, std::clamp(o.time_degree, 1, 3)};
        sg.weather = SmoothTable::fit("weather", {wsgrid, hgrid, tgrid}, wv, static_cast<int>(kWeatherFields), 2, deg);
        sg.weather_ds = sg.weather.derivative(0).select_outputs(wind);
        sg.weather_dh = sg.weather.derivative(1).select_outputs(wind);
        sg.weather_dt = sg.weather.derivative(2).select_outputs(wind);
    }
    sg.route = SmoothTable::fit("route", {sgrid}, rv, static_cast<int>(kRouteFields));
    {
        // Path curvature, exact on every arc (the route's constant 1/r) and zero on
        // the legs, piecewise linear with 50 m ramps at the arc ends: the turn's
        // bank is right everywhere inside an arc (a spline through the azimuth
        // would smooth the curvature step and under-read a short arc's bank).
        // Wider ramps were tried: 1 km ramps under-read the turn load (its
        // integral is quadratic in the curvature) and drifted SGN-HAN's replay by 13 s.
        constexpr double ramp = 50.0;
        std::vector<double> ks{sg.s_lo};
        for (const RouteSegment& seg : P.route.segments()) {
            if (seg.kind != SegmentKind::Arc || seg.s_end <= sg.s_lo || seg.s_start >= sg.s_hi) continue;
            const double half = std::min(0.5 * ramp, 0.25 * (seg.s_end - seg.s_start));
            for (double v : {seg.s_start - half, seg.s_start + half, seg.s_end - half, seg.s_end + half}) {
                if (v > ks.back() + 1.0 && v < sg.s_hi - 1.0) ks.push_back(v);
            }
        }
        ks.push_back(sg.s_hi);
        std::vector<double> kv;
        for (double v : ks) kv.push_back(P.route.point_at(v).curvature);
        sg.route_curvature = SmoothTable::fit("route_curvature", {ks}, kv, 1, 2, 1);
    }

    // Off-grid check against the WeatherModel at cell midpoints: every station
    // cell, every height cell and (time-varying weather) every time cell.
    std::vector<double> tmid;
    const std::vector<double>& tcheck = sg.time_affine && tfit.size() >= 2 ? tfit : tgrid;
    if (sg.time_invariant) {
        tmid.push_back(0.5 * (tgrid[0] + tgrid[1]));
    } else {
        for (std::size_t q = 0; q + 1 < tcheck.size(); ++q) tmid.push_back(0.5 * (tcheck[q] + tcheck[q + 1]));
    }
    for (std::size_t i = 0; i + 1 < wsgrid.size(); ++i) {
        const double s = 0.5 * (wsgrid[i] + wsgrid[i + 1]);
        const PathPoint pp = P.route.point_at(s);
        for (std::size_t j = 0; j + 1 < hgrid.size(); ++j) {
            for (const double t : tmid) {
                const double h = 0.5 * (hgrid[j] + hgrid[j + 1]);
                const WeatherPoint w = sample_weather(P, pp, h, t);
                double f[kWeatherFields];
                SmoothLookup{&sg}.weather(s, h, t, f);
                const double we = std::max({std::abs(f[kWEast] - w.f[kWEast]), std::abs(f[kWNorth] - w.f[kWNorth]),
                                            std::abs(f[kWUp] - w.f[kWUp])});
                if (we > sg.max_wind_error) {
                    sg.max_wind_error = we;
                    sg.max_wind_error_at = {s, h, t};
                }
                sg.max_temp_error = std::max(sg.max_temp_error, std::abs(f[kTemp] - w.f[kTemp]));
                sg.max_p_rel_error = std::max(sg.max_p_rel_error, std::abs(std::expm1(f[kLnP] - w.f[kLnP])));
                sg.max_hp_error = std::max(sg.max_hp_error, std::abs(f[kHp] - w.f[kHp]));
            }
        }
    }

    const AircraftModel& ac = P.aircraft;
    // Fitted through the multilinear interpolant (what the native model and
    // replay evaluate), sampled o.table_subdivisions times per cell.
    const int sub = o.table_subdivisions;
    sg.idle = SmoothTable::from_table(ac.engines.idle_thrust, 2, sub);
    sg.max_climb = SmoothTable::from_table(ac.engines.max_climb_thrust, 2, sub);
    sg.fuel_flow = SmoothTable::from_table(ac.engines.fuel_flow, 2, sub);
    sg.buffet = SmoothTable::from_table(ac.buffet_onset_cl, 2, sub);
    // Check samples between the dense interpolation nodes (a subdivision count
    // coprime with `sub`, so inter-node ringing is seen); fuel flow must stay
    // positive where its source is.
    sg.checks.push_back(check_surrogate(sg.idle, ac.engines.idle_thrust, -1, true, coprime_at_least(5, sub), &diags));
    sg.checks.push_back(
        check_surrogate(sg.max_climb, ac.engines.max_climb_thrust, -1, true, coprime_at_least(5, sub), &diags));
    sg.checks.push_back(check_surrogate(sg.fuel_flow, ac.engines.fuel_flow, 2, true, coprime_at_least(3, sub), &diags));
    sg.checks.push_back(check_surrogate(sg.buffet, ac.buffet_onset_cl, -1, true, coprime_at_least(9, sub), &diags));

    std::ostringstream os;
    os << "weather surrogate " << wsgrid.size() << " x " << hgrid.size() << " x " << tgrid.size()
       << " (s, h, t) samples (" << kinks << " slope kinks clustered in h)"
       << (sg.time_invariant ? " (time-invariant: fitted on (s, h))"
           : sg.time_affine  ? " (time-affine: fitted on (s, h))"
                             : " (3D; affine res w=" + std::to_string(affine_res_w) + " m/s)")
       << "; off-grid error: wind " << sg.max_wind_error << " m/s (at s "
       << sg.max_wind_error_at[0] / units::nm << " NM, h " << sg.max_wind_error_at[1] << " m), T " << sg.max_temp_error
       << " K, p " << 100 * sg.max_p_rel_error << " %, Hp " << sg.max_hp_error << " m";
    sg.note = os.str();
    return sg;
}

// ---------------------------------------------------------------------------

void SmoothLookup::weather(double s, double h, double t, double* out) const {
    if (sg->time_affine) {
        const double x[2] = {s, h};
        double v[2 * kWeatherFields];
        sg->weather.eval(std::span<const double>(x, 2), std::span<double>(v, 2 * kWeatherFields));
        const double dt = t - sg->t_ref;
        for (std::size_t i = 0; i < kWeatherFields; ++i) out[i] = v[i] + dt * v[kWeatherFields + i];
        return;
    }
    const double x[3] = {s, h, t};
    sg->weather.eval(std::span<const double>(x, sg->time_invariant ? 2 : 3), std::span<double>(out, kWeatherFields));
}

void SmoothLookup::weather_and_dt(double s, double h, double t, double* out, double* dt_out) const {
    if (sg->time_affine) {
        const double x[2] = {s, h};
        double v[2 * kWeatherFields];
        sg->weather.eval(std::span<const double>(x, 2), std::span<double>(v, 2 * kWeatherFields));
        const double dt = t - sg->t_ref;
        for (std::size_t i = 0; i < kWeatherFields; ++i) out[i] = v[i] + dt * v[kWeatherFields + i];
        dt_out[0] = v[kWeatherFields + kWEast];
        dt_out[1] = v[kWeatherFields + kWNorth];
        dt_out[2] = v[kWeatherFields + kWUp];
        return;
    }
    weather(s, h, t, out);
    wind_d(2, s, h, t, dt_out);
}

void SmoothLookup::wind_d(int dim, double s, double h, double t, double* out) const {
    if (dim == 2 && sg->time_invariant) {
        for (std::size_t i = 0; i < kWindDerivFields; ++i) out[i] = 0.0;
        return;
    }
    if (sg->time_affine) {
        if (dim == 2) {
            double dummy[kWeatherFields];
            weather_and_dt(s, h, t, dummy, out);
            return;
        }
        const double x[2] = {s, h};
        double v[2 * kWindDerivFields];
        const SmoothTable& tb = dim == 0 ? sg->weather_ds : sg->weather_dh;
        tb.eval(std::span<const double>(x, 2), std::span<double>(v, 2 * kWindDerivFields));
        const double dt = t - sg->t_ref;
        for (std::size_t i = 0; i < kWindDerivFields; ++i) out[i] = v[i] + dt * v[kWindDerivFields + i];
        return;
    }
    const double x[3] = {s, h, t};
    const SmoothTable& tb = dim == 0 ? sg->weather_ds : dim == 1 ? sg->weather_dh : sg->weather_dt;
    tb.eval(std::span<const double>(x, sg->time_invariant ? 2 : 3), std::span<double>(out, kWindDerivFields));
}

void SmoothLookup::route(double s, double* out) const {
    const double x[1] = {s};
    sg->route.eval(x, std::span<double>(out, kRouteFields));
}

double SmoothLookup::curvature(double s) const {
    const double x[1] = {s};
    return sg->route_curvature.eval1(x);
}

double SmoothLookup::idle(double hp, double mach) const {
    const double x[2] = {hp, mach};
    return sg->idle.eval1(x);
}

double SmoothLookup::max_climb(double hp, double mach) const {
    const double x[2] = {hp, mach};
    return sg->max_climb.eval1(x);
}

double SmoothLookup::fuel_flow(double hp, double mach, double tpe) const {
    const double x[3] = {hp, mach, tpe};
    return sg->fuel_flow.eval1(x);
}

double SmoothLookup::buffet(double mach) const {
    const double x[1] = {mach};
    return sg->buffet.eval1(x);
}

StageEval<double> smooth_stage(const Surrogates& sg, const ModelConstants& K, const NlpX& x, const NlpU& u, double t,
                               double frac, const PhaseConfig& cfg) {
    SmoothLookup L{&sg};
    return stage_eval<DoubleMath>(x.data(), u.data(), t, frac, cfg.c.data(), K, L);
}

// ---------------------------------------------------------------------------

StateVector full_state(const Problem& P, double t, const NlpX& x, double gamma, double thrust, double flap, double sb,
                       double gear) {
    const PathPoint pp = P.route.point_at(x[kS]);
    StateVector X{};
    X[kLat] = pp.position.lat_deg * units::deg;
    X[kLon] = pp.position.lon_deg * units::deg;
    X[kH] = x[kHe];
    X[kTas] = x[kV];
    X[kGamma] = gamma;
    WeatherSample ws;
    P.weather->sample(P.epoch_unix + t, X[kLat], X[kLon], X[kH], ws);
    const double az = pp.azimuth_deg * units::deg;
    const double wc = ws.wind[0] * std::cos(az) - ws.wind[1] * std::sin(az);
    const double crab = std::asin(std::clamp(-wc / std::max(x[kV] * std::cos(gamma), 1.0), -0.9, 0.9));
    X[kPsi] = az + crab;
    X[kMass] = x[kM];
    X[kBank] = 0.0;
    X[kThrust] = thrust;
    X[kFlap] = flap;
    X[kSpoiler] = sb;
    X[kGear] = gear;
    return X;
}

void native_stage(const Problem& P, double t, const NlpX& x, const NlpU& u, double flap, double gear, NativeStage& o) {
    const AircraftModel& ac = P.aircraft;
    const PathPoint pp = P.route.point_at(x[kS]);
    o.azimuth = pp.azimuth_deg * units::deg;
    o.curvature = pp.curvature;
    const double sb = std::clamp(u[kSb], 0.0, 1.0);
    StateVector X = full_state(P, t, x, u[kGammaU], 0.0, flap, sb, gear);
    prepare_stage(t, X, P.epoch_unix, ac, *P.weather, P.model, o.ctx);
    StageContext& c = o.ctx;
    const double tmax = std::max(c.thrust_max, c.thrust_idle);
    o.thrust = c.thrust_idle + std::clamp(u[kEta], 0.0, 1.0) * (tmax - c.thrust_idle);
    c.thrust = o.thrust;
    const double Rd = direction_radius(c.lat, o.azimuth);
    const double along = c.v_ground[0] * std::sin(o.azimuth) + c.v_ground[1] * std::cos(o.azimuth);
    // The coordinated turn that holds the path at this ground speed, as the
    // lateral guidance commands it on an arc: chi-dot = kappa sdot,
    // psi-dot = GS chi-dot / (V cos(crab)), bank = atan(V psi-dot / g).
    const double sdot = along * Rd / (Rd + x[kHe]);
    const double crab = std::max(std::cos(c.psi - c.track), 0.3);
    c.bank = std::atan(o.curvature * sdot * c.air.ground_speed / (c.g * crab));
    // A steady flight-path angle: the same load balance as the dynamics (wind,
    // transport-rate terms and the turn included), gamma-dot = 0.
    o.n = required_load_factor(c, 0.0);
    const AeroForces f = aero_forces(c, ac, o.n);
    o.drag = f.drag;
    bool ood = c.out_of_domain;
    o.fuel_flow = ac.fuel_flow(o.thrust, c.air.pressure_altitude, c.air.mach, c.air.T, &ood);
    o.out_of_domain = ood;
    o.xdot[kS] = sdot;
    o.xdot[kHe] = c.v_ground[2];
    o.xdot[kV] = (o.thrust - f.drag) / c.mass - c.g * std::sin(c.gamma) - c.a_wind_v + c.frame_v;
    o.xdot[kM] = -o.fuel_flow;
}

}  // namespace strangetide::nlp
