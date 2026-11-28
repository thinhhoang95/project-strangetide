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

ModelConstants make_model_constants(const AircraftModel& ac) {
    ModelConstants k;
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
// spacing growing linearly away from the fine regions.
std::vector<double> station_grid(const CompiledRoute& route, double s_lo, double s_hi, const SurrogateOptions& o) {
    std::vector<std::pair<double, double>> fine;
    for (const RouteSegment& seg : route.segments()) {
        if (seg.kind == SegmentKind::Arc || seg.role.rfind("hold", 0) == 0) {
            fine.emplace_back(seg.s_start - 2 * units::nm, seg.s_end + 2 * units::nm);
        }
    }
    auto spacing = [&](double s) {
        double dist = 1e300;
        for (const auto& [a, b] : fine) {
            if (s >= a && s <= b) return o.ds_turn;
            dist = std::min(dist, s < a ? a - s : s - b);
        }
        return std::min(o.ds, o.ds_turn + 0.5 * dist);
    };
    std::vector<double> g{s_lo};
    while (g.back() < s_hi) {
        const double next = g.back() + spacing(g.back());
        if (next >= s_hi - 0.3 * spacing(g.back())) {
            g.push_back(s_hi);
            break;
        }
        g.push_back(next);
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

}  // namespace

Surrogates build_surrogates(const Problem& P, double s_lo, double s_hi, double t_lo, double t_hi,
                            const SurrogateOptions& o, Diagnostics& diags) {
    Surrogates sg;
    const double L = P.route.length();
    s_lo = std::max(0.0, s_lo);
    s_hi = std::min(L, s_hi);
    const std::vector<double> sgrid = station_grid(P.route, s_lo, s_hi, o);
    const std::vector<double> hgrid = uniform_grid(o.h_lo, o.h_hi, o.dh, 4);
    const std::vector<double> tgrid = uniform_grid(t_lo, t_hi, o.dt, 2);
    sg.s_lo = sgrid.front();
    sg.s_hi = sgrid.back();
    sg.s_grid = sgrid;
    sg.h_lo = hgrid.front();
    sg.h_hi = hgrid.back();
    sg.t_lo = tgrid.front();
    sg.t_hi = tgrid.back();

    std::vector<PathPoint> pts(sgrid.size());
    for (std::size_t i = 0; i < sgrid.size(); ++i) pts[i] = P.route.point_at(sgrid[i]);

    std::vector<double> wv;
    wv.reserve(sgrid.size() * hgrid.size() * tgrid.size() * kWeatherFields);
    std::vector<double> rv;
    for (std::size_t i = 0; i < sgrid.size(); ++i) {
        for (double h : hgrid) {
            for (double t : tgrid) {
                const WeatherPoint w = sample_weather(P, pts[i], h, t);
                wv.insert(wv.end(), w.f, w.f + kWeatherFields);
            }
        }
        const WeatherPoint w0 = sample_weather(P, pts[i], 0.0, tgrid.front());
        rv.push_back(w0.geoid);
        rv.push_back(direction_radius(pts[i].position.lat_deg * units::deg, pts[i].azimuth_deg * units::deg));
        rv.push_back(pts[i].azimuth_deg * units::deg);
    }
    // Azimuth unwrapped along the route (continuous through every turn).
    for (std::size_t i = 1; i < sgrid.size(); ++i) {
        double& az = rv[i * kRouteFields + kAzimuth];
        const double prev = rv[(i - 1) * kRouteFields + kAzimuth];
        az = prev + geo::wrap_pi(az - prev);
    }
    // Time-invariant weather (every time sample equal): fit (s, h) only.
    {
        const std::size_t nt = tgrid.size();
        bool same = true;
        for (std::size_t b = 0; b + kWeatherFields * nt <= wv.size() && same; b += kWeatherFields * nt) {
            for (std::size_t j = 1; j < nt && same; ++j) {
                for (std::size_t f = 0; f < kWeatherFields; ++f) {
                    if (wv[b + j * kWeatherFields + f] != wv[b + f]) {
                        same = false;
                        break;
                    }
                }
            }
        }
        sg.time_invariant = same;
        if (same) {
            std::vector<double> w2;
            w2.reserve(wv.size() / nt);
            for (std::size_t b = 0; b < wv.size(); b += kWeatherFields * nt) {
                for (std::size_t f = 0; f < kWeatherFields; ++f) w2.push_back(wv[b + f]);
            }
            wv = std::move(w2);
        }
    }
    const std::vector<int> wind = {static_cast<int>(kWEast), static_cast<int>(kWNorth), static_cast<int>(kWUp)};
    if (sg.time_invariant) {
        sg.weather = SmoothTable::fit("weather", {sgrid, hgrid}, wv, static_cast<int>(kWeatherFields));
        sg.weather_ds = sg.weather.derivative(0).select_outputs(wind);
        sg.weather_dh = sg.weather.derivative(1).select_outputs(wind);
    } else {
        sg.weather = SmoothTable::fit("weather", {sgrid, hgrid, tgrid}, wv, static_cast<int>(kWeatherFields));
        sg.weather_ds = sg.weather.derivative(0).select_outputs(wind);
        sg.weather_dh = sg.weather.derivative(1).select_outputs(wind);
        sg.weather_dt = sg.weather.derivative(2).select_outputs(wind);
    }
    sg.route = SmoothTable::fit("route", {sgrid}, rv, static_cast<int>(kRouteFields));

    // Off-grid check against the WeatherModel (cell midpoints, a subset).
    {
        // Every station cell (an ill-fitted cell anywhere along the route shows up here).
        for (std::size_t i = 0; i + 1 < sgrid.size(); ++i) {
            const double s = 0.5 * (sgrid[i] + sgrid[i + 1]);
            const PathPoint pp = P.route.point_at(s);
            for (std::size_t j = 0; j + 1 < hgrid.size(); j += 3) {
                const double h = 0.5 * (hgrid[j] + hgrid[j + 1]);
                const double t = 0.5 * (tgrid[0] + tgrid[1]);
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
    sg.checks.push_back(check_surrogate(sg.idle, ac.engines.idle_thrust, -1, true, 4, &diags));
    sg.checks.push_back(check_surrogate(sg.max_climb, ac.engines.max_climb_thrust, -1, true, 4, &diags));
    sg.checks.push_back(check_surrogate(sg.fuel_flow, ac.engines.fuel_flow, 2, false, 3, &diags));
    sg.checks.push_back(check_surrogate(sg.buffet, ac.buffet_onset_cl, -1, true, 8, &diags));

    std::ostringstream os;
    os << "weather surrogate " << sgrid.size() << " x " << hgrid.size() << " x " << tgrid.size()
       << " (s, h, t) samples" << (sg.time_invariant ? " (time-invariant: fitted on (s, h))" : "")
       << "; off-grid error: wind " << sg.max_wind_error << " m/s (at s "
       << sg.max_wind_error_at[0] / units::nm << " NM, h " << sg.max_wind_error_at[1] << " m), T " << sg.max_temp_error
       << " K, p " << 100 * sg.max_p_rel_error << " %, Hp " << sg.max_hp_error << " m";
    sg.note = os.str();
    return sg;
}

// ---------------------------------------------------------------------------

void SmoothLookup::weather(double s, double h, double t, double* out) const {
    const double x[3] = {s, h, t};
    sg->weather.eval(std::span<const double>(x, sg->time_invariant ? 2 : 3), std::span<double>(out, kWeatherFields));
}

void SmoothLookup::wind_d(int dim, double s, double h, double t, double* out) const {
    const double x[3] = {s, h, t};
    if (dim == 2 && sg->time_invariant) {
        for (std::size_t i = 0; i < kWindDerivFields; ++i) out[i] = 0.0;
        return;
    }
    const SmoothTable& tb = dim == 0 ? sg->weather_ds : dim == 1 ? sg->weather_dh : sg->weather_dt;
    tb.eval(std::span<const double>(x, sg->time_invariant ? 2 : 3), std::span<double>(out, kWindDerivFields));
}

void SmoothLookup::route(double s, double* out) const {
    const double x[1] = {s};
    sg->route.eval(x, std::span<double>(out, kRouteFields));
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
    // Wings level and a steady flight-path angle: the same load balance as the
    // dynamics (wind and transport-rate terms included), gamma-dot = 0.
    o.n = required_load_factor(c, 0.0);
    const AeroForces f = aero_forces(c, ac, o.n);
    o.drag = f.drag;
    bool ood = c.out_of_domain;
    o.fuel_flow = ac.fuel_flow(o.thrust, c.air.pressure_altitude, c.air.mach, c.air.T, &ood);
    o.out_of_domain = ood;
    const double Rd = direction_radius(c.lat, o.azimuth);
    const double along = c.v_ground[0] * std::sin(o.azimuth) + c.v_ground[1] * std::cos(o.azimuth);
    o.xdot[kS] = along * Rd / (Rd + x[kHe]);
    o.xdot[kHe] = c.v_ground[2];
    o.xdot[kV] = (o.thrust - f.drag) / c.mass - c.g * std::sin(c.gamma) - c.a_wind_v + c.frame_v;
    o.xdot[kM] = -o.fuel_flow;
}

}  // namespace strangetide::nlp
