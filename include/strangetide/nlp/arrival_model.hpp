#pragma once

// Reduced along-path point-mass model for the sparse multiphase NLP (plan
// milestone 5). The lateral path is the compiled route (fixed); the aircraft
// flies on it with the same aircraft package, atmosphere, air-data relations
// and WeatherModel wind as the 12-state simulator.
//
// States  x = (s, h, V, m):  station along the route (m), ellipsoidal height
//         (m), true airspeed (m/s), mass (kg).
// Controls u = (gamma, eta, sb): air-relative flight-path angle (rad), throttle
//         eta in [0, 1] between idle (0) and max climb (1) thrust, speedbrake.
// Dynamics (time-based; a phase normalizes time to tau in [0, 1]):
//   ds/dt = (sqrt((V cos g)^2 - w_c^2) + w_a) R / (R + h)
//   dh/dt = V sin g + w_u
//   dV/dt = (T - D)/m - g sin g - A_V,   A_V = e_V . DW/Dt
//   dm/dt = -FF(T, Hp, M, T_amb)
// where DW/Dt = dW/dt + (dW/ds) ds/dt + (dW/dh) dh/dt is the material
// derivative of the wind vector along the path and e_V the air-velocity unit
// vector (heading crabbed into the cross wind).
// with T = T_idle + eta (T_max - T_idle), wings-level lift
// n = cos(gamma) + (A_gamma - cos(gamma) GS^2 / (R + h)) / g (gamma-dot = 0),
// w_a / w_c / w_u the along-path / right / up wind, R the normal-section
// radius in the path direction. Configuration (flap, gear) is fixed per phase
// or moves linearly over a fixed-duration transit phase.
//
// Simplifications relative to the 12-state model are listed in
// docs/src/nlp/arrival_model.md; replay (replay.hpp) re-integrates this model
// with the native stage functions (prepare_stage, multilinear tables, exact
// weather samples) so those differences are measured, not assumed.
//
// Everything here is CasADi-free: the stage kernel is a template over a math
// policy and a table-lookup policy, instantiated natively (double, B-spline
// surrogates) here and with casadi::MX in arrival_nlp.cpp.

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "strangetide/nlp/smooth_table.hpp"
#include "strangetide/simulator.hpp"

namespace strangetide::nlp {

enum NlpStateIndex : std::size_t { kS = 0, kHe, kV, kM, kNx };
enum NlpControlIndex : std::size_t { kGammaU = 0, kEta, kSb, kNu };
using NlpX = std::array<double, kNx>;
using NlpU = std::array<double, kNu>;

// Weather surrogate fields on (s, h_ell, t). The wind is fitted as the local
// east/north/up vector (not path-frame components), so turning in a uniform
// wind produces no spurious shear.
enum WeatherField : std::size_t { kLnP = 0, kTemp, kHp, kWEast, kWNorth, kWUp, kFfRatio, kLapse, kWeatherFields };
// Route fields on s: geoid undulation, normal-section radius along the path,
// path azimuth (rad, unwrapped).
enum RouteField : std::size_t { kGeoid = 0, kRadius, kAzimuth, kRouteFields };
// Outputs of the wind-derivative tables (d/ds, d/dh, d/dt of the wind vector).
inline constexpr std::size_t kWindDerivFields = 3;

// Aerodynamic configuration of a phase: detent coefficients at the phase start
// (a) and end (b). A steady phase has a == b; a transit phase interpolates with
// the phase-local travel fraction (tau), exactly as AircraftModel::aero_at does
// between two adjacent detents.
struct PhaseConfig {
    double flap_a = 0, flap_b = 0;
    double gear_a = 0, gear_b = 0;
    bool transit = false;
    // [cd_min_a, cd_min_b, cl0_a, cl0_b, k_a, k_b, gear_a, gear_b, clmax_a, clmax_b, ratio_a, ratio_b]
    std::array<double, 12> c{};
    [[nodiscard]] double flap_at(double frac) const { return flap_a + frac * (flap_b - flap_a); }
    [[nodiscard]] double gear_at(double frac) const { return gear_a + frac * (gear_b - gear_a); }
};
inline constexpr std::size_t kCfgSize = 12;
PhaseConfig make_phase_config(const AircraftModel& ac, double flap_a, double flap_b, double gear_a, double gear_b);

// Aircraft constants used by the stage kernel.
struct ModelConstants {
    double wing_area = 0;
    double engines = 2;
    double cd_gear = 0, cd_speedbrake = 0, cl_speedbrake = 0;
    double mcrit_0 = 0.8, mcrit_cl_slope = 0.1, wave_drag_factor = 20;
};
ModelConstants make_model_constants(const AircraftModel& ac);

// Smooth surrogates for one route / weather / aircraft.
struct SurrogateOptions {
    double ds = 10 * units::nm;          // station spacing on straight legs
    double ds_turn = 1.0 * units::nm;    // on arcs and holding patterns (azimuth changes quickly)
    double h_lo = -600.0, h_hi = 13600.0, dh = 250.0;  // ellipsoidal height grid, m
    double dt = 1800.0;                  // s, weather time grid
    // Aircraft tables: samples of the multilinear interpolant per cell (first
    // build: 4 gives a 0.84 s gate disagreement in replay, 8 gives 0.22 s).
    int table_subdivisions = 8;
};

struct Surrogates {
    // Weather samples identical at every time: the tables are (s, h) only and
    // the time derivative is zero (a gridded forecast keeps (s, h, t)).
    bool time_invariant = false;
    SmoothTable weather;                              // (s, h[, t]) -> kWeatherFields
    SmoothTable weather_ds, weather_dh, weather_dt;   // derivatives of the wind vector (east, north, up)
    SmoothTable route;                                // s -> kRouteFields
    SmoothTable idle, max_climb, fuel_flow, buffet;   // per engine (N), kg/s per engine, C_L
    std::vector<SmoothCheck> checks;                  // table shape checks
    double s_lo = 0, s_hi = 0, t_lo = 0, t_hi = 0, h_lo = 0, h_hi = 0;
    std::vector<double> s_grid;  // the station samples
    // Largest surrogate error against the WeatherModel at off-grid points.
    double max_wind_error = 0, max_temp_error = 0, max_p_rel_error = 0, max_hp_error = 0;
    std::array<double, 3> max_wind_error_at{};  // (s, h, t) of the largest wind error
    std::string note;
};

// Build every surrogate: the weather is sampled through the WeatherModel
// interface along the route (never through a concrete weather type), the
// engine and buffet tables are interpolated by cubic B-splines.
Surrogates build_surrogates(const Problem& problem, double s_lo, double s_hi, double t_lo, double t_hi,
                            const SurrogateOptions& options, Diagnostics& diags);

// ---------------------------------------------------------------------------
// Stage kernel

template <class S>
struct StageEval {
    S sdot, hdot, vdot, mdot;
    S p, temp, rho, a, mach, cas, eas, hp, q, g, gs;
    S cl, cl_wing, cd, drag, thrust, idle, tmax, ff, n;
    S w_along, w_cross, w_up, geoid, h_msl;
    S cl_buffet, cl_max, ratio, gear;
};

// Ideal subsonic pitot relation (airdata.cpp), smooth for M < 1.
template <class M>
typename M::S cas_from_mach_p(const typename M::S& mach, const typename M::S& p) {
    using S = typename M::S;
    const S qc = p * (M::pow(1.0 + 0.2 * mach * mach, S(3.5)) - 1.0);
    return phys::a0 * M::sqrt(5.0 * (M::pow(qc / phys::p0 + 1.0, S(2.0 / 7.0)) - 1.0));
}

// Barometric altitude (m) for an altimeter setting, troposphere branch of the
// standard atmosphere (exact below 11 km, where every QNH datum lies).
template <class M>
typename M::S baro_altitude_tropo(const typename M::S& p, double setting) {
    using S = typename M::S;
    constexpr double L = 0.0065;
    const double expo = L * phys::R_air / phys::g0;
    return phys::T0 / L * (1.0 - M::pow(p / setting, S(expo)));
}

// One evaluation of the reduced model. x: kNx states, u: kNu controls, t:
// elapsed s, frac: configuration travel fraction, cfg: PhaseConfig::c.
// L provides weather(s,h,t,out8), wind_d(dim,s,h,t,out3), route(s,out3),
// idle(hp,M), max_climb(hp,M), fuel_flow(hp,M,T_per_engine), buffet(M).
template <class M, class L>
StageEval<typename M::S> stage_eval(const typename M::S* x, const typename M::S* u, const typename M::S& t,
                                    const typename M::S& frac, const typename M::S* cfg, const ModelConstants& K,
                                    const L& look) {
    using S = typename M::S;
    StageEval<S> o;
    const S& s = x[kS];
    const S& h = x[kHe];
    const S& V = x[kV];
    const S& m = x[kM];
    const S& gam = u[kGammaU];
    const S& eta = u[kEta];
    const S& sb = u[kSb];

    S w[kWeatherFields];
    look.weather(s, h, t, w);
    S r[kRouteFields];
    look.route(s, r);
    o.p = M::exp(w[kLnP]);
    o.temp = w[kTemp];
    o.hp = w[kHp];
    const S sa = M::sin(r[kAzimuth]), ca = M::cos(r[kAzimuth]);
    o.w_along = w[kWEast] * sa + w[kWNorth] * ca;
    o.w_cross = w[kWEast] * ca - w[kWNorth] * sa;  // + to the right of the path
    o.w_up = w[kWUp];
    o.geoid = r[kGeoid];
    o.h_msl = h - o.geoid;
    const S gr = phys::r0_geopotential / (phys::r0_geopotential + o.h_msl);
    o.g = phys::g0 * gr * gr;
    o.rho = o.p / (phys::R_air * o.temp);
    o.a = M::sqrt(phys::kappa * phys::R_air * o.temp);
    o.mach = V / o.a;
    o.q = 0.5 * o.rho * V * V;
    o.eas = V * M::sqrt(o.rho / phys::rho0);
    o.cas = cas_from_mach_p<M>(o.mach, o.p);

    const S cg = M::cos(gam), sg = M::sin(gam);
    const S vh = V * cg;
    // Crab: the air-velocity heading psi = azimuth + delta cancels the cross wind.
    const S sd = -o.w_cross / vh;
    const S cd = M::sqrt(1.0 - sd * sd);
    o.gs = vh * cd + o.w_along;
    o.sdot = o.gs * r[kRadius] / (r[kRadius] + h);
    o.hdot = V * sg + o.w_up;

    // Material derivative of the wind vector along the path, projected on the
    // air-velocity direction e_V = (cos g sin psi, cos g cos psi, sin g).
    S ds[kWindDerivFields], dh[kWindDerivFields], dt[kWindDerivFields];
    look.wind_d(0, s, h, t, ds);
    look.wind_d(1, s, h, t, dh);
    look.wind_d(2, s, h, t, dt);
    S dw[kWindDerivFields];
    for (std::size_t i = 0; i < kWindDerivFields; ++i) dw[i] = ds[i] * o.sdot + dh[i] * o.hdot + dt[i];
    const S spsi = sa * cd + ca * sd, cpsi = ca * cd - sa * sd;
    const S a_v = cg * (spsi * dw[0] + cpsi * dw[1]) + sg * dw[2];

    // Configuration (linear between the phase's two detents).
    auto lerp = [&](std::size_t i) { return cfg[i] + frac * (cfg[i + 1] - cfg[i]); };
    const S cd_min = lerp(0), cl0 = lerp(2), kind = lerp(4);
    o.gear = lerp(6);
    o.cl_max = lerp(8);
    o.ratio = lerp(10);

    // Wings-level load factor for gamma-dot = 0, as required_load_factor():
    // n = cos g + (A_gamma - c_gamma) / g, with the wind-shear projection on
    // e_gamma and the transport-rate (centrifugal) relief of the local-level
    // frame, c_gamma = cos g GS^2 / (R + h).
    const S a_g = -sg * (spsi * dw[0] + cpsi * dw[1]) + cg * dw[2];
    o.n = cg + (a_g - cg * o.gs * o.gs / (r[kRadius] + h)) / o.g;
    const S qs = o.q * K.wing_area;
    o.cl = o.n * m * o.g / qs;
    o.cl_wing = o.cl - K.cl_speedbrake * sb;
    const S dcl = o.cl_wing - cl0;
    const S dm = o.mach - (K.mcrit_0 - K.mcrit_cl_slope * o.cl_wing);
    const S wave = M::if_positive(dm, dm * dm * dm * dm, S(0.0));
    o.cd = cd_min + kind * dcl * dcl + K.wave_drag_factor * wave + K.cd_gear * o.gear + K.cd_speedbrake * sb;
    o.drag = qs * o.cd;

    o.idle = K.engines * look.idle(o.hp, o.mach);
    o.tmax = K.engines * look.max_climb(o.hp, o.mach) * w[kLapse];
    o.thrust = o.idle + eta * (o.tmax - o.idle);
    o.ff = K.engines * look.fuel_flow(o.hp, o.mach, o.thrust / K.engines) * w[kFfRatio];
    o.cl_buffet = look.buffet(o.mach);

    o.vdot = (o.thrust - o.drag) / m - o.g * sg - a_v;
    o.mdot = -o.ff;
    return o;
}

// Native math policy.
struct DoubleMath {
    using S = double;
    static double sqrt(double v) { return std::sqrt(v); }
    static double exp(double v) { return std::exp(v); }
    static double sin(double v) { return std::sin(v); }
    static double cos(double v) { return std::cos(v); }
    static double pow(double a, double b) { return std::pow(a, b); }
    static double if_positive(double c, double a, double b) { return c > 0 ? a : b; }
};

// Native evaluation of the smooth model (the CasADi function's twin).
struct SmoothLookup {
    const Surrogates* sg = nullptr;
    void weather(double s, double h, double t, double* out) const;
    void wind_d(int dim, double s, double h, double t, double* out) const;
    void route(double s, double* out) const;
    double idle(double hp, double mach) const;
    double max_climb(double hp, double mach) const;
    double fuel_flow(double hp, double mach, double tpe) const;
    double buffet(double mach) const;
};

StageEval<double> smooth_stage(const Surrogates& sg, const ModelConstants& K, const NlpX& x, const NlpU& u, double t,
                               double frac, const PhaseConfig& cfg);

// ---------------------------------------------------------------------------
// Native stage: the reduced model evaluated with the simulator's own stage
// functions (prepare_stage / aero_forces / fuel_flow, multilinear tables,
// WeatherModel samples with their gradients, transport-rate terms).

struct NativeStage {
    NlpX xdot{};
    StageContext ctx;
    double azimuth = 0;     // path azimuth, rad
    double curvature = 0;   // path curvature, 1/m
    double n = 1;           // realized load factor (wings level, gamma-dot = 0)
    double drag = 0, thrust = 0, fuel_flow = 0;
    bool out_of_domain = false;
};

void native_stage(const Problem& problem, double t, const NlpX& x, const NlpU& u, double flap, double gear,
                  NativeStage& out);

// 12-state vector of a reduced state (position on the path, heading crabbed
// into the wind, bank 0, thrust T).
StateVector full_state(const Problem& problem, double t, const NlpX& x, double gamma, double thrust, double flap,
                       double sb, double gear);

}  // namespace strangetide::nlp
