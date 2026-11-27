#pragma once

// Point-mass dynamics with twelve continuous states:
//   position   lat, lon (rad, geodetic; lon unwrapped), h (m, ellipsoidal)
//   velocity   V (TAS, m/s), gamma (air-relative flight-path angle), psi (air-velocity azimuth)
//   mass       m (kg)
//   responses  bank phi (rad), thrust T (N total, spool state)
//   config     flap (detent units), spoiler (0..1), gear (0 up .. 1 down)
//
// With e_V, e_gamma, e_psi the air-velocity, climb and right-horizontal unit
// vectors, v_g = V e_V + W and A_W = dW/dt + (v_g . grad) W projected on them:
//
//   dV/dt            = (T - D)/m - g sin(gamma) - A_V     + c_V
//   V dgamma/dt      = n g cos(phi) - g cos(gamma) - A_g  + c_g
//   V cos(gamma) dpsi/dt = n g sin(phi) - A_psi           + c_psi
//
// where c = -omega x v_g is the transport-rate term of the local-level frame on
// the ellipsoid (option earth_frame_terms; zero gives the flat local-tangent
// model of the plan's fixtures). Earth rotation (Coriolis) is neglected.
//
// One force balance: guidance commands dgamma/dt; the required load
// n_req = (V gamma_dot + g cos(gamma) + A_g - c_g) / (g cos(phi)) is clipped to
// the commanded and lift-available limits, and the *realized* n is used for
// C_L, induced drag and both rate equations.
//
// Actuators move at constant physical rates supplied by the event driver; the
// integrator step never sets a response time.

#include <array>

#include "strangetide/aircraft.hpp"
#include "strangetide/airdata.hpp"
#include "strangetide/weather.hpp"

namespace strangetide {

enum StateIndex : std::size_t {
    kLat = 0,
    kLon,
    kH,
    kTas,
    kGamma,
    kPsi,
    kMass,
    kBank,
    kThrust,
    kFlap,
    kSpoiler,
    kGear,
    kStateSize
};
using StateVector = std::array<double, kStateSize>;

struct Controls {
    double gamma_dot_cmd = 0;  // rad/s
    double bank_cmd = 0;       // rad
    double thrust_cmd = 0;     // N total
    double flap_rate = 0;      // detent units per s (constant within a step)
    double spoiler_rate = 0;   // 1/s
    double gear_rate = 0;      // 1/s
};

struct ModelOptions {
    bool earth_frame_terms = true;
    bool gravity_varies_with_height = true;
};

// Everything that depends on (t, x) only, computed once per integrator stage
// and shared by guidance and the right-hand side.
struct StageContext {
    double t = 0;       // elapsed s from the epoch
    double t_unix = 0;  // absolute time used for weather
    WeatherSample wx;
    airdata::AirDataState air;
    double g = 0;
    double lat = 0, lon = 0, h = 0, V = 0, gamma = 0, psi = 0, mass = 0, bank = 0;
    double flap = 0, spoiler = 0, gear = 0, thrust = 0;
    Vec3 e_v{}, e_gamma{}, e_psi{};
    Vec3 v_ground{};    // ENU m/s
    double track = 0;   // ground-track azimuth, rad
    double a_wind_v = 0, a_wind_gamma = 0, a_wind_psi = 0;  // projections of A_W
    double frame_v = 0, frame_gamma = 0, frame_psi = 0;     // projections of -omega x v_g
    double radius_m = 0, radius_n = 0;  // meridian and normal radii of curvature plus h
    double thrust_max = 0, thrust_idle = 0;  // total available now
    AircraftModel::AeroCoeffs aero{};
    double n_stall = 0;   // load factor at which the wing reaches C_Lmax
    double n_buffet = 0;  // raw buffet-onset load factor (clean); kInf when not applicable
    bool out_of_domain = false;
};

struct StageOutputs {
    StateVector xdot{};
    double n_required = 0;
    double n_realized = 0;
    bool lift_limited = false;     // physical lift limit (C_Lmax) bound the command
    bool command_limited = false;  // commanded load-factor authority bound the command
    double cl = 0, cl_wing = 0, cd = 0, lift = 0, drag = 0;
    double thrust_cmd_clamped = 0;
    double fuel_flow = 0;          // total kg/s
    double v_dot = 0, gamma_dot = 0, psi_dot = 0;
};

void prepare_stage(double t, const StateVector& x, double epoch_unix, const AircraftModel& ac,
                   const WeatherModel& weather, const ModelOptions& options, StageContext& ctx);

// Load factor that realizes gamma_dot at the context state (no limits applied).
double required_load_factor(const StageContext& ctx, double gamma_dot);

struct AeroForces {
    double cl = 0, cl_wing = 0, cd = 0, lift = 0, drag = 0;
};
// Aerodynamic forces at load factor n in the context's configuration.
AeroForces aero_forces(const StageContext& ctx, const AircraftModel& ac, double n);

void finish_stage(const StageContext& ctx, const Controls& u, const AircraftModel& ac, StageOutputs& out);

// Convenience: prepare + finish.
void evaluate_stage(double t, const StateVector& x, const Controls& u, double epoch_unix, const AircraftModel& ac,
                    const WeatherModel& weather, const ModelOptions& options, StageContext& ctx, StageOutputs& out);

}  // namespace strangetide
