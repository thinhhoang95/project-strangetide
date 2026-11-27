#include "strangetide/dynamics.hpp"

#include <algorithm>
#include <cmath>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"
#include "strangetide/units.hpp"

namespace strangetide {

namespace {

double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

}  // namespace

void prepare_stage(double t, const StateVector& x, double epoch_unix, const AircraftModel& ac,
                   const WeatherModel& weather, const ModelOptions& options, StageContext& c) {
    c.t = t;
    c.t_unix = epoch_unix + t;
    c.lat = x[kLat];
    c.lon = x[kLon];
    c.h = x[kH];
    c.V = std::max(x[kTas], 1.0);
    c.gamma = x[kGamma];
    c.psi = x[kPsi];
    c.mass = x[kMass];
    c.bank = x[kBank];
    c.thrust = x[kThrust];
    c.flap = x[kFlap];
    c.spoiler = std::clamp(x[kSpoiler], 0.0, 1.0);
    c.gear = std::clamp(x[kGear], 0.0, 1.0);
    c.out_of_domain = false;

    weather.sample(c.t_unix, c.lat, c.lon, c.h, c.wx);
    const atmosphere::Ambient& amb = c.wx.ambient;

    c.g = phys::g0;
    if (options.gravity_varies_with_height) {
        const double r = phys::r0_geopotential / (phys::r0_geopotential + c.wx.h_msl);
        c.g = phys::g0 * r * r;
    }

    const double sg = std::sin(c.gamma), cg = std::cos(c.gamma);
    const double sp = std::sin(c.psi), cp = std::cos(c.psi);
    c.e_v = {cg * sp, cg * cp, sg};
    c.e_gamma = {-sg * sp, -sg * cp, cg};
    c.e_psi = {cp, -sp, 0.0};
    const Vec3& w = c.wx.wind;
    c.v_ground = {c.V * c.e_v[0] + w[0], c.V * c.e_v[1] + w[1], c.V * c.e_v[2] + w[2]};
    c.track = std::atan2(c.v_ground[0], c.v_ground[1]);

    // Material derivative of the wind along the ground path.
    Vec3 aw = c.wx.dwind_dt;
    for (std::size_t i = 0; i < 3; ++i) aw[i] += dot(c.wx.dwind_dx[i], c.v_ground);
    c.a_wind_v = dot(aw, c.e_v);
    c.a_wind_gamma = dot(aw, c.e_gamma);
    c.a_wind_psi = dot(aw, c.e_psi);

    c.radius_m = geo::meridian_radius(c.lat) + c.h;
    c.radius_n = geo::normal_radius(c.lat) + c.h;
    if (options.earth_frame_terms) {
        const double ve = c.v_ground[0], vn = c.v_ground[1];
        const Vec3 omega = {-vn / c.radius_m, ve / c.radius_n, ve * std::tan(c.lat) / c.radius_n};
        const Vec3 cvec = cross(omega, c.v_ground);
        c.frame_v = -dot(cvec, c.e_v);
        c.frame_gamma = -dot(cvec, c.e_gamma);
        c.frame_psi = -dot(cvec, c.e_psi);
    } else {
        c.frame_v = c.frame_gamma = c.frame_psi = 0.0;
    }

    // Air data in every basis.
    airdata::AirDataState& a = c.air;
    a.p = amb.p;
    a.T = amb.T;
    a.rho = amb.rho;
    a.a = amb.a;
    a.tas = c.V;
    a.mach = c.V / amb.a;
    a.qc = airdata::impact_pressure_from_mach(a.mach, amb.p);
    a.cas = airdata::cas_from_impact_pressure(a.qc);
    a.eas = airdata::eas_from_tas(c.V, amb.rho);
    a.ias = ac.ias_from_cas(a.cas, c.flap);
    a.q = 0.5 * amb.rho * c.V * c.V;
    a.pressure_altitude = atmosphere::pressure_altitude(amb.p);
    a.h_msl = c.wx.h_msl;
    a.ground_speed = std::hypot(c.v_ground[0], c.v_ground[1]);

    bool ood = false;
    c.thrust_max = ac.max_climb_thrust(a.pressure_altitude, a.mach, c.wx.isa_deviation, &ood);
    c.thrust_idle = ac.idle_thrust(a.pressure_altitude, a.mach, &ood);
    c.aero = ac.aero_at(c.flap);
    const double cl_wing_max = c.aero.cl_max + ac.cl_speedbrake * c.spoiler;
    c.n_stall = a.q * ac.wing_area * cl_wing_max / (c.mass * c.g);
    // Raw buffet onset applies to the clean wing only (the table is clean).
    // The wing carries C_L - dC_L,sb (spoiler increment negative), so the clean
    // onset table limits the *wing* coefficient: total onset = onset + dC_L,sb.
    // Approximation: the clean-wing onset applies with spoilers deployed.
    c.n_buffet = c.flap < 1e-6 ? a.q * ac.wing_area *
                                     (ac.buffet_onset_cl(a.mach, &ood) + ac.cl_speedbrake * c.spoiler) /
                                     (c.mass * c.g)
                               : kInf;
    c.out_of_domain = ood;
}

double required_load_factor(const StageContext& c, double gamma_dot) {
    const double cphi = std::max(std::cos(c.bank), 0.1);
    return (c.V * gamma_dot + c.g * std::cos(c.gamma) + c.a_wind_gamma - c.frame_gamma) / (c.g * cphi);
}

AeroForces aero_forces(const StageContext& c, const AircraftModel& ac, double n) {
    AeroForces f;
    const double qs = c.air.q * ac.wing_area;
    f.lift = n * c.mass * c.g;
    f.cl = f.lift / qs;
    // Signed (negative) spoiler lift increment: the wing carries the difference.
    f.cl_wing = f.cl - ac.cl_speedbrake * c.spoiler;
    const double dcl = f.cl_wing - c.aero.cl_at_cd_min;
    const double mcrit = ac.mcrit_0 - ac.mcrit_cl_slope * f.cl_wing;
    const double dm = std::max(0.0, c.air.mach - mcrit);
    f.cd = c.aero.cd_min + c.aero.k_induced * dcl * dcl + ac.wave_drag_factor * dm * dm * dm * dm +
           ac.cd_gear * c.gear + ac.cd_speedbrake * c.spoiler;
    f.drag = qs * f.cd;
    return f;
}

void finish_stage(const StageContext& c, const Controls& u, const AircraftModel& ac, StageOutputs& o) {
    // Lift: required load, then commanded authority and physical availability.
    o.n_required = required_load_factor(c, u.gamma_dot_cmd);
    const double n_hi_cmd = ac.n_cmd_max;
    const double n_lo_cmd = ac.n_cmd_min;
    double n = std::clamp(o.n_required, n_lo_cmd, n_hi_cmd);
    o.command_limited = n != o.n_required;
    o.lift_limited = n > c.n_stall;
    if (o.lift_limited) n = c.n_stall;
    o.n_realized = n;

    const AeroForces f = aero_forces(c, ac, n);
    o.cl = f.cl;
    o.cl_wing = f.cl_wing;
    o.cd = f.cd;
    o.lift = f.lift;
    o.drag = f.drag;

    const double cphi = std::cos(c.bank), sphi = std::sin(c.bank);
    const double cg = std::cos(c.gamma);
    o.v_dot = (c.thrust - f.drag) / c.mass - c.g * std::sin(c.gamma) - c.a_wind_v + c.frame_v;
    o.gamma_dot = (n * c.g * cphi - c.g * cg - c.a_wind_gamma + c.frame_gamma) / c.V;
    o.psi_dot = (n * c.g * sphi - c.a_wind_psi + c.frame_psi) / (c.V * cg);

    // Thrust spool lag toward the clamped command.
    o.thrust_cmd_clamped = std::clamp(u.thrust_cmd, c.thrust_idle, std::max(c.thrust_max, c.thrust_idle));
    const double tau = o.thrust_cmd_clamped > c.thrust ? ac.engines.spool_tau_up : ac.engines.spool_tau_down;
    const double thrust_dot = (o.thrust_cmd_clamped - c.thrust) / tau;

    // Bank response: first-order lag with roll-rate limit.
    const double bank_dot = std::clamp((u.bank_cmd - c.bank) / ac.tau_bank, -ac.roll_rate_max, ac.roll_rate_max);

    bool ood = false;
    o.fuel_flow = ac.fuel_flow(std::max(c.thrust, 0.0), c.air.pressure_altitude, c.air.mach, c.air.T, &ood);

    StateVector& d = o.xdot;
    d[kLat] = c.v_ground[1] / c.radius_m;
    d[kLon] = c.v_ground[0] / (c.radius_n * std::cos(c.lat));
    d[kH] = c.v_ground[2];
    d[kTas] = o.v_dot;
    d[kGamma] = o.gamma_dot;
    d[kPsi] = o.psi_dot;
    d[kMass] = -o.fuel_flow;
    d[kBank] = bank_dot;
    d[kThrust] = thrust_dot;
    d[kFlap] = u.flap_rate;
    d[kSpoiler] = u.spoiler_rate;
    d[kGear] = u.gear_rate;
}

void evaluate_stage(double t, const StateVector& x, const Controls& u, double epoch_unix, const AircraftModel& ac,
                    const WeatherModel& weather, const ModelOptions& options, StageContext& ctx, StageOutputs& out) {
    prepare_stage(t, x, epoch_unix, ac, weather, options, ctx);
    finish_stage(ctx, u, ac, out);
}

}  // namespace strangetide
