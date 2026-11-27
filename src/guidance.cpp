#include "strangetide/guidance.hpp"

#include <algorithm>
#include <cmath>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"

namespace strangetide {

std::string_view to_string(VerticalMode mode) {
    switch (mode) {
        case VerticalMode::Climb: return "CLIMB";
        case VerticalMode::Cruise: return "CRUISE";
        case VerticalMode::Descent: return "DESCENT";
        case VerticalMode::AltitudeHold: return "ALT_HOLD";
        case VerticalMode::Path: return "PATH";
    }
    return "?";
}

std::string_view to_string(DescentMode mode) { return mode == DescentMode::Path ? "path" : "speed"; }

std::string describe(const ConfigSequence& sequence, const AircraftModel& ac) {
    std::string s;
    for (const ConfigStep& step : sequence) {
        if (!s.empty()) s += '>';
        switch (step.kind) {
            case ConfigStep::Kind::Flap: {
                const std::string name = step.detent >= 0 && step.detent < ac.detent_count()
                                             ? ac.flaps[static_cast<std::size_t>(step.detent)].name
                                             : std::to_string(step.detent);
                const bool numeric = !name.empty() && name.find_first_not_of("0123456789") == std::string::npos;
                s += numeric ? "F" + name : name;
                break;
            }
            case ConfigStep::Kind::GearDown: s += "GEAR"; break;
            case ConfigStep::Kind::SpeedbrakeExtend: s += "SB+"; break;
            case ConfigStep::Kind::SpeedbrakeRetract: s += "SB-"; break;
        }
    }
    return s;
}

double altitude_in_datum(const StageContext& ctx, AltitudeDatum datum, double altimeter_setting) {
    switch (datum) {
        case AltitudeDatum::PressureAltitude: return ctx.air.pressure_altitude;
        case AltitudeDatum::Qnh: return atmosphere::baro_altitude(ctx.air.p, altimeter_setting);
        case AltitudeDatum::Msl: return ctx.air.h_msl;
        case AltitudeDatum::Ellipsoidal: return ctx.h;
    }
    return ctx.air.h_msl;
}

double datum_rate_factor(const StageContext& ctx, AltitudeDatum datum, double altimeter_setting) {
    // dH/dz = (rho g) / (rho_ref(H) g0) = (T_isa(H) / T) (g / g0), with H the
    // indicated altitude in the datum's reference atmosphere.
    if (datum == AltitudeDatum::PressureAltitude) {
        return atmosphere::isa_temperature(ctx.air.pressure_altitude) / ctx.air.T * (ctx.g / phys::g0);
    }
    if (datum == AltitudeDatum::Qnh) {
        const double h = atmosphere::baro_altitude(ctx.air.p, altimeter_setting);
        return atmosphere::isa_temperature(h) / ctx.air.T * (ctx.g / phys::g0);
    }
    return 1.0;
}

double to_cas(const StageContext& ctx, const AircraftModel& ac, double value, airdata::SpeedBasis basis) {
    using airdata::SpeedBasis;
    switch (basis) {
        case SpeedBasis::IAS: return ac.cas_from_ias(value, ctx.flap);
        case SpeedBasis::CAS: return value;
        case SpeedBasis::EAS:
            return airdata::cas_from_tas(airdata::tas_from_eas(value, ctx.air.rho), ctx.air.p, ctx.air.T);
        case SpeedBasis::Mach: return airdata::cas_from_mach(value, ctx.air.p);
        case SpeedBasis::TAS: return airdata::cas_from_tas(value, ctx.air.p, ctx.air.T);
        case SpeedBasis::GroundSpeed: {
            // Through the current wind triangle: the TAS that gives this ground speed now.
            const double tas = std::max(1.0, value - (ctx.air.ground_speed - ctx.V));
            return airdata::cas_from_tas(tas, ctx.air.p, ctx.air.T);
        }
    }
    return value;
}

double min_operating_cas(const StageContext& ctx, const AircraftModel& ac) {
    const double vs_eas = ac.stall_eas(ctx.mass, ctx.flap, 1.0);
    const double vmin_eas = ctx.aero.min_speed_ratio * vs_eas;
    return airdata::cas_from_tas(airdata::tas_from_eas(vmin_eas, ctx.air.rho), ctx.air.p, ctx.air.T);
}

double min_clean_cas(const StageContext& ctx, const AircraftModel& ac) {
    if (ac.flaps.empty()) return 0.0;
    const double vmin_eas = ac.flaps.front().min_speed_ratio * ac.stall_eas(ctx.mass, 0.0, 1.0);
    return airdata::cas_from_tas(airdata::tas_from_eas(vmin_eas, ctx.air.rho), ctx.air.p, ctx.air.T);
}

double effective_speed_limit_cas(const StageContext& ctx, const AircraftModel& ac, const ProfileParams& prof) {
    if (prof.speed_limit_ias <= 0) return kInf;
    return std::max(to_cas(ctx, ac, prof.speed_limit_ias, airdata::SpeedBasis::IAS),
                    min_clean_cas(ctx, ac) + 10.0 * units::kt);
}

double speed_target_cas(const StageContext& ctx, double station, const GuidanceState& gs, const GuidanceInputs& in) {
    const AircraftModel& ac = *in.aircraft;
    const ProfileParams& prof = *in.profile;
    const double p = ctx.air.p;
    double target = 0;
    if (!gs.descent_started) {
        // Climb schedule while climbing and while levelled at a climb constraint.
        const bool climbing = gs.mode == VerticalMode::Climb || gs.mode == VerticalMode::AltitudeHold;
        // Cruise holds Mach above the crossover; below it the CAS schedule caps the
        // speed (a low-altitude cruise at M0.78 would otherwise run to VMO).
        target = climbing ? std::min(prof.climb_cas, airdata::cas_from_mach(prof.climb_mach, p))
                          : std::min(airdata::cas_from_mach(prof.cruise_mach, p),
                                     std::max(prof.climb_cas, prof.descent_cas));
    } else {
        target = std::min(prof.descent_cas, airdata::cas_from_mach(prof.descent_mach, p));
        // On the VNAV path its planned speed is the schedule: the descent schedule with
        // the path's deceleration segments (and the deceleration from a faster cruise
        // speed planned into the TOD).
        if (gs.mode == VerticalMode::Path && in.path && in.path->valid()) target = in.path->cas_at(station);
    }

    if (gs.decel_started && in.sequence) {
        const ConfigSequence& seq = *in.sequence;
        std::size_t k = gs.next_config_step;
        // On the VNAV path the planned deceleration (the path's speed) is the target;
        // each step still waits for its permission speed.
        if (gs.mode == VerticalMode::Path && in.path && in.path->valid()) k = seq.size();
        for (; k < seq.size(); ++k) {
            const ConfigStep& step = seq[k];
            if (step.kind == ConfigStep::Kind::Flap) {
                const SpeedPlacard& vfe = ac.flaps[static_cast<std::size_t>(step.detent)].vfe;
                target = std::min(target, to_cas(ctx, ac, vfe.value, vfe.basis) - prof.placard_margin);
                break;
            }
            if (step.kind == ConfigStep::Kind::GearDown) {
                target = std::min(target, to_cas(ctx, ac, ac.vlo_extend.value, ac.vlo_extend.basis) -
                                              prof.placard_margin);
                break;
            }
        }
        if (gs.next_config_step >= seq.size()) {
            target = std::min(target, to_cas(ctx, ac, prof.approach_ias, airdata::SpeedBasis::IAS));
        }
    }

    // Placards of the configuration already out (e.g. a start with flaps or gear
    // extended, before the deceleration schedule has begun).
    if (ctx.flap > 1e-9) {
        const SpeedPlacard& vfe = ac.vfe_for_position(ctx.flap);
        if (vfe.active()) target = std::min(target, to_cas(ctx, ac, vfe.value, vfe.basis) - prof.placard_margin);
    }
    if (ctx.gear > 1e-9 && ac.vle.active()) {
        target = std::min(target, to_cas(ctx, ac, ac.vle.value, ac.vle.basis) - prof.placard_margin);
    }

    // Procedure speed limit of the current segment (e.g. maximum holding speed).
    if (in.route) {
        const RouteSegment& seg = in.route->segments()[static_cast<std::size_t>(in.route->segment_at(station))];
        if (seg.speed_limit_ias < 1e100) {
            target = std::min(target, to_cas(ctx, ac, seg.speed_limit_ias - 5.0 * units::kt, airdata::SpeedBasis::IAS));
        }
    }

    for (const GuidanceState::SpeedCap& cap : gs.persistent_caps) {
        const SpeedBound b = cap.at(p);
        target = std::min(target, to_cas(ctx, ac, b.value, b.basis) - 2.0 * units::kt);
    }

    // Plan decelerations so speed restrictions ahead are met at their crossings.
    // The planned rate `a` is a TAS deceleration in time (kept below the law's
    // limit); in CAS it is a * CAS/TAS, and along the ground dV/ds = rate / GS.
    // The profile ends one tracking time-constant early so the lag is absorbed.
    const double gspeed = std::max(ctx.air.ground_speed, 30.0);
    const double cas_rate = in.gains.speed_constraint_decel * ctx.air.cas / std::max(ctx.V, 30.0);
    const double lead = gspeed / in.gains.k_speed;
    for (const SpeedConstraintAhead& c : in.speed_constraints) {
        if (c.station < station - 1.0) continue;
        const auto upper = c.window.upper_at(p);  // CAS below the crossover, Mach above
        if (!upper) continue;
        // An AT restriction aims at its value; a box aims 3 kt inside its top.
        const double inside = c.window.form() == ConstraintForm::At ? 0.0 : 3.0 * units::kt;
        const double vlim = to_cas(ctx, ac, upper->value, upper->basis) - inside;
        const double dist = std::max(0.0, c.station - station - lead);
        target = std::min(target, vlim + cas_rate * dist / gspeed);
    }

    // Never target below the minimum operating speed of the actual configuration:
    // slower speeds are reachable only by extending (the deceleration schedule).
    target = std::max(target, min_operating_cas(ctx, ac) + 3.0 * units::kt);

    if (prof.speed_limit_ias > 0) {
        // Descending: decelerate before reaching the limit altitude. Climbing or
        // level: hold the limit until above it.
        const double h_qnh = atmosphere::baro_altitude(p, in.qnh);
        // On the VNAV path the deceleration is a path segment ending 1000 ft above the limit altitude.
        const double band = gs.descent_started ? (gs.mode == VerticalMode::Path ? 1000.0 : 3000.0) * units::ft : 0.0;
        if (h_qnh < prof.speed_limit_altitude + band) {
            // max(250 kt, Vmin clean + 10 kt); the target stays 5 kt inside it and
            // never below the configuration's minimum speed floor.
            target = std::min(target, std::max(effective_speed_limit_cas(ctx, ac, prof) - 5.0 * units::kt,
                                               min_operating_cas(ctx, ac) + 3.0 * units::kt));
        }
    }

    target = std::min(target, to_cas(ctx, ac, ac.vmo.value, ac.vmo.basis) - 5.0 * units::kt);
    target = std::min(target, airdata::cas_from_mach(ac.mmo.value - 0.01, p));

    // A minimum speed at the next restriction (within 20 NM): aim 1 kt inside it
    // when every maximum in force allows that (without the tracking buffers the
    // maxima use otherwise), so a narrow feasible band stays reachable.
    for (const SpeedConstraintAhead& c : in.speed_constraints) {
        if (c.station < station - 1.0) continue;
        if (c.station - station > 20 * units::nm) break;
        const auto lo = c.window.lower_at(p);
        if (!lo) break;
        double cap = std::min(to_cas(ctx, ac, ac.vmo.value, ac.vmo.basis) - 1.0 * units::kt,
                              airdata::cas_from_mach(ac.mmo.value - 0.002, p));
        if (const auto up = c.window.upper_at(p)) cap = std::min(cap, to_cas(ctx, ac, up->value, up->basis) - 0.5 * units::kt);
        for (const GuidanceState::SpeedCap& cp : gs.persistent_caps) {
            const SpeedBound b = cp.at(p);
            cap = std::min(cap, to_cas(ctx, ac, b.value, b.basis) - 0.5 * units::kt);
        }
        if (prof.speed_limit_ias > 0 && atmosphere::baro_altitude(p, in.qnh) < prof.speed_limit_altitude) {
            cap = std::min(cap, effective_speed_limit_cas(ctx, ac, prof) - 0.5 * units::kt);
        }
        if (in.route) {
            const RouteSegment& seg = in.route->segments()[static_cast<std::size_t>(in.route->segment_at(station))];
            if (seg.speed_limit_ias < 1e100) cap = std::min(cap, to_cas(ctx, ac, seg.speed_limit_ias, airdata::SpeedBasis::IAS));
        }
        target = std::max(target, std::min(to_cas(ctx, ac, lo->value, lo->basis) + 1.0 * units::kt, cap));
        break;
    }
    return target;
}

double path_anticipation_time(const StageContext& ctx, const AircraftModel& ac) {
    const double gamma_rate = std::max(0.05, 1.0 - ac.n_cmd_min) * ctx.g / std::max(ctx.V, 30.0);
    return 0.5 * ac.tau_gamma + 0.5 * (3.0 * units::deg) / gamma_rate;
}

SpeedBand path_speed_band(const StageContext& ctx, double station, const GuidanceState& gs, const GuidanceInputs& in,
                          double target) {
    const AircraftModel& ac = *in.aircraft;
    const ProfileParams& prof = *in.profile;
    const double p = ctx.air.p;
    const double kt = units::kt;
    // Tightest maximum in force, without the target's tracking buffers.
    double cap = std::min(to_cas(ctx, ac, ac.vmo.value, ac.vmo.basis) - 1.0 * kt,
                          airdata::cas_from_mach(ac.mmo.value - 0.005, p));
    if (ctx.flap > 1e-9) {
        const SpeedPlacard& vfe = ac.vfe_for_position(ctx.flap);
        if (vfe.active()) cap = std::min(cap, to_cas(ctx, ac, vfe.value, vfe.basis) - 1.0 * kt);
    }
    if (ctx.gear > 1e-9 && ac.vle.active()) cap = std::min(cap, to_cas(ctx, ac, ac.vle.value, ac.vle.basis) - 1.0 * kt);
    if (in.route) {
        const RouteSegment& seg = in.route->segments()[static_cast<std::size_t>(in.route->segment_at(station))];
        if (seg.speed_limit_ias < 1e100) cap = std::min(cap, to_cas(ctx, ac, seg.speed_limit_ias, airdata::SpeedBasis::IAS) - 1.0 * kt);
    }
    for (const GuidanceState::SpeedCap& c : gs.persistent_caps) {
        const SpeedBound b = c.at(p);
        cap = std::min(cap, to_cas(ctx, ac, b.value, b.basis) - 1.0 * kt);
    }
    if (prof.speed_limit_ias > 0 && atmosphere::baro_altitude(p, in.qnh) < prof.speed_limit_altitude) {
        cap = std::min(cap, effective_speed_limit_cas(ctx, ac, prof) - 1.0 * kt);
    }
    // Restrictions ahead: their bound plus the deceleration still possible to it.
    const double gspeed = std::max(ctx.air.ground_speed, 30.0);
    const double cas_rate = in.gains.speed_constraint_decel * ctx.air.cas / std::max(ctx.V, 30.0);
    double floor = min_operating_cas(ctx, ac) + 3.0 * kt;
    for (const SpeedConstraintAhead& c : in.speed_constraints) {
        if (c.station < station - 1.0) continue;
        if (const auto up = c.window.upper_at(p)) {
            const double dist = std::max(0.0, c.station - station);
            cap = std::min(cap, to_cas(ctx, ac, up->value, up->basis) - 0.5 * kt + cas_rate * dist / gspeed);
        }
    }
    for (const SpeedConstraintAhead& c : in.speed_constraints) {
        if (c.station < station - 1.0) continue;
        if (c.station - station > 20 * units::nm) break;
        if (const auto lo = c.window.lower_at(p)) floor = std::max(floor, to_cas(ctx, ac, lo->value, lo->basis) + 0.5 * kt);
        break;
    }
    SpeedBand b;
    b.ceiling = cap;
    b.high = std::clamp(cap - target, 0.0, prof.path_speed_band);
    b.low = std::clamp(target - floor, 0.0, prof.path_speed_band);
    return b;
}

void compute_guidance(const StageContext& ctx, const PathProjection& proj, const GuidanceState& gs,
                      const GuidanceInputs& in, GuidanceOutput& out) {
    const AircraftModel& ac = *in.aircraft;
    const GuidanceGains& g = in.gains;

    // ---- vertical ----
    out.target_cas = speed_target_cas(ctx, proj.station, gs, in);
    const double v_target = airdata::tas_from_cas(out.target_cas, ctx.air.p, ctx.air.T);
    const double dv_des = std::clamp(g.k_speed * (v_target - ctx.V), -g.max_decel, g.max_accel);

    const double n_steady = std::cos(ctx.gamma) / std::max(std::cos(ctx.bank), 0.3);
    const double drag = aero_forces(ctx, ac, n_steady).drag;

    double thrust_cmd = 0;
    double gamma_target = 0;
    auto energy_gamma = [&](double thrust) {
        const double s = ((thrust - drag) / ctx.mass - ctx.a_wind_v + ctx.frame_v - dv_des) / ctx.g;
        return std::asin(std::clamp(s, -1.0, 1.0));
    };
    // Thrust anticipation: the flight-path angle lags its command by tau_gamma,
    // so the energy share uses the thrust the engines will have reached by then
    // (first-order spool), not the current thrust; otherwise a spool-up goes
    // into speed first (an overshoot at a speed limit).
    auto anticipated = [&](double cmd, double tau_spool) {
        const double k = 1.0 - std::exp(-ac.tau_gamma / std::max(tau_spool, 1e-3));
        return ctx.thrust + (cmd - ctx.thrust) * k;
    };
    switch (gs.mode) {
        case VerticalMode::Climb:
            thrust_cmd = ctx.thrust_max;
            gamma_target = std::clamp(energy_gamma(anticipated(thrust_cmd, ac.engines.spool_tau_up)), 0.0, g.gamma_max);
            break;
        case VerticalMode::Descent:
            thrust_cmd = ctx.thrust_idle;
            gamma_target =
                std::clamp(energy_gamma(anticipated(thrust_cmd, ac.engines.spool_tau_down)), g.gamma_min, 0.0);
            break;
        case VerticalMode::Cruise:
        case VerticalMode::AltitudeHold: {
            const double h = altitude_in_datum(ctx, gs.hold_datum, gs.hold_setting);
            const double hdot_datum = std::clamp(g.k_alt * (gs.hold_altitude - h), -g.max_vs_hold, g.max_vs_hold);
            const double hdot_geo = hdot_datum / datum_rate_factor(ctx, gs.hold_datum, gs.hold_setting);
            gamma_target = std::asin(std::clamp((hdot_geo - ctx.wx.wind[2]) / ctx.V, -0.25, 0.25));
            thrust_cmd = drag + ctx.mass * ctx.g * std::sin(gamma_target) +
                         ctx.mass * (dv_des + ctx.a_wind_v - ctx.frame_v);
            break;
        }
        case VerticalMode::Path: {
            const VerticalPath* vp = in.path;
            if (!vp || !vp->valid()) {  // no path: idle with speed on pitch
                thrust_cmd = ctx.thrust_idle;
                gamma_target =
                    std::clamp(energy_gamma(anticipated(thrust_cmd, ac.engines.spool_tau_down)), g.gamma_min, 0.0);
                break;
            }
            // Pitch: the path's angle as a geometric vertical speed at the along-track
            // ground speed (feed-forward), plus deviation feedback, converted to the
            // air-relative flight-path angle through the vertical wind.
            const double s = proj.station;
            const double dh_dz = datum_rate_factor(ctx, AltitudeDatum::PressureAltitude);
            const double dev = ctx.air.pressure_altitude - vp->altitude_at(s);
            const double vg_along = std::max(30.0, ctx.air.ground_speed * std::cos(ctx.track - proj.azimuth));
            const double corr = std::clamp(g.k_path * dev, -g.max_path_correction, g.max_path_correction);
            // A change of path angle is anticipated by the flight-path response, so
            // it is not first absorbed as deviation.
            const double ahead = s + vg_along * path_anticipation_time(ctx, ac);
            const double hdot = (vp->gradient_at(ahead) * vg_along - corr) / dh_dz;
            gamma_target = std::asin(std::clamp((hdot - ctx.wx.wind[2]) / ctx.V, -0.25, 0.25));
            const double sg = std::sin(gamma_target);
            auto hold = [&](double dv) {
                return drag + ctx.mass * ctx.g * sg + ctx.mass * (dv + ctx.a_wind_v - ctx.frame_v);
            };
            const SpeedBand band = path_speed_band(ctx, s, gs, in, out.target_cas);
            if (vp->idle_at(s) || gs.drag_out) {
                // Idle segments, geometric ones steeper than idle, and never against
                // the speedbrake: the speed floats; thrust only below the band.
                // Any deceleration is accepted above the floor (no thrust against drag).
                const double v_floor = airdata::tas_from_cas(out.target_cas - band.low, ctx.air.p, ctx.air.T);
                const double dv_floor = std::min(g.k_speed * (v_floor - ctx.V), g.max_accel);
                thrust_cmd = std::max(ctx.thrust_idle, hold(dv_floor));
            } else {
                thrust_cmd = hold(dv_des);  // geometric (thrust needed), level, final: autothrust on speed
            }
            // Overspeed protection: above the band (and never past a limit) the speed
            // is held on pitch, so the aircraft leaves the path upward instead.
            const double v_prot_cas = std::min(out.target_cas + band.high + 5.0 * units::kt,
                                               std::max(band.ceiling, out.target_cas + 2.0 * units::kt));
            const double v_prot = airdata::tas_from_cas(v_prot_cas, ctx.air.p, ctx.air.T);
            const double dv_prot = std::clamp(g.k_speed * (v_prot - ctx.V), -g.max_decel, g.max_accel);
            const double t_eff = std::clamp(thrust_cmd, ctx.thrust_idle, ctx.thrust_max);
            const double t_ant = anticipated(t_eff, t_eff > ctx.thrust ? ac.engines.spool_tau_up : ac.engines.spool_tau_down);
            const double s_prot = ((t_ant - drag) / ctx.mass - ctx.a_wind_v + ctx.frame_v - dv_prot) / ctx.g;
            gamma_target = std::max(gamma_target, std::asin(std::clamp(s_prot, -1.0, 1.0)));
            gamma_target = std::clamp(gamma_target, g.gamma_min, g.gamma_max);
            break;
        }
    }
    out.gamma_target = gamma_target;
    out.controls.thrust_cmd = thrust_cmd;
    out.controls.gamma_dot_cmd = (gamma_target - ctx.gamma) / ac.tau_gamma;

    // ---- lateral ----
    const double vg = std::max(ctx.air.ground_speed, 1.0);
    const double l1 = std::max(vg * g.l1_time, 1500.0);
    const double chi_cmd = proj.azimuth - std::atan(proj.cross_track / l1);
    const CompiledRoute& route = *in.route;
    const double s_ahead = proj.station + vg * g.anticipation_time;
    const double kappa = route.segments()[static_cast<std::size_t>(route.segment_at(s_ahead))].curvature();
    const double chi_dot = kappa * vg + geo::wrap_pi(chi_cmd - ctx.track) / g.track_tau;
    const double crab = std::cos(ctx.psi - ctx.track);
    const double psi_dot = vg * chi_dot / (ctx.V * std::max(crab, 0.3));
    double bank_cmd = std::atan(ctx.V * psi_dot / ctx.g);

    const double n_avail = std::min({ac.n_cmd_max, ctx.n_stall, ctx.n_buffet});
    const double cg = std::cos(ctx.gamma);
    double lift_bank = 0;
    out.wings_level_infeasible = n_avail <= cg;
    if (!out.wings_level_infeasible) lift_bank = std::acos(cg / n_avail);
    out.bank_limit = std::min(ac.bank_max_cmd, lift_bank);
    bank_cmd = std::clamp(bank_cmd, -out.bank_limit, out.bank_limit);
    out.controls.bank_cmd = bank_cmd;
}

}  // namespace strangetide
