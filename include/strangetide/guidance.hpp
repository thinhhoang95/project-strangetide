#pragma once

// Guidance: pure functions of (stage context, path projection, discrete
// guidance state, profile parameters). They may be evaluated at any trial
// state in any order; discrete changes happen only in the event driver.
//
// Lateral: nonlinear path following on the compiled route with curvature
// feed-forward (anticipated by the roll response) and wind-triangle
// conversion of the ground-track rate into an air-heading rate and bank.
//
// Vertical modes:
//   Climb         max climb thrust, speed on pitch (energy law)
//   Cruise        altitude hold on pressure altitude, speed on thrust
//   Descent       idle thrust, speed on pitch, never climbing
//   AltitudeHold  hold a constraint floor in its own datum, speed on thrust
//   Path          VNAV PATH: pitch tracks the vertical path (path-angle feed-
//                 forward plus deviation feedback); autothrust on speed, idle
//                 with a speed band on idle and deceleration segments

#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "strangetide/aircraft.hpp"
#include "strangetide/dynamics.hpp"
#include "strangetide/flight_plan.hpp"
#include "strangetide/route.hpp"
#include "strangetide/vnav.hpp"

namespace strangetide {

enum class VerticalMode { Climb, Cruise, Descent, AltitudeHold, Path };
std::string_view to_string(VerticalMode mode);

// Descent guidance: an FMS geometric path (VNAV PATH / managed DES, the
// default), or idle thrust with speed on pitch from a scheduled TOD (Speed).
enum class DescentMode { Path, Speed };
std::string_view to_string(DescentMode mode);

struct ConfigStep {
    enum class Kind { Flap, GearDown, SpeedbrakeExtend, SpeedbrakeRetract };
    Kind kind = Kind::Flap;
    int detent = 0;  // for Flap
};
using ConfigSequence = std::vector<ConfigStep>;
std::string describe(const ConfigSequence& sequence, const AircraftModel& ac);

// Decision variables and schedule of the fixed-route problem.
struct ProfileParams {
    double cruise_pressure_altitude = 35000 * units::ft;  // m
    double cruise_mach = 0.78;
    double climb_cas = 290 * units::kt;
    double climb_mach = 0.78;
    double descent_cas = 280 * units::kt;
    double descent_mach = 0.78;
    double tod_station = kInf;    // m along the route where the descent starts
    double decel_station = kInf;  // m where the approach deceleration starts
    int config_sequence = 0;      // index into Problem::config_sequences
    double approach_ias = 140 * units::kt;     // target after the last configuration step
    double placard_margin = 5 * units::kt;     // decelerate this far below a placard before extending
    // Regulatory limit: speed_limit_ias below speed_limit_altitude (QNH), raised
    // to the minimum clean speed (+10 kt) when that is higher (heavy aircraft:
    // max(250 kt, Vmin clean)).
    double speed_limit_ias = 250 * units::kt;  // 0 disables
    double speed_limit_altitude = 10000 * units::ft;  // QNH altitude below which the limit applies
    // A maximum speed published at a procedure fix stays in force for the rest
    // of the procedure (cumulative speed persistence on STARs/approaches), until
    // a leg that clears it (PlanLeg::clears_speed_limits).
    bool persist_procedure_speed_limits = true;
    bool persist_all_speed_limits = false;  // also restrictions outside procedures
    // Drag management in descent: extend the speedbrake when the gradient needed
    // to meet the next "at or below" restriction (including the energy of any
    // required deceleration) exceeds the clean idle gradient ("DRAG REQUIRED").
    bool automatic_speedbrake = true;
    // Path (default): the descent follows the FMS vertical path; its TOD and
    // deceleration point come from the path, and tod_station / decel_station are
    // not used. Speed: idle descent with speed on pitch from tod_station.
    DescentMode descent_mode = DescentMode::Path;
    // VNAV PATH: on idle and deceleration segments the speed floats up to this far
    // either side of its target (inside the limits in force) before the speedbrake
    // (too fast) or thrust (too slow) intervenes.
    double path_speed_band = 10 * units::kt;
};

struct GuidanceGains {
    double k_speed = 0.1;                  // 1/s: speed error -> acceleration demand
    double max_accel = 0.4;                // m/s^2
    double max_decel = 0.5 * units::kt;    // m/s^2 (0.5 kt/s)
    double k_alt = 1.0 / 15.0;             // 1/s: altitude error -> vertical speed demand
    double max_vs_hold = 2500 * units::fpm;
    double l1_time = 20.0;                 // s: cross-track convergence look-ahead
    double track_tau = 5.0;                // s: track-angle loop time constant
    double anticipation_time = 3.0;        // s: curvature look-ahead for roll-in
    double gamma_min = -7.0 * units::deg;
    double gamma_max = 12.0 * units::deg;
    double speed_constraint_decel = 0.2;   // m/s^2 used to plan decelerations to speed restrictions
    double k_path = 1.0 / 15.0;            // 1/s: vertical path deviation -> vertical speed correction
    double max_path_correction = 1500 * units::fpm;  // largest vertical speed correction toward the path
};

// A speed restriction ahead on the route, in its published basis.
struct SpeedConstraintAhead {
    double station = 0;
    SpeedWindow window;
};

// Discrete guidance state (changed only by events).
struct GuidanceState {
    VerticalMode mode = VerticalMode::Cruise;
    bool descent_started = false;
    bool decel_started = false;
    std::size_t next_config_step = 0;
    // Altitude-hold target in its own datum (cruise FL or a constraint floor).
    double hold_altitude = 0;
    AltitudeDatum hold_datum = AltitudeDatum::PressureAltitude;
    double hold_setting = 101325.0;
    // Persisting maximum speeds from crossed procedure restrictions, each kept in
    // its published basis (an IAS cap and a Mach cap can each become the tighter one).
    struct SpeedCap {
        double value = kInf;
        airdata::SpeedBasis basis = airdata::SpeedBasis::IAS;
        int leg_index = -1;
        double mach = kInf;  // CAS/Mach pair: the Mach cap applies above the crossover
        // The cap in force at static pressure p.
        [[nodiscard]] SpeedBound at(double p) const {
            if (mach < 1e100 && basis != airdata::SpeedBasis::Mach && p <= crossover_pressure(value, mach)) {
                return {mach, airdata::SpeedBasis::Mach};
            }
            return {value, basis};
        }
    };
    std::vector<SpeedCap> persistent_caps;
    // Speedbrake out by drag management: on the VNAV path thrust stays at idle
    // (above the speed band's floor) instead of fighting it.
    bool drag_out = false;
};

struct GuidanceInputs {
    const AircraftModel* aircraft = nullptr;
    const CompiledRoute* route = nullptr;
    const ProfileParams* profile = nullptr;
    const ConfigSequence* sequence = nullptr;
    std::span<const SpeedConstraintAhead> speed_constraints;  // ahead of the aircraft
    double qnh = 101325.0;
    GuidanceGains gains;
    const VerticalPath* path = nullptr;  // VNAV path in force (path mode), changed only by events
};

struct GuidanceOutput {
    Controls controls;           // actuator rates are filled by the event driver
    double target_cas = 0;       // m/s
    double gamma_target = 0;     // rad
    double bank_limit = 0;       // rad: min(commanded limit, lift-available limit)
    bool wings_level_infeasible = false;
};

// Altitude of the aircraft in a given datum (m).
double altitude_in_datum(const StageContext& ctx, AltitudeDatum datum, double altimeter_setting);
// Rate of that altitude for a geometric vertical speed (hydrostatic, standard lapse).
double datum_rate_factor(const StageContext& ctx, AltitudeDatum datum, double altimeter_setting = 101325.0);

// Speed target (CAS, m/s) for the current state and discrete guidance state.
double speed_target_cas(const StageContext& ctx, double station, const GuidanceState& gs, const GuidanceInputs& in);

// Value in CAS of a speed given in `basis` at the current air data and configuration.
double to_cas(const StageContext& ctx, const AircraftModel& ac, double value, airdata::SpeedBasis basis);

// Minimum operating speed (CAS) for the actual configuration and mass.
double min_operating_cas(const StageContext& ctx, const AircraftModel& ac);
// Minimum operating speed (CAS) in the clean configuration at the actual mass.
double min_clean_cas(const StageContext& ctx, const AircraftModel& ac);
// The regulatory speed limit in force (CAS): max(limit IAS, Vmin clean + 10 kt).
double effective_speed_limit_cas(const StageContext& ctx, const AircraftModel& ac, const ProfileParams& profile);

// VNAV PATH speed band around `target` (CAS, m/s): how far the speed may float
// above it (before the speedbrake) and below it (before thrust) on idle and
// deceleration segments. Each side is ProfileParams::path_speed_band, cut so the
// float stays inside the maxima in force (placards, the regulatory limit,
// persisting caps, restrictions ahead as an unbuffered deceleration ramp) and
// above the minima (configuration minimum, a minimum speed at the next fix).
struct SpeedBand {
    double low = 0;
    double high = 0;
    double ceiling = kInf;  // tightest maximum in force (CAS)
};
// VNAV PATH anticipation (s): a change of path angle is commanded this early -
// half the flight-path lag plus half the time a 3 deg pitch change takes at the
// commanded minimum load factor - so the transition (the TOD pitch-over too)
// straddles the path break instead of trailing it.
double path_anticipation_time(const StageContext& ctx, const AircraftModel& ac);
SpeedBand path_speed_band(const StageContext& ctx, double station, const GuidanceState& gs, const GuidanceInputs& in,
                          double target);

void compute_guidance(const StageContext& ctx, const PathProjection& proj, const GuidanceState& gs,
                      const GuidanceInputs& in, GuidanceOutput& out);

}  // namespace strangetide
