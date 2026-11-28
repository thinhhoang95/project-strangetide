#pragma once

// Event-driven rollout and replay.
//
// The event driver integrates the 12-state model with RK4 (reproducible
// baseline) or adaptive Dormand-Prince 5(4) (independent replay reference).
// Steps are split at the earliest event: scheduled events (actuator detent
// arrivals) at their exact analytic times, state events (route crossings,
// top of descent, deceleration onset, altitude captures, configuration speed
// gates, fuel exhaustion, placard guards) by bracketing and root finding on
// re-integrated sub-steps. Simultaneous events fire in a fixed priority order.
// Discrete changes and logs are committed only after an accepted step.
//
// rollout, replay and the optimizer all return the same Trajectory format:
// UTC-referenced samples, leg crossings, events, and the minimum signed margin
// of every constraint with its time and leg.

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "strangetide/aircraft.hpp"
#include "strangetide/diagnostics.hpp"
#include "strangetide/dynamics.hpp"
#include "strangetide/flight_plan.hpp"
#include "strangetide/guidance.hpp"
#include "strangetide/route.hpp"
#include "strangetide/weather.hpp"

namespace strangetide {

struct InitialState {
    geo::LatLon position;
    double altitude = 35000 * units::ft;  // m in `altitude_datum`
    AltitudeDatum altitude_datum = AltitudeDatum::PressureAltitude;
    double speed = 0.78;                  // m/s, or Mach when speed_basis == Mach
    airdata::SpeedBasis speed_basis = airdata::SpeedBasis::Mach;
    std::optional<double> heading_deg;    // air-velocity azimuth; default: crab onto the route
    double flight_path_angle = 0;         // rad, air-relative
    std::optional<double> vertical_speed; // m/s geometric; when set it defines the flight-path angle
    double bank = 0;                      // rad
    double zero_fuel_mass = 0;            // kg (OEW + payload)
    double fuel = 0;                      // usable fuel, kg
    int flap_detent = 0;
    bool gear_down = false;
    double speedbrake = 0;
    std::optional<double> thrust;         // N total; default: trimmed for the initial state
    // Elapsed seconds since the epoch at this state (0: the run starts at the
    // epoch). A restart mid-flight keeps the plan's epoch, so RTA windows, hold
    // exit times and the weather stay on the same clock.
    double elapsed = 0;
    // The flight is already past its top of descent (a restart mid-descent): the
    // run starts in descent whatever the schedule's TOD, so it never climbs back.
    bool descending = false;
    // Station on the route (m) where the start lies, when the position alone is
    // ambiguous (holding laps share their geometry). Used when the projection near
    // it is as close as the nearest point of the whole route; NaN = none.
    double station_hint = kNaN;
};

struct GateSpec {
    int leg_index = -1;                       // plan leg whose crossing ends the run (-1: last)
    std::optional<AltitudeWindow> altitude;   // gate window (in addition to the leg's restriction)
    std::optional<SpeedWindow> speed;
    int min_flap_detent = -1;                 // required, arrived flap detent
    bool gear_down = false;
    bool speedbrake_retracted = true;
    std::optional<double> passage_tolerance;  // m: largest miss distance at the gate (default: the leg's corridor)
    bool landing = true;  // an approach gate: the landing mass (MLW) is checked; false for a partial end in flight
};

struct ReserveSpec {
    double final_reserve = 1200.0;          // kg that must remain on landing
    double burn_gate_to_landing = 150.0;    // kg: declared remaining burn from the gate to touchdown
};

// Hard vs soft constraints, as an FMS distinguishes safety limits from ATC
// requests that can become unachievable ("UNABLE RTA", "UNABLE NEXT ALT").
// Physics, structural masses, placards (VMO/MMO/VFE/VLO/VLE), buffet, the
// reserve floor and the route corridor are always hard. The kinds enabled here
// may be missed: a miss s >= 0 (beyond the constraint's tolerance) costs
// w (s^2 + a s) kg in the objective and is reported, instead of making the
// trajectory infeasible. The optimizer first searches with every constraint
// hard (so the slack is exactly zero whenever the plan is feasible) and relaxes
// only if that finds nothing.
struct SoftConstraintPolicy {
    bool time = false;      // RTA windows (s)
    bool altitude = false;  // leg and end altitude windows (ft)
    bool speed = false;     // leg and end speed windows, persisting limits (kt; Mach counts x 600 kt)
    double w_time = 1.0, a_time = 10.0;            // kg/s^2, s
    double w_altitude = 0.01, a_altitude = 100.0;  // kg/ft^2, ft
    double w_speed = 1.0, a_speed = 10.0;          // kg/kt^2, kt
    [[nodiscard]] bool any() const { return time || altitude || speed; }
};

struct Problem {
    AircraftModel aircraft;
    std::shared_ptr<const WeatherModel> weather;
    CompiledRoute route;
    double epoch_unix = 0;  // declared epoch; all times are elapsed seconds from it
    double qnh = 101325.0;  // reporting / speed-limit altimeter setting
    InitialState initial;
    GateSpec gate;
    ReserveSpec reserve;
    std::vector<ConfigSequence> config_sequences;
    ModelOptions model;
    double time_cost = 0;  // c_t in kg/s: J = m0 - mf + c_t (tf - t0) (+ soft-constraint penalty)
    SoftConstraintPolicy soft;
};

enum class IntegratorKind { RK4, DormandPrince45 };

struct SimSettings {
    IntegratorKind integrator = IntegratorKind::RK4;
    double step_enroute = 4.0;            // s (RK4)
    double step_terminal = 1.0;           // s (RK4) once the descent has started
    double rel_tol = 1e-8;                // Dormand-Prince
    double max_step = 10.0;               // s, Dormand-Prince
    double event_time_tolerance = 1e-3;   // s
    double max_duration = 10 * 3600.0;    // s
    double max_wall_time = kInf;          // s of wall-clock time; the run stops with TimeLimit (solver deadlines)
    double sample_interval = 10.0;        // s between output samples (events always sampled)
    bool verify_extrema = false;          // replay: search margin minima inside each step
    bool record_samples = true;
    GuidanceGains gains;
};

struct TrajectorySample {
    double t = 0;
    double lat_deg = 0, lon_deg = 0;  // longitude wrapped to [-180, 180)
    double h_ell = 0, h_msl = 0, pressure_altitude = 0, qnh_altitude = 0;  // m
    double tas = 0, cas = 0, ias = 0, mach = 0, ground_speed = 0;         // m/s, Mach
    double track_deg = 0, heading_deg = 0, gamma_deg = 0, bank_deg = 0;
    double mass = 0, fuel_used = 0, thrust = 0, fuel_flow = 0;
    double flap = 0, speedbrake = 0, gear = 0, load_factor = 0;
    double station = 0, cross_track = 0;
    VerticalMode mode = VerticalMode::Cruise;
    double path_altitude = kNaN;  // pressure altitude of the VNAV path here (m), NaN without a descent path
};

struct CrossingRecord {
    int leg_index = -1;
    std::string fix;
    std::string leg_id;
    double t = 0;
    double station = 0;
    double pressure_altitude = 0, qnh_altitude = 0, h_msl = 0;  // m
    double ias = 0, cas = 0, mach = 0, ground_speed = 0;         // m/s, Mach
    double mass = 0;
    double flap = 0, gear = 0;
    CrossingKind kind = CrossingKind::FixPassage;
    double lat_deg = 0, lon_deg = 0;  // where the crossing actually happened
    double miss_distance = 0;         // m: from the fix (passages, gate) or from the path (fly-by bisector)
    // Path-terminator checks (leg.termination.<id>, leg.heading.<id> margins):
    // CA/FA/VA: compiled termination minus where the altitude was reached along
    // the route (m, + = reached before the turn); heading legs: mean ground track
    // minus heading on the leg's straight part (deg). NaN when not applicable.
    double termination_offset = kNaN;
    double mean_drift_deg = kNaN;
};

struct EventRecord {
    double t = 0;
    double station = 0;
    std::string kind;
    std::string detail;
};

// Minimum signed margin of one constraint (positive = satisfied), in the
// constraint's own unit and basis.
struct MarginRecord {
    std::string id;
    std::string kind;
    std::string unit;
    double margin = kInf;
    double t = 0;
    int leg_index = -1;
    std::string leg_id;
    double tolerance = 0;  // a margin >= -tolerance counts as satisfied
    bool evaluated = false;
    bool soft = false;     // a miss is a penalized slack, not an infeasibility (SoftConstraintPolicy)
    bool informational = false;  // reported only, never a violation (vnav.path_deviation)

    // Met in full (no slack).
    [[nodiscard]] bool met() const { return informational || !evaluated || margin >= -tolerance; }
    // Acceptable: met, or soft.
    [[nodiscard]] bool satisfied() const { return soft || met(); }
    // Shortfall beyond the tolerance, in `unit` (0 when met).
    [[nodiscard]] double slack() const { return met() ? 0.0 : -(margin + tolerance); }
};

enum class RunStatus { ReachedGate, FuelExhausted, TimeLimit, NoProgress, InvalidInitialState, IntegrationFailure };
std::string_view to_string(RunStatus status);

struct Trajectory {
    RunStatus status = RunStatus::ReachedGate;
    std::string status_detail;
    std::vector<TrajectorySample> samples;
    std::vector<CrossingRecord> crossings;
    std::vector<EventRecord> events;
    std::vector<MarginRecord> margins;
    Diagnostics diagnostics;

    double epoch_unix = 0;
    double t_start = 0;  // elapsed seconds at the initial state (InitialState::elapsed)
    double t_end = 0;
    double mass_start = 0, mass_end = 0;
    double fuel_used = 0;
    double objective = 0;  // m0 - mf + c_t (tf - t0) + penalty
    double penalty = 0;    // soft-constraint penalty, kg (0 when every soft constraint is met)
    // FMS-style messages for every missed soft constraint, with the shortfall:
    // "UNABLE RTA SYNB: 38.0 s late", "UNABLE ALT WPT2: 420 ft high".
    std::vector<std::string> unable;
    // VNAV (path mode): every vertical path built, in order (at the start, the
    // update before the TOD, a hold exit); the last one was flown to the end.
    std::vector<VerticalPath> vertical_paths;

    // Work counters
    long steps = 0;
    long rhs_evaluations = 0;
    long event_localizations = 0;
    double wall_time = 0;  // s

    std::string integrator;
    std::string model_version;
    std::string weather_version;

    [[nodiscard]] bool reached_gate() const { return status == RunStatus::ReachedGate; }
    // Reached the end with every hard constraint met (soft ones may carry slack).
    [[nodiscard]] bool feasible() const;
    // Feasible and every soft constraint met as well (zero slack).
    [[nodiscard]] bool all_met() const;
    [[nodiscard]] const MarginRecord* worst_margin() const;  // most violated (or smallest) evaluated margin
    [[nodiscard]] const MarginRecord* margin(std::string_view id) const;
    [[nodiscard]] const CrossingRecord* crossing(std::string_view fix) const;
    [[nodiscard]] std::vector<const MarginRecord*> violations() const;
};

// Forward rollout of a schedule.
Trajectory simulate(const Problem& problem, const ProfileParams& profile, const SimSettings& settings);

// Prefix reuse across rollouts of one problem and one set of settings (the
// optimizer's search). Rollouts whose schedules differ only in tod_station /
// decel_station fly the identical trajectory (same steps, same events) up to
// the first of those stations, as long as the set of climb constraints (the
// "at or below" windows before the TOD) is the same. The cache keeps engine
// snapshots at committed steps along such prefixes and resumes a new rollout
// from the latest snapshot strictly before its first decision station; an
// exact repeat returns the stored result. Results equal uncached rollouts.
// Path mode (DescentMode::Path): the TOD and deceleration onset come from the
// vertical path, so schedules differing in the descent CAS/Mach share the prefix
// up to the path update before their TOD (with the same max(climb CAS, descent
// CAS), the cruise cap below the crossover).
class RolloutCache {
public:
    RolloutCache(const Problem& problem, const SimSettings& settings, double spacing = 15 * units::nm,
                 std::size_t max_families = 48);
    ~RolloutCache();
    RolloutCache(const RolloutCache&) = delete;
    RolloutCache& operator=(const RolloutCache&) = delete;

    // `max_wall_time` overrides the settings' wall-clock limit for this rollout.
    Trajectory simulate(const ProfileParams& profile, double max_wall_time = kInf);

    struct Stats {
        long exact_hits = 0;      // identical schedule: stored result returned
        long prefix_hits = 0;     // resumed from a snapshot
        long misses = 0;          // flown from the start
        double skipped_time = 0;  // s of simulated flight not re-integrated
        double flown_time = 0;    // s of simulated flight integrated
    };
    [[nodiscard]] const Stats& stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Replay: re-integrate the same schedule with an independent, tighter method
// and interior-extremum search; acceptance requires every margin and agreement
// with the candidate within the given tolerances.
struct ReplayTolerances {
    double crossing_time = 1.0;   // s
    double fuel_fraction = 0.001; // of trip fuel
    double fuel_absolute = 5.0;   // kg floor for short segments
    double rel_tol = 1e-9;        // Dormand-Prince relative tolerance
    double max_step = 4.0;        // s; interior samples every max_step / 4
    // Agreement of each soft constraint's shortfall (when the candidate carries slack).
    double slack_time = 1.0;      // s
    double slack_altitude = 50.0; // ft
    double slack_speed = 2.0;     // kt (Mach x 600)
};

struct ReplayReport {
    Trajectory replay;
    bool accepted = false;
    double max_crossing_time_error = 0;  // s, over the ordered crossing sequence
    double fuel_error = 0;               // kg
    double resolution = 0;               // s: largest gap between margin samples
    std::string reason;
    std::string verification_note;
};

// `rollout` carries the behaviour-defining settings (guidance gains, ...) of the
// trajectory being verified; replay changes only the numerical method.
ReplayReport replay(const Problem& problem, const ProfileParams& profile, const Trajectory& candidate,
                    const ReplayTolerances& tolerances = {}, const SimSettings* rollout = nullptr);

// Initial state -> 12-state vector, with explicit diagnostics for impossible states.
std::optional<StateVector> make_initial_state(const Problem& problem, Diagnostics& diags);

std::string format_utc(double t_unix);
double parse_utc(const std::string& iso8601);  // "YYYY-MM-DDTHH:MM:SSZ"; NaN on failure

}  // namespace strangetide
