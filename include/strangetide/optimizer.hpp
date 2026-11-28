#pragma once

// Fixed-route schedule optimizer (plan milestone 4).
//
// Decision variables: cruise Mach (bounded), top-of-descent station,
// deceleration-onset station and one configuration sequence from a small
// admissible enumeration. In path mode (the default, DescentMode::Path) the TOD
// and deceleration onset are outputs of the FMS vertical path, and the descent
// CAS (with the descent Mach tied to the cruise Mach) replaces them as the
// decision; RTAs are met through speeds (cruise Mach, then descent CAS).
// Speed mode: a backward energy/distance estimate centres the
// descent window; the joint TOD x deceleration domain is sampled on a grid
// first, and bisection is used only inside a bracket the samples established
// (a feasible point next to an infeasible one), never on the whole window.
// The latest feasible TOD is then refined on fuel by golden section. An RTA
// root search on Mach brackets the signed crossing-time residual of one window
// (late on one side, early on the other) between candidates that cross the
// same fixes in the same order.
//
// Acceptance is decided by replay (independent adaptive integrator plus
// interior extremum search), never by the search itself, and the winner is
// chosen by replayed objective. The wall-time budget covers search, replay and
// the final rollout; on the deadline the best replay-verified candidate -
// possibly the baseline - is returned.

#include <optional>
#include <string>
#include <vector>

#include "strangetide/simulator.hpp"

namespace strangetide {

enum class OptimizationOutcome {
    VerifiedFeasible,         // a candidate passed independent replay; every constraint met
    VerifiedWithSlack,        // hard constraints verified; soft ones missed by the reported shortfalls ("UNABLE")
    InvalidInput,             // malformed problem or impossible initial state
    DemonstrablyUnreachable,  // a hard constraint is provably unreachable under stated bounds
    SearchExhausted,          // no verified solution found (says nothing about existence)
};
std::string_view to_string(OptimizationOutcome outcome);

struct DecisionBounds {
    double mach_min = 0.74;
    double mach_max = 0.80;
    int mach_grid = 3;                 // initial grid points (refined by golden section)
    double tod_window = 60 * units::nm;     // search below/above the energy estimate
    double tod_refine_window = 40 * units::nm;  // golden-section span below the latest feasible TOD
    double decel_min_distance = 3 * units::nm;   // before the gate
    double decel_max_distance = 50 * units::nm;  // before the gate
    int tod_grid = 6;                  // joint TOD x deceleration sampling before any bisection
    int decel_grid = 3;
    int refine_brackets = 2;           // distinct feasible grid brackets refined locally
    std::vector<int> sequences;        // admissible sequence indices (empty = all)
    // Path mode (DescentMode::Path): the TOD and deceleration point are outputs of
    // the vertical path; the descent CAS is searched instead (grid, then golden
    // section on the objective), with the descent Mach tied to the cruise Mach.
    double descent_cas_min = 250 * units::kt;
    double descent_cas_max = 310 * units::kt;
    int descent_cas_grid = 4;
    double descent_cas_tolerance = 2 * units::kt;
};

// Warm start from a previous solution (plan section 3, seed reuse). `params` is
// the previous schedule mapped onto this problem (remap_schedule). optimize()
//  1. flies and replays the baseline it is given (pass the same remapped
//     schedule: the immediate verified fallback);
//  2. searches a local window around `params` only: its configuration sequence,
//     its Mach (plus the window ends when an RTA needs a bracket), and the TOD /
//     deceleration stations (speed mode) or the descent CAS (path mode) within
//     the half-widths below;
//  3. accepts that result when it is verified with every constraint met;
//     otherwise, with `cold_fallback`, runs the full cold search on the
//     remaining budget and returns the better verified result.
struct WarmStart {
    ProfileParams params;
    double mach_half_width = 0.01;
    double tod_half_width = 8 * units::nm;
    double decel_half_width = 6 * units::nm;
    double descent_cas_half_width = 12 * units::kt;
    bool cold_fallback = true;
};

struct OptimizerSettings {
    DecisionBounds bounds;
    std::optional<WarmStart> warm_start;
    double station_tolerance = 400.0;  // m, bisection resolution
    double time_budget = 120.0;        // s of wall time, verification and output included
    double verification_reserve = 0.25;  // fraction of the budget kept for replay and the final rollout
    SimSettings rollout;               // candidate rollouts (coarser, fast)
    ReplayTolerances replay;
    // Certified ground-speed cap (m/s) for reachability proofs. 0 = derive one where
    // the weather model allows a certified bound (plain column); otherwise the proof
    // is skipped.
    double ground_speed_bound = 0;
};

struct CandidateSummary {
    ProfileParams params;
    bool feasible = false;
    double objective = 0;
    double rta_time = 0;
    double replay_objective = kNaN;  // set once the candidate has been replayed
    std::string note;
};

struct OptimizationResult {
    OptimizationOutcome outcome = OptimizationOutcome::SearchExhausted;
    std::string reason;
    ProfileParams best;
    Trajectory trajectory;               // accepted (or closest diagnostic) rollout
    std::optional<ReplayReport> replay;  // replay of `trajectory`
    Trajectory baseline;
    bool baseline_verified = false;
    bool baseline_admissible = true;     // its sequence is in DecisionBounds::sequences
    // Selection uses replayed objectives; differences within `tie_tolerance`
    // (replay fuel and clock tolerances) are ties and keep the baseline.
    double replay_objective = kNaN;
    double baseline_replay_objective = kNaN;
    double tie_tolerance = 0;
    std::vector<CandidateSummary> candidates;
    // VerifiedWithSlack: each missed soft constraint with its shortfall, as the
    // replay-verified trajectory flies it ("UNABLE RTA SYNB: 38.0 s late").
    std::vector<std::string> unable;
    int rollouts = 0;
    int replays = 0;
    RolloutCache::Stats cache;  // prefix reuse during the search
    // Warm start: "local" (the local search around the previous solution gave the
    // result), "cold fallback" (it verified nothing complete; the full search
    // ran), or empty without a warm start.
    std::string warm_start;
    int warm_rollouts = 0;  // rollouts of the local search
    double wall_time = 0;
    Diagnostics diagnostics;
};

// Optimistic earliest arrival time over `distance` at ground speed bound `gs_max`.
double earliest_arrival_bound(double distance, double gs_max);

// Certified upper bound on ground speed: the speed envelope (VMO through every
// detent's calibration, MMO) bounded on each altitude band of the column with the
// band's lowest pressure and highest temperature, plus the largest wind at any
// knot of the piecewise-linear profile. Only a plain ColumnWeather admits one; for
// other weather (or a linear field) nullopt and the reason.
std::optional<double> ground_speed_bound(const Problem& problem, std::string* reason = nullptr);

// Lower bound on the distance flown between stations `s_from` < `s_to` by a path
// that stays within `offset` of the centreline (an arc of radius r and sweep
// theta flown `offset` inside is (r - offset) theta long).
double distance_lower_bound(const CompiledRoute& route, double s_from, double s_to, double offset);

struct UnreachableProof {
    std::string constraint_id;
    std::string message;
};
// Check every RTA window up to the gate against the earliest-arrival bound from
// the initial position (distance lower bound with the corridor, ground-speed cap).
std::optional<UnreachableProof> prove_rta_unreachable(const Problem& problem, double gs_max);

// Backward energy/distance estimate of the top-of-descent station.
double estimate_tod_station(const Problem& problem, const ProfileParams& params);

// Pressure altitude at which an altitude in `datum` (with `setting` for QNH)
// lies, through the problem's weather column at the initial position.
double pressure_altitude_of(const Problem& problem, double value, AltitudeDatum datum, double setting);
// The run's end needs a descent from the cruise level: the gate's altitude
// window has an upper bound below it.
bool descent_required(const Problem& problem, const ProfileParams& params);
// The run's end needs a configuration change (a flap detent or the gear).
bool configuration_required(const Problem& problem);

// Automatic vertical profile for a run that may start and end in any phase:
//  - cruise level (when `auto_cruise`): the preferred level (FL350, capped 2000 ft
//    below the aircraft's maximum operating altitude), lowered so the climb
//    (~2.5 NM per 1000 ft) and the descent (~3 NM per 1000 ft) fit the distance,
//    and never below the initial altitude (then there is no climb);
//  - top of descent: only when a descent is required, from the backward
//    estimate less `tod_early`, never before the start (descend now);
//  - deceleration onset: only when the end needs a configuration, `decel_distance`
//    before it, never before the start.
struct VerticalPlan {
    double cruise_pressure_altitude = 0;
    double tod_station = kInf;
    double decel_station = kInf;
    bool descent = false;
    std::string note;
};
VerticalPlan plan_vertical_profile(const Problem& problem, const ProfileParams& params, bool auto_cruise,
                                   double decel_distance = 30 * units::nm, double tod_early = 8 * units::nm);

OptimizationResult optimize(const Problem& problem, const ProfileParams& baseline, const OptimizerSettings& settings);

// --- Re-planning after a route change (direct-to, hold, new forecast) ---

// Distance from `station` to the run's end (gate) along the path, not counting
// holding patterns (entry and laps): a level hold does not move the descent
// relative to the gate.
double distance_to_gate(const Problem& problem, double station);
// The station at `distance` (as distance_to_gate measures it) before the end,
// clamped to the start of the route.
double station_at_distance_to_gate(const Problem& problem, double distance);

// A schedule solved on `from` mapped onto `to`. Mach, speeds and the
// configuration sequence carry over. Speed mode: the deceleration onset keeps
// its distance to the gate; the TOD keeps its offset from the energy estimate
// (estimate_tod_station) in distance to the gate, so it follows a changed
// descent requirement (a skipped altitude restriction, a new hold altitude)
// and is never trusted blindly. Path mode: the TOD and deceleration are
// outputs of the path and are left unset. `note` describes the mapping.
ProfileParams remap_schedule(const ProfileParams& previous, const Problem& from, const Problem& to,
                             std::string* note = nullptr);

// Restart from a point of a previous trajectory (an in-flight re-plan, or the
// unchanged upstream part of an edited route): the last recorded sample of
// `previous` at or before elapsed time `t_restart` becomes the initial state
// of `to` (position, ellipsoidal height, TAS, heading, flight-path angle, bank,
// mass, configuration, thrust, elapsed time), so only the remaining flight is
// simulated and optimized. The epoch, RTAs and holds keep their clock. Needs
// `previous` recorded with samples; a flap or gear in transit is rounded to
// the nearest position (warning).
std::optional<Problem> restart_problem(const Problem& to, const Trajectory& previous, double t_restart,
                                       Diagnostics& diags);

// The flight of `prefix` before elapsed time `t_split` followed by `suffix`
// (a run restarted there): samples (fuel counted from the prefix's start),
// crossings, events and the vertical paths built before the split, then the
// suffix's; mass, fuel, soft penalty (with `soft`), UNABLE list and objective
// over the whole flight. Margins: only each run's minimum is known, so a prefix
// minimum after the split is dropped when met and kept (warning
// `splice.prefix_margin`) when violated. Work counters add both runs.
Trajectory splice_trajectory(const Trajectory& prefix, const Trajectory& suffix, double t_split,
                             double time_cost = 0.0, const SoftConstraintPolicy& soft = {});

}  // namespace strangetide
