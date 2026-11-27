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

struct OptimizerSettings {
    DecisionBounds bounds;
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

}  // namespace strangetide
