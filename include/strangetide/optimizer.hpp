#pragma once

// Fixed-route schedule optimizer (plan milestone 4).
//
// Decision variables: cruise Mach (bounded), top-of-descent station,
// deceleration-onset station and one configuration sequence from a small
// admissible enumeration. A backward energy/distance estimate brackets the
// descent stations; candidates are forward-simulated with the full model.
// Feasibility at the gate is monotone in the deceleration onset (earlier is
// slower) and arrival altitude is monotone in the top of descent (later is
// higher), so each is found by bisection. An RTA root search on Mach is used
// only where crossing time is continuous and monotone for one mode sequence.
//
// Acceptance is decided by replay (independent adaptive integrator plus
// interior extremum search), never by the search itself. On a deadline the
// best replay-verified candidate - possibly the baseline - is returned.

#include <optional>
#include <string>
#include <vector>

#include "strangetide/simulator.hpp"

namespace strangetide {

enum class OptimizationOutcome {
    VerifiedFeasible,         // a candidate passed independent replay
    InvalidInput,             // malformed problem or impossible initial state
    DemonstrablyUnreachable,  // a constraint is provably unreachable under stated bounds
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
    std::vector<int> sequences;        // admissible sequence indices (empty = all)
};

struct OptimizerSettings {
    DecisionBounds bounds;
    double station_tolerance = 400.0;  // m, bisection resolution
    double time_budget = 120.0;        // s of wall time
    SimSettings rollout;               // candidate rollouts (coarser, fast)
    ReplayTolerances replay;
    double ground_speed_bound = 0;     // m/s for reachability proofs; 0 = derive from envelope and wind
};

struct CandidateSummary {
    ProfileParams params;
    bool feasible = false;
    double objective = 0;
    double rta_time = 0;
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
    std::vector<CandidateSummary> candidates;
    int rollouts = 0;
    double wall_time = 0;
    Diagnostics diagnostics;
};

// Optimistic earliest arrival time over `distance` at ground speed bound `gs_max`.
double earliest_arrival_bound(double distance, double gs_max);

// Upper bound on ground speed from the speed envelope (VMO/MMO over the
// operating altitude band) plus the strongest wind in the weather column.
double ground_speed_bound(const Problem& problem);

struct UnreachableProof {
    std::string constraint_id;
    std::string message;
};
// Check every RTA window against the earliest-arrival bound from the initial position.
std::optional<UnreachableProof> prove_rta_unreachable(const Problem& problem, double gs_max);

// Backward energy/distance estimate of the top-of-descent station.
double estimate_tod_station(const Problem& problem, const ProfileParams& params);

OptimizationResult optimize(const Problem& problem, const ProfileParams& baseline, const OptimizerSettings& settings);

}  // namespace strangetide
