#pragma once

// Replay acceptance for NLP solutions (plan: "Make replay the acceptance
// decision"). The NLP's exact control interpolation (piecewise-constant gamma,
// throttle and speedbrake per interval, the phase sequence with its durations
// and configuration motion) is re-integrated forward from the original initial
// state with an independent adaptive Dormand-Prince 5(4) method at tight
// tolerance, through the native stage functions: prepare_stage (air data,
// WeatherModel samples with their gradients, transport-rate terms), the
// multilinear aircraft tables and aero_forces - not the NLP's B-spline
// surrogates. The events are every route crossing between the start and the
// gate (CompiledRoute::crossings, not the phase sequence), with the
// simulator's crossing semantics: restriction windows (none on intermediate
// hold passages, no altitude window on CA/FA/VA legs), RTAs, the hold exit
// time, and persisting speed limits (from crossings behind the start too)
// that apply from the replayed crossing on, in their published basis.
// Checked: node defects, crossing times at every NLP station event and the
// gate, the endpoint, every envelope, turn and procedure margin at accepted
// steps and quarter points between events, table-domain exits, and fuel. Soft
// constraints follow the native policy (ReplayTolerances): every soft margin
// must agree between the NLP and replay on met vs missed and on shortfall
// within the slack tolerances (so an unmodeled miss still rejects the iterate).
// NaN never passes a comparison.
//
// An iterate that fails replay is never reported as the solution
// (arrival_nlp.hpp keeps the verified fallback).
//
// CasADi-free.

#include <string>

#include "strangetide/nlp/warm_start.hpp"

namespace strangetide::nlp {

struct NlpReplayTolerances {
    double rel_tol = 1e-9;          // Dormand-Prince relative tolerance
    double max_step = 2.0;          // s; margins also sampled at quarter steps
    double crossing_time = 1.0;     // s, at every restricted fix and the gate
    double fuel_fraction = 0.001;   // of trip fuel
    double fuel_absolute = 5.0;     // kg floor
    double gate_overrun = 180.0;    // s flown past the NLP's end with its last control, looking for the gate
    double sample_interval = 10.0;  // s between output samples (nodes always sampled)
    // Agreement of each soft constraint's shortfall (as ReplayTolerances).
    double slack_time = 1.0;        // s
    double slack_altitude = 50.0;   // ft
    double slack_speed = 2.0;       // kt (Mach x 600)
    // Diagnostic only: integrate the NLP's own smooth model instead of the native
    // stage functions (separates transcription error from surrogate error). A
    // replay with this set is never an acceptance.
    const Surrogates* smooth_model = nullptr;
};

struct NlpReplayReport {
    bool accepted = false;
    std::string reason;
    Trajectory trajectory;  // the replayed trajectory in the simulator's format
    double max_crossing_time_error = 0;  // s
    std::string worst_crossing;
    double fuel_nlp = 0, fuel_replay = 0, fuel_error = 0;  // kg
    double t_gate_nlp = 0, t_gate_replay = 0;
    NlpX max_defect{};      // largest |replay - NLP| over the nodes, per state (m, m, m/s, kg)
    std::vector<std::vector<NlpX>> node_states;  // replayed state at every node (phase, node)
    double resolution = 0;  // s between margin samples
    bool out_of_domain = false;
    std::string verification_note;
};

NlpReplayReport replay_nlp(const Problem& problem, const ProfileParams& profile, const ArrivalSpec& spec,
                           const WarmStart& solution, const NlpReplayTolerances& tolerances = {});

// The NLP trajectory (a replay from spec.t0) against a verified fallback, over
// the same flight. The fallback starting at t0 (same mass): compared directly.
// Starting earlier and passing through the NLP's initial state at t0: the NLP
// trajectory is spliced behind the fallback's flown prefix (splice_trajectory)
// and the whole flights are compared. Otherwise not comparable (the fallback
// is kept). Improved when the candidate's objective is below the fallback's
// by the tie tolerance max(fuel_absolute, fuel_fraction x fuel) + time_cost x
// crossing_time.
struct FallbackComparison {
    bool comparable = false;
    bool spliced = false;
    bool improved = false;
    double tie_tolerance = 0;
    double candidate_objective = kNaN, fallback_objective = kNaN;
    Trajectory trajectory;  // the candidate over the fallback's span
    std::string reason;     // when not improved
};
FallbackComparison compare_with_fallback(const Problem& problem, const ArrivalSpec& spec, const Trajectory& replayed,
                                         const Trajectory& fallback, const NlpReplayTolerances& tolerances = {});

// Local transcription error of every interval on the smooth (NLP) model: the
// node state integrated accurately across the interval with its control,
// against the next node, in units of `tolerance` (per state). Used for mesh
// refinement; returns phase -> interval -> scaled error.
std::vector<std::vector<double>> interval_errors(const Problem& problem, const Surrogates& surrogates,
                                                 const ArrivalSpec& spec, const WarmStart& solution,
                                                 const NlpX& tolerance);

// The mesh refined where the error exceeds 1 (or is not finite), and, with the
// solution's durations, where an interval is longer than its phase's
// max_interval: those intervals are split in two. Returns the number split.
int refine_mesh(ArrivalSpec& spec, const std::vector<std::vector<double>>& errors, int max_intervals_per_phase = 64,
                const WarmStart* solution = nullptr);

}  // namespace strangetide::nlp
