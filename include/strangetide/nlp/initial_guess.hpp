#pragma once

// Primal initial guess for the NLP from a native trajectory (plan: "A rollout
// provides a primal initial guess"): the native 12-state trajectory is
// interpolated onto the NLP mesh by time, phase by phase. CasADi-free.

#include "strangetide/nlp/warm_start.hpp"

namespace strangetide::nlp {

// Linear interpolation of a trajectory's samples at time t (clamped to the run).
TrajectorySample sample_at(const Trajectory& trajectory, double t);

// States at the nodes and interval midpoints, controls at interval midpoints:
// gamma from the native flight-path angle, throttle from the native thrust
// between the native idle and max-climb thrust at that state, speedbrake as
// deployed (0 where the phase does not allow it). No duals.
WarmStart guess_from_trajectory(const Problem& problem, const ArrivalSpec& spec, const Trajectory& native);

}  // namespace strangetide::nlp
