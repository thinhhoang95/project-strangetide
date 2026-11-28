// EXPERIMENTAL, unsupported: Python entry point to the sparse multiphase NLP
// (src/nlp/, CasADi/Ipopt). Compiled into strangetide._core only when the build
// has STRANGETIDE_EXPERIMENTAL_NLP and STRANGETIDE_WITH_CASADI (the target
// strangetide_nlp exists); otherwise _core.nlp_available is False and the
// strangetide.nlp wrapper raises NlpNotBuiltError.
//
// One call, `_nlp_refine`, does what `strangetide_nlp_experiments sgn-han` does
// for any scenario: it re-flies the native optimum densely, derives the
// arrival phase sequence from it (NLP start: the native top of climb by
// default), seeds the NLP from that trajectory, solves with mesh refinement
// and replays. The native trajectory is the fallback: only a replay-verified
// NLP trajectory that beats it replaces it.

#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <cmath>
#include <limits>
#include <string>

#include "strangetide/nlp/arrival_nlp.hpp"
#include "strangetide/nlp/initial_guess.hpp"
#include "strangetide/nlp/phases.hpp"
#include "strangetide/optimizer.hpp"
#include "strangetide/simulator.hpp"

namespace nb = nanobind;

namespace strangetide::python {

namespace {

using nlp::NlpOutcome;
using nlp::NlpResult;
using nlp::NlpSolveStats;

struct NlpRefineOptions {
    int refine_rounds = 1;           // mesh-refinement rounds after the first solve
    double max_wall_time = 300.0;    // s per Ipopt solve
    int max_iter = 800;              // Ipopt iterations per solve
    bool hermite_simpson = false;    // transcription: multiple shooting (default) or Hermite-Simpson
    int print_level = 0;             // Ipopt output level
    // NLP start, elapsed s along the native trajectory; NaN: the native top of climb.
    double start_time = std::numeric_limits<double>::quiet_NaN();
};

NlpResult nlp_refine(const Problem& problem, const OptimizationResult& native, const OptimizerSettings& optimizer,
                     const NlpRefineOptions& o) {
    // A verified native result (with or without soft-constraint slack) is the
    // fallback; replay ranks a zero-slack trajectory ahead of one with slack.
    const bool verified = native.outcome == OptimizationOutcome::VerifiedFeasible ||
                          native.outcome == OptimizationOutcome::VerifiedWithSlack;
    const Trajectory* fallback = verified ? &native.trajectory : nullptr;

    SimSettings rollout = optimizer.rollout;
    rollout.record_samples = true;
    rollout.sample_interval = 1.0;
    const Trajectory dense = simulate(problem, native.best, rollout);
    if (!dense.reached_gate()) {
        Diagnostics d;
        d.error("nlp.spec.native", "the native schedule's dense rollout did not reach the gate", "nlp_refine");
        NlpResult r = nlp::unsupported_result(d, "the native schedule's dense rollout did not reach the gate", fallback);
        r.outcome = NlpOutcome::Failed;
        return r;
    }

    nlp::SpecOptions so;
    so.start_time = o.start_time;
    so.cruise_mach_lo = optimizer.bounds.mach_min;
    so.cruise_mach_hi = optimizer.bounds.mach_max;
    Diagnostics d;
    const auto spec = nlp::derive_arrival_spec(problem, native.best, dense, so, d);
    if (!spec) {
        NlpResult r = nlp::unsupported_result(d, {}, fallback);
        if (d.contains("nlp.spec.native")) r.outcome = NlpOutcome::Failed;
        return r;
    }
    const nlp::WarmStart guess = nlp::guess_from_trajectory(problem, *spec, dense);

    nlp::NlpSettings s;
    s.print_level = o.print_level;
    s.max_iter = o.max_iter;
    s.max_wall_time = o.max_wall_time;
    s.transcription = o.hermite_simpson ? nlp::Transcription::HermiteSimpson : nlp::Transcription::MultipleShooting;
    nlp::ArrivalOptions ao;
    ao.refine_rounds = o.refine_rounds;
    return nlp::solve_arrival(problem, native.best, *spec, guess, false, s, ao, fallback);
}

}  // namespace

void register_nlp(nb::module_& m) {
    nb::enum_<NlpOutcome>(m, "NlpOutcome")
        .value("Verified", NlpOutcome::Verified)
        .value("Unverified", NlpOutcome::Unverified)
        .value("Unsupported", NlpOutcome::Unsupported)
        .value("Failed", NlpOutcome::Failed);

    nb::class_<NlpRefineOptions>(m, "NlpRefineOptions")
        .def(nb::init<>())
        .def_rw("refine_rounds", &NlpRefineOptions::refine_rounds)
        .def_rw("max_wall_time", &NlpRefineOptions::max_wall_time)
        .def_rw("max_iter", &NlpRefineOptions::max_iter)
        .def_rw("hermite_simpson", &NlpRefineOptions::hermite_simpson)
        .def_rw("print_level", &NlpRefineOptions::print_level)
        .def_rw("start_time", &NlpRefineOptions::start_time);

    nb::class_<NlpSolveStats>(m, "NlpSolveStats")
        .def_ro("status", &NlpSolveStats::status)
        .def_ro("success", &NlpSolveStats::success)
        .def_ro("warm", &NlpSolveStats::warm)
        .def_ro("iterations", &NlpSolveStats::iterations)
        .def_ro("solve_wall", &NlpSolveStats::solve_wall)
        .def_ro("build_wall", &NlpSolveStats::build_wall)
        .def_ro("objective", &NlpSolveStats::objective)
        .def_ro("variables", &NlpSolveStats::variables)
        .def_ro("constraints", &NlpSolveStats::constraints)
        .def_ro("intervals", &NlpSolveStats::intervals);

    nb::class_<NlpResult>(m, "NlpResult")
        .def_ro("outcome", &NlpResult::outcome)
        .def_ro("reason", &NlpResult::reason)
        .def_ro("trajectory", &NlpResult::trajectory)
        .def_ro("fallback", &NlpResult::fallback)
        .def_ro("improved", &NlpResult::improved)
        .def_ro("tie_tolerance", &NlpResult::tie_tolerance)
        .def_ro("candidate_objective", &NlpResult::candidate_objective)
        .def_ro("fallback_objective", &NlpResult::fallback_objective)
        .def_ro("nlp_fuel", &NlpResult::nlp_fuel)
        .def_ro("nlp_time", &NlpResult::nlp_time)
        .def_ro("wall_time", &NlpResult::wall_time)
        .def_ro("round", &NlpResult::round)
        .def_ro("stats", &NlpResult::stats)
        .def_ro("rounds", &NlpResult::rounds)
        .def_ro("diagnostics", &NlpResult::diagnostics)
        .def_prop_ro("replay_accepted", [](const NlpResult& r) { return r.replay && r.replay->accepted; })
        .def_prop_ro("replay_reason", [](const NlpResult& r) { return r.replay ? r.replay->reason : std::string(); })
        .def_prop_ro("max_crossing_time_error",
                     [](const NlpResult& r) { return r.replay ? r.replay->max_crossing_time_error : std::nan(""); })
        .def_prop_ro("fuel_error", [](const NlpResult& r) { return r.replay ? r.replay->fuel_error : std::nan(""); });

    m.def("_nlp_refine", &nlp_refine, nb::arg("problem"), nb::arg("native"), nb::arg("optimizer"),
          nb::arg("options") = NlpRefineOptions(), nb::call_guard<nb::gil_scoped_release>(),
          "EXPERIMENTAL: refine a native optimization result with the sparse NLP (CasADi/Ipopt); "
          "the native trajectory is kept unless a replay-verified NLP trajectory beats it.");
}

}  // namespace strangetide::python
