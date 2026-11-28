#pragma once

// Sparse multiphase NLP on CasADi/Ipopt (plan section 3 and milestone 5).
// EXPERIMENTAL, unsupported: replay-verified on all 13 scenarios
// (output/2026-11-28_1414_nlp_matrix_fixes), but slow (0.5-300 s per solve). Built only with
// -DSTRANGETIDE_EXPERIMENTAL_NLP=ON -DSTRANGETIDE_WITH_CASADI=ON (library
// strangetide_nlp; on Windows MinGW g++ only). strangetide_core never depends
// on it.
//
// Formulation (see docs/src/nlp/arrival_nlp.md):
//  - one fixed legal phase sequence (phases.hpp); each phase normalized to
//    tau in [0, 1] with a free duration T_k (fixed for transits), dx/dtau =
//    T_k f(x, u); phase-end states carried into the next phase (linkage);
//  - the reduced along-path model (arrival_model.hpp) as one compact CasADi MX
//    stage function built from the same template as its native twin, with the
//    aircraft tables and the WeatherModel samples as C2 B-splines;
//  - transcription: direct multiple shooting with an RK4 map (M steps per
//    interval) or Hermite-Simpson collocation (separated form), piecewise-
//    constant controls in both;
//  - constraints: event equalities (fix stations, the 10,000 ft capture),
//    windows at fixes (RTA, altitude, speed) and at the gate, path
//    inequalities at every node (placards with a back-off, minimum speed,
//    buffet, procedure caps, cruise Mach range, level cruise/holds), reserve
//    and landing mass;
//  - scaling: fixed scales per quantity for variables, residuals and cost.
//
// Acceptance: every solution is replayed (replay.hpp); only a verified
// iterate is returned as the trajectory, otherwise the verified fallback.

#include <casadi/casadi.hpp>

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "strangetide/nlp/initial_guess.hpp"
#include "strangetide/nlp/replay.hpp"

namespace strangetide::nlp {

enum class Transcription { MultipleShooting, HermiteSimpson };
std::string_view to_string(Transcription t);

struct NlpSettings {
    Transcription transcription = Transcription::MultipleShooting;
    int rk4_steps = 2;  // multiple shooting: RK4 steps per interval

    // Objective: fuel + c_t time (problem) + small regularization (kg).
    double reg_gamma = 0.02;      // kg per (1 deg change of gamma between intervals)^2
    double reg_eta = 0.5;         // kg per (throttle change)^2
    double reg_sb = 0.5;          // kg per (speedbrake change)^2
    double speedbrake_cost = 0.05;  // kg per 100 s at full speedbrake (breaks the fuel-neutral degeneracy)

    // Ipopt.
    int max_iter = 800;
    double tol = 1e-7;
    // "Acceptable" stops must be near-optimal too (Ipopt's default dual
    // tolerance there is 1e10, which leaves multipliers useless for warm starts).
    double acceptable_tol = 1e-5;
    double acceptable_dual_inf_tol = 1.0;
    double acceptable_constr_viol_tol = 1e-4;
    double acceptable_compl_inf_tol = 1e-3;
    int acceptable_iter = 15;
    int print_level = 0;
    bool exact_hessian = true;
    std::string linear_solver = "mumps";
    std::string mu_strategy = "adaptive";
    double max_wall_time = 300.0;

    // Generate C code for the stage function and every derivative CasADi builds
    // from it (der_options), and compile it at run time with `jit_compiler`
    // (CasADi shell importer). The NLP-level graph stays MX and calls the
    // compiled kernels through map. Plan: "generate and compile ... callbacks
    // when profiling justifies it" - without it the MX virtual machine spends
    // about 1 s per Hessian of the Lagrangian on the first-build arrival.
    bool jit = false;
    std::string jit_compiler = "gcc";
    std::string jit_flags = "-O1";

    // Ipopt warm-start options (used when solve(..., warm = true) with optimal
    // multipliers of the same structure and transcription).
    double warm_mu_init = 1e-6;
    double warm_bound_push = 1e-9;
    double warm_bound_frac = 1e-9;
    double warm_slack_bound_push = 1e-9;
    double warm_slack_bound_frac = 1e-9;
    double warm_mult_bound_push = 1e-9;
    std::string warm_mu_strategy = "monotone";
    // A record spliced across a structure change (WarmStart::partial: phases
    // filled or remapped with zero multipliers, spans rescaled): a barrier start
    // that lets Ipopt move the active set.
    double partial_warm_mu_init = 1e-3;
    double partial_warm_bound_push = 1e-5;
    std::string partial_warm_mu_strategy = "adaptive";

    // Surrogates and replay.
    SurrogateOptions surrogate;
    NlpReplayTolerances replay;
};

struct NlpSolveStats {
    std::string status;
    bool success = false;
    // Dual warm start used (false: cold options, also when the record's duals
    // were not optimal or come from another transcription).
    bool warm = false;
    bool partial_warm = false;  // with the moderate options of a partial splice
    int iterations = 0;
    double solve_wall = 0;  // s: Ipopt incl. function evaluations
    double build_wall = 0;  // s: surrogates, CasADi graph and solver construction
    double objective = kNaN;
    int variables = 0, constraints = 0, intervals = 0;
    // Wall time in the NLP callbacks (CasADi stats): f, g, grad_f, jac_g, hess_l.
    double t_f = 0, t_g = 0, t_grad_f = 0, t_jac_g = 0, t_hess_l = 0;
};

enum class NlpOutcome {
    Verified,     // the solver converged and replay accepted the iterate
    Unverified,   // the solver returned an iterate that replay rejected: never reported as the solution
    Unsupported,  // the phase derivation rejected the structure (no Ipopt solve attempted)
    Failed,       // the solver failed (or the problem could not be built)
};
std::string_view to_string(NlpOutcome outcome);

struct NlpResult {
    NlpOutcome outcome = NlpOutcome::Failed;
    std::string reason;
    ArrivalSpec spec;                      // the structure solved (after mesh refinement)
    WarmStart solution;                    // last iterate with multipliers: the warm-start record for re-solves
    std::optional<NlpReplayReport> replay;
    // The verified NLP trajectory (its replay; spliced behind the fallback's
    // flown prefix when the fallback starts before the NLP), or the fallback.
    // Without a verified trajectory and without a fallback: an explicit
    // non-trajectory (RunStatus::IntegrationFailure, margin nlp.verified = -1),
    // never a default (vacuously feasible) one.
    Trajectory trajectory;
    // `trajectory` is the fallback: the NLP iterate was not verified, or it was
    // verified but its replayed objective does not beat the fallback's over the
    // same flight (a local NLP can converge to a worse local optimum). Only a
    // feasible fallback is used.
    bool fallback = false;
    bool improved = false;                 // verified and better than the fallback beyond the tie tolerance
    // kg: max(replay fuel_absolute, fuel_fraction x fuel) + time_cost x crossing_time.
    double tie_tolerance = 0;
    double candidate_objective = kNaN;     // the NLP trajectory's objective over the fallback's flight
    double fallback_objective = kNaN;
    NlpSolveStats stats;                   // the solve of the reported round
    int round = -1;                        // the reported mesh-refinement round
    std::vector<NlpSolveStats> rounds;     // every solve (mesh refinement rounds)
    double nlp_fuel = kNaN, nlp_time = kNaN;  // of the NLP iterate
    double wall_time = 0;                  // s: everything (build, solves, replays)
    Diagnostics diagnostics;
};

// The CasADi stage function of the reduced model, built from the same template
// as smooth_stage() with the surrogates as casadi::Function::bspline objects
// (identical knots and coefficients): (x[4], u[3], t, frac, cfg[12]) ->
// (xdot[4], aux[ArrivalNlp::aux_names()]).
casadi::Function make_stage_function(const Surrogates& surrogates, const ModelConstants& constants,
                                     const casadi::Dict& options = casadi::Dict());

// One constraint or variable-bound violation at a candidate point (in the NLP's
// scaled residual units for constraints, physical units for variable bounds).
struct ConstraintViolation {
    std::string phase;  // phase id
    std::string kind;   // "bound", "defect", "defect_mid", "link", "path", "path_mid", "event"
    std::string name;   // variable or constraint name
    int index = -1;     // node or interval index (-1 for phase scalars and events)
    double value = 0;
    double lb = -kInf, ub = kInf;
    double violation = 0;  // excess beyond [lb, ub] (> 0, or +inf if non-finite)
};

// One NLP instance (structure, data and solver).
class ArrivalNlp {
public:
    ArrivalNlp(const Problem& problem, const ProfileParams& profile, ArrivalSpec spec, const NlpSettings& settings);
    ~ArrivalNlp();
    ArrivalNlp(const ArrivalNlp&) = delete;
    ArrivalNlp& operator=(const ArrivalNlp&) = delete;

    // Solve from `init` (compatible with spec()). warm: pass its multipliers and
    // use the Ipopt warm-start options. The iterate is unpacked into
    // `solution` (with multipliers).
    NlpSolveStats solve(const WarmStart& init, bool warm, WarmStart& solution);

    // Evaluate every variable bound (before clamping) and every NLP constraint
    // (at the clamped point Ipopt receives) at `point`; returns all entries
    // whose violation exceeds `tol`. Does not construct the Ipopt solver.
    [[nodiscard]] std::vector<ConstraintViolation> evaluate(const WarmStart& point, double tol = 1e-6) const;

    // Change the bounds of one event window without rebuilding the solver (same
    // structure): `id` as in WindowSpec::id; `mach` selects the basis of a
    // speed window (a restriction with a CAS and a Mach bound has one window
    // per basis, and the call needs it). The bounds are taken as enforced: the
    // caller applies any inset (SpecOptions::window_*_inset), in the window's
    // unit (s, m in its datum, m/s CAS or Mach). Returns false when no window,
    // or more than one, matches (nothing is changed then).
    bool set_window(const std::string& id, double lower, double upper, std::optional<bool> mach = std::nullopt);

    [[nodiscard]] const ArrivalSpec& spec() const;
    [[nodiscard]] const Surrogates& surrogates() const;
    // Surrogate shape-check findings (warnings; an error aborts construction).
    [[nodiscard]] const Diagnostics& diagnostics() const;
    [[nodiscard]] double build_wall() const;
    // The CasADi stage function (x[4], u[3], t, frac, cfg[12]) -> (xdot[4], aux).
    [[nodiscard]] const casadi::Function& stage_function() const;
    // Names of the aux outputs, in order.
    [[nodiscard]] static const std::vector<std::string>& aux_names();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Solve, refine the mesh where the smooth-model interval error exceeds the
// tolerance or an interval is longer than twice its kind's target (warm-started
// on the refined mesh), replay every converged round and decide the outcome:
// the verified round with the lowest replayed objective is the candidate, and
// it replaces `fallback` (a verified trajectory) only when it beats it over the
// same flight. A non-verified iterate never replaces `fallback`.
struct ArrivalOptions {
    int refine_rounds = 0;
    // Extra refinement rounds attempted only when every converged round so far
    // was rejected by replay (e.g. crossing-time drift on a long flight);
    // skipped once a round verifies.
    int extra_refine_if_unverified = 2;
    // m, m, m/s, kg per interval. A speed error persists: 0.002 m/s over a
    // 4000 s cruise is 8 m, so the speed tolerance is the tight one.
    NlpX refine_tolerance = {2.0, 0.5, 0.002, 0.02};
    int max_intervals_per_phase = 96;
};
NlpResult solve_arrival(const Problem& problem, const ProfileParams& profile, ArrivalSpec spec, const WarmStart& init,
                        bool warm, const NlpSettings& settings, const ArrivalOptions& options = {},
                        const Trajectory* fallback = nullptr);

// Construct an explicit Unsupported result when derive_arrival_spec rejects the
// structure (no Ipopt solve). Keeps a verified fallback when provided, else
// attaches the explicit non-trajectory (never a default vacuously feasible one).
NlpResult unsupported_result(const Diagnostics& diagnostics, const std::string& reason = {},
                             const Trajectory* fallback = nullptr);

}  // namespace strangetide::nlp
