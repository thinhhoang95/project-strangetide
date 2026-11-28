#pragma once

// Sparse multiphase NLP on CasADi/Ipopt (plan section 3 and milestone 5).
// Optional: built only with -DSTRANGETIDE_WITH_CASADI=ON (library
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

    // Ipopt warm-start options (used when solve(..., warm = true)).
    double warm_mu_init = 1e-6;
    double warm_bound_push = 1e-9;
    double warm_bound_frac = 1e-9;
    double warm_slack_bound_push = 1e-9;
    double warm_slack_bound_frac = 1e-9;
    double warm_mult_bound_push = 1e-9;
    std::string warm_mu_strategy = "monotone";

    // Surrogates and replay.
    SurrogateOptions surrogate;
    NlpReplayTolerances replay;
};

struct NlpSolveStats {
    std::string status;
    bool success = false;
    bool warm = false;  // dual warm start used (false: cold options, also when the record's duals were not optimal)
    int iterations = 0;
    double solve_wall = 0;  // s: Ipopt incl. function evaluations
    double build_wall = 0;  // s: surrogates, CasADi graph and solver construction
    double objective = kNaN;
    int variables = 0, constraints = 0, intervals = 0;
    // Wall time in the NLP callbacks (CasADi stats): f, g, grad_f, jac_g, hess_l.
    double t_f = 0, t_g = 0, t_grad_f = 0, t_jac_g = 0, t_hess_l = 0;
};

enum class NlpOutcome {
    Verified,    // the solver converged and replay accepted the iterate
    Unverified,  // the solver returned an iterate that replay rejected: never reported as the solution
    Failed,      // the solver failed (or the problem could not be built)
};
std::string_view to_string(NlpOutcome outcome);

struct NlpResult {
    NlpOutcome outcome = NlpOutcome::Failed;
    std::string reason;
    ArrivalSpec spec;                      // the structure solved (after mesh refinement)
    WarmStart solution;                    // last iterate with multipliers: the warm-start record for re-solves
    std::optional<NlpReplayReport> replay;
    Trajectory trajectory;                 // the verified NLP trajectory (replay), or the fallback
    // `trajectory` is the fallback: the NLP iterate was not verified, or it was
    // verified but its replayed objective does not beat the fallback's (a local
    // NLP can converge to a worse local optimum).
    bool fallback = false;
    bool improved = false;                 // verified and better than the fallback beyond the tie tolerance
    double tie_tolerance = 0;              // kg: max(replay fuel_absolute, fuel_fraction x fuel)
    NlpSolveStats stats;                   // last solve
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

    // Change the RTA / window bounds of an event without rebuilding the solver
    // (same structure): `id` as in WindowSpec::id. Returns false if absent.
    bool set_window(const std::string& id, double lower, double upper);

    [[nodiscard]] const ArrivalSpec& spec() const;
    [[nodiscard]] const Surrogates& surrogates() const;
    [[nodiscard]] double build_wall() const;
    // The CasADi stage function (x[4], u[3], t, frac, cfg[12]) -> (xdot[4], aux).
    [[nodiscard]] const casadi::Function& stage_function() const;
    // Names of the aux outputs, in order.
    [[nodiscard]] static const std::vector<std::string>& aux_names();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Solve, replay, refine the mesh where the smooth-model interval error exceeds
// the tolerance (warm-started on the refined mesh), and decide the outcome. A
// non-verified iterate never replaces `fallback` (a verified trajectory).
struct ArrivalOptions {
    int refine_rounds = 0;
    NlpX refine_tolerance = {5.0, 1.0, 0.02, 0.05};  // m, m, m/s, kg per interval
    int max_intervals_per_phase = 64;
};
NlpResult solve_arrival(const Problem& problem, const ProfileParams& profile, ArrivalSpec spec, const WarmStart& init,
                        bool warm, const NlpSettings& settings, const ArrivalOptions& options = {},
                        const Trajectory* fallback = nullptr);

}  // namespace strangetide::nlp
