# nlp/arrival_nlp

Sparse multiphase NLP on CasADi/Ipopt (plan milestone 5). Optional library `strangetide_nlp`, built only with `-DSTRANGETIDE_WITH_CASADI=ON` (on Windows: MinGW g++, preset `windows-mingw-nlp`). `strangetide_core` never depends on it.

- `make_stage_function(surrogates, constants)`: one compact MX `Function` (x, u, t, frac, cfg) → (xdot, aux), built from the same template as `smooth_stage`.
  - The surrogates are `Function::bspline` objects with the same knots and coefficients. Every input is clamped to the table's padded knot range first, as the native twin does: a CasADi B-spline returns 0 (with a zero gradient) outside its knots.
  - `aux`: CAS, Mach, Hp, EAS, q, p, g, buffet C_L, C_Lmax, Vmin ratio, h_MSL, n, thrust, fuel flow, T, tan(bank).
- `ArrivalNlp(problem, profile, spec, settings)` builds:
  - variables per phase: duration T_k, node states (N+1)×4, controls N×3, Hermite–Simpson midpoints N×4, and—when weather is time-varying (`!sg.time_invariant`)—an explicit sparse phase-start time variable `t_k` linked by `t_k - t_{k-1} - T_{k-1} = 0` (eliminates dense cumulative-sum coupling `Σ T_j` in `jac_g` and `hess_l`, cutting per-iteration cost ~2.4× on gridded weather; time-invariant solves keep the cumulative sum). All scaled by fixed scales (s 1e5 m, h 1e4 m, V 100 m/s, m 1e4 kg, gamma 0.05 rad, T 1000 s; cost in units of 100 kg);
  - soft constraints (`Problem::soft`): one nonnegative slack variable `s >= 0` per unique soft margin id (scaled by 10 s, 100 ft or 10 kt-eq), with the native quadratic-plus-linear penalty `w (s² + a s)` in the objective. Two-sided soft windows split into `:lo`/`:hi` rows sharing one slack variable; soft persisting speed caps relax against the same `soft_id`. A compact `soft_eval_fn` computes exact un-insetted shortfalls against `met_lower`/`met_upper` into `WarmStart::soft_slacks`;
  - dynamics: dx/dtau = T_k f, with time t = t_k + tau T_k.
    - Multiple shooting: one RK4 map of M steps per interval, `map`ped over every interval; defect `x_{i+1} - Phi(x_i, u_i)`.
    - Hermite–Simpson, separated form: midpoint and end defects, with the control constant over the interval as in replay.
  - linkage of the phase-end states (and phase-start times when sparse);
  - path constraints, evaluated from mapped calls of the stage function:
    - at every node (caps, minimum speed, buffet, buffet reserve, ceiling, turn bank, level cruise and holds); a state-only constraint that phase k-1 already imposes at the shared node is not repeated at node 0 of phase k (a duplicated equality made the Jacobian rank-deficient on every multi-phase cruise);
    - buffet (control-dependent) also at node 0 of phase 0 and, with the incoming interval's control, at every interior node (`buffet_left`);
    - Hermite–Simpson: every inequality also at the interval midpoints (`lam_path_mid`);
    - the speed limit below its altitude: `max(limit CAS, Vmin clean + 10 kt)` at every node from its mass and air data;
  - events: fix station, 10,000 ft QNH capture/release (`End::BaroAltitude`), TOC level-off (`End::PressureAltitude`, propagating `end_level` so a following `Cruise` skips its redundant node-0 `"level"` equality), windows (time, altitude in datum with the two-branch barometric altitude, CAS or Mach), plus `ArrivalSpec::start_windows` registered in `soft_eval_fn` at node 0 for crossings coincident with `t0`; bounds for the final mass (reserve, landing); no speedbrake on the gate phase's last interval when the gate requires it retracted;
  - objective: fuel + c_t (t - t0) + soft-constraint penalty, plus a small regularization of control changes and a speedbrake cost (breaks the fuel-neutral speedbrake degeneracy);
  - bookkeeping of every block by phase and name (each path constraint with its node range), so primal and duals pack and unpack as `WarmStart` records. The packed initial point is clamped into the variable bounds.
  - An empty spec, or a surrogate check error (`diagnostics()`), aborts construction.
- `evaluate(point, tol)`: evaluates all variable bounds (pre-clamping) and all NLP constraints (at the clamped point Ipopt receives) without constructing Ipopt, returning `ConstraintViolation` records for seed diagnostics (`strangetide_nlp_experiments seed-check`).
- `solve(init, warm, solution)`:
  - Ipopt with MUMPS, exact Hessian, `mu_strategy` adaptive.
  - "Acceptable" stops are near-optimal too: dual 1.0, constraint 1e-4, complementarity 1e-3, 15 iterations. Ipopt's default acceptable dual tolerance of 1e10 left an acceptable stop's multipliers useless; a warm restart from them diverged.
  - Warm, from an optimal record (`duals_optimal`) of the same transcription: `warm_start_init_point`, `lam_x0`/`lam_g0`, bound push/frac 1e-9, `mu_init` 1e-6, monotone mu. A record spliced across a structure change (`WarmStart::partial`) uses moderate options instead: `mu_init` 1e-3, adaptive mu, push 1e-5 (`NlpSolveStats::partial_warm`). Otherwise only the primal point is reused, with the cold options (`NlpSolveStats::warm` = false).
  - Stats: iterations, solve and build wall time, callback times.
- `set_window(id, lo, hi, mach)`: changes one window (hard or soft) without rebuilding the solver. The bounds are taken as enforced (the caller applies the insets). A restriction with a CAS and a Mach bound has one window per basis; the call needs `mach` then, and refuses an ambiguous or unknown id.
- `unsupported_result(diagnostics, reason, fallback)`: builds an immediate `NlpOutcome::Unsupported` result (zero Ipopt rounds, wall time 0, verified fallback preserved when provided) when `derive_arrival_spec` rejects an unrepresentable structure or start.
- `solve_arrival(...)`:
  1. reject an empty `ArrivalSpec` immediately (`NlpOutcome::Failed`, no Ipopt call); otherwise solve;
  2. for `refine_rounds` (default `max_intervals_per_phase = 96`), plus up to `extra_refine_if_unverified` (default 2) additional rounds attempted only when no converged round has verified in replay yet: split intervals whose smooth-model local error exceeds the tolerance or that are longer than twice their kind's target; when the round was rejected by replay, also mark intervals containing replay-caught path violations and (if crossing-time error exceeded tolerance) re-align shifted arc entry/midpoint/exit `tau` nodes to the solution's actual station profile. Splice the solution onto the refined mesh and re-solve warm (with a single cold-barrier retry from the same primal iterate if a tight dual warm start stalls/declares infeasibility without hitting wall time);
  3. replay every converged round; among verified rounds, rank strict-feasible (`all_met()`, class 0) ahead of feasible-with-slack (class 1) and choose the lowest replayed objective (a refinement round that fails replay, fails to converge, or fails to build never discards a verified earlier round; `NlpResult::round`, `stats` of that round);
  4. outcome: `Verified`, `Unverified` (replay rejected), `Unsupported` (rejected in spec derivation), or `Failed`;
  5. select by replayed objective over the same flight (`compare_with_fallback`, with the same class-0 ahead of class-1 ranking): a verified candidate replaces a feasible fallback only when it beats it by the tie tolerance max(5 kg, 0.1 %) + c_t × 1 s. A fallback flown from before the NLP start is compared, and returned, spliced with the NLP trajectory. A local NLP can converge to a worse local optimum; Hermite–Simpson on a 2× mesh gave 1460 kg against the native 1269 kg.
  - An unverified iterate is never returned as the trajectory. Without a feasible fallback the trajectory is an explicit non-result (`IntegrationFailure`, margin `nlp.verified` = -1), never a default (vacuously feasible) `Trajectory`.
- `NlpSettings::jit`: compiles the stage function and its derivative functions (`der_options`) with gcc through the CasADi shell importer.
  - On the first build it cut the solve about 6× (86 s → 13 s, both measured under Windows background throttling), but the compilation took about 2 min, so it is off by default.
  - JIT of the whole NLP generated a 117 MB C file.
  - Unthrottled, the MX virtual machine needs about 0.2 s per Ipopt iteration on the first build (72 intervals); most of it is the Hessian of the Lagrangian.

Runtime note (Windows): the CasADi wheel's DLLs use MSVCRT and their own libstdc++; Strawberry g++ 13 targets the UCRT. Consumers of `strangetide_nlp` link libstdc++/libgcc statically and, with a UCRT toolchain, allocate C++ objects on the MSVCRT heap ([msvcrt_heap](msvcrt_heap.md)). Put the casadi directory first on `PATH`.
