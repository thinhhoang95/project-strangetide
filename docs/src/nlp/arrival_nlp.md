# nlp/arrival_nlp

Sparse multiphase NLP on CasADi/Ipopt (plan milestone 5). Optional library `strangetide_nlp`, built only with `-DSTRANGETIDE_WITH_CASADI=ON` (on Windows: MinGW g++, preset `windows-mingw-nlp`). `strangetide_core` never depends on it.

- `make_stage_function(surrogates, constants)`: one compact MX `Function` (x, u, t, frac, cfg) → (xdot, aux), built from the same template as `smooth_stage`.
  - The surrogates are `Function::bspline` objects with the same knots and coefficients. Every input is clamped to the table's padded knot range first, as the native twin does: a CasADi B-spline returns 0 (with a zero gradient) outside its knots.
  - `aux`: CAS, Mach, Hp, EAS, q, p, g, buffet C_L, C_Lmax, Vmin ratio, h_MSL, n, thrust, fuel flow, T, tan(bank).
- `ArrivalNlp(problem, profile, spec, settings)` builds:
  - variables per phase: duration T_k, node states (N+1)×4, controls N×3, and Hermite–Simpson midpoints N×4; all scaled by fixed scales (s 1e5 m, h 1e4 m, V 100 m/s, m 1e4 kg, gamma 0.05 rad, T 1000 s; cost in units of 100 kg);
  - dynamics: dx/dtau = T_k f, with time t = t0 + Σ T_j + tau T_k.
    - Multiple shooting: one RK4 map of M steps per interval, `map`ped over every interval; defect `x_{i+1} - Phi(x_i, u_i)`.
    - Hermite–Simpson, separated form: midpoint and end defects, with the control constant over the interval as in replay.
  - linkage of the phase-end states;
  - path constraints, evaluated from mapped calls of the stage function:
    - at every node (caps, minimum speed, buffet, buffet reserve, ceiling, turn bank, level cruise and holds); a state-only constraint that phase k-1 already imposes at the shared node is not repeated at node 0 of phase k (a duplicated equality made the Jacobian rank-deficient on every multi-phase cruise);
    - buffet (control-dependent) also at node 0 of phase 0 and, with the incoming interval's control, at every interior node (`buffet_left`);
    - Hermite–Simpson: every inequality also at the interval midpoints (`lam_path_mid`);
    - the speed limit below its altitude: `max(limit CAS, Vmin clean + 10 kt)` at every node from its mass and air data;
  - events: fix station, 10,000 ft QNH capture, windows (time, altitude in datum with the two-branch barometric altitude, CAS or Mach); bounds for the final mass (reserve, landing); no speedbrake on the gate phase's last interval when the gate requires it retracted;
  - objective: fuel + c_t (t - t0), plus a small regularization of control changes and a speedbrake cost (breaks the fuel-neutral speedbrake degeneracy);
  - bookkeeping of every block by phase and name (each path constraint with its node range), so primal and duals pack and unpack as `WarmStart` records. The packed initial point is clamped into the variable bounds.
  - An empty spec, or a surrogate check error (`diagnostics()`), aborts construction.
- `solve(init, warm, solution)`:
  - Ipopt with MUMPS, exact Hessian, `mu_strategy` adaptive.
  - "Acceptable" stops are near-optimal too: dual 1.0, constraint 1e-4, complementarity 1e-3, 15 iterations. Ipopt's default acceptable dual tolerance of 1e10 left an acceptable stop's multipliers useless; a warm restart from them diverged.
  - Warm, from an optimal record (`duals_optimal`) of the same transcription: `warm_start_init_point`, `lam_x0`/`lam_g0`, bound push/frac 1e-9, `mu_init` 1e-6, monotone mu. A record spliced across a structure change (`WarmStart::partial`) uses moderate options instead: `mu_init` 1e-3, adaptive mu, push 1e-5 (`NlpSolveStats::partial_warm`). Otherwise only the primal point is reused, with the cold options (`NlpSolveStats::warm` = false).
  - Stats: iterations, solve and build wall time, callback times.
- `set_window(id, lo, hi, mach)`: changes one window without rebuilding the solver. The bounds are taken as enforced (the caller applies the insets). A restriction with a CAS and a Mach bound has one window per basis; the call needs `mach` then, and refuses an ambiguous or unknown id.
- `solve_arrival(...)`:
  1. solve;
  2. for `refine_rounds`: split the intervals whose smooth-model local error exceeds the tolerance, or that are longer than twice their kind's target, splice the solution onto the refined mesh and re-solve warm;
  3. replay every converged round; the verified one with the lowest replayed objective is the candidate (a refinement round that fails replay, fails to converge, or fails to build never discards a verified earlier round; `NlpResult::round`, `stats` of that round);
  4. outcome: `Verified`, `Unverified` (replay rejected) or `Failed`;
  5. select by replayed objective over the same flight (`compare_with_fallback`): a verified candidate replaces the feasible fallback only when it beats it by the tie tolerance max(5 kg, 0.1 %) + c_t × 1 s. A fallback flown from before the NLP start is compared, and returned, spliced with the NLP trajectory. A local NLP can converge to a worse local optimum; Hermite–Simpson on a 2× mesh gave 1460 kg against the native 1269 kg.
  - An unverified iterate is never returned as the trajectory. Without a feasible fallback the trajectory is an explicit non-result (`IntegrationFailure`, margin `nlp.verified` = -1), never a default (vacuously feasible) `Trajectory`.
- `NlpSettings::jit`: compiles the stage function and its derivative functions (`der_options`) with gcc through the CasADi shell importer.
  - On the first build it cut the solve about 6× (86 s → 13 s, both measured under Windows background throttling), but the compilation took about 2 min, so it is off by default.
  - JIT of the whole NLP generated a 117 MB C file.
  - Unthrottled, the MX virtual machine needs about 0.2 s per Ipopt iteration on the first build (72 intervals); most of it is the Hessian of the Lagrangian.

Runtime note (Windows): the CasADi wheel's DLLs use MSVCRT and their own libstdc++; Strawberry g++ 13 targets the UCRT. Consumers of `strangetide_nlp` link libstdc++/libgcc statically and, with a UCRT toolchain, allocate C++ objects on the MSVCRT heap ([msvcrt_heap](msvcrt_heap.md)). Put the casadi directory first on `PATH`.
