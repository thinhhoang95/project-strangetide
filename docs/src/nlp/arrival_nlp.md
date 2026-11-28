# nlp/arrival_nlp

Sparse multiphase NLP on CasADi/Ipopt (plan milestone 5). Optional library `strangetide_nlp`, built only with `-DSTRANGETIDE_WITH_CASADI=ON` (on Windows: MinGW g++, preset `windows-mingw-nlp`). `strangetide_core` never depends on it.

- `make_stage_function(surrogates, constants)`: one compact MX `Function` (x, u, t, frac, cfg) → (xdot, aux), built from the same template as `smooth_stage`.
  - The surrogates are `Function::bspline` objects with the same knots and coefficients.
  - `aux`: CAS, Mach, Hp, EAS, q, p, g, buffet C_L, C_Lmax, Vmin ratio, h_MSL, n, thrust, fuel flow, T.
- `ArrivalNlp(problem, profile, spec, settings)` builds:
  - variables per phase: duration T_k, node states (N+1)×4, controls N×3, and Hermite–Simpson midpoints N×4; all scaled by fixed scales (s 1e5 m, h 1e4 m, V 100 m/s, m 1e4 kg, gamma 0.05 rad, T 1000 s; cost in units of 100 kg);
  - dynamics: dx/dtau = T_k f, with time t = t0 + Σ T_j + tau T_k.
    - Multiple shooting: one RK4 map of M steps per interval, `map`ped over every interval; defect `x_{i+1} - Phi(x_i, u_i)`.
    - Hermite–Simpson, separated form: midpoint and end defects, with the control constant over the interval as in replay.
  - linkage of the phase-end states (an early hold exit may add a station jump);
  - path constraints at every node (caps, minimum speed, buffet, buffet reserve, ceiling, level cruise and holds), evaluated from one mapped call of the stage function;
  - events: fix station, 10,000 ft QNH capture, windows (time, altitude in datum, CAS or Mach); bounds for the final mass (reserve, landing);
  - objective: fuel + c_t time, plus a small regularization of control changes and a speedbrake cost (breaks the fuel-neutral speedbrake degeneracy);
  - bookkeeping of every block by phase and name, so primal and duals pack and unpack as `WarmStart` records.
- `solve(init, warm, solution)`:
  - Ipopt with MUMPS, exact Hessian, `mu_strategy` adaptive.
  - "Acceptable" stops are near-optimal too: dual 1.0, constraint 1e-4, complementarity 1e-3, 15 iterations. Ipopt's default acceptable dual tolerance of 1e10 left an acceptable stop's multipliers useless; a warm restart from them diverged.
  - Warm: `warm_start_init_point`, `lam_x0`/`lam_g0`, bound push/frac 1e-9, `mu_init` 1e-6, monotone mu. It is used only when the record's duals come from an optimal solve (`WarmStart::duals_optimal`); otherwise only the primal point is reused, with the cold options, and `NlpSolveStats::warm` = false.
  - Stats: iterations, solve and build wall time, callback times.
- `set_window(id, lo, hi)`: changes an RTA or window without rebuilding the solver.
- `solve_arrival(...)`:
  1. solve;
  2. for `refine_rounds`: split the intervals whose smooth-model local error exceeds the tolerance, splice the solution onto the refined mesh and re-solve warm;
  3. replay;
  4. decide the outcome: `Verified`, `Unverified` (replay rejected: `trajectory` is the fallback and `fallback` = true) or `Failed`. A failed refinement round keeps the previous converged round.
  5. select by replayed objective, as the native optimizer does: a verified iterate that does not beat the verified fallback by the tie tolerance, max(5 kg, 0.1 %), keeps the fallback (`improved` = false, `fallback` = true). A local NLP can converge to a worse local optimum; Hermite–Simpson on a 2× mesh gave 1460 kg against the native 1269 kg.
  - An unverified iterate is never returned as the trajectory.
- `NlpSettings::jit`: compiles the stage function and its derivative functions (`der_options`) with gcc through the CasADi shell importer.
  - On the first build it cut the solve about 6× (86 s → 13 s, both measured under Windows background throttling), but the compilation took about 2 min, so it is off by default.
  - JIT of the whole NLP generated a 117 MB C file.
  - Unthrottled, the MX virtual machine needs about 0.2 s per Ipopt iteration on the first build (72 intervals); most of it is the Hessian of the Lagrangian.

Runtime note (Windows): the CasADi wheel's DLLs use MSVCRT and their own libstdc++; Strawberry g++ 13 targets the UCRT. Consumers of `strangetide_nlp` link libstdc++/libgcc statically and allocate C++ objects on the MSVCRT heap ([msvcrt_heap](msvcrt_heap.md)). Put the casadi directory first on `PATH`.
