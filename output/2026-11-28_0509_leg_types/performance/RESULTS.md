# Rollout speed and existing results

Base commit `28a991a` built side by side (`build/base_build`, same clang-cl
Release flags and dependencies) and run back to back with this branch on the
same machine.

`strangetide bench --runs 30` (first-build target, 332 NM, RK4 4 s / 2 s, 1,199 steps):

| Build | rollout p50 | p95 | replay end to end |
|---|---|---|---|
| base, run 1 | 12.09 ms | 12.21 ms | 75.1 ms |
| this branch, run 1 | 12.05 ms | 12.34 ms | 74.7 ms |
| base, run 2 | 12.13 ms | 12.46 ms | 75.6 ms |
| this branch, run 2 | 12.05 ms | 12.55 ms | 74.9 ms |

- **Rollout speed is unchanged** (within run-to-run noise). The path-terminator
  tracking costs one segment-role check per committed step, plus one altitude
  evaluation per pending CA/FA/VA leg.
- `[optimizer]` test tag: base 17.7 s / 18.4 s, this branch 17.0 s / 17.5 s.
- The full suite took 13.4 s at the start of the session and 35-37 s later for
  both builds: the machine slowed down (thermal or power state, other sessions);
  the side-by-side runs above are the comparison.
- **Existing results are unchanged:** `fly` on `vvts_n500_baom1s`,
  `sgn_han_b738`, `partial_climb`, `partial_descent`, `partial_hold`,
  `partial_two_points`, `constraints_forms`, `constraints_soft_rta` and
  `constraints_soft_altitude` prints the same status, ETA, fuel and objective
  with both builds (final code); the SGN-HAN test still solves to 4351.6 kg.
