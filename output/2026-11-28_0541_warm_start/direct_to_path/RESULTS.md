# direct_to_path

Direct SADAS-NIVEN (skips DADEN..VIDEN on Q2), path mode, plus an in-flight restart at t = 1200 s.

Command: see [run.ps1](../run.ps1); log: [run.log](run.log); warm result: `replan_warm.{csv,json}`.

| Run | Outcome | Fuel (kg) | ETA (s) | Rollouts | Wall (s) |
|---|---|---|---|---|---|
| previous plan, cold | verified_feasible | 4346.3 | 7071.8 | 71 | 1.81 |
| re-plan, cold | verified_feasible | 4307.9 | 7008.3 | 71 | 1.72 |
| re-plan, warm | verified_feasible | 4307.9 | 7008.3 | 15 | 0.65 |
| restart, cold (remaining flight) | verified_feasible | 2873.9 | 7008.3 | 71 | 1.43 |
| restart, warm (remaining flight) | verified_feasible | 2873.9 | 7008.3 | 15 | 0.59 |

- Remapping: path mode: the TOD and deceleration come from the vertical path
- Restart spliced at 1177.4 s: whole-flight fuel 4307.9 kg, ETA +7008.3 s (the full warm re-plan: 4307.9 kg, +7008.3 s).
- The direct-to shortens the route ahead of the TOD. In path mode the TOD and deceleration come from the path, so the warm start only re-centres Mach (M0.740), descent CAS (250 kt) and the sequence: 15 rollouts instead of 71, the same verified schedule. The restart from the previous trajectory (sample at 1177.4 s, before SADAS) optimizes only the remaining flight; spliced with the flown prefix it gives the same whole-flight fuel and ETA as the full re-plan.
