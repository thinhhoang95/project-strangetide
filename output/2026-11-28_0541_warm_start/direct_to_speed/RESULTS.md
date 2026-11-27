# direct_to_speed

Direct SADAS-NIVEN, speed mode, plus the restart at t = 1200 s.

Command: see [run.ps1](../run.ps1); log: [run.log](run.log); warm result: `replan_warm.{csv,json}`.

| Run | Outcome | Fuel (kg) | ETA (s) | Rollouts | Wall (s) |
|---|---|---|---|---|---|
| previous plan, cold | verified_feasible | 4351.6 | 7050.2 | 428 | 3.16 |
| re-plan, cold | verified_feasible | 4313.2 | 6986.6 | 428 | 3.19 |
| re-plan, warm | verified_feasible | 4313.2 | 6986.6 | 70 | 0.91 |
| restart, cold (remaining flight) | verified_feasible | 2879.1 | 6986.6 | 428 | 3.18 |
| restart, warm (remaining flight) | verified_feasible | 2879.1 | 6986.6 | 70 | 0.84 |

- Remapping: TOD 161.6 NM before the gate (10.2 NM from the estimate) -> 161.6 NM; deceleration 3.0 NM before the gate
- Restart spliced at 1177.4 s: whole-flight fuel 4313.2 kg, ETA +6986.6 s (the full warm re-plan: 4313.2 kg, +6986.6 s).
- Speed mode remaps the TOD by its offset from the energy estimate (10.2 NM) and the deceleration by distance to the gate (3.0 NM); both land on the cold optimum, so the local 3 x 3 window and its refinement verify the same schedule in 70 rollouts instead of 428.
