# hold_speed

One-lap holding pattern at BISON, speed mode.

Command: see [run.ps1](../run.ps1); log: [run.log](run.log); warm result: `replan_warm.{csv,json}`.

| Run | Outcome | Fuel (kg) | ETA (s) | Rollouts | Wall (s) |
|---|---|---|---|---|---|
| previous plan, cold | verified_feasible | 4351.6 | 7050.2 | 428 | 3.25 |
| re-plan, cold | verified_feasible | 4544.9 | 7417.1 | 428 | 3.69 |
| re-plan, warm | verified_feasible | 4544.7 | 7387.3 | 70 | 0.83 |

- Remapping: TOD 161.6 NM before the gate (10.2 NM from the estimate) -> 163.9 NM; deceleration 3.0 NM before the gate
- The remapped TOD (163.9 NM before the gate, holds excluded) is within 0.3 NM of where the local search ends up; the warm search also finds M0.745 slightly better than the cold search (4544.7 vs 4544.9 kg, 30 s earlier), 70 rollouts instead of 428.
