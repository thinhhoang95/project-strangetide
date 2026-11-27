# rta_minus120_speed

RTA at BIVIM moved 120 s earlier, speed mode.

Command: see [run.ps1](../run.ps1); log: [run.log](run.log); warm result: `replan_warm.{csv,json}`.

| Run | Outcome | Fuel (kg) | ETA (s) | Rollouts | Wall (s) |
|---|---|---|---|---|---|
| previous plan, cold | verified_feasible | 4351.6 | 7050.2 | 428 | 3.21 |
| re-plan, cold | verified_feasible | 4352.8 | 6958.4 | 553 | 3.17 |
| re-plan, warm | verified_feasible | 4352.9 | 6957.0 | 124 | 1.32 |

- Remapping: TOD 161.6 NM before the gate (10.2 NM from the estimate) -> 161.6 NM; deceleration 3.0 NM before the gate
- Same RTA logic in speed mode: 124 rollouts instead of 553; 0.1 kg more fuel than cold (M0.756 vs M0.755), within the tie tolerance.
