# rta_minus120_path

RTA at BIVIM moved from 02:20:50Z to 02:18:50Z (+/- 30 s), path mode.

Command: see [run.ps1](../run.ps1); log: [run.log](run.log); warm result: `replan_warm.{csv,json}`.

| Run | Outcome | Fuel (kg) | ETA (s) | Rollouts | Wall (s) |
|---|---|---|---|---|---|
| previous plan, cold | verified_feasible | 4346.3 | 7071.8 | 71 | 1.56 |
| re-plan, cold | verified_feasible | 4347.1 | 6980.8 | 94 | 1.62 |
| re-plan, warm | verified_feasible | 4346.9 | 6979.2 | 33 | 0.83 |

- Remapping: path mode: the TOD and deceleration come from the vertical path
- The previous Mach (M0.740) is 86 s late. The warm start flies the window end in the residual's direction (M0.750, still late), then a secant step on the crossing-time residual lands inside the window, and a least-change bisection with the descent held finds M0.756: 33 rollouts instead of 94, 0.2 kg less fuel than the cold search (which stops at M0.755).
