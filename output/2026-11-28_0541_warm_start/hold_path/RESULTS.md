# hold_path

One-lap holding pattern at BISON (STAR), path mode.

Command: see [run.ps1](../run.ps1); log: [run.log](run.log); warm result: `replan_warm.{csv,json}`.

| Run | Outcome | Fuel (kg) | ETA (s) | Rollouts | Wall (s) |
|---|---|---|---|---|---|
| previous plan, cold | verified_feasible | 4346.3 | 7071.8 | 71 | 1.80 |
| re-plan, cold | verified_feasible | 4541.7 | 7442.6 | 71 | 2.03 |
| re-plan, warm | verified_feasible | 4541.7 | 7442.6 | 15 | 0.77 |

- Remapping: path mode: the TOD and deceleration come from the vertical path
- The hold adds about 30 NM of racetrack; distance to the gate excludes it, so nothing in the descent moves relative to the gate. Same verified schedule, 15 rollouts instead of 71. The reported T/D distance (194.4 NM) includes the hold laps.
