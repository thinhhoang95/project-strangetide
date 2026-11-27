# new_forecast_path

New forecast: the column weather (ISA+8, 270/40 kt) replaced by GFS gridded winds (data/scenarios/sgn_han_b738_gfs.json), path mode.

Command: see [run.ps1](../run.ps1); log: [run.log](run.log); warm result: `replan_warm.{csv,json}`.

| Run | Outcome | Fuel (kg) | ETA (s) | Rollouts | Wall (s) |
|---|---|---|---|---|---|
| previous plan, cold | verified_feasible | 4346.3 | 7071.8 | 71 | 1.74 |
| re-plan, cold | verified_feasible | 4293.3 | 6905.3 | 71 | 2.07 |
| re-plan, warm | verified_feasible | 4293.3 | 6905.3 | 15 | 0.57 |

- Remapping: path mode: the TOD and deceleration come from the vertical path
- The route is unchanged; the weather and the epoch change. The previous schedule is still the optimum under the new forecast: verified in 15 rollouts instead of 71.
