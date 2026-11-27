# Batch 2026-11-28 05:41 - warm-started re-planning (native optimizer)

Re-plans after a route or weather change, warm-started from the previous verified solution (`remap_schedule`, `OptimizerSettings::warm_start`, `restart_problem`, `splice_trajectory`; see [optimizer](../../docs/src/optimizer.md)), against a cold re-plan of the same changed problem.

Run from the repository root after a `windows-release` build: `./output/2026-11-28_0541_warm_start/run.ps1` (each case is `strangetide replan BEFORE AFTER --descent-mode M --out DIR`).

- Build: clang-cl Release, one thread; the process opts out of Windows power throttling (`request_full_cpu_performance`; without it later solves in a process ran 3-4x slower, see [platform](../../docs/src/platform.md)).
- Flight: SGN-HAN on the B737-800 prior (`sgn_han_before.json`: the scenario of `data/scenarios/sgn_han_b738.json` with paths relative to this folder); variants `sgn_han_dct.json`, `sgn_han_hold.json`, `sgn_han_rta*.json`.
- Wall time of a warm re-plan is bounded below by the fixed work: the baseline rollout and replay, the winner's replay and the detailed output rollout (about 0.4 s here).

| # | Experiment | Change | Cold: rollouts / wall | Warm: rollouts / wall | Fuel cold / warm (kg) |
|---|---|---|---|---|---|
| 1 | [direct_to_path](direct_to_path/RESULTS.md) | Direct SADAS-NIVEN (skips DADEN..VIDEN on Q2) | 71 / 1.72 s | 15 / 0.65 s | 4307.9 / 4307.9 |
| 2 | [direct_to_speed](direct_to_speed/RESULTS.md) | Direct SADAS-NIVEN | 428 / 3.19 s | 70 / 0.91 s | 4313.2 / 4313.2 |
| 3 | [hold_path](hold_path/RESULTS.md) | One-lap holding pattern at BISON (STAR) | 71 / 2.03 s | 15 / 0.77 s | 4541.7 / 4541.7 |
| 4 | [hold_speed](hold_speed/RESULTS.md) | One-lap holding pattern at BISON | 428 / 3.69 s | 70 / 0.83 s | 4544.9 / 4544.7 |
| 5 | [rta_minus120_path](rta_minus120_path/RESULTS.md) | RTA at BIVIM moved from 02:20:50Z to 02:18:50Z (+/- 30 s) | 94 / 1.62 s | 33 / 0.83 s | 4347.1 / 4346.9 |
| 6 | [rta_minus120_speed](rta_minus120_speed/RESULTS.md) | RTA at BIVIM moved 120 s earlier | 553 / 3.17 s | 124 / 1.32 s | 4352.8 / 4352.9 |
| 7 | [new_forecast_path](new_forecast_path/RESULTS.md) | New forecast: column weather replaced by GFS gridded winds | 71 / 2.07 s | 15 / 0.57 s | 4293.3 / 4293.3 |

Findings:
- Every warm re-plan was verified by the local search alone (no cold fallback): 3-8x fewer rollouts and 2-4.4x less wall time, with the same verified answer within the tie tolerance (at most 0.2 kg either way).
- Path mode needs the least: the TOD and deceleration are outputs of the path, so only Mach, descent CAS and the sequence are re-centred (15 rollouts).
- A moved RTA outside the Mach window is handled by the residual secant and a least-change bisection instead of a cold search (before that step was added, the same case fell back to the cold search: 112 rollouts).
- Restarting from the previous trajectory optimizes only the remaining flight; the spliced whole flight equals the full re-plan.
- The cold fallback is exercised in `tests/test_warm_start.cpp` (a Mach window that cannot meet the RTA).
