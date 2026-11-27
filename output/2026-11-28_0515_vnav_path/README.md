# Batch 2026-11-28 05:15: VNAV PATH vs the idle (speed) descent

This batch compares the geometric-path descent, VNAV PATH (`descent_mode: path`, now the default), with the idle, speed-on-pitch descent that was the only mode before (`speed`). Each example scenario is optimized three times, one run after another:

- `path/`: this branch, path mode;
- `speed/`: this branch, `--descent-mode speed`;
- `speed_base/`: the base commit `28a991a` (built in `build/base-src`), speed mode only.

Commands (Windows, clang-cl Release, single thread, AIRAC 2501 from `STRANGETIDE_AIRAC_DIR`), in [run_batch.ps1](run_batch.ps1):

```
strangetide fly data/scenarios/<scenario>.json --optimize [--descent-mode path|speed] --out output/2026-11-28_0515_vnav_path/<scenario>/<run>
```

[compare.py](compare.py) takes the metrics from `run.log`, `optimized.json` and `optimized.csv`:

- TOD and decel are the stations flown, in NM before the end;
- max path dev is the informational `vnav.path_deviation` margin (largest tracking deviation once captured);
- speedbrake is the time integral of the deployed fraction, in full-deployment seconds.

| # | Experiment | Path: fuel, outcome | Speed (= base commit) | Solve path / speed / base |
|---|---|---|---|---|
| 1 | [sgn_han_b738](sgn_han_b738/RESULTS.md) | **4346.3 kg**, TOD 164.1 NM, max dev 46 ft, 6 DRAG REQUIRED | 4351.6 kg, TOD 161.6 NM | 1.97 / 6.11 / 5.99 s |
| 2 | [partial_descent](partial_descent/RESULTS.md) | 1296.6 kg, TOD 75.8 NM, 46 ft, no speedbrake | **1290.9 kg** | 0.89 / 1.51 / 1.52 s |
| 3 | [partial_hold](partial_hold/RESULTS.md) | **1942.8 kg**, 3 path builds (hold exit), 39 ft | 2129.5 kg | 1.76 / 8.87 / 9.45 s |
| 4 | [partial_climb](partial_climb/RESULTS.md) | 2041.7 kg (no descent: identical) | 2041.7 kg | 0.16 s each |
| 5 | [partial_two_points](partial_two_points/RESULTS.md) | 1758.8 kg (no descent: identical) | 1758.8 kg | 0.12 s each |
| 6 | [constraints_forms](constraints_forms/RESULTS.md) | **1459.5 kg**, AT FL110 pinned, 37 ft | 1515.0 kg | 1.79 / 14.26 / 15.41 s |
| 7 | [constraints_soft_rta](constraints_soft_rta/RESULTS.md) | **1259.2 kg**, UNABLE RTA SYNB 183.8 s late | 1280.6 kg, the same 183.8 s | 2.70 / 15.55 / 15.08 s |
| 8 | [constraints_soft_altitude](constraints_soft_altitude/RESULTS.md) | **1885.7 kg**, UNABLE ALT XRAY **2202 ft** high | 2148.0 kg, 2862 ft high | 4.22 / 8.83 / 9.11 s |

- **Speed mode is unchanged.** Every speed run equals the base commit: same fuel, time, TOD, deceleration, UNABLE shortfalls and rollout counts. Solve times differ only by run-to-run noise (±1.5 s on 15 s).
- **Fuel:**
  - lower in path mode on 5 of the 6 scenarios with a descent. Two gains are structural: in `partial_hold` and `constraints_soft_altitude`, a restriction below the cruise level keeps the path level at it instead of descending at idle to the gate's floor, because the path never climbs;
  - SGN-HAN is 5 kg lower;
  - `partial_descent` is 5.7 kg higher: the path decelerates from its FMS DECEL point (9.6 NM), where the speed-mode optimizer pushes the onset to the latest feasible 3.0 NM.
- **Path:** the TOD and the deceleration point are outputs of the path. The optimizer picks the descent CAS and lands at or near 250 kt (its lower bound) everywhere except the soft-altitude case (306 kt).
- **Tracking:** at most 37 to 49 ft from the path (the TOD pitch-over, segment breaks and speedbrake cycles).
- **Speedbrake:**
  - SGN-HAN: on the STAR stretch that is steeper than idle (HOBIN to DONMO);
  - `constraints_soft_altitude`: rejoining the path from 11,700 ft above;
  - nowhere else.
- **Solve time:** 1.7x to 8x faster in path mode on the scenarios with a descent, because the TOD x deceleration search is replaced by a 4-point descent CAS grid plus golden section (71 to 136 rollouts against 205 to 957).
- **Rollout and replay cost** ([bench_path.log](bench_path.log), [bench_speed.log](bench_speed.log), [bench_speed_base.log](bench_speed_base.log), first-build target, 40 runs):
  - rollout p50: path 13.41 ms, speed 12.98 ms, base 12.95 ms. Path mode costs +3.6 % per rollout for its two path builds;
  - replay: 82.4 ms against 67.4 ms. The path replay takes 6 % more steps (1215 against 1144), and each step pays for the path guidance.
