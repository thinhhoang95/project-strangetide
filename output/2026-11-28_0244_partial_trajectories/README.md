# Batch 2026-11-28 02:44 — partial trajectories

Partial runs from minimal, friendly scenario input: start anywhere along the route in any phase, end at a fix, and FMS holds. Each run first flies the automatically planned baseline, then optimizes. Command:

```
strangetide fly data/scenarios/<scenario>.json --optimize --out output/2026-11-28_0244_partial_trajectories/<scenario>
```

- **Build:** g++ Release (`build/gcc-release`), after the review-1 sprint. The source tree is uncommitted at the time of the runs; the next commit contains it.
- **Common inputs:**
  - aircraft: the synthetic twinjet;
  - weather: ISA column, as in each scenario file;
  - no mass, fuel, flaps, cruise level, TOD, deceleration or turn sizing is given — all are planned (each step shows as an `info` line in `run.log`).
- **Files per experiment:** `run.log` (console report), `baseline.csv/.json` and `optimized.csv/.json` (samples, crossings, events, margins), `RESULTS.md`.

| # | Experiment | Start → end | Baseline fuel | Optimized (replay-verified) | Solve | Notes |
|---|---|---|---|---|---|---|
| 1 | [partial_descent](partial_descent/RESULTS.md) | mid-route FL240, −1500 fpm → approach gate SYNG | 1548.5 kg | **1405.4 kg** (−9.2 %) | 17.9 s | no climb from a descending start; auto TOD 76.7 NM |
| 2 | [partial_climb](partial_climb/RESULTS.md) | 5000 ft QNH, +2000 fpm → SYNA in cruise | 2075.7 kg | **2041.7 kg** (−1.6 %) | 0.4 s | levels at the FL150 climb constraint, auto cruise FL350, no descent |
| 3 | [partial_hold](partial_hold/RESULTS.md) | FL250 cruise → 2-lap HM hold at SYNB → gate | 2367.0 kg | **2167.4 kg** (−8.4 %) | 60.9 s | hold flown level at FL150 at 225 kt |
| 4 | [partial_two_points](partial_two_points/RESULTS.md) | FL120 climbing at P1 → P2 (two arbitrary points) | 1795.9 kg | **1758.8 kg** (−2.1 %) | 0.3 s | auto cruise FL350, end in cruise |

- **Outcome:** all four are `verified_feasible`; every margin is satisfied in the baseline and in the optimized trajectory. The replay agrees within 0.19 s at crossings and 0.11 kg in fuel.
- **Solve time:** concurrent runs, so wall times are indicative. Runs without a descent search only Mach (8 rollouts). Runs with a descent use the joint TOD × deceleration grid (337–428 rollouts).
