# Batch 2026-11-28 00:20: first trajectory runs

First runs of the trajectory library after implementing plan milestones 1, 2 and
the first version of 4. Release build, g++ 13.2 (MinGW-w64), single thread,
synthetic aircraft `SYN-TWIN-1@0.1.0`. Every number comes from the synthetic
model and is an engineering check, not aircraft accuracy.

| # | Experiment | Command | Outcome | Notes |
|---|---|---|---|---|
| 01 | [First build target](01_first_build_target/results.md) | `strangetide demo --out .../01_first_build_target` | Baseline feasible. Optimized fuel -7.2 %. Wind change breaks the old schedule (gate 3,146 ft high). Re-plan verified. | Plan section 6 "first build target" |
| 02 | [VVTS real AIRAC route](02_vvts_n500_baom1s/results.md) | `strangetide fly data/scenarios/vvts_n500_baom1s.json --optimize --out .../02_vvts_n500_baom1s` | Baseline feasible. Optimized fuel -4.1 %, replay-verified. | AIRAC 2501: PANDI N500 BAOMY + BAOM1S/07L, gate TSH |
| 03 | [Single-prediction latency](03_bench/results.md) | `strangetide bench --runs 30` | Rollout p50 25.3 ms, replay 72.7 ms | Benchmark "single prediction" workload |

Artifacts per experiment: `console.log`, plus `*.csv` (UTC samples) and `*.json`
(crossings, signed margins, events, versions) for each trajectory.

> Superseded: numbers for experiment 01 were recomputed after the guidance changes in
> [2026-11-28_0052_sgn_han_b738/03_first_build_rerun](../2026-11-28_0052_sgn_han_b738/03_first_build_rerun/results.md).
