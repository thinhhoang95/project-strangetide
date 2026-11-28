# Batch 2026-11-28 04:50 — Python binding benchmarks

Performance, scaling, determinism, and per-worker memory evaluation of the optional nanobind Python binding (`strangetide._core`, `STRANGETIDE_BUILD_PYTHON=ON`).

- **Machine:** Windows 11 (`Intel64 Family 6 Model 154 Stepping 3`, 20 logical CPUs, hybrid P+E cores).
- **Build:** clang-cl 19.1.5 Release (`windows-release`), Python 3.13.14, nanobind 3.1.0, numpy 2.5.5.
- **Scenarios:** all 9 scenarios in `data/scenarios/`, including AIRAC-backed `vvts_n500_baom1s.json` and `sgn_han_b738.json` (`STRANGETIDE_AIRAC_DIR=D:/project-strangetide/airac/airac`).
- **Raw measurements:** [benchmark_data.json](benchmark_data.json).

| # | Experiment | Workload | Headline result |
|---|---|---|---|
| 1 | [single_call](single_call/RESULTS.md) | Single-call latency vs C++ CLI (`partial_descent`, `constraints_forms`) | Warm nanobind overhead **13–28 µs** (0.07–0.24% of rollout); cold Python E2E is **4–8 ms faster** than CLI subprocess spawn |
| 2 | [batch_throughput](batch_throughput/RESULTS.md) | `simulate_many` (144 jobs across 9 scenarios) & `optimize_many` (9 scenarios) at 1, 2, 4, 8 threads | `simulate_many`: **3.72×** at 4 threads (**93.1%** eff), **5.29×** at 8 threads (**330.5 traj/s**, **365 sim-hr/s**); `optimize_many`: **2.99×** at 4 threads; 100% bit-for-bit deterministic |
| 3 | [worker_memory](worker_memory/RESULTS.md) | Isolated process memory (`GetProcessMemoryInfo`) on `sgn_han_b738.json` at 1, 2, 4, 8 threads | `simulate_many`: **~0.4–0.5 MB/worker**; `optimize_many` (with per-worker `RolloutCache`): **~10.6 MB/worker** |
