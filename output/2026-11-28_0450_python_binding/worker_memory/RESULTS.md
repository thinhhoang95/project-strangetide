# Memory per worker thread

Measured in fresh isolated Python subprocesses using Windows `GetProcessMemoryInfo` (`WorkingSetSize`, `PrivateUsage`, `PeakWorkingSetSize`) on the largest scenario (`sgn_han_b738.json`, 751 NM, 32 crossings, AIRAC-backed).

- Note: loading the AIRAC text files temporarily peaks process memory at ~121.7 MB before releasing the temporary parser tables; the `after` column measures steady private memory held immediately after the batch completes while results are live in Python.

| Workload | Threads | Private bytes after batch (MB) | Working set after batch (MB) | Delta vs 1 thread (MB) | Est. memory per added worker (MB) |
|---|---:|---:|---:|---:|---:|
| `simulate_many` (32 jobs, full) | 2 | 69.26 | 79.19 | — | — |
| `simulate_many` (32 jobs, full) | 4 | 69.56 | 79.50 | +0.30 (vs 2t) | ~0.15 |
| `simulate_many` (32 jobs, full) | 8 | 71.97 | 81.81 | +2.71 (vs 2t) | **~0.45** |
| `simulate_many` (32 jobs, `summary_only`) | 4 | 63.88 | 73.77 | — | — |
| `simulate_many` (32 jobs, `summary_only`) | 8 | 65.45 | 75.31 | +1.57 (vs 4t) | **~0.39** |
| `optimize_many` (8 jobs, `summary_only`) | 1 | 21.42 | 32.33 | 0.00 | — |
| `optimize_many` (8 jobs, `summary_only`) | 2 | 33.01 | 43.95 | +11.59 | **~11.6** |
| `optimize_many` (8 jobs, `summary_only`) | 4 | 52.80 | 63.74 | +31.38 | **~10.5** |
| `optimize_many` (8 jobs, `summary_only`) | 8 | 95.59 | 106.24 | +74.17 | **~10.6** |

## Findings

- **Shared immutable inputs stay single-copy:** `AircraftModel`, `CompiledRoute`, and `const WeatherModel` are shared by `const Problem*` across all worker threads with zero duplication.
- **`simulate_many` worker footprint is tiny (~0.4–0.5 MB/worker):** each thread owns only a stack/heap `Engine` workspace. Switching to `summary_only=True` cuts retained memory by ~6 MB across 32 SGN-HAN trajectories (~190 KB saved per trajectory by skipping sample storage).
- **`optimize_many` worker footprint is ~10.6 MB/worker:** scales cleanly and linearly (`21.4 → 33.0 → 52.8 → 95.6 MB` at 1/2/4/8 threads), dominated by each worker's private `RolloutCache` prefix snapshots along the 751 NM SGN-HAN route.
