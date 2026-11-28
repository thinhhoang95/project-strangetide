# Batch 2026-11-28 08:00: VNAV review-3 fixes, rerun of the path-mode experiments

Branch `fix/vnav-review3`, on top of the integration tip `3cbbba1`. The fixes are for code review 3, §2.1-2.6 (see [vnav](../../docs/src/vnav.md), [simulator](../../docs/src/simulator.md), [optimizer](../../docs/src/optimizer.md)). This batch reruns the two batches whose numbers they could move, into this folder; the original folders are left as recorded:

- [2026-11-28_0515_vnav_path](../2026-11-28_0515_vnav_path/README.md): path and speed;
- [2026-11-28_0541_warm_start](../2026-11-28_0541_warm_start/README.md): every case.

Commands are in [run_batch.ps1](run_batch.ps1). Each run is `strangetide fly ... --optimize --descent-mode M` or `strangetide replan BEFORE AFTER --descent-mode M`, with clang-cl Release, one thread and AIRAC 2501 from `STRANGETIDE_AIRAC_DIR`. [compare.py](compare.py) prints both comparisons (`python -I output/2026-11-28_0800_vnav_review3/compare.py`).

| # | Experiment | Result |
|---|---|---|
| 1 | [vnav](vnav/RESULTS.md): the 8 scenarios of batch 0515, path and speed | Speed: identical. Path: identical except `partial_descent` (1296.6 → 1295.5 kg, TOD 75.8 → 75.5 NM: the `config_at` CAS/TAS fix, §2.6) and `constraints_soft_rta` (the same answer in 144 rollouts instead of 136: the new path-mode RTA search, §2.3). The prefix cache resumes more (SGN-HAN 49 → 61 resumed, 47 → 59 % skipped: the path-family key, §2.5.3). |
| 2 | [warm](warm/RESULTS.md): the 7 re-plans of batch 0541 | Identical fuel, ETA, profile and rollout counts, cold and warm; only wall-time noise. |

The speed-mode solve times are about half of those recorded in 0515 (for example SGN-HAN 6.11 → 3.65 s). That comes from the integration tip's Windows EcoQoS opt-out (`request_full_cpu_performance`), not from these fixes: the rollout counts are identical.
