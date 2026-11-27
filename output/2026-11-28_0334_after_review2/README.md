# Batch 2026-11-28 03:34 — every example after review 2

All example scenarios re-run on the final code: the review-2 fixes, the prefix cache and the projection seed. Command, per scenario:

```
strangetide fly data/scenarios/<scenario>.json --optimize --out output/2026-11-28_0334_after_review2/<scenario>
```

g++ Release, single thread, run one after another (wall times are comparable). Each folder has `run.log`, `baseline.*`, `optimized.*` and `RESULTS.md`.

| Experiment | Outcome | Baseline → optimized | Solve (before) | Prefix cache |
|---|---|---|---|---|
| [partial_descent](partial_descent/RESULTS.md) | verified_feasible | 1440.0 → **1290.9 kg** | 7.3 s (17.7 s) | 196 resumed, 133 repeats |
| [partial_climb](partial_climb/RESULTS.md) | verified_feasible | 2075.7 → **2041.7 kg** | 0.4 s (0.4 s) | no descent: Mach only |
| [partial_hold](partial_hold/RESULTS.md) | verified_feasible | 2306.0 → **2129.5 kg** | 11.7 s (60.9 s) | 252 resumed, 168 repeats |
| [partial_two_points](partial_two_points/RESULTS.md) | verified_feasible | 1795.9 → **1758.8 kg** | 0.3 s (0.3 s) | no descent: Mach only |
| [constraints_forms](constraints_forms/RESULTS.md) | verified_feasible | baseline infeasible → **1515.0 kg** | 15.0 s (30.5 s) | 464 resumed, 224 repeats |
| [constraints_soft_rta](constraints_soft_rta/RESULTS.md) | verified_with_slack: UNABLE RTA SYNB 183.8 s late | → 1280.6 kg | 15.0 s (27.9 s) | 795 resumed, 147 repeats |
| [constraints_soft_altitude](constraints_soft_altitude/RESULTS.md) | verified_with_slack: UNABLE ALT XRAY 2862 ft high | → 2148.0 kg | 11.5 s (12.6 s) | descent from the start: no prefix |
| [sgn_han_b738](sgn_han_b738/RESULTS.md) (4 sequences) | verified_feasible | baseline infeasible → **4351.6 kg** | 8.4 s | 252 resumed, 168 repeats, 80 % skipped |

- **Same verified results** where the model did not change: constraints_forms, both soft cases' shortfalls, partial_climb, partial_two_points, SGN-HAN.
- **Lower fuel** in partial_descent and partial_hold, from a review-2 fix: below the crossover the cruise now follows the CAS schedule (FL240/FL250 at ≤ 290 kt) instead of letting M0.78 drive the aircraft to about 345 kt CAS.
- **Speed:** 2–5× faster solves on the routes with a descent search. The SGN-HAN test (two sequences) went 53 s → 5.7 s.
