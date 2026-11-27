# Batch 2026-11-28 00:52: SGN-HAN with the 737-800 prior

First real-route run of a 737-800 from SGN to HAN. Code changes since the previous batch:
- 737-800 public-data prior and per-aircraft approach sequences
- per-leg procedure turn sizing
- 250 kt limit applied in climb
- cumulative speed persistence
- descent drag management (automatic speedbrake)
- CAS/GS-correct deceleration planning
- constraint-aware TOD estimate and golden-section TOD refinement

Release build, g++ 13.2 (MinGW-w64), single thread, AIRAC 2501.

| # | Experiment | Command | Outcome | Notes |
|---|---|---|---|---|
| 01 | [SGN-HAN optimize](01_sgn_han_b738/results.md) | `strangetide fly data/scenarios/sgn_han_b738.json --optimize --out .../01_sgn_han_b738` | Verified feasible: 4,352 kg, 117.5 min, 29.7 s solve | All four approach sequences searched |
| 02 | [SGN-HAN test](02_sgn_han_test/results.md) | `strangetide_tests "[sgn-han]"` (Release and Debug) | Pass: 19.0 s solve (Release), 50.3 s (Debug) | Two sequences, 32 assertions |
| 03 | [First-build rerun](03_first_build_rerun/results.md) | `strangetide demo --out .../03_first_build_rerun` | Optimized -7.1 % fuel. After the wind change the old schedule misses the gate speed and RTA. Re-plan verified. | Supersedes the numbers of batch `2026-11-28_0020` |
