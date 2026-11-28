# Start-point sweep: `constraints_forms`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/constraints_forms.json`
- **Before (`841a496`):** verified=11, unsupported=0, unverified=0, failed=0, skipped=6
- **After (`120d664`):** verified=11, unsupported=0, unverified=0, failed=0, skipped=6

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 48.8 s, xerr 0.422 s) | **verified** (improved, 48.0 s, xerr 0.422 s) | 88 | 48.0 | 0.422 | 0.031 | replay accepted |
| `default` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 47.6 s, xerr 0.422 s) | **verified** (improved, 48.3 s, xerr 0.422 s) | 88 | 48.3 | 0.422 | 0.031 | replay accepted |
| `climb_25` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_50` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_75` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `cruise_capture` | - | - | skipped | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | 630.0 | 35000 ft, 261 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 56.2 s, xerr 0.075 s) | **verified** (improved, 57.6 s, xerr 0.075 s) | 113 | 57.6 | 0.075 | 0.018 | replay accepted |
| `at_tod` | 1262.0 | 35000 ft, 261 kt, F0.0/G0.0 (PATH) | **verified** (improved, 41.3 s, xerr 0.101 s) | **verified** (improved, 38.9 s, xerr 0.101 s) | 79 | 38.9 | 0.101 | 0.007 | replay accepted |
| `mid_descent` | 2410.2 | 9918 ft, 245 kt, F0.0/G0.0 (PATH) | **verified** (improved, 9.3 s, xerr 0.148 s) | **verified** (improved, 8.5 s, xerr 0.148 s) | 26 | 8.5 | 0.148 | 0.013 | replay accepted |
| `at_restricted_fix` | 1454.4 | 29823 ft, 250 kt, F0.0/G0.0 (PATH) | **verified** (improved, 30.9 s, xerr 0.075 s) | **verified** (improved, 29.6 s, xerr 0.075 s) | 66 | 29.6 | 0.075 | 0.006 | replay accepted |
| `after_10k_capture` | 2386.8 | 10054 ft, 245 kt, F0.0/G0.0 (PATH) | **verified** (improved, 9.7 s, xerr 0.182 s) | **verified** (improved, 8.8 s, xerr 0.182 s) | 26 | 8.8 | 0.182 | 0.015 | replay accepted |
| `flap_transit` | 3560.5 | 3626 ft, 201 kt, F0.5/G0.0 (PATH) | **verified** (improved, 6.6 s, xerr 0.002 s) | **verified** (improved, 7.5 s, xerr 0.002 s) | 35 | 7.5 | 0.002 | 0.001 | replay accepted |
| `gear_transit` | 3616.8 | 3396 ft, 182 kt, F2.8/G0.5 (PATH) | **verified** (improved, 3.4 s, xerr 0.002 s) | **verified** (improved, 6.1 s, xerr 0.003 s) | 37 | 6.1 | 0.003 | 0.003 | replay accepted |
| `steady_config` | 3679.1 | 3177 ft, 153 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.3 s, xerr 0.001 s) | **verified** (improved, 1.9 s, xerr 0.001 s) | 9 | 1.9 | 0.001 | 0.001 | replay accepted |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 3663.9 | 3228 ft, 160 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.2 s, xerr 0.001 s) | **verified** (improved, 1.9 s, xerr 0.001 s) | 9 | 1.9 | 0.001 | 0.001 | replay accepted |
