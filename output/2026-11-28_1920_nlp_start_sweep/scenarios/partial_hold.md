# Start-point sweep: `partial_hold`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/partial_hold.json`
- **Before (`841a496`):** verified=11, unsupported=0, unverified=2, failed=0, skipped=4
- **After (`120d664`):** verified=13, unsupported=0, unverified=0, failed=0, skipped=4

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 25000 ft, 292 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 47.7 s, xerr 0.111 s) | **verified** (improved, 49.0 s, xerr 0.111 s) | 52 | 49.0 | 0.111 | 0.018 | replay accepted |
| `default` | 0.0 | 25000 ft, 292 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 47.3 s, xerr 0.111 s) | **verified** (improved, 49.0 s, xerr 0.111 s) | 52 | 49.0 | 0.111 | 0.018 | replay accepted |
| `climb_25` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_50` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_75` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `cruise_capture` | - | - | skipped | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | 543.2 | 25000 ft, 290 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 66.5 s, xerr 0.138 s) | **verified** (improved, 69.5 s, xerr 0.138 s) | 82 | 69.5 | 0.138 | 0.022 | replay accepted |
| `at_tod` | 1088.3 | 25000 ft, 290 kt, F0.0/G0.0 (PATH) | **verified** (improved, 41.3 s, xerr 0.198 s) | **verified** (improved, 46.4 s, xerr 0.198 s) | 50 | 46.4 | 0.198 | 0.030 | replay accepted |
| `mid_descent` | 3132.4 | 14970 ft, 253 kt, F0.0/G0.0 (PATH) | **verified** (improved, 14.3 s, xerr 0.005 s) | **verified** (improved, 16.1 s, xerr 0.005 s) | 43 | 16.1 | 0.005 | 0.002 | replay accepted |
| `at_restricted_fix` | 1517.3 | 14970 ft, 226 kt, F0.0/G0.0 (ALT_HOLD) | **unverified** (53.0 s) | **verified** (improved, 50.7 s, xerr 0.203 s) | 64 | 50.7 | 0.203 | 0.029 | replay accepted |
| `after_10k_capture` | 3805.3 | 9974 ft, 244 kt, F0.0/G0.0 (PATH) | **verified** (improved, 11.4 s, xerr 0.001 s) | **verified** (improved, 12.3 s, xerr 0.001 s) | 59 | 12.3 | 0.001 | 0.001 | replay accepted |
| `flap_transit` | 4043.4 | 6117 ft, 210 kt, F0.5/G0.0 (PATH) | **verified** (improved, 12.4 s, xerr 0.000 s) | **verified** (improved, 10.2 s, xerr 0.000 s) | 45 | 10.2 | 0.000 | 0.001 | replay accepted |
| `gear_transit` | 4117.2 | 5432 ft, 181 kt, F2.8/G0.5 (PATH) | **verified** (improved, 3.8 s, xerr 0.000 s) | **verified** (improved, 6.2 s, xerr 0.000 s) | 27 | 6.2 | 0.000 | 0.000 | replay accepted |
| `steady_config` | 4201.3 | 3932 ft, 152 kt, F4.0/G1.0 (PATH) | **verified** (improved, 1.9 s, xerr 0.000 s) | **verified** (improved, 2.1 s, xerr 0.000 s) | 10 | 2.1 | 0.000 | 0.001 | replay accepted |
| `in_hold` | 1871.4 | 14970 ft, 225 kt, F0.0/G0.0 (ALT_HOLD) | **unverified** (40.5 s) | **verified** (improved, 42.7 s, xerr 0.138 s) | 65 | 42.7 | 0.138 | 0.021 | replay accepted |
| `after_hold_exit` | 2230.4 | 14970 ft, 226 kt, F0.0/G0.0 (PATH) | **verified** (improved, 26.7 s, xerr 0.041 s) | **verified** (improved, 29.4 s, xerr 0.041 s) | 60 | 29.4 | 0.041 | 0.008 | replay accepted |
| `before_gate_60s` | 4212.0 | 3742 ft, 150 kt, F4.0/G1.0 (PATH) | **verified** (improved, 1.8 s, xerr 0.000 s) | **verified** (improved, 2.0 s, xerr 0.000 s) | 9 | 2.0 | 0.000 | 0.001 | replay accepted |
