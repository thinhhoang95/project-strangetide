# Start-point sweep: `legs_inline_friendly`

- **End kind:** Gate in cruise
- **Scenario file:** `data/scenarios/legs_inline_friendly.json`
- **Before (`841a496`):** verified=4, unsupported=0, unverified=0, failed=5, skipped=8
- **After (`120d664`):** verified=9, unsupported=0, unverified=0, failed=0, skipped=8

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 134 ft, 220 kt, F0.0/G0.0 (CLIMB) | **failed** (14.7 s) | **verified** (improved, 13.1 s, xerr 0.126 s) | 27 | 13.1 | 0.126 | 0.025 | replay accepted |
| `default` | 243.9 | 14991 ft, 258 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 8.6 s, xerr 0.031 s) | **verified** (improved, 8.6 s, xerr 0.031 s) | 19 | 8.6 | 0.031 | 0.004 | replay accepted |
| `climb_25` | 48.0 | 3851 ft, 234 kt, F0.0/G0.0 (CLIMB) | **failed** (46.2 s) | **verified** (improved, 14.9 s, xerr 0.301 s) | 34 | 14.9 | 0.301 | 0.031 | replay accepted |
| `climb_50` | 93.1 | 7567 ft, 227 kt, F0.0/G0.0 (CLIMB) | **failed** (43.0 s) | **verified** (improved, 10.3 s, xerr 0.040 s) | 21 | 10.3 | 0.040 | 0.007 | replay accepted |
| `climb_75` | 146.2 | 11284 ft, 228 kt, F0.0/G0.0 (CLIMB) | **failed** (28.7 s) | **verified** (improved, 12.0 s, xerr 0.105 s) | 28 | 12.0 | 0.105 | 0.008 | replay accepted |
| `cruise_capture` | 191.9 | 14123 ft, 228 kt, F0.0/G0.0 (CRUISE) | **failed** (39.2 s) | **verified** (improved, 9.6 s, xerr 0.011 s) | 20 | 9.6 | 0.011 | 0.002 | replay accepted |
| `mid_cruise` | 647.0 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 6.6 s, xerr 0.022 s) | **verified** (improved, 6.1 s, xerr 0.022 s) | 19 | 6.1 | 0.022 | 0.002 | replay accepted |
| `at_tod` | - | - | skipped | skipped | - | - | - | - | no top of descent |
| `mid_descent` | - | - | skipped | skipped | - | - | - | - | no descent |
| `at_restricted_fix` | 866.1 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 2.2 s, xerr 0.004 s) | **verified** (improved, 2.1 s, xerr 0.004 s) | 12 | 2.1 | 0.004 | 0.001 | replay accepted |
| `after_10k_capture` | - | - | skipped | skipped | - | - | - | - | no descending 10000 ft speed-limit capture |
| `flap_transit` | - | - | skipped | skipped | - | - | - | - | no flap transit |
| `gear_transit` | - | - | skipped | skipped | - | - | - | - | no gear transit |
| `steady_config` | - | - | skipped | skipped | - | - | - | - | no steady configured phase |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 1008.2 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 1.9 s, xerr 0.002 s) | **verified** (improved, 2.0 s, xerr 0.002 s) | 8 | 2.0 | 0.002 | 0.000 | replay accepted |
