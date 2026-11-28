# Start-point sweep: `vvts_n500_baom1s`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/vvts_n500_baom1s.json`
- **Before (`841a496`):** verified=11, unsupported=0, unverified=0, failed=0, skipped=6
- **After (`120d664`):** verified=11, unsupported=0, unverified=0, failed=0, skipped=6

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 39.7 s, xerr 0.478 s) | **verified** (improved, 40.7 s, xerr 0.478 s) | 79 | 40.7 | 0.478 | 0.006 | replay accepted |
| `default` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 39.2 s, xerr 0.478 s) | **verified** (improved, 40.6 s, xerr 0.478 s) | 79 | 40.6 | 0.478 | 0.006 | replay accepted |
| `climb_25` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_50` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_75` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `cruise_capture` | - | - | skipped | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | 1129.9 | 35000 ft, 255 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 58.5 s, xerr 0.096 s) | **verified** (improved, 62.0 s, xerr 0.096 s) | 141 | 62.0 | 0.096 | 0.012 | replay accepted |
| `at_tod` | 2261.7 | 35000 ft, 255 kt, F0.0/G0.0 (PATH) | **verified** (improved, 45.6 s, xerr 0.090 s) | **verified** (improved, 46.4 s, xerr 0.090 s) | 125 | 46.4 | 0.090 | 0.009 | replay accepted |
| `mid_descent` | 2858.9 | 18910 ft, 253 kt, F0.0/G0.0 (PATH) | **verified** (improved, 36.8 s, xerr 0.132 s) | **verified** (improved, 37.5 s, xerr 0.132 s) | 130 | 37.5 | 0.132 | 0.017 | replay accepted |
| `at_restricted_fix` | 3153.7 | 11936 ft, 253 kt, F0.0/G0.0 (PATH) | **verified** (improved, 26.1 s, xerr 0.136 s) | **verified** (improved, 27.1 s, xerr 0.136 s) | 106 | 27.1 | 0.136 | 0.018 | replay accepted |
| `after_10k_capture` | 3249.5 | 10004 ft, 248 kt, F0.0/G0.0 (PATH) | **verified** (improved, 27.3 s, xerr 0.175 s) | **verified** (improved, 26.2 s, xerr 0.175 s) | 108 | 26.2 | 0.175 | 0.025 | replay accepted |
| `flap_transit` | 3458.1 | 6468 ft, 225 kt, F0.5/G0.0 (PATH) | **verified** (improved, 12.4 s, xerr 0.001 s) | **verified** (improved, 7.1 s, xerr 0.000 s) | 33 | 7.1 | 0.000 | 0.000 | replay accepted |
| `gear_transit` | 3602.1 | 4804 ft, 181 kt, F2.8/G0.5 (PATH) | **verified** (improved, 3.5 s, xerr 0.000 s) | **verified** (improved, 5.2 s, xerr 0.000 s) | 22 | 5.2 | 0.000 | 0.001 | replay accepted |
| `steady_config` | 3661.8 | 3748 ft, 157 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.0 s, xerr 0.000 s) | **verified** (improved, 2.1 s, xerr 0.000 s) | 9 | 2.1 | 0.000 | 0.000 | replay accepted |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 3643.3 | 4064 ft, 162 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.0 s, xerr 0.000 s) | **verified** (improved, 2.3 s, xerr 0.000 s) | 12 | 2.3 | 0.000 | 0.001 | replay accepted |
