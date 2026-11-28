# Start-point sweep: `partial_descent`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/partial_descent.json`
- **Before (`841a496`):** verified=11, unsupported=0, unverified=0, failed=0, skipped=6
- **After (`120d664`):** verified=11, unsupported=0, unverified=0, failed=0, skipped=6

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 24000 ft, 290 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 59.4 s, xerr 0.114 s) | **verified** (improved, 57.0 s, xerr 0.114 s) | 146 | 57.0 | 0.114 | 0.005 | replay accepted |
| `default` | 0.0 | 24000 ft, 290 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 56.9 s, xerr 0.114 s) | **verified** (improved, 56.7 s, xerr 0.114 s) | 146 | 56.7 | 0.114 | 0.005 | replay accepted |
| `climb_25` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_50` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_75` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `cruise_capture` | - | - | skipped | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | 887.5 | 24000 ft, 287 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 19.8 s, xerr 0.065 s) | **verified** (improved, 19.1 s, xerr 0.065 s) | 46 | 19.1 | 0.065 | 0.017 | replay accepted |
| `at_tod` | 1772.5 | 24000 ft, 290 kt, F0.0/G0.0 (PATH) | **verified** (improved, 24.1 s, xerr 0.004 s) | **verified** (improved, 23.4 s, xerr 0.004 s) | 88 | 23.4 | 0.004 | 0.002 | replay accepted |
| `mid_descent` | 2194.5 | 13390 ft, 249 kt, F0.0/G0.0 (PATH) | **verified** (improved, 23.1 s, xerr 0.003 s) | **verified** (improved, 23.3 s, xerr 0.003 s) | 112 | 23.3 | 0.003 | 0.002 | replay accepted |
| `at_restricted_fix` | 927.6 | 24000 ft, 278 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 17.7 s, xerr 0.021 s) | **verified** (improved, 19.1 s, xerr 0.021 s) | 46 | 19.1 | 0.021 | 0.004 | replay accepted |
| `after_10k_capture` | 2350.6 | 9975 ft, 242 kt, F0.0/G0.0 (PATH) | **verified** (improved, 14.0 s, xerr 0.002 s) | **verified** (improved, 14.3 s, xerr 0.002 s) | 71 | 14.3 | 0.002 | 0.002 | replay accepted |
| `flap_transit` | 2618.6 | 5822 ft, 202 kt, F0.5/G0.0 (PATH) | **verified** (improved, 16.2 s, xerr 0.000 s) | **verified** (improved, 9.3 s, xerr 0.000 s) | 40 | 9.3 | 0.000 | 0.001 | replay accepted |
| `gear_transit` | 2674.2 | 5266 ft, 181 kt, F2.8/G0.5 (PATH) | **verified** (improved, 4.8 s, xerr 0.000 s) | **verified** (improved, 6.1 s, xerr 0.000 s) | 26 | 6.1 | 0.000 | 0.000 | replay accepted |
| `steady_config` | 2764.2 | 3968 ft, 143 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.0 s, xerr 0.000 s) | **verified** (improved, 2.2 s, xerr 0.000 s) | 13 | 2.2 | 0.000 | 0.000 | replay accepted |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 2781.0 | 3697 ft, 141 kt, F4.0/G1.0 (PATH) | **verified** (improved, 1.9 s, xerr 0.000 s) | **verified** (improved, 2.1 s, xerr 0.000 s) | 12 | 2.1 | 0.000 | 0.001 | replay accepted |
