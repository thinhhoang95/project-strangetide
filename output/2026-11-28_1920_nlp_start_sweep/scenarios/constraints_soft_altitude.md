# Start-point sweep: `constraints_soft_altitude`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/constraints_soft_altitude.json`
- **Before (`841a496`):** verified=9, unsupported=0, unverified=1, failed=0, skipped=7
- **After (`120d664`):** verified=10, unsupported=0, unverified=0, failed=0, skipped=7

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (DESCENT) | **verified** (improved, 40.0 s, xerr 0.718 s) | **verified** (improved, 36.3 s, xerr 0.718 s) | 60 | 36.3 | 0.718 | 0.052 | replay accepted |
| `default` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (DESCENT) | **verified** (improved, 38.4 s, xerr 0.718 s) | **verified** (improved, 36.1 s, xerr 0.718 s) | 60 | 36.1 | 0.718 | 0.052 | replay accepted |
| `climb_25` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_50` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_75` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `cruise_capture` | - | - | skipped | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | - | - | skipped | skipped | - | - | - | - | no settled cruise span |
| `at_tod` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (DESCENT) | **verified** (improved, 38.8 s, xerr 0.718 s) | **verified** (improved, 36.1 s, xerr 0.718 s) | 60 | 36.1 | 0.718 | 0.052 | replay accepted |
| `mid_descent` | 1573.6 | 14950 ft, 306 kt, F0.0/G0.0 (PATH) | **verified** (improved, 19.3 s, xerr 0.009 s) | **verified** (improved, 18.4 s, xerr 0.009 s) | 42 | 18.4 | 0.009 | 0.000 | replay accepted |
| `at_restricted_fix` | 216.6 | 17203 ft, 300 kt, F0.0/G0.0 (DESCENT) | **unverified** (38.4 s) | **verified** (improved, 25.4 s, xerr 0.017 s) | 42 | 25.4 | 0.017 | 0.027 | replay accepted |
| `after_10k_capture` | 2890.2 | 9979 ft, 244 kt, F0.0/G0.0 (PATH) | **verified** (improved, 15.2 s, xerr 0.002 s) | **verified** (improved, 14.1 s, xerr 0.002 s) | 72 | 14.1 | 0.002 | 0.002 | replay accepted |
| `flap_transit` | 3149.1 | 5860 ft, 210 kt, F0.5/G0.0 (PATH) | **verified** (improved, 19.3 s, xerr 0.000 s) | **verified** (improved, 10.4 s, xerr 0.000 s) | 49 | 10.4 | 0.000 | 0.001 | replay accepted |
| `gear_transit` | 3225.4 | 5182 ft, 181 kt, F2.8/G0.5 (PATH) | **verified** (improved, 4.3 s, xerr 0.000 s) | **verified** (improved, 6.9 s, xerr 0.000 s) | 38 | 6.9 | 0.000 | 0.000 | replay accepted |
| `steady_config` | 3308.4 | 3836 ft, 151 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.3 s, xerr 0.000 s) | **verified** (improved, 2.1 s, xerr 0.000 s) | 13 | 2.1 | 0.000 | 0.001 | replay accepted |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 3317.9 | 3686 ft, 149 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.2 s, xerr 0.000 s) | **verified** (improved, 2.0 s, xerr 0.000 s) | 9 | 2.0 | 0.000 | 0.001 | replay accepted |
