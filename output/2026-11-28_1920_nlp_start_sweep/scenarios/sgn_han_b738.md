# Start-point sweep: `sgn_han_b738`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/sgn_han_b738.json`
- **Before (`841a496`):** verified=10, unsupported=0, unverified=1, failed=4, skipped=2
- **After (`120d664`):** verified=15, unsupported=0, unverified=0, failed=0, skipped=2

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 4954 ft, 245 kt, F0.0/G0.0 (CLIMB) | **failed** (303.1 s) | **verified** (improved, 287.0 s, xerr 0.311 s) | 247 | 287.0 | 0.311 | 0.920 | replay accepted |
| `default` | 831.9 | 34991 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 197.0 s, xerr 0.173 s) | **verified** (improved, 239.7 s, xerr 0.653 s) | 232 | 239.7 | 0.653 | 0.548 | replay accepted |
| `climb_25` | 121.7 | 12465 ft, 264 kt, F0.0/G0.0 (CLIMB) | **failed** (303.9 s) | **verified** (improved, 307.4 s, xerr 0.197 s) | 265 | 307.4 | 0.197 | 0.956 | replay accepted |
| `climb_50` | 271.2 | 19977 ft, 278 kt, F0.0/G0.0 (CLIMB) | **failed** (303.3 s) | **verified** (improved, 297.8 s, xerr 0.634 s) | 273 | 297.8 | 0.634 | 1.005 | replay accepted |
| `climb_75` | 489.3 | 27488 ft, 279 kt, F0.0/G0.0 (CLIMB) | **failed** (303.9 s) | **verified** (improved, 263.8 s, xerr 0.354 s) | 245 | 263.8 | 0.354 | 0.807 | replay accepted |
| `cruise_capture` | 791.9 | 34707 ft, 251 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 168.1 s, xerr 0.673 s) | **verified** (improved, 201.3 s, xerr 0.336 s) | 186 | 201.3 | 0.336 | 0.759 | replay accepted |
| `mid_cruise` | 2923.9 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | **unverified** (420.7 s) | **verified** (improved, 170.2 s, xerr 0.694 s) | 184 | 170.2 | 0.694 | 0.266 | replay accepted (round 0; the later round was rejected: crossing-time disagreement exceeds tolerance (NB361)) |
| `at_tod` | 5038.8 | 35000 ft, 250 kt, F0.0/G0.0 (PATH) | **verified** (improved, 143.8 s, xerr 0.596 s) | **verified** (improved, 134.7 s, xerr 0.596 s) | 191 | 134.7 | 0.596 | 0.037 | replay accepted (round 0; the later round was rejected: crossing-time disagreement exceeds tolerance (NB361)) |
| `mid_descent` | 6003.0 | 13349 ft, 248 kt, F0.0/G0.0 (PATH) | **verified** (improved, 60.2 s, xerr 0.157 s) | **verified** (improved, 54.1 s, xerr 0.157 s) | 122 | 54.1 | 0.157 | 0.002 | replay accepted |
| `at_restricted_fix` | 4845.8 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 161.0 s, xerr 0.136 s) | **verified** (improved, 169.1 s, xerr 0.280 s) | 224 | 169.1 | 0.280 | 0.134 | replay accepted |
| `after_10k_capture` | 6172.5 | 9846 ft, 244 kt, F0.0/G0.0 (PATH) | **verified** (improved, 52.9 s, xerr 0.043 s) | **verified** (improved, 47.8 s, xerr 0.043 s) | 109 | 47.8 | 0.043 | 0.011 | replay accepted |
| `flap_transit` | 6969.1 | 2575 ft, 203 kt, F0.6/G0.0 (PATH) | **verified** (improved, 12.4 s, xerr 0.000 s) | **verified** (improved, 6.1 s, xerr 0.000 s) | 31 | 6.1 | 0.000 | 0.001 | replay accepted |
| `gear_transit` | 6998.8 | 2459 ft, 194 kt, F4.0/G0.5 (PATH) | **verified** (improved, 3.6 s, xerr 0.000 s) | **verified** (improved, 2.7 s, xerr 0.000 s) | 17 | 2.7 | 0.000 | 0.001 | replay accepted |
| `steady_config` | 7036.8 | 2321 ft, 175 kt, F5.0/G1.0 (PATH) | **verified** (improved, 2.1 s, xerr 0.000 s) | **verified** (improved, 1.8 s, xerr 0.000 s) | 9 | 1.8 | 0.000 | 0.001 | replay accepted |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 7011.8 | 2410 ft, 187 kt, F5.0/G1.0 (PATH) | **verified** (improved, 2.4 s, xerr 0.000 s) | **verified** (improved, 2.1 s, xerr 0.000 s) | 13 | 2.1 | 0.000 | 0.001 | replay accepted |
