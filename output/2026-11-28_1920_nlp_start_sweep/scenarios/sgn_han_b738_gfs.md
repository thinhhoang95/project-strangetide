# Start-point sweep: `sgn_han_b738_gfs`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/sgn_han_b738_gfs.json`
- **Before (`841a496`):** verified=10, unsupported=0, unverified=1, failed=4, skipped=2
- **After (`120d664`):** verified=15, unsupported=0, unverified=0, failed=0, skipped=2

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 4954 ft, 245 kt, F0.0/G0.0 (CLIMB) | **failed** (304.7 s) | **verified** (improved, 388.2 s, xerr 0.343 s) | 262 | 388.2 | 0.343 | 0.809 | replay accepted |
| `default` | 871.2 | 34992 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 347.1 s, xerr 0.436 s) | **verified** (improved, 267.3 s, xerr 0.952 s) | 210 | 267.3 | 0.952 | 0.676 | replay accepted |
| `climb_25` | 120.4 | 12465 ft, 263 kt, F0.0/G0.0 (CLIMB) | **failed** (305.3 s) | **verified** (improved, 373.9 s, xerr 0.228 s) | 262 | 373.9 | 0.228 | 0.856 | replay accepted |
| `climb_50` | 280.3 | 19977 ft, 278 kt, F0.0/G0.0 (CLIMB) | **failed** (304.1 s) | **verified** (improved, 310.4 s, xerr 0.701 s) | 217 | 310.4 | 0.701 | 0.628 | replay accepted |
| `climb_75` | 513.7 | 27488 ft, 279 kt, F0.0/G0.0 (CLIMB) | **failed** (305.2 s) | **verified** (improved, 278.6 s, xerr 0.573 s) | 218 | 278.6 | 0.573 | 0.523 | replay accepted |
| `cruise_capture` | 831.2 | 34727 ft, 251 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 288.7 s, xerr 0.344 s) | **verified** (improved, 324.2 s, xerr 0.368 s) | 244 | 324.2 | 0.368 | 0.591 | replay accepted |
| `mid_cruise` | 2846.8 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 217.7 s, xerr 0.202 s) | **verified** (improved, 241.0 s, xerr 0.312 s) | 221 | 241.0 | 0.312 | 0.254 | replay accepted |
| `at_tod` | 4845.9 | 35000 ft, 250 kt, F0.0/G0.0 (PATH) | **verified** (improved, 157.4 s, xerr 0.534 s) | **verified** (improved, 136.8 s, xerr 0.376 s) | 159 | 136.8 | 0.376 | 0.104 | replay accepted (round 0; the later round was rejected: crossing-time disagreement exceeds tolerance (NB361)) |
| `mid_descent` | 5822.1 | 13342 ft, 248 kt, F0.0/G0.0 (PATH) | **verified** (improved, 45.4 s, xerr 0.714 s) | **verified** (improved, 57.7 s, xerr 0.703 s) | 107 | 57.7 | 0.703 | 0.114 | replay accepted |
| `at_restricted_fix` | 4669.7 | 35002 ft, 250 kt, F0.0/G0.0 (CRUISE) | **unverified** (240.2 s) | **verified** (improved, 180.4 s, xerr 0.626 s) | 194 | 180.4 | 0.626 | 0.071 | replay accepted |
| `after_10k_capture` | 5995.2 | 9852 ft, 241 kt, F0.0/G0.0 (PATH) | **verified** (improved, 57.3 s, xerr 0.285 s) | **verified** (improved, 66.5 s, xerr 0.298 s) | 137 | 66.5 | 0.298 | 0.057 | replay accepted |
| `flap_transit` | 6800.4 | 2575 ft, 203 kt, F0.6/G0.0 (PATH) | **verified** (improved, 11.7 s, xerr 0.005 s) | **verified** (improved, 10.4 s, xerr 0.005 s) | 54 | 10.4 | 0.005 | 0.004 | replay accepted |
| `gear_transit` | 6832.3 | 2454 ft, 194 kt, F4.0/G0.5 (PATH) | **verified** (improved, 3.2 s, xerr 0.017 s) | **verified** (improved, 2.7 s, xerr 0.017 s) | 14 | 2.7 | 0.017 | 0.005 | replay accepted |
| `steady_config` | 6870.3 | 2319 ft, 175 kt, F5.0/G1.0 (PATH) | **verified** (improved, 2.1 s, xerr 0.018 s) | **verified** (improved, 2.0 s, xerr 0.018 s) | 10 | 2.0 | 0.018 | 0.004 | replay accepted |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 6845.3 | 2406 ft, 187 kt, F5.0/G1.0 (PATH) | **verified** (improved, 2.2 s, xerr 0.022 s) | **verified** (improved, 2.1 s, xerr 0.022 s) | 14 | 2.1 | 0.022 | 0.005 | replay accepted |
