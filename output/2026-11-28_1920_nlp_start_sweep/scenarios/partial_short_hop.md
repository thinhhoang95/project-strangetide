# Start-point sweep: `partial_short_hop`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/partial_short_hop.json`
- **Before (`841a496`):** *(new scenario added for climb-topology coverage)*
- **After (`120d664`):** verified=13, unsupported=0, unverified=0, failed=0, skipped=4

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 3087 ft, 240 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 23.2 s, xerr 0.261 s) | 59 | 23.2 | 0.261 | 0.035 | replay accepted |
| `default` | 0.0 | 3087 ft, 240 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 23.1 s, xerr 0.261 s) | 59 | 23.1 | 0.261 | 0.035 | replay accepted |
| `climb_25` | 43.5 | 6361 ft, 242 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 32.7 s, xerr 0.219 s) | 94 | 32.7 | 0.219 | 0.030 | replay accepted |
| `climb_50` | 88.3 | 9634 ft, 242 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 19.9 s, xerr 0.272 s) | 52 | 19.9 | 0.272 | 0.036 | replay accepted |
| `climb_75` | 147.5 | 12907 ft, 265 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 41.2 s, xerr 0.197 s) | 127 | 41.2 | 0.197 | 0.029 | replay accepted |
| `cruise_capture` | - | - | *(new scenario)* | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | - | - | *(new scenario)* | skipped | - | - | - | - | no settled cruise span |
| `at_tod` | 211.1 | 16181 ft, 278 kt, F0.0/G0.0 (ALT_HOLD) | *(new scenario)* | **verified** (improved, 21.7 s, xerr 0.078 s) | 60 | 21.7 | 0.078 | 0.002 | replay accepted |
| `mid_descent` | 745.7 | 10775 ft, 242 kt, F0.0/G0.0 (PATH) | *(new scenario)* | **verified** (improved, 13.7 s, xerr 0.001 s) | 53 | 13.7 | 0.001 | 0.002 | replay accepted |
| `at_restricted_fix` | 605.3 | 13296 ft, 272 kt, F0.0/G0.0 (PATH) | *(new scenario)* | **verified** (improved, 22.9 s, xerr 0.003 s) | 93 | 22.9 | 0.003 | 0.002 | replay accepted |
| `after_10k_capture` | 783.4 | 9977 ft, 243 kt, F0.0/G0.0 (PATH) | *(new scenario)* | **verified** (improved, 11.1 s, xerr 0.001 s) | 51 | 11.1 | 0.001 | 0.002 | replay accepted |
| `flap_transit` | 1002.3 | 6449 ft, 215 kt, F0.5/G0.0 (PATH) | *(new scenario)* | **verified** (improved, 10.8 s, xerr 0.000 s) | 47 | 10.8 | 0.000 | 0.000 | replay accepted |
| `gear_transit` | 1061.1 | 5885 ft, 196 kt, F1.8/G0.6 (PATH) | *(new scenario)* | **verified** (improved, 6.9 s, xerr 0.000 s) | 28 | 6.9 | 0.000 | 0.000 | replay accepted |
| `steady_config` | 1180.3 | 3811 ft, 153 kt, F4.0/G1.0 (PATH) | *(new scenario)* | **verified** (improved, 2.1 s, xerr 0.000 s) | 10 | 2.1 | 0.000 | 0.001 | replay accepted |
| `in_hold` | - | - | *(new scenario)* | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | *(new scenario)* | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 1185.4 | 3725 ft, 152 kt, F4.0/G1.0 (PATH) | *(new scenario)* | **verified** (improved, 2.1 s, xerr 0.000 s) | 13 | 2.1 | 0.000 | 0.001 | replay accepted |
