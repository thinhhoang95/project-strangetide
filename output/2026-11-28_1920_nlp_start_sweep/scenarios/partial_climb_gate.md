# Start-point sweep: `partial_climb_gate`

- **End kind:** Gate in climb
- **Scenario file:** `data/scenarios/partial_climb_gate.json`
- **Before (`841a496`):** *(new scenario added for climb-topology coverage)*
- **After (`120d664`):** verified=7, unsupported=0, unverified=0, failed=0, skipped=10

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 1588 ft, 220 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 6.3 s, xerr 0.015 s) | 29 | 6.3 | 0.015 | 0.010 | replay accepted |
| `default` | 0.0 | 1588 ft, 220 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 6.4 s, xerr 0.015 s) | 29 | 6.4 | 0.015 | 0.010 | replay accepted |
| `climb_25` | 76.0 | 7086 ft, 242 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 6.5 s, xerr 0.035 s) | 40 | 6.5 | 0.035 | 0.001 | replay accepted |
| `climb_50` | 163.0 | 12585 ft, 259 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 4.8 s, xerr 0.026 s) | 19 | 4.8 | 0.026 | 0.005 | replay accepted |
| `climb_75` | 259.8 | 18083 ft, 253 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 2.3 s, xerr 0.000 s) | 13 | 2.3 | 0.000 | 0.000 | replay accepted |
| `cruise_capture` | - | - | *(new scenario)* | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | - | - | *(new scenario)* | skipped | - | - | - | - | no settled cruise span |
| `at_tod` | - | - | *(new scenario)* | skipped | - | - | - | - | no top of descent |
| `mid_descent` | - | - | *(new scenario)* | skipped | - | - | - | - | no descent |
| `at_restricted_fix` | 230.1 | 16961 ft, 241 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 4.2 s, xerr 0.029 s) | 15 | 4.2 | 0.029 | 0.004 | replay accepted |
| `after_10k_capture` | - | - | *(new scenario)* | skipped | - | - | - | - | no descending 10000 ft speed-limit capture |
| `flap_transit` | - | - | *(new scenario)* | skipped | - | - | - | - | no flap transit |
| `gear_transit` | - | - | *(new scenario)* | skipped | - | - | - | - | no gear transit |
| `steady_config` | - | - | *(new scenario)* | skipped | - | - | - | - | no steady configured phase |
| `in_hold` | - | - | *(new scenario)* | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | *(new scenario)* | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 350.6 | 21320 ft, 278 kt, F0.0/G0.0 (CLIMB) | *(new scenario)* | **verified** (improved, 2.1 s, xerr 0.000 s) | 13 | 2.1 | 0.000 | 0.000 | replay accepted |
