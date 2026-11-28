# Start-point sweep: `sid_vvts_xoba1p`

- **End kind:** Gate in cruise
- **Scenario file:** `data/scenarios/sid_vvts_xoba1p.json`
- **Before (`841a496`):** verified=4, unsupported=0, unverified=0, failed=5, skipped=8
- **After (`120d664`):** verified=4, unsupported=5, unverified=0, failed=0, skipped=8

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 216 ft, 220 kt, F0.0/G0.0 (CLIMB) | **failed** (78.8 s) | unsupported (0.000 s) | 0 | 0.000 | - | - | `nlp.spec.unsupported_start`: fixed-path turn on SID XOBA1P[07R] #4 requires at least 24.9751 deg bank even at minimum operating speed (exceeds NLP bank limit 24.5 deg; native flight uses lateral corridor width) |
| `default` | 264.6 | 14992 ft, 257 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 8.1 s, xerr 0.025 s) | **verified** (improved, 8.7 s, xerr 0.025 s) | 132 | 8.7 | 0.025 | 0.049 | replay accepted |
| `climb_25` | 51.3 | 3912 ft, 227 kt, F0.0/G0.0 (CLIMB) | **failed** (35.7 s) | unsupported (0.000 s) | 0 | 0.000 | - | - | `nlp.spec.unsupported_start`: fixed-path turn on SID XOBA1P[07R] #3 D102J requires at least 28.3382 deg bank even at minimum operating speed (exceeds NLP bank limit 24.5 deg; native flight uses lateral corridor width) |
| `climb_50` | 103.9 | 7608 ft, 228 kt, F0.0/G0.0 (CLIMB) | **failed** (18.1 s) | unsupported (0.000 s) | 0 | 0.000 | - | - | `nlp.spec.unsupported_start`: initial state on a route turn requires 31.4632 deg bank on the fixed centerline (exceeds commanded limit 25 deg) |
| `climb_75` | 161.6 | 11304 ft, 228 kt, F0.0/G0.0 (CLIMB) | **failed** (9.0 s) | unsupported (0.000 s) | 0 | 0.000 | - | - | `nlp.spec.unsupported_start`: initial state on a route turn requires 35.6928 deg bank on the fixed centerline (exceeds commanded limit 25 deg) |
| `cruise_capture` | 212.6 | 14175 ft, 228 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 6.3 s, xerr 0.121 s) | **verified** (improved, 7.8 s, xerr 0.088 s) | 66 | 7.8 | 0.088 | 0.064 | replay accepted |
| `mid_cruise` | 454.2 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 1.9 s, xerr 0.000 s) | **verified** (improved, 2.0 s, xerr 0.000 s) | 13 | 2.0 | 0.000 | 0.020 | replay accepted |
| `at_tod` | - | - | skipped | skipped | - | - | - | - | no top of descent |
| `mid_descent` | - | - | skipped | skipped | - | - | - | - | no descent |
| `at_restricted_fix` | 9.0 | 653 ft, 224 kt, F0.0/G0.0 (CLIMB) | **failed** (20.6 s) | unsupported (0.000 s) | 0 | 0.000 | - | - | `nlp.spec.unsupported_start`: fixed-path turn on SID XOBA1P[07R] #3 D102J requires at least 24.8705 deg bank even at minimum operating speed (exceeds NLP bank limit 24.5 deg; native flight uses lateral corridor width) |
| `after_10k_capture` | - | - | skipped | skipped | - | - | - | - | no descending 10000 ft speed-limit capture |
| `flap_transit` | - | - | skipped | skipped | - | - | - | - | no flap transit |
| `gear_transit` | - | - | skipped | skipped | - | - | - | - | no gear transit |
| `steady_config` | - | - | skipped | skipped | - | - | - | - | no steady configured phase |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 604.0 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 1.8 s, xerr 0.000 s) | **verified** (improved, 1.9 s, xerr 0.000 s) | 8 | 1.9 | 0.000 | 0.000 | replay accepted |
