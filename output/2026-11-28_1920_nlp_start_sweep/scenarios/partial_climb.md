# Start-point sweep: `partial_climb`

- **End kind:** Gate in cruise
- **Scenario file:** `data/scenarios/partial_climb.json`
- **Before (`841a496`):** verified=4, unsupported=0, unverified=0, failed=5, skipped=8
- **After (`120d664`):** verified=9, unsupported=0, unverified=0, failed=0, skipped=8

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 5086 ft, 240 kt, F0.0/G0.0 (CLIMB) | **failed** (27.5 s) | **verified** (improved, 22.9 s, xerr 0.223 s) | 61 | 22.9 | 0.223 | 0.147 | replay accepted |
| `default` | 1144.2 | 34990 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 6.0 s, xerr 0.032 s) | **verified** (fallback, 6.1 s, xerr 0.032 s) | 18 | 6.1 | 0.032 | 0.005 | replay accepted, but the replayed objective 2041.68 kg (spliced behind the fallback's prefix) does not beat... |
| `climb_25` | 109.4 | 12564 ft, 260 kt, F0.0/G0.0 (CLIMB) | **failed** (14.1 s) | **verified** (improved, 9.2 s, xerr 0.089 s) | 19 | 9.2 | 0.089 | 0.019 | replay accepted |
| `climb_50` | 617.3 | 20043 ft, 288 kt, F0.0/G0.0 (CLIMB) | **failed** (9.5 s) | **verified** (improved, 12.4 s, xerr 0.166 s) | 42 | 12.4 | 0.166 | 0.090 | replay accepted |
| `climb_75` | 835.2 | 27521 ft, 289 kt, F0.0/G0.0 (CLIMB) | **failed** (5.9 s) | **verified** (improved, 10.5 s, xerr 0.149 s) | 38 | 10.5 | 0.149 | 0.039 | replay accepted |
| `cruise_capture` | 1104.2 | 34669 ft, 252 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 6.4 s, xerr 0.009 s) | **verified** (fallback, 6.3 s, xerr 0.030 s) | 17 | 6.3 | 0.030 | 0.006 | replay accepted, but the replayed objective 2041.8 kg (spliced behind the fallback's prefix) does not beat ... |
| `mid_cruise` | 2034.3 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 2.4 s, xerr 0.005 s) | **verified** (fallback, 2.1 s, xerr 0.005 s) | 5 | 2.1 | 0.005 | 0.007 | replay accepted, but the replayed objective 2041.66 kg (spliced behind the fallback's prefix) does not beat... |
| `at_tod` | - | - | skipped | skipped | - | - | - | - | no top of descent |
| `mid_descent` | - | - | skipped | skipped | - | - | - | - | no descent |
| `at_restricted_fix` | 516.7 | 15000 ft, 290 kt, F0.0/G0.0 (CLIMB) | **failed** (10.1 s) | **verified** (improved, 19.2 s, xerr 0.089 s) | 68 | 19.2 | 0.089 | 0.016 | replay accepted |
| `after_10k_capture` | - | - | skipped | skipped | - | - | - | - | no descending 10000 ft speed-limit capture |
| `flap_transit` | - | - | skipped | skipped | - | - | - | - | no flap transit |
| `gear_transit` | - | - | skipped | skipped | - | - | - | - | no gear transit |
| `steady_config` | - | - | skipped | skipped | - | - | - | - | no steady configured phase |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 2885.8 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 1.7 s, xerr 0.000 s) | **verified** (fallback, 2.0 s, xerr 0.000 s) | 6 | 2.0 | 0.000 | 0.001 | replay accepted, but the replayed objective 2041.66 kg (spliced behind the fallback's prefix) does not beat... |
