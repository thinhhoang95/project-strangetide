# Start-point sweep: `partial_two_points`

- **End kind:** Gate in cruise
- **Scenario file:** `data/scenarios/partial_two_points.json`
- **Before (`841a496`):** verified=4, unsupported=0, unverified=0, failed=4, skipped=9
- **After (`120d664`):** verified=8, unsupported=0, unverified=0, failed=0, skipped=9

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 12000 ft, 280 kt, F0.0/G0.0 (CLIMB) | **failed** (6.0 s) | **verified** (improved, 19.9 s, xerr 0.035 s) | 81 | 19.9 | 0.035 | 0.026 | replay accepted |
| `default` | 680.2 | 34990 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 2.3 s, xerr 0.015 s) | **verified** (fallback, 2.5 s, xerr 0.015 s) | 5 | 2.5 | 0.015 | 0.009 | replay accepted, but the replayed objective 1758.82 kg (spliced behind the fallback's prefix) does not beat... |
| `climb_25` | 103.6 | 17750 ft, 288 kt, F0.0/G0.0 (CLIMB) | **failed** (6.8 s) | **verified** (improved, 13.4 s, xerr 0.037 s) | 52 | 13.4 | 0.037 | 0.011 | replay accepted |
| `climb_50` | 237.8 | 23500 ft, 288 kt, F0.0/G0.0 (CLIMB) | **failed** (7.9 s) | **verified** (improved, 8.5 s, xerr 0.033 s) | 28 | 8.5 | 0.033 | 0.007 | replay accepted |
| `climb_75` | 433.5 | 29250 ft, 284 kt, F0.0/G0.0 (CLIMB) | **failed** (4.6 s) | **verified** (improved, 6.9 s, xerr 0.023 s) | 20 | 6.9 | 0.023 | 0.013 | replay accepted |
| `cruise_capture` | 640.2 | 34671 ft, 252 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 2.4 s, xerr 0.014 s) | **verified** (fallback, 7.0 s, xerr 0.020 s) | 25 | 7.0 | 0.020 | 0.008 | replay accepted, but the replayed objective 1754.56 kg (spliced behind the fallback's prefix) does not beat... |
| `mid_cruise` | 1722.2 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 2.0 s, xerr 0.006 s) | **verified** (fallback, 2.2 s, xerr 0.006 s) | 5 | 2.2 | 0.006 | 0.005 | replay accepted, but the replayed objective 1758.81 kg (spliced behind the fallback's prefix) does not beat... |
| `at_tod` | - | - | skipped | skipped | - | - | - | - | no top of descent |
| `mid_descent` | - | - | skipped | skipped | - | - | - | - | no descent |
| `at_restricted_fix` | - | - | skipped | skipped | - | - | - | - | no intermediate restricted fix |
| `after_10k_capture` | - | - | skipped | skipped | - | - | - | - | no descending 10000 ft speed-limit capture |
| `flap_transit` | - | - | skipped | skipped | - | - | - | - | no flap transit |
| `gear_transit` | - | - | skipped | skipped | - | - | - | - | no gear transit |
| `steady_config` | - | - | skipped | skipped | - | - | - | - | no steady configured phase |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 2727.0 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 1.8 s, xerr 0.000 s) | **verified** (fallback, 1.9 s, xerr 0.000 s) | 6 | 1.9 | 0.000 | 0.000 | replay accepted, but the replayed objective 1758.81 kg (spliced behind the fallback's prefix) does not beat... |
