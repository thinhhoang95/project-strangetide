# Start-point sweep: `app_vvts_d07l_arc`

- **End kind:** Gate clean in descent
- **Scenario file:** `data/scenarios/app_vvts_d07l_arc.json`
- **Before (`841a496`):** verified=7, unsupported=0, unverified=0, failed=0, skipped=10
- **After (`120d664`):** verified=7, unsupported=0, unverified=0, failed=0, skipped=10

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 3114 ft, 210 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 24.0 s, xerr 0.038 s) | **verified** (improved, 21.5 s, xerr 0.038 s) | 78 | 21.5 | 0.038 | 0.038 | replay accepted |
| `default` | 0.0 | 3114 ft, 210 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 22.8 s, xerr 0.038 s) | **verified** (improved, 22.6 s, xerr 0.038 s) | 78 | 22.6 | 0.038 | 0.038 | replay accepted |
| `climb_25` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_50` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_75` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `cruise_capture` | - | - | skipped | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | 174.4 | 3114 ft, 245 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 14.4 s, xerr 0.060 s) | **verified** (improved, 14.3 s, xerr 0.060 s) | 69 | 14.3 | 0.060 | 0.007 | replay accepted |
| `at_tod` | 351.3 | 3114 ft, 245 kt, F0.0/G0.0 (PATH) | **verified** (fallback, 5.8 s, xerr 0.026 s) | **verified** (fallback, 6.0 s, xerr 0.026 s) | 30 | 6.0 | 0.026 | 0.003 | replay accepted, but the replayed objective 247.239 kg (spliced behind the fallback's prefix) does not beat... |
| `mid_descent` | 423.9 | 2431 ft, 222 kt, F0.0/G0.0 (PATH) | **verified** (fallback, 1.9 s, xerr 0.000 s) | **verified** (fallback, 2.0 s, xerr 0.000 s) | 10 | 2.0 | 0.000 | 0.000 | replay accepted, but the replayed objective 248.003 kg (spliced behind the fallback's prefix) does not beat... |
| `at_restricted_fix` | 420.5 | 2455 ft, 224 kt, F0.0/G0.0 (PATH) | **verified** (fallback, 1.8 s, xerr 0.001 s) | **verified** (fallback, 2.0 s, xerr 0.001 s) | 9 | 2.0 | 0.001 | 0.001 | replay accepted, but the replayed objective 247.961 kg (spliced behind the fallback's prefix) does not beat... |
| `after_10k_capture` | - | - | skipped | skipped | - | - | - | - | no descending 10000 ft speed-limit capture |
| `flap_transit` | - | - | skipped | skipped | - | - | - | - | no flap transit |
| `gear_transit` | - | - | skipped | skipped | - | - | - | - | no gear transit |
| `steady_config` | - | - | skipped | skipped | - | - | - | - | no steady configured phase |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 435.7 | 2351 ft, 218 kt, F0.0/G0.0 (PATH) | **verified** (fallback, 1.9 s, xerr 0.003 s) | **verified** (fallback, 2.0 s, xerr 0.003 s) | 11 | 2.0 | 0.003 | 0.001 | replay accepted, but the replayed objective 248.14 kg (spliced behind the fallback's prefix) does not beat ... |
