# Start-point sweep: `constraints_soft_rta`

- **End kind:** Gate in approach config
- **Scenario file:** `data/scenarios/constraints_soft_rta.json`
- **Before (`841a496`):** verified=10, unsupported=0, unverified=1, failed=0, skipped=6
- **After (`120d664`):** verified=11, unsupported=0, unverified=0, failed=0, skipped=6

| Start kind | t0 s | Start state | Before | After | It | Wall s | Crossing err s | Fuel err kg | Notes |
|---|---:|---|---|---|---:|---:|---:|---:|---|
| `t0` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 36.4 s, xerr 0.100 s) | **verified** (fallback, 36.1 s, xerr 0.028 s) | 73 | 36.1 | 0.028 | 0.019 | replay accepted, but the replayed objective 37090.6 kg does not beat the verified fallback's 36883.4 kg by ... |
| `default` | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | **verified** (fallback, 36.1 s, xerr 0.100 s) | **verified** (fallback, 36.0 s, xerr 0.028 s) | 73 | 36.0 | 0.028 | 0.019 | replay accepted, but the replayed objective 37090.6 kg does not beat the verified fallback's 36883.4 kg by ... |
| `climb_25` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_50` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `climb_75` | - | - | skipped | skipped | - | - | - | - | no climb phase |
| `cruise_capture` | - | - | skipped | skipped | - | - | - | - | no cruise level capture |
| `mid_cruise` | 890.0 | 35000 ft, 272 kt, F0.0/G0.0 (CRUISE) | **verified** (improved, 35.1 s, xerr 0.108 s) | **verified** (improved, 35.8 s, xerr 0.019 s) | 80 | 35.8 | 0.019 | 0.010 | replay accepted |
| `at_tod` | 1782.8 | 35000 ft, 272 kt, F0.0/G0.0 (PATH) | **verified** (improved, 25.9 s, xerr 0.174 s) | **verified** (improved, 26.2 s, xerr 0.174 s) | 70 | 26.2 | 0.174 | 0.023 | replay accepted |
| `mid_descent` | 2432.9 | 17867 ft, 246 kt, F0.0/G0.0 (PATH) | **verified** (improved, 14.6 s, xerr 0.004 s) | **verified** (improved, 14.4 s, xerr 0.004 s) | 55 | 14.4 | 0.004 | 0.002 | replay accepted |
| `at_restricted_fix` | 1383.9 | 35000 ft, 272 kt, F0.0/G0.0 (CRUISE) | **unverified** (38.4 s) | **verified** (improved, 26.1 s, xerr 0.096 s) | 62 | 26.1 | 0.096 | 0.015 | replay accepted |
| `after_10k_capture` | 2790.7 | 9981 ft, 239 kt, F0.0/G0.0 (PATH) | **verified** (improved, 10.9 s, xerr 0.002 s) | **verified** (improved, 10.4 s, xerr 0.002 s) | 47 | 10.4 | 0.002 | 0.002 | replay accepted |
| `flap_transit` | 3085.0 | 5529 ft, 199 kt, F0.5/G0.0 (PATH) | **verified** (improved, 16.8 s, xerr 0.000 s) | **verified** (improved, 10.7 s, xerr 0.001 s) | 49 | 10.7 | 0.001 | 0.001 | replay accepted |
| `gear_transit` | 3140.7 | 5070 ft, 182 kt, F2.8/G0.5 (PATH) | **verified** (improved, 4.6 s, xerr 0.000 s) | **verified** (improved, 6.3 s, xerr 0.000 s) | 30 | 6.3 | 0.000 | 0.000 | replay accepted |
| `steady_config` | 3232.1 | 3889 ft, 141 kt, F4.0/G1.0 (PATH) | **verified** (improved, 2.1 s, xerr 0.000 s) | **verified** (improved, 2.1 s, xerr 0.000 s) | 13 | 2.1 | 0.000 | 0.001 | replay accepted |
| `in_hold` | - | - | skipped | skipped | - | - | - | - | no hold |
| `after_hold_exit` | - | - | skipped | skipped | - | - | - | - | no hold exit before gate |
| `before_gate_60s` | 3249.5 | 3642 ft, 137 kt, F4.0/G1.0 (PATH) | **verified** (improved, 1.9 s, xerr 0.000 s) | **verified** (improved, 2.0 s, xerr 0.000 s) | 10 | 2.0 | 0.000 | 0.001 | replay accepted |
