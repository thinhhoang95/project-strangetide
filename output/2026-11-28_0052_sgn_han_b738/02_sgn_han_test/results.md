# 02: SGN-HAN test (`tests/test_sgn_han.cpp`)

The test is tagged `[sgn-han][real-data][slow]` and skips without `airac/airac`.
It searches approach sequences {0, 1} to keep Debug runs affordable.

| Value | Result | Check |
|---|---|---|
| Solve wall time | 19.0 s Release (`release.log`); 50.3 s Debug (`debug.log`) | < 300 s budget |
| Rollouts | 136 | - |
| Outcome | verified feasible, replay accepted | required |
| Replay agreement | 0.158 s crossings, 0.112 kg fuel | <= 1 s, <= 0.1 % fuel |
| Air time | 117.5 min | 105-130 min |
| Trip fuel | 4,351.8 kg | 3,500-5,200 kg |
| Top of climb | 13.2 min | 12-30 min |
| Cruise altitude | 35,000 ft | FL350 +/- 150 ft |
| Cruise fuel flow | 2,215.7 kg/h | 1,800-2,800 kg/h |
| TOD before gate | 161.6 NM | 120-220 NM |
| Gate | 2,000 ft QNH, 174.7 kt IAS, flaps 15, gear 1.0 | in window, configured |
| Max bank | 23.8 deg | <= 25 deg |
| Min corridor / speed / reserve margins | 1.0 NM / 3.0 kt / 1,198 kg | > 0 |

All 32 assertions pass in both builds.
