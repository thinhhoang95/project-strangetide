# partial_descent

Scenario: [partial_descent.json](../../../data/scenarios/partial_descent.json). Start at 12.6 N 108.6 E, between SYNA and SYNB: FL240, 290 kt IAS, −1500 fpm. End: gate SYNG, 2700–3300 ft QNH, 130–155 kt, flaps FULL, gear down.

**Planned inputs** (info diagnostics):
- ZFW 54,540 kg (OEW + 60 % payload);
- fuel 2,976 kg (burn + 5 % + reserves);
- flaps 0;
- turns sized from the predicted ground speed;
- no climb from a descending start, so cruise stays at FL240;
- TOD 76.7 NM before the end. The start is before the path, so the aircraft levels off and waits for it, as VNAV does.

| | Baseline (planned) | Optimized |
|---|---|---|
| Profile | FL240 M0.780, TOD 76.7 NM, decel 30 NM, F1>F2>GEAR>F3>FULL | FL240 M0.740, TOD 62.3 NM, decel 3.0 NM, F1>F2>F3>GEAR>FULL |
| SYNB | 828.1 s, FL240, 277.6 kt | 860.4 s, FL240, 277.6 kt |
| Gate SYNG | 2730.3 s, 2700 ft, 140.0 kt, FULL | 2577.8 s, 2946 ft, 150.2 kt, FULL |
| Fuel | 1548.5 kg | **1405.4 kg** |
| Constraints | all satisfied | all satisfied |

- **Optimizer:** 337 rollouts in 17.7 s. The replay was accepted with a crossing-time error of 0.071 s and a fuel error of 0.04 kg.
- **Observations:**
  - SYNA is behind the start; it is logged and not evaluated.
  - The deceleration onset sits at the 3 NM search bound. Speed-constraint planning slows the aircraft to its clean minimum before the onset, and the flap/gear steps then fit in the last 3 NM. The bound is a search setting (`decel_min_distance`), not a physical limit.
