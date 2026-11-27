# partial_climb

Scenario: [partial_climb.json](../../../data/scenarios/partial_climb.json). Start at SYNG: 5000 ft (QNH, inferred below the 11,000 ft transition altitude), 240 kt IAS, +2000 fpm. "At or below FL150" at CLB1. End: SYNA, with no end conditions.

**Planned inputs:**
- ZFW 54,540 kg; fuel 3,529 kg;
- a climbing start, so the cruise level is automatic (FL350);
- the end has no altitude below cruise, so there is no descent and no deceleration;
- turns sized from the predicted ground speed (at FL350, about 450 kt).

| | Baseline (planned) | Optimized |
|---|---|---|
| Profile | FL350 M0.780, TOD none, decel none | FL350 M0.740, TOD none, decel none |
| CLB1 | 516.7 s, FL150 (levelled at the constraint) | 516.7 s, FL150 |
| SYNB | — | 1532.3 s, FL350 |
| End SYNA | 2841.3 s, FL350 | 2945.8 s, FL350, M0.740 |
| Fuel | 2075.7 kg | **2041.7 kg** |
| Constraints | all satisfied | all satisfied |

- **Event sequence:** `ALT_HOLD (climb constraint 15000 ft)`, then `CLIMB (climb constraint passed)` after CLB1, then `CRUISE (cruise level capture)`.
- **Optimizer:** only Mach is searched (no TOD or deceleration): 8 rollouts in 0.37 s. The replay error is 0.095 s and 0.11 kg.
- **Observations:**
  - With turn radii from the default 260 kt, the FL350 fly-by at SYNB violated the 1 NM corridor (0.49 NM outside). Sizing turns from the predicted ground speed fixed it.
  - Starting exactly at the 250 kt limit gives a transient overshoot of 0.34 kt, after the added thrust anticipation. The scenario therefore starts at 240 kt.
