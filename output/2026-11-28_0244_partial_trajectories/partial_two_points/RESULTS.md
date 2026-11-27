# partial_two_points

Scenario: [partial_two_points.json](../../../data/scenarios/partial_two_points.json). The route is just two arbitrary points: P1 (10.80 N 106.65 E) and P2 (N16 03.0 E108 12.0, degree-minute form). Start at P1: FL120 (above the transition altitude, so a flight level), 280 kt IAS, +1500 fpm. End: P2, with no end conditions.

**Planned inputs:**
- ZFW 54,540 kg; fuel 3,236 kg;
- a climbing start, so cruise is the automatic FL350;
- no descent and no deceleration.

| | Baseline (planned) | Optimized |
|---|---|---|
| Profile | FL350 M0.780 | FL350 M0.740 |
| End P2 | 2666.9 s, FL350, 449.6 kt GS | 2787.0 s, FL350, 426.6 kt GS |
| Fuel | 1795.9 kg | **1758.8 kg** |
| Constraints | all satisfied | all satisfied |

- **Optimizer:** 8 rollouts in 0.30 s. The replay error is 0.000 s and 0.00 kg: a single straight geodesic leg and no events after the level-off.
- **Observation:** between two arbitrary points, the run starts in climb and ends in cruise, with no descent planned or flown.
