# 03: First build target, rerun after the guidance changes

The setup is identical to batch `2026-11-28_0020`, experiment 01.

| Step | Schedule | Fuel kg | Result |
|---|---|---|---|
| 1 baseline, 40 kt wind | M0.780, TOD 105.0 NM, decel 30 NM | 1,377.9 | all satisfied (previously 1,357.5) |
| 2 optimized, 40 kt | M0.785, TOD 110.9 NM, decel 3.2 NM, SB+>F1>F2>GEAR>F3>FULL | 1,279.5 | verified, -7.1 %, 193 rollouts, 11.0 s |
| 3 same schedule, wind 0 | as step 2 | 1,153.9 | **2 violations**: RTA -58.2 s, gate speed -9.0 kt |
| 4 re-optimized, wind 0 | M0.740, TOD 117.3 NM, decel 4.1 NM | 1,115.1 | verified, 262 rollouts, 23.2 s |

**What changed and why**
- Step 3 now misses on gate *speed* rather than altitude: automatic speedbrake recovers the altitude, as a crew would after a "DRAG REQUIRED" message. Flown strictly as planned (no reactive drag), the schedule still misses the gate. The test asserts both readings.
- The baseline costs 20 kg more. It now holds 245 kt rather than 247 kt below 10,000 ft (5 kt margin), and the deceleration toward the gate speed starts earlier, absorbing the tracking lag.
- The TOD search now runs a golden-section search on fuel below the latest feasible TOD. With reactive drag, the latest feasible TOD is no longer the fuel optimum. Before this change the optimum regressed to 1,406 kg.
