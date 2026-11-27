# constraints_forms

Scenario: [constraints_forms.json](../../../data/scenarios/constraints_forms.json). `speed_persistence: all`.

| Fix | Restriction (form) | Optimized crossing | Margin |
|---|---|---|---|
| SYNB | RTA **AT** 06:24:00Z ±30 s | 06:24:00.873Z | −0.87 s, within ±30 s: met |
| SYNB | **AT OR BELOW** 290 kt / M0.76 (CAS/Mach pair) | FL314, M0.753, above the 290/.76 crossover | +0.0072 Mach, checked in Mach |
| MIKE | **AT** FL110 (±100 ft) | FL111 (11,088 ft pressure altitude) | −88 ft, within ±100 ft: met |
| MIKE | **AT OR BELOW** 250 kt, persisting | 245.1 kt | +4.9 kt; persistence margin +4.2 kt |
| NOVA | clears the persisting limits | "persisting speed limits cleared at NOVA" | — |
| SYNG | gate | 2700 ft QNH, 154.8 kt, FULL | all met |

- **Baseline (planned heuristic):** reaches the gate but misses the AT altitude at MIKE by 105.7 ft beyond its tolerance (`<-- VIOLATED`).
- **Optimized:** FL350 M0.770, TOD 175.2 NM, deceleration 3.2 NM, F1>F2>F3>GEAR>FULL. Fuel 1515.0 kg, every constraint met.
- **Optimizer:** 697 rollouts, 30.5 s. The replay agrees within 0.027 s and 0.05 kg.
- **With the prefix cache:** 15.3 s, the same schedule and fuel. 464 rollouts resumed from snapshots, 224 exact repeats, 8 flown from the start; 54 % of simulated time skipped.
