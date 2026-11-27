# partial_descent

Scenario: [partial_descent.json](../../../data/scenarios/partial_descent.json). Partial: start mid-route at FL240, descending, to the SYNG approach gate.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_feasible | 1296.6 | 47.41 | 75.8 | 9.6 | 189.1 | 46 | 0 | 0 | 71 | 0.89 |
| speed | verified_feasible | 1290.9 | 46.11 | 73.2 | 3.0 | 147.3 | - | 0 | 0 | 337 | 1.51 |
| speed_base | verified_feasible | 1290.9 | 46.11 | 73.2 | 3.0 | 147.3 | - | 0 | 0 | 337 | 1.52 |

- path: FL240 M0.740, VNAV PATH descent 251 kt, T/D 75.8 NM before gate, decel 9.6 NM before gate, config F1>F2>F3>GEAR>FULL

- speed: FL240 M0.740, descent 280 kt, TOD 73.2 NM before gate, decel 3.0 NM before gate, config F1>F2>F3>GEAR>FULL

- speed_base: FL240 M0.740, descent 280 kt, TOD 73.2 NM before gate, decel 3.0 NM before gate, config F1>F2>F3>GEAR>FULL

Flown vertical path (update before T/D, 2 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|
| decel | 75.3 | 61.6 | 24000 | 20420 | 2.46 | 2.50 | 280-253 |
| idle | 61.6 | 31.6 | 20420 | 11191 | 2.90 | 2.95 | 253-249 |
| decel | 31.6 | 30.6 | 11191 | 10988 | 1.92 | 1.95 | 249-245 |
| idle | 30.6 | 8.6 | 10988 | 5623 | 2.30 | 2.34 | 245-202 |
| decel | 8.6 | 0.6 | 5623 | 3087 | 2.99 | 3.04 | 202-144 |
| level | 0.6 | 0.0 | 3087 | 3087 | 0.00 | 0.00 | 144-144 |

- **Fuel:** path 1296.6 kg, speed 1290.9 kg (+5.7 kg, +0.4 %), 1.3 min longer.
- **Why:** the approach. The path decelerates from its DECEL point 9.6 NM out at the planned 0.2 m/s2, while the speed-mode optimizer pushes the deceleration onset to 3.0 NM, the latest that still meets the gate.
- **TOD:** 75.8 NM (speed 73.2 NM). The descending start at FL240 levels and waits for the path. The cruise there is 280 kt CAS (below the crossover) against a 251 kt descent: the path plans that deceleration into its first segment (2.46 deg, 280 to 253 kt), so no speedbrake is needed at the TOD.
- **Tracking:** 46 ft at most.
- **Solve:** 0.89 s / 71 rollouts against 1.51 s / 337.
