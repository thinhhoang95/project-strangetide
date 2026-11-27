# constraints_forms

Scenario: [constraints_forms.json](../../../data/scenarios/constraints_forms.json). Constraint forms: AT RTA +/-30 s, 290 kt/M0.76 pair, AT FL110 (+/-100 ft) at MIKE, persisting 250 kt cleared at NOVA.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_feasible | 1459.5 | 62.06 | 185.6 | 7.6 | 767.6 | 37 | 0 | 0 | 81 | 1.79 |
| speed | verified_feasible | 1515.0 | 60.89 | 175.2 | 3.2 | 768.0 | - | 0 | 0 | 697 | 14.26 |
| speed_base | verified_feasible | 1515.0 | 60.89 | 175.2 | 3.2 | 768.0 | - | 0 | 0 | 697 | 15.41 |

- path: FL350 M0.770, VNAV PATH descent 250 kt, T/D 185.6 NM before gate, decel 7.6 NM before gate, config F1>F2>F3>GEAR>FULL

- speed: FL350 M0.770, descent 280 kt, TOD 175.2 NM before gate, decel 3.2 NM before gate, config F1>F2>F3>GEAR>FULL

- speed_base: FL350 M0.770, descent 280 kt, TOD 175.2 NM before gate, decel 3.2 NM before gate, config F1>F2>F3>GEAR>FULL

Flown vertical path (update before T/D, 2 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|
| decel | 185.1 | 179.2 | 35000 | 33729 | 2.03 | 2.07 | 259-251 |
| idle | 179.2 | 100.2 | 33729 | 11000 | 2.71 | 2.76 | 251-245 |
| geometric | 100.2 | 0.6 | 11000 | 3087 | 0.75 | 0.76 | 245-144 |
| level | 0.6 | 0.0 | 3087 | 3087 | 0.00 | 0.00 | 144-144 |

Pinned restrictions: MIKE 11000 ft (AT 11000 FT).

- **Fuel:** path 1459.5 kg, speed 1515.0 kg (-55.5 kg, -3.7 %), 1.2 min longer.
- **Path:** the AT FL110 at MIKE is pinned at its value. The path decelerates from the M0.77 cruise (259 kt) to the 250 kt descent on its first segment, is idle down to MIKE, then flies one shallow geometric segment (0.75 deg, thrust) to the gate. Both modes pick M0.770; the path flies a 250 kt descent and an earlier TOD (185.6 NM against 175.2 NM).
- **Restrictions:** all met, the AT RTA included. The 290 kt/M0.76 pair is checked in Mach above its crossover, as in speed mode.
- **Tracking:** 37 ft; no speedbrake.
- **Solve:** 1.79 s / 81 rollouts against 14.26 s / 697.
