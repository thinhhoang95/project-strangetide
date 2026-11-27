# partial_hold

Scenario: [partial_hold.json](../../../data/scenarios/partial_hold.json). Partial: FL250 cruise, two-lap hold at SYNB with "at or below FL150" at the hold fix, approach to SYNG.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_feasible | 1942.8 | 71.20 | 261.9 | 11.6 | 1256.0 | 39 | 0 | 0 | 71 | 1.76 |
| speed | verified_feasible | 2129.5 | 75.85 | 259.7 | 3.0 | 1441.9 | - | 0 | 0 | 428 | 8.87 |
| speed_base | verified_feasible | 2129.5 | 75.85 | 259.7 | 3.0 | 1441.9 | - | 0 | 0 | 428 | 9.45 |

- path: FL250 M0.740, VNAV PATH descent 253 kt, T/D 261.9 NM before gate, decel 11.6 NM before gate, config F1>F2>F3>GEAR>FULL

- speed: FL250 M0.740, descent 280 kt, TOD 259.7 NM before gate, decel 3.0 NM before gate, config F1>F2>F3>GEAR>FULL

- speed_base: FL250 M0.740, descent 280 kt, TOD 259.7 NM before gate, decel 3.0 NM before gate, config F1>F2>F3>GEAR>FULL

Flown vertical path (hold exit, 3 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|
| idle | 46.8 | 33.6 | 14970 | 11180 | 2.72 | 2.72 | 253-252 |
| decel | 33.6 | 31.6 | 11180 | 10802 | 1.79 | 1.79 | 252-245 |
| idle | 31.6 | 10.6 | 10802 | 6003 | 2.15 | 2.16 | 245-208 |
| decel | 10.6 | 0.6 | 6003 | 3087 | 2.75 | 2.75 | 208-144 |
| level | 0.6 | 0.0 | 3087 | 3087 | 0.00 | 0.00 | 144-144 |

- **Fuel:** path 1942.8 kg, speed 2129.5 kg (-186.7 kg, -8.8 %), 4.7 min shorter.
- **Why:** "at or below FL150" at the hold fix SYNB lies upstream of the idle TOD that the gate alone gives (about 77 NM out). The path treats it as a descent constraint, since the path never climbs. It descends from FL250 at its TOD 262 NM out to FL149.5 at SYNB, holds level at the entry altitude, and the path rebuilt at the hold exit stays level at FL149.5 until its own TOD 46.8 NM before the gate. Speed mode instead descends at idle after the hold exit, captures the gate's floor 125 NM out and flies the rest low (its descent fuel is 1442 kg against 1256 kg).
- **Builds:** 3 (start, update before the TOD, hold exit).
- **Tracking:** 39 ft, no speedbrake.
- **Solve:** 1.76 s / 71 rollouts against 8.87 s / 428 (base commit 9.45 s).
