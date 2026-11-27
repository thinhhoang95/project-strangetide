# partial_two_points

Scenario: [partial_two_points.json](../../../data/scenarios/partial_two_points.json). Partial: between two arbitrary points, climb into cruise (no descent): identical in both modes.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_feasible | 1758.8 | 46.45 | - | - | - | - | 0 | 0 | 8 | 0.12 |
| speed | verified_feasible | 1758.8 | 46.45 | - | - | - | - | 0 | 0 | 8 | 0.12 |
| speed_base | verified_feasible | 1758.8 | 46.45 | - | - | - | - | 0 | 0 | 8 | 0.12 |

- path: FL350 M0.740, VNAV PATH descent 280 kt, config F1>F2>GEAR>F3>FULL

- speed: FL350 M0.740, descent 280 kt, TOD none, decel none, config F1>F2>GEAR>F3>FULL

- speed_base: FL350 M0.740, descent 280 kt, TOD none, decel none, config F1>F2>GEAR>F3>FULL

Flown vertical path (start, 1 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|

- No descent: identical results in both modes and in the base commit (1758.8 kg).
