# partial_climb

Scenario: [partial_climb.json](../../../data/scenarios/partial_climb.json). Partial: climb to an end fix (no descent): path mode has nothing to build and is identical to speed mode.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_feasible | 2041.7 | 49.10 | - | - | - | - | 0 | 0 | 8 | 0.16 |
| speed | verified_feasible | 2041.7 | 49.10 | - | - | - | - | 0 | 0 | 8 | 0.16 |
| speed_base | verified_feasible | 2041.7 | 49.10 | - | - | - | - | 0 | 0 | 8 | 0.16 |

- path: FL350 M0.740, VNAV PATH descent 280 kt, config F1>F2>GEAR>F3>FULL

- speed: FL350 M0.740, descent 280 kt, TOD none, decel none, config F1>F2>GEAR>F3>FULL

- speed_base: FL350 M0.740, descent 280 kt, TOD none, decel none, config F1>F2>GEAR>F3>FULL

Flown vertical path (start, 1 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|

- No descent and no configuration at the end: the path builder finds nothing to build (one empty build is recorded). Both modes give the same verified schedule (2041.7 kg), the same rollouts and the same solve time. Speed mode equals the base commit.
