# constraints_soft_rta

Scenario: [constraints_soft_rta.json](../../../data/scenarios/constraints_soft_rta.json). Soft RTA: "at or before 06:20Z" at SYNB, unreachable at any envelope speed.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_with_slack | 1259.2 | 55.16 | 117.8 | 9.6 | 211.3 | 49 | 0 | 0 | 136 | 2.70 |
| speed | verified_with_slack | 1280.6 | 52.01 | 102.7 | 3.7 | 158.4 | - | 2 | 62 | 957 | 15.55 |
| speed_base | verified_with_slack | 1280.6 | 52.01 | 102.7 | 3.7 | 158.4 | - | 2 | 62 | 957 | 15.08 |

- path: FL350 M0.800, VNAV PATH descent 250 kt, T/D 117.8 NM before gate, decel 9.6 NM before gate, config F1>F2>F3>GEAR>FULL; UNABLE RTA SYNB: 183.8 s late

- speed: FL350 M0.800, descent 280 kt, TOD 102.7 NM before gate, decel 3.7 NM before gate, config F1>F2>GEAR>F3>FULL; UNABLE RTA SYNB: 183.8 s late

- speed_base: FL350 M0.800, descent 280 kt, TOD 102.7 NM before gate, decel 3.7 NM before gate, config F1>F2>GEAR>F3>FULL; UNABLE RTA SYNB: 183.8 s late

Flown vertical path (update before T/D, 2 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|
| decel | 117.2 | 105.6 | 35000 | 32350 | 2.14 | 2.18 | 266-251 |
| idle | 105.6 | 32.6 | 32350 | 11036 | 2.75 | 2.80 | 251-249 |
| decel | 32.6 | 31.6 | 11036 | 10851 | 1.74 | 1.77 | 249-245 |
| idle | 31.6 | 8.6 | 10851 | 5401 | 2.23 | 2.27 | 245-202 |
| decel | 8.6 | 0.6 | 5401 | 3087 | 2.73 | 2.77 | 202-144 |
| level | 0.6 | 0.0 | 3087 | 3087 | 0.00 | 0.00 | 144-144 |

- In both modes pass 1 (every constraint hard) exhausts, and pass 2 relaxes the RTA and flies the least lateness at M0.80: **UNABLE RTA SYNB: 183.8 s late** in both. The RTA fix is in cruise, so the descent cannot help.
- **Fuel:** path 1259.2 kg, speed 1280.6 kg (-21.4 kg). Speed mode used the speedbrake twice (62 s); the path did not use it.
- **Solve:** 2.70 s / 136 rollouts against 15.55 s / 957.
