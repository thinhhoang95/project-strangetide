# constraints_soft_altitude

Scenario: [constraints_soft_altitude.json](../../../data/scenarios/constraints_soft_altitude.json). Soft altitude: "at or below FL150" at XRAY only 25 NM after the FL350 start.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_with_slack | 1885.7 | 56.30 | 332.3 | 11.6 | 1885.7 | 48 | 1 | 208 | 102 | 4.22 |
| speed | verified_with_slack | 2148.0 | 74.98 | 332.4 | 3.4 | 2148.0 | - | 1 | 220 | 205 | 8.83 |
| speed_base | verified_with_slack | 2148.0 | 74.98 | 332.4 | 3.4 | 2148.0 | - | 1 | 220 | 205 | 9.11 |

- path: FL350 M0.800, VNAV PATH descent 306 kt, T/D 332.3 NM before gate, decel 11.6 NM before gate, config F1>F2>F3>GEAR>FULL; UNABLE ALT XRAY: 2202 ft high (AT OR BELOW FL150)

- speed: FL350 M0.800, descent 280 kt, TOD 332.4 NM before gate, decel 3.4 NM before gate, config F1>F2>F3>GEAR>FULL; UNABLE ALT XRAY: 2862 ft high (AT OR BELOW FL150)

- speed_base: FL350 M0.800, descent 280 kt, TOD 332.4 NM before gate, decel 3.4 NM before gate, config F1>F2>F3>GEAR>FULL; UNABLE ALT XRAY: 2862 ft high (AT OR BELOW FL150)

Flown vertical path (start, 1 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|
| idle | 332.3 | 307.4 | 23297 | 14950 | 3.16 | 3.16 | 306-306 |
| level | 307.4 | 52.3 | 14950 | 14950 | 0.00 | 0.00 | 306-297 |
| decel | 52.3 | 33.6 | 14950 | 10894 | 2.05 | 2.05 | 297-245 |
| idle | 33.6 | 10.6 | 10894 | 5741 | 2.11 | 2.11 | 245-208 |
| decel | 10.6 | 0.6 | 5741 | 3087 | 2.50 | 2.50 | 208-144 |
| level | 0.6 | 0.0 | 3087 | 3087 | 0.00 | 0.00 | 144-144 |

Pinned restrictions: XRAY 14950 ft (AT OR BELOW FL150).

- **Shortfall:** path **UNABLE ALT XRAY: 2202 ft high**, speed 2862 ft high. The start is 11,700 ft above its own path (the TOD is behind it). The aircraft descends at idle with the speedbrake to rejoin the path. The optimizer picks a 306 kt descent, a steeper idle descent, to lose more height in the 25 NM.
- **Fuel:** path 1885.7 kg in 56.3 min, speed 2148.0 kg in 75.0 min. After XRAY the path stays level at FL149.5 (it never climbs back) until its descent 52 NM before the gate. Speed mode descends at idle to the gate's floor 251 NM out and flies most of the route low and slow.
- **Solve:** 4.22 s / 102 rollouts against 8.83 s / 205. The descent starts at the start, so neither mode has a prefix to share.
