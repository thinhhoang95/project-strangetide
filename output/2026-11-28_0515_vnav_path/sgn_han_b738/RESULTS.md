# sgn_han_b738

Scenario: [sgn_han_b738.json](../../../data/scenarios/sgn_han_b738.json). SGN-HAN B737-800 (real AIRAC): VVTS TSH Q2 BIVIM, STAR BISO1A (BIV1A), gate NB361 2000-2600 ft QNH, flap 15, gear down; climbing start at 5000 ft.

Runs: `path/` (this branch, VNAV PATH, the default), `speed/` (this branch, `--descent-mode speed`), `speed_base/` (base commit 28a991a). Each has `run.log`, `baseline.*` and `optimized.*`.

| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| path | verified_feasible | 4346.3 | 117.86 | 164.1 | 5.7 | 537.2 | 46 | 6 | 97 | 71 | 1.97 |
| speed | verified_feasible | 4351.6 | 117.50 | 161.6 | 3.0 | 539.2 | - | 2 | 76 | 428 | 6.11 |
| speed_base | verified_feasible | 4351.6 | 117.50 | 161.6 | 3.0 | 539.2 | - | 2 | 76 | 428 | 5.99 |

- path: FL350 M0.740, VNAV PATH descent 250 kt, T/D 164.1 NM before gate, decel 5.7 NM before gate, config F1>F5>F15>GEAR

- speed: FL350 M0.740, descent 280 kt, TOD 161.6 NM before gate, decel 3.0 NM before gate, config F1>F5>F15>GEAR

- speed_base: FL350 M0.740, descent 280 kt, TOD 161.6 NM before gate, decel 3.0 NM before gate, config F1>F5>F15>GEAR

Flown vertical path (update before T/D, 2 builds), pressure altitude:

| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |
|---|---|---|---|---|---|---|---|
| idle | 163.6 | 140.7 | 35000 | 28777 | 2.56 | 2.63 | 249-249 |
| decel | 140.7 | 139.7 | 28777 | 28579 | 1.87 | 1.92 | 249-247 |
| idle | 139.7 | 84.7 | 28579 | 14950 | 2.34 | 2.40 | 247-248 |
| geometric | 84.7 | 69.8 | 14950 | 13050 | 1.20 | 1.23 | 248-248 |
| geometric | 69.8 | 40.0 | 13050 | 4904 | 2.58 | 2.65 | 248-218 |
| geometric | 40.0 | 0.7 | 4904 | 2253 | 0.64 | 0.65 | 218-170 |
| level | 0.7 | 0.0 | 2253 | 2253 | 0.00 | 0.00 | 170-170 |

Pinned restrictions: BISON 14950 ft (at or below FL150); HOBIN 13050 ft (at or above FL130); DONMO 4904 ft (between 4000 ft and 5000 ft).

- **Fuel:** path 4346.3 kg against the speed-mode optimum 4351.6 kg (-5.3 kg, -0.1 %), 22 s longer. Both pick M0.740; the path's search picks the lowest descent CAS in its bounds (250 kt, against the fixed 280 kt the speed mode flies).
- **TOD:** flown 164.1 NM before NB361 (speed mode 161.6 NM). It is the path's own TOD: the start path (built while climbing, with the start mass) put it at 164.1 NM, the update 20 NM before it (actual mass 61.3 t) at 163.6 NM, and the pitch-over is anticipated by about 0.5 NM.
- **Path:** idle at the 250 kt schedule (with a 2 kt deceleration to a STAR speed restriction, aimed 3 kt inside) down to BISON, then three geometric segments through the pinned STAR restrictions BISON (at or below FL150, laid 50 ft inside), HOBIN (at or above FL130) and DONMO (between 4000 and 5000 ft, 50 ft inside its top). SONTA (at or above 6000 ft) is met by the line at 7508 ft. HOBIN-DONMO (2.58 deg) is steeper than idle and flown at idle with the speedbrake (6 DRAG REQUIRED, 97 s of full-deployment equivalent); DONMO-NB361 (0.64 deg) needs thrust.
- **Deceleration:** the path's DECEL point is 5.7 NM before the gate (speed mode searched it to 3.0 NM, the latest feasible).
- **Tracking:** at most 46 ft from the path (the TOD pitch-over and the speedbrake cycles on the steep segment).
- **Solve:** 1.97 s and 71 rollouts against 6.11 s and 428 rollouts in speed mode. Speed mode reproduces the base commit exactly (4351.6 kg, TOD 161.6 NM, 428 rollouts; 5.99 s).
