# partial_two_points

Scenario: [partial_two_points.json](../../../data/scenarios/partial_two_points.json). Command: `strangetide fly data/scenarios/partial_two_points.json --optimize --out <this folder>`.

- `outcome: verified_feasible - verified candidate: fuel 1758.81 kg, replayed objective 1758.81 (verified baseline 1795.87)`
- `rollouts 8, replays 2, wall 0.31 s; prefix cache: 0 resumed, 0 repeated, 7 from the start, 0 % of simulated time skipped`
- `baseline: feasible (replay-verified), objective 1795.9`
- `accepted: FL350 M0.740, descent 280 kt, TOD none, decel none, config F1>F2>GEAR>F3>FULL`
- `replay: accepted (accepted), max crossing-time error 0.000 s, fuel error 0.00 kg, replay wall 91.7 ms`
- wall time (process): `0m0.483s`

**Comparison:** Unchanged from batch 0244 (1795.9 -> 1758.8 kg).

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
P1               0.0  2026-11-27T06:00:00.000Z     FL120    280.0   0.525    332.0     57776  0.00
P2            2787.0  2026-11-27T06:46:26.973Z     FL350    249.6   0.740    426.6     56017  0.00
```
