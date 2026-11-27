# partial_descent

Scenario: [partial_descent.json](../../../data/scenarios/partial_descent.json). Command: `strangetide fly data/scenarios/partial_descent.json --optimize --out <this folder>`.

- `outcome: verified_feasible - verified candidate: fuel 1290.93 kg, replayed objective 1290.93 (verified baseline 1440.04)`
- `rollouts 337, replays 2, wall 7.31 s; prefix cache: 196 resumed, 133 repeated, 7 from the start, 72 % of simulated time skipped`
- `baseline: feasible (replay-verified), objective 1440.0`
- `accepted: FL240 M0.740, descent 280 kt, TOD 73.2 NM before gate, decel 3.0 NM before gate, config F1>F2>F3>GEAR>FULL`
- `replay: accepted (accepted), max crossing-time error 0.036 s, fuel error 0.01 kg, replay wall 118.4 ms`
- wall time (process): `0m7.922s`

**Comparison:** Previous batch (0244): 1548.5 -> 1405.4 kg in 17.7 s. Lower now because cruise below the crossover follows the CAS schedule (FL240 at <= 290 kt instead of M0.78 ~ 345 kt CAS, review-2 fix); 2.4x faster with the prefix cache.

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
SYNB           927.6  2026-11-27T06:15:27.559Z     FL240    277.6   0.654    367.2     56817  0.00
SYNG          2766.8  2026-11-27T06:46:06.840Z      2800    148.5   0.243    142.3     56111  4.00
```
