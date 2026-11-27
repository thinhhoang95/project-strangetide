# partial_climb

Scenario: [partial_climb.json](../../../data/scenarios/partial_climb.json). Command: `strangetide fly data/scenarios/partial_climb.json --optimize --out <this folder>`.

- `outcome: verified_feasible - verified candidate: fuel 2041.66 kg, replayed objective 2041.56 (verified baseline 2075.61)`
- `rollouts 8, replays 2, wall 0.37 s; prefix cache: 0 resumed, 0 repeated, 7 from the start, 0 % of simulated time skipped`
- `baseline: feasible (replay-verified), objective 2075.7`
- `accepted: FL350 M0.740, descent 280 kt, TOD none, decel none, config F1>F2>GEAR>F3>FULL`
- `replay: accepted (accepted), max crossing-time error 0.094 s, fuel error 0.11 kg, replay wall 118.6 ms`
- wall time (process): `0m0.553s`

**Comparison:** Unchanged from batch 0244 (2075.7 -> 2041.7 kg); no descent, so only Mach is searched.

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
SYNG             0.0  2026-11-27T06:00:00.000Z      5000    240.0   0.397    257.4     58069  0.00
CLB1           516.7  2026-11-27T06:08:36.691Z     FL150    289.9   0.574    359.5     57551  0.00
SYNB          1532.3  2026-11-27T06:25:32.307Z     FL350    249.6   0.740    426.7     56725  0.00
SYNA          2945.8  2026-11-27T06:49:05.753Z     FL350    249.6   0.740    426.7     56028  0.00
```
