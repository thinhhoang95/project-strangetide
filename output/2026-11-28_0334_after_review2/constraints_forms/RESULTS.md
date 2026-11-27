# constraints_forms

Scenario: [constraints_forms.json](../../../data/scenarios/constraints_forms.json). Command: `strangetide fly data/scenarios/constraints_forms.json --optimize --out <this folder>`.

- `outcome: verified_feasible - verified candidate: fuel 1515.01 kg, replayed objective 1514.96`
- `rollouts 697, replays 1, wall 15.04 s; prefix cache: 464 resumed, 224 repeated, 8 from the start, 54 % of simulated time skipped`
- `baseline: infeasible, objective 1724.4`
- `accepted: FL350 M0.770, descent 280 kt, TOD 175.2 NM before gate, decel 3.2 NM before gate, config F1>F2>F3>GEAR>FULL`
- `replay: accepted (accepted), max crossing-time error 0.026 s, fuel error 0.05 kg, replay wall 154.6 ms`
- wall time (process): `0m15.234s`

**Comparison:** Same verified schedule and fuel as batch 0305 (1515.01 kg); 30.5 s -> 15.0 s.

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
SYNA             0.0  2026-11-27T06:00:00.000Z     FL350    264.4   0.780    424.6     64000  0.00
SYNB          1440.9  2026-11-27T06:24:00.873Z     FL314    275.7   0.753    407.6     63246  0.00
MIKE          2114.6  2026-11-27T06:35:14.553Z     FL111    245.1   0.453    266.1     63168  0.00
NOVA          2801.7  2026-11-27T06:46:41.699Z      2700    245.0   0.389    239.1     62938  0.00
SYNG          3653.4  2026-11-27T07:00:53.443Z      2700    154.8   0.252    148.8     62485  4.00
```
