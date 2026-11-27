# partial_hold

Scenario: [partial_hold.json](../../../data/scenarios/partial_hold.json). Command: `strangetide fly data/scenarios/partial_hold.json --optimize --out <this folder>`.

- `outcome: verified_feasible - verified candidate: fuel 2129.53 kg, replayed objective 2129.71 (verified baseline 2306.04)`
- `rollouts 428, replays 2, wall 11.67 s; prefix cache: 252 resumed, 168 repeated, 7 from the start, 52 % of simulated time skipped`
- `baseline: feasible (replay-verified), objective 2306.0`
- `accepted: FL250 M0.740, descent 280 kt, TOD 259.7 NM before gate, decel 3.0 NM before gate, config F1>F2>F3>GEAR>FULL`
- `replay: accepted (accepted), max crossing-time error 0.062 s, fuel error 0.18 kg, replay wall 259.8 ms`
- wall time (process): `0m12.068s`

**Comparison:** Previous batch (0244): 2367.0 -> 2167.4 kg in 60.9 s. Lower now because the FL250 cruise follows the CAS schedule; 5.2x faster with the prefix cache.

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
SYNA             0.0  2026-11-27T06:00:00.000Z     FL250    292.5   0.700    421.5     58311  0.00
SYNB          1501.6  2026-11-27T06:25:01.564Z     FL150    228.3   0.454    284.6     57566  0.00
SYNB          1855.3  2026-11-27T06:30:55.350Z     FL150    225.0   0.448    280.7     57394  0.00
SYNB          2209.2  2026-11-27T06:36:49.219Z     FL150    225.0   0.448    280.7     57220  0.00
SYNG          4551.1  2026-11-27T07:15:51.137Z      2700    147.7   0.241    158.0     56182  4.00
```
