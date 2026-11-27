# constraints_soft_rta

Scenario: [constraints_soft_rta.json](../../../data/scenarios/constraints_soft_rta.json). Command: `strangetide fly data/scenarios/constraints_soft_rta.json --optimize --out <this folder>`.

- `outcome: verified_with_slack - verified candidate: fuel 1280.55 kg, replayed objective 36908.8 (verified baseline 52514.6); UNABLE: [UNABLE RTA SYNB: 183.8 s late]`
- `rollouts 957, replays 14, wall 14.98 s; prefix cache: 795 resumed, 147 repeated, 13 from the start, 65 % of simulated time skipped`
- `baseline: feasible (replay-verified), objective 52525.0`
- `accepted: FL350 M0.800, descent 280 kt, TOD 102.7 NM before gate, decel 3.7 NM before gate, config F1>F2>GEAR>F3>FULL`
- `UNABLE RTA SYNB: 183.8 s late`
- `soft-constraint penalty 35624.1 kg`
- `replay: accepted (accepted), max crossing-time error 0.048 s, fuel error 0.00 kg, replay wall 128.7 ms`
- wall time (process): `0m15.144s`

**Comparison:** Same shortfall as batch 0305 (UNABLE RTA SYNB: 183.8 s late, fastest Mach M0.80); fuel 1300.3 -> 1280.6 kg; 27.9 s -> 15.0 s.

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
SYNA             0.0  2026-11-27T06:00:00.000Z     FL350    264.4   0.780    424.6     64000  0.00
SYNB          1383.9  2026-11-27T06:23:03.860Z     FL350    271.9   0.800    428.1     63185  0.00
SYNG          3120.6  2026-11-27T06:52:00.626Z      2993    154.7   0.254    148.9     62719  4.00
```
