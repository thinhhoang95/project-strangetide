# constraints_soft_altitude

Scenario: [constraints_soft_altitude.json](../../../data/scenarios/constraints_soft_altitude.json). Command: `strangetide fly data/scenarios/constraints_soft_altitude.json --optimize --out <this folder>`.

- `outcome: verified_with_slack - verified candidate: fuel 2147.96 kg, replayed objective 86933.1 (verified baseline 87103.5); UNABLE: [UNABLE ALT XRAY: 2862 ft high (AT OR BELOW FL150)]`
- `rollouts 205, replays 14, wall 11.52 s; prefix cache: 0 resumed, 31 repeated, 172 from the start, 15 % of simulated time skipped`
- `baseline: feasible (replay-verified), objective 87109.7`
- `accepted: FL350 M0.800, descent 280 kt, TOD 332.4 NM before gate, decel 3.4 NM before gate, config F1>F2>F3>GEAR>FULL`
- `UNABLE ALT XRAY: 2862 ft high (AT OR BELOW FL150)`
- `soft-constraint penalty 84795.6 kg`
- `replay: accepted (accepted), max crossing-time error 0.021 s, fuel error 0.02 kg, replay wall 166.7 ms`
- wall time (process): `0m11.737s`

**Comparison:** Same as batch 0305 (UNABLE ALT XRAY: 2862 ft high, 2148.0 kg). The descent starts at the start, so there is no shared prefix to reuse.

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
SYNA             0.0  2026-11-27T06:00:00.000Z     FL350    264.4   0.780    449.7     64000  0.00
XRAY           218.7  2026-11-27T06:03:38.672Z     FL179    283.2   0.592    364.3     63979  0.00
SYNB          2120.2  2026-11-27T06:35:20.219Z      2700    244.9   0.389    254.9     63175  0.00
SYNG          4498.5  2026-11-27T07:14:58.547Z      2700    154.6   0.252    165.2     61852  4.00
```
