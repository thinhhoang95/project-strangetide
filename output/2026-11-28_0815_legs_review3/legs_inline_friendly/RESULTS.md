# legs_inline_friendly: rerun after the review-3 leg fixes

Scenario: [legs_inline_friendly.json](../../../data/scenarios/legs_inline_friendly.json); the setup is as in
[the leg-types batch](../../2026-11-28_0509_leg_types/legs_inline_friendly/RESULTS.md).

```
strangetide fly data/scenarios/legs_inline_friendly.json --out output/2026-11-28_0815_legs_review3/legs_inline_friendly
```

| | Base (3cbbba1) | Fixed |
|---|---|---|
| Resolution | 4 terminations, 3 rollouts, last change 0.000 NM / 0.109 deg | 4 terminations, 2 rollouts, last change 0.000 NM / 0.275 deg |
| (1200) CA end | 17.1 s, offset -0.000 NM | 17.1 s, offset -0.000 NM |
| (INTC) VI end | 257.1 s, drift 3.9 deg | 256.6 s, drift 3.9 deg |
| (NAV D40.0) VD end | 482.3 s, drift 4.7 deg | 482.2 s, drift 4.7 deg |
| (VECTORS) VM end | 1068.3 s, drift -1.7 deg | 1068.2 s, drift -1.7 deg |
| Fuel | 952.9 kg | 952.8 kg |
| `leg.termination` CA | -0.000 NM (signed offset) | 0.100 NM (headroom, two-sided) |
| `leg.heading` VI / VD / VM | 4.91 / 4.98 / 4.83 deg | 4.92 / 4.67 / 4.87 deg |

- The heading is now measured only in steady flight. Samples while banked, or within the turn anticipation of the leg's end, are left out (review 3.7).
- The drift change after the second rollout (0.275 deg) is within the 0.5 deg tolerance, so the fixed point stops one rollout earlier.
- The VM is the last leg, so no prediction rollout is cut here.
- All constraints met.
