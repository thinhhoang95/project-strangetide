# sid_vvts_xoba1p: rerun after the review-3 leg fixes

Scenario: [sid_vvts_xoba1p.json](../../../data/scenarios/sid_vvts_xoba1p.json); the setup is as in
[the leg-types batch](../../2026-11-28_0509_leg_types/sid_vvts_xoba1p/RESULTS.md).

```
strangetide fly data/scenarios/sid_vvts_xoba1p.json --optimize --out output/2026-11-28_0815_legs_review3/sid_vvts_xoba1p
```

| | Base (3cbbba1) | Fixed |
|---|---|---|
| Resolution | 3 terminations (VA altitude, VA and VI drift), 3 rollouts, last change 0.002 NM / 0.011 deg | 2 terminations (VA altitude, VI drift), 3 rollouts, last change 0.002 NM / 0.079 deg |
| (540) VA end | 9.0 s, 538 ft, offset -0.002 NM | 9.0 s, 538 ft, offset -0.002 NM |
| (INTC) VI end | 347.0 s, drift 2.2 deg | 347.8 s, drift 2.0 deg |
| XOBAV | 664.2 s | 664.0 s |
| Fuel | 814.3 kg | 814.2 kg |
| `leg.termination` VA | -0.002 NM (signed offset) | 0.098 NM (headroom, two-sided) |
| `leg.heading` VA | 1.82 deg | not measured (`leg.heading_unmeasured`) |
| `leg.heading` VI | 3.74 deg | 4.42 deg |
| Optimizer | `verified_feasible` (baseline), 8 rollouts, 14 replays, 0.37 s | `verified_feasible` (baseline), 8 rollouts, 14 replays, 0.35 s |
| Replay error | 0.895 s, 0.48 kg | 0.939 s, 0.50 kg |

- The 0.41 NM VA (9 s from DER07R at 100 ft to 540 ft) is turning or within the turn anticipation of the DF throughout. Its heading is no longer measured, so its drift stays at the wind prediction (-3.9 deg). Before, the banked samples were averaged in (review 3.7).
- The VI's measured mean heading is closer to the published heading once its roll into the CF turn is excluded (margin 3.74 → 4.42 deg).
- Resolution rollouts after the first stop 120 s after the VI crossing: about 468 s of the 664 s flight.
- All margins met; outcome as before.
