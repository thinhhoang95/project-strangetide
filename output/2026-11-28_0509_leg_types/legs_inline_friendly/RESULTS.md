# legs_inline_friendly: path terminators typed inline

Scenario: [legs_inline_friendly.json](../../../data/scenarios/legs_inline_friendly.json).
Inline legs with friendly forms and inferred types: `{"course": "070", "until":
"at or above 1200 ft"}` (CA), `{"course": "070", "radial": "120", "navaid":
"NAV2"}` (CR), `{"heading": "030", "until": "intercept"}` (VI), `{"fix": "WPT1",
"course": "011"}` (CF), `{"heading": "011", "dme": "40 NM", "navaid": "NAV"}` (VD),
`{"fix": "WPT2", "direct": true}` (DF), `{"heading": "090", "manual": "3 min"}` (VM).
Scenario `magnetic_variation` 1W; navaids declared in `navaids`. Synthetic twinjet.

```
strangetide fly data/scenarios/legs_inline_friendly.json --out output/2026-11-28_0509_leg_types/legs_inline_friendly
```

- **Resolution:** 4 conditional terminations (CA altitude; VI, VD, VM drift) in 3 prediction rollouts; last change 0.000 NM, 0.109 deg. The VM's "3 min" became 13.0 NM at its design ground speed (warning `plan.manual_termination`).
- **Flown:** all constraints met.

| Fix | t | Altitude | Note |
|---|---|---|---|
| DEP | 0.0 s | 100 ft | IF with the initial course 069T |
| (1200) | 17.1 s | 1200 ft | CA end; termination offset 0.00 NM |
| (NAV2 R120) | 175.1 s | FL131 | CR end on the radial |
| (INTC) | 257.1 s | FL150 | VI intercept of the CF 010T course; drift 3.9 deg |
| WPT1 | 408.3 s | FL150 | CF end |
| (NAV D40.0) | 482.3 s | FL150 | VD end; drift 4.7 deg |
| WPT2 | 866.2 s | FL150 | DF; "at or below FL150" met |
| (VECTORS) | 1068.3 s | FL150 | VM end |

- **Heading margins** (5 deg minus the mean heading error): VI 4.91, VD 4.98, VM 4.83 deg.
- Fuel 952.9 kg, 1068.3 s.
- **Rerun** after the review-3 leg fixes: [2026-11-28_0815_legs_review3/legs_inline_friendly](../../2026-11-28_0815_legs_review3/legs_inline_friendly/RESULTS.md) (small changes in the heading measurement and the two-sided `leg.termination`).
