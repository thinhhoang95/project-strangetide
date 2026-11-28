# sid_vvts_xoba1p: a conventional SID flown and optimized

Scenario: [sid_vvts_xoba1p.json](../../../data/scenarios/sid_vvts_xoba1p.json).
VVTS runway 07R, SID XOBA1P (VA 070 to 540 ft, DF SG fly-over, TF D102J, VI 221,
CF 182 to XOBAV); 737-800 prior at 66 t, airborne at the departure end of the
runway at 100 ft and 220 kt, climb 230 kt to FL150; wind 160/15 kt at the surface
veering to 200/30 kt at 10,000 ft.

```
strangetide fly data/scenarios/sid_vvts_xoba1p.json --optimize --out output/2026-11-28_0509_leg_types/sid_vvts_xoba1p
```

- **Magnetic variation:** TSH and the VOR nearest VVTS carry -1.0 deg (1 W): VA 070M flies 069T, VI 221M 220T, CF 182M 181T. The departure end (DER07R) is the 25L threshold, on the runway's true course 069.1.
- **Resolution:** 3 conditional terminations (VA altitude, VA and VI drift) converged in 3 prediction rollouts; last change 0.002 NM and 0.011 deg.
- **Flown (baseline = optimized, verified):**

| Fix | t | Altitude | IAS | Note |
|---|---|---|---|---|
| DER07R | 0.0 s | 100 ft | 220 kt | start |
| (540) | 9.0 s | 538 ft | 225 kt | VA end; reached 0.002 NM after the compiled turn (tolerance 0.1 NM) |
| SG | 79.1 s | 5,828 ft | 228 kt | fly-over, turn at 80 % of the design radius (legs too short) |
| D102J | 169.4 s | FL118 | 228 kt | fly-by |
| (INTC) | 347.0 s | FL150 | 280 kt | VI intercept of the 181 course, fly-by; drift flown 2.2 deg |
| XOBAV | 664.2 s | FL150 | 280 kt | end |

- **Margins:** all met. `leg.termination` -0.002 NM (tolerance 0.1 NM); `leg.heading` 1.8 deg on the short VA and 3.7 deg on the VI (mean heading 3.2 and 1.3 deg off the published one: the drift changes while climbing through the veering wind); corridor 0.26 NM at D102J.
- **Optimizer:** `verified_feasible`, the baseline (Mach and descent decisions do not change a climb that ends at FL150); 8 rollouts, 8 replays, 0.21 s. Replay accepted: crossing-time error 0.895 s, fuel error 0.48 kg; the replay meets the termination and heading margins as well.
- Fuel 814.3 kg, 664.2 s.
- **Rerun** after the review-3 leg fixes: [2026-11-28_0815_legs_review3/sid_vvts_xoba1p](../../2026-11-28_0815_legs_review3/sid_vvts_xoba1p/RESULTS.md) (small changes in the heading measurement and the two-sided `leg.termination`).
