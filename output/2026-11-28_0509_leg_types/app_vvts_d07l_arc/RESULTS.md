# app_vvts_d07l_arc: CI onto the 12 DME arc, CF to the final approach fix

Scenario: [app_vvts_d07l_arc.json](../../../data/scenarios/app_vvts_d07l_arc.json).
VVTS VOR/DME 07L, transition D129N: from D129N (R129, 14 DME) CI 309M inbound on
the radial, AF right on the TSH 12 DME arc to D253L, CF 073M to BUNVI and FF07L.
737-800 prior at 61 t, 3000 ft, 210 kt; the run ends at the FAF (no landing checks).

```
strangetide fly data/scenarios/app_vvts_d07l_arc.json --optimize --out output/2026-11-28_0509_leg_types/app_vvts_d07l_arc
```

- **Geometry:** the CI ends at its intercept with the arc (1.6 NM from D129N); fly-by fillets onto the arc and off it at D253L (the latter at 1.64 NM instead of the 1.99 NM design radius: CF D253L-BUNVI is 2 NM long, warning `plan.af_join_radius`). The final ends at the MAPt (missed approach not requested).
- **Flown (baseline = optimized):** D129N 0 s 3000 ft, (INTC) 25.9 s, D253L 397.0 s 2000 ft, BUNVI 421.5 s 2000 ft, FF07L 494.2 s 1531 ft 208 kt.
- **Margins:** all met; corridor 0.053 NM at FF07L (RNP 0.3 on the final; the turn off the arc at 240 kt), bank 10 deg below the limit, FF07L 1531 ft vs "at or above 1480 ft".
- **Optimizer:** `verified_feasible` (baseline kept; the best candidate replayed at 246.0 kg vs 248.6 kg, within the tie tolerance); 330 rollouts (119 resumed from the prefix cache, 147 repeated), 0.40 s. Replay accepted: crossing-time error 0.081 s, fuel error 0.05 kg.
- Fuel 248.7 kg, 494.2 s.
