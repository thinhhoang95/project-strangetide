# sgn_han_gfs

**Scenario:** [data/scenarios/sgn_han_b738_gfs.json](../../../data/scenarios/sgn_han_b738_gfs.json). It differs from the reference in two places:
- epoch 2026-11-27T13:00Z;
- `"weather": {"grib": [f000, f003, f006], "region": "auto", "vertical_wind": false, "geoid_undulation": "-10 m"}`.

**Weather:** `gridded-weather/1 NCEP run 2026-11-27T12:00Z valid 12:00Z..18:00Z (3 times) 17 levels 1000-100 hPa grid 39x67 @0.25deg`. This is the 57×73 file cropped to the route's box plus 3°. The route stays inside the grid and the forecast times; no sample was clamped.

**Artifacts:** `run.log`, `baseline.{csv,json}`, `optimized.{csv,json}`.

| Quantity | Baseline | Optimized | vs column reference |
|---|---|---|---|
| Status | reached gate, 1 violation | `verified_feasible`, all constraints satisfied | same |
| Profile | FL350 M0.780, TOD 162.3 NM, decel 25 NM | FL350 **M0.740**, TOD **164.4 NM**, decel 3.0 NM, F1>F5>F15>GEAR | TOD 2.8 NM earlier |
| Trip fuel | 4414.5 kg | **4288.4 kg** | −63.2 kg (−1.5 %) |
| Time to the gate | 6750.9 s | 6889.0 s | −161.2 s |
| Cruise TAS / GS | | 438.8 / 444.9 kt (wind component +6.1 kt) | TAS +6.4 kt, GS +22.5 kt |
| Cruise fuel flow | | 2244 kg/h | +24 kg/h |

- **Solve:** 4.34 s, 428 rollouts (the same search as the reference), 1 replay. The prefix cache skipped 79 % of the simulated time. Wall time including the GRIB2 decode of 3 × 0.5 MB: 4.86 s.
- **Replay:** max crossing-time error 0.159 s, fuel error 0.37 kg.
- **One rollout:** 27.4 ms (2254 steps, 9684 RHS evaluations), i.e. 2.83 µs per RHS evaluation, +0.33 µs (+13 %) over the column.
- **Why the forecast changes the answer:** the column assumed ISA+8 K and a 40 kt westerly. The forecast is ISA+14 to +18 K over the route with light winds.
  - The warmer air raises TAS at the same Mach, and the crosswind assumption turns into a small tailwind.
  - Higher TAS at the same Mach means a slightly higher fuel flow, but the shorter flight time wins overall.
  - Both runs select M0.740, the bottom of the Mach range. The fuel optimum sits at the low-speed bound either way.
