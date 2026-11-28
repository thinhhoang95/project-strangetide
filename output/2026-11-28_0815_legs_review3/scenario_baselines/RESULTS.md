# scenario_baselines: every scenario flown with the base and fixed builds

```
for f in data/scenarios/*.json; do
  build/base3_build/strangetide.exe fly $f --out <base>/$(basename $f .json)
  build/windows-release/strangetide.exe fly $f --out <fix>/$(basename $f .json)
done
```

`baseline.json` compared field by field (the `work` counters excluded).

| Scenario | Result | Fuel base → fixed (kg) |
|---|---|---|
| constraints_forms, constraints_soft_altitude, constraints_soft_rta | identical | unchanged |
| partial_climb, partial_descent, partial_hold, partial_two_points | identical | unchanged |
| sgn_han_b738, sgn_han_b738_gfs, vvts_n500_baom1s | identical | unchanged |
| app_vvts_d07l_arc | differs by 1e-10 (CI intercept now from the analytic root) | 248.60 → 248.60 |
| sid_vvts_xoba1p | changed: see [sid_vvts_xoba1p](../sid_vvts_xoba1p/RESULTS.md) | 814.30 → 814.15 |
| legs_inline_friendly | changed: see [legs_inline_friendly](../legs_inline_friendly/RESULTS.md) | 952.86 → 952.77 |

- Both changed scenarios have heading legs. The heading flown is now measured only in steady flight: wings level within 2 deg, and before the roll into the next turn. The drift fed back into the resolution changes by a few tenths of a degree.
- `leg.termination.<leg>` is now the headroom `tolerance - |offset|` (two-sided). A termination 0.002 NM late used to read -0.002 NM; it now reads 0.098 NM.
