# sgn_han_gfs_vertical_wind

**Scenario:** [scenario.json](scenario.json), the same as [sgn_han_gfs](../sgn_han_gfs/RESULTS.md) but with `"vertical_wind": true`. At each level, omega (Pa/s) becomes w = −ω / (ρ g), with ρ = p / (R T).

**Artifacts:** `scenario.json`, `run.log`, `baseline.{csv,json}`, `optimized.{csv,json}`.

| Quantity | Optimized | vs sgn_han_gfs |
|---|---|---|
| Status | `verified_feasible`, all constraints satisfied | same |
| Profile | FL350 M0.740, TOD 164.5 NM, decel 3.0 NM, F1>F5>F15>GEAR | TOD +0.1 NM |
| Trip fuel | 4288.3 kg | −0.1 kg |
| Time to the gate | 6889.0 s | 0.0 s |

- **Solve:** 4.37 s, 428 rollouts. The replay's max crossing-time error is 0.126 s and its fuel error 0.37 kg.
- **One rollout:** 29.0 ms (+6 % over vertical wind off; the vertical component enters the wind derivatives).
- **Effect:** omega along this route is a few hundredths of a Pa/s, which converts to |w| below 0.03 m/s (the VVTS profile shows at most 0.021 m/s). That is negligible for fuel and time, which is why vertical wind is off by default. It can matter in convective or mountain-wave forecasts.
