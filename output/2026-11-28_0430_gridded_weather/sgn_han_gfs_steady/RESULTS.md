# sgn_han_gfs_steady

**Scenario:** [scenario.json](scenario.json), the same as [sgn_han_gfs](../sgn_han_gfs/RESULTS.md) but with only the 12Z analysis (`f000`) and `"outside": "clamp"`:
- one valid time is used as a steady field;
- the 13:00Z epoch lies outside the single forecast time, so the loader warns (`weather.coverage`) instead of refusing.

**Artifacts:** `scenario.json`, `run.log`, `baseline.{csv,json}`, `optimized.{csv,json}`.

| Quantity | Baseline | Optimized | vs sgn_han_gfs (time-interpolated) |
|---|---|---|---|
| Status | reached gate, **2 violations** | `verified_feasible`, all constraints satisfied | same outcome |
| Baseline violations | procedure speed limit after NB502 missed by 1.03 kt; after SONTA by 0.08 kt | | the time-interpolated baseline has 1 violation |
| Profile | FL350 M0.780, TOD 163.8 NM, decel 25 NM | FL350 M0.740, TOD 163.8 NM, **decel 45.1 NM**, F1>F5>GEAR>F15 | decel 42 NM earlier, gear before F15 |
| Trip fuel | 4412.9 kg | **4452.5 kg** | +164.1 kg (+3.8 %) |
| Time to the gate | 6752.8 s | 7059.3 s | +170.3 s |
| Cruise TAS / GS | | 439.0 / 444.7 kt | within 0.3 kt |

- **Solve:** 7.15 s, 622 rollouts (more bisection inside the deceleration brackets). The prefix cache skipped 75 % of the simulated time.
- **Replay:** max crossing-time error 0.047 s, fuel error 0.24 kg.
- **Reading:** the cruise is the same as with time interpolation, so the en-route wind barely changes in 3 h. The arrival into VVNB is different:
  - with the analysis held steady, the descent through the STAR's 250 kt and 220 kt procedure limits overshoots them slightly;
  - no late-deceleration schedule meets them, and the optimizer must start slowing 45 NM out.
  Arrival speed margins of a few knots react to how the low-level wind evolves over 2 h, so flights should use the forecast times that bracket them. The loader enforces that unless `"outside": "clamp"` is set.
