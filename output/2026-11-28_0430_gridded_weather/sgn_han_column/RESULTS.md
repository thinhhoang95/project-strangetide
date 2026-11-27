# sgn_han_column (reference)

**Scenario:** [data/scenarios/sgn_han_b738.json](../../../data/scenarios/sgn_han_b738.json), unchanged. The weather is a horizontally uniform column:
- MSL pressure 1015 hPa, ISA+8 K;
- wind 040°/10 kt at the surface, 250°/15 kt at 10,000 ft and 270°/40 kt at 35,000 ft.

**Artifacts:** `run.log`, `baseline.{csv,json}`, `optimized.{csv,json}`.

| Quantity | Baseline | Optimized |
|---|---|---|
| Status | reached gate, 1 violation | `verified_feasible`, all constraints satisfied |
| Profile | FL350 M0.780, TOD 159.3 NM, decel 25 NM, F1>F5>GEAR>F15 | FL350 **M0.740**, TOD **161.6 NM**, decel 3.0 NM, F1>F5>F15>GEAR |
| Trip fuel | 4475.3 kg | **4351.6 kg** |
| Time to the gate | 6894.7 s | 7050.2 s |
| Cruise TAS / GS | | 432.4 / 422.4 kt (wind component −10.0 kt) |
| Cruise fuel flow | | 2220 kg/h |

- **Solve:** 3.75 s, 428 rollouts, 1 replay. The prefix cache skipped 80 % of the simulated time.
- **Replay:** max crossing-time error 0.212 s, fuel error 0.04 kg.
- **One rollout:** 24.6 ms (2283 steps, 9848 RHS evaluations), i.e. 2.50 µs per RHS evaluation.
- This reproduces the [earlier SGN-HAN result](../../2026-11-28_0052_sgn_han_b738/README.md) (4351.6 kg, M0.740, TOD 161.6 NM). The weather refactor changed nothing for column weather.
