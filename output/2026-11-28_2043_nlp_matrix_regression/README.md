# Batch 2026-11-28 20:43: NLP 15-Scenario Default-Start Matrix Regression

Regression check of the sparse multiphase NLP across all 15 scenarios in `data/scenarios/` (the 13 existing scenarios plus the 2 new synthetic climb scenarios `partial_climb_gate` and `partial_short_hop`) at commit `120d664` on `feat/nlp-start-points`, compared directly against the previous 13/13 sprint batch [2026-11-28_1414_nlp_matrix_fixes](../2026-11-28_1414_nlp_matrix_fixes/README.md). Replay acceptance tolerances, hard margins, soft-constraint shortfall checks, and same-flight fallback selection are unchanged.

```bash
# MinGW build (preset windows-mingw-nlp) of feat/nlp-start-points 120d664; CasADi directory first on PATH
# STRANGETIDE_AIRAC_DIR=<repo>/airac/airac (licensed data, not committed)
bash agy/run_matrix.sh output/2026-11-28_2043_nlp_matrix_regression
# runs: strangetide_nlp_experiments sgn-han --scenario data/scenarios/<name>.json --refine 1 --out <batch>/<name>
```

[batch.log](batch.log) records exit codes and wall times (exit 0: NLP replay-verified). Each scenario directory contains `RESULTS.md`, the full `stdout.txt`, `results.json`, `native.csv`, and `nlp_replay.csv`. Full technical report: [2026-11-28_gemini_nlp_start_points.md](../../docs/reviews/2026-11-28_gemini_nlp_start_points.md).

Every scenario has `time_cost` 0: the objective is fuel alone (plus native soft-constraint penalties on `constraints_soft_*`). Fuel and time columns compare the replayed NLP trajectory with the native optimum over the same span (from the NLP start `t0` to the gate).

| Scenario | Native | Ref (`1414`) | Now (`2043`) | Ipopt iterations | Solve s | Crossing err s | Fuel vs native | Time vs native |
|---|---|---|---|---|---|---|---|---|
| [app_vvts_d07l_arc](app_vvts_d07l_arc/RESULTS.md) | verified_feasible, 0.4 s | verified (−7.8 kg, xerr 0.038 s) | **verified** | 51 + 27 | 19.3 | 0.038 | −7.8 kg (−3.1 %) | +1 s |
| [constraints_forms](constraints_forms/RESULTS.md) | verified_feasible, 5.0 s | verified (−95.6 kg, xerr 0.422 s) | **verified** | 72 + 16 | 44.7 | 0.422 | −95.6 kg (−6.5 %) | +81 s |
| [constraints_soft_altitude](constraints_soft_altitude/RESULTS.md) | verified_with_slack, 7.1 s | verified (−254.1 kg, xerr 0.718 s) | **verified** (with slack) | 55 + 5 | 32.7 | 0.718 | −254.1 kg (−13.5 %; obj −52.7 %) | +582 s |
| [constraints_soft_rta](constraints_soft_rta/RESULTS.md) | verified_with_slack, 5.7 s | verified (−55.8 kg, xerr 0.100 s) | **verified** (fallback kept)¹ | 62 + 11 | 32.4 | 0.028 | −55.8 kg (−4.4 %; obj +0.6 %) | +160 s |
| [legs_inline_friendly](legs_inline_friendly/RESULTS.md) | verified_feasible, 0.1 s | verified (−73.9 kg, xerr 0.031 s) | **verified** | 13 + 6 | 4.8 | 0.031 | −73.9 kg (−14.1 %) | +164 s |
| [partial_climb](partial_climb/RESULTS.md) | verified_feasible, 1.2 s | verified (+0.0 kg, xerr 0.032 s) | **verified** (tie, fallback kept) | 9 + 9 | 2.5 | 0.032 | +0.0 kg (+0.0 %) | +0 s |
| [partial_climb_gate](partial_climb_gate/RESULTS.md) | verified_feasible, 0.3 s | *(new)* | **verified** | 26 + 3 | 2.8 | 0.015 | −239.2 kg (−36.4 %) | +66 s |
| [partial_descent](partial_descent/RESULTS.md) | verified_feasible, 3.4 s | verified (−127.9 kg, xerr 0.114 s) | **verified** | 140 + 6 | 54.4 | 0.114 | −127.9 kg (−9.9 %) | +561 s |
| [partial_hold](partial_hold/RESULTS.md) | verified_feasible, 4.9 s | verified (−134.8 kg, xerr 0.111 s) | **verified** | 35 + 17 | 44.5 | 0.111 | −134.8 kg (−6.9 %) | +557 s |
| [partial_short_hop](partial_short_hop/RESULTS.md) | verified_feasible, 2.6 s | *(new)* | **verified** | 47 + 12 | 19.3 | 0.261 | −82.1 kg (−11.9 %) | +160 s |
| [partial_two_points](partial_two_points/RESULTS.md) | verified_feasible, 0.8 s | verified (+0.0 kg, xerr 0.015 s) | **verified** (tie, fallback kept) | 5 | 0.6 | 0.015 | +0.0 kg (+0.0 %) | +0 s |
| [sgn_han_b738](sgn_han_b738/RESULTS.md) | verified_feasible, 7.6 s | verified (−58.8 kg, xerr 0.173 s) | **verified**² | 185 + 28 + 19 | 239.3 | 0.653 | −62.9 kg (−2.0 %) | +25 s |
| [sgn_han_b738_gfs](sgn_han_b738_gfs/RESULTS.md) | verified_feasible, 8.8 s | verified (−65.1 kg, xerr 0.436 s) | **verified**³ | 179 + 31 | 256.9 | 0.952 | −65.1 kg (−2.2 %) | +68 s |
| [sid_vvts_xoba1p](sid_vvts_xoba1p/RESULTS.md) | verified_feasible, 0.8 s | verified (−39.8 kg, xerr 0.025 s) | **verified** | 129 + 3 | 5.3 | 0.025 | −39.8 kg (−14.7 %) | +38 s |
| [vvts_n500_baom1s](vvts_n500_baom1s/RESULTS.md) | verified_feasible, 3.4 s | verified (−27.1 kg, xerr 0.478 s) | **verified** | 73 + 6 | 36.9 | 0.478 | −27.1 kg (−1.9 %) | +10 s |

## Regression Analysis

- **15 / 15 (100 %) verified (exit 0)**, total batch wall time `974 s` (16.2 min).
- **10 / 13 existing scenarios are bit-for-bit identical** to `1414` in iterations, fuel, time, and crossing error (`app_vvts_d07l_arc`, `constraints_forms`, `constraints_soft_altitude`, `legs_inline_friendly`, `partial_climb`, `partial_descent`, `partial_hold`, `partial_two_points`, `sid_vvts_xoba1p`, `vvts_n500_baom1s`).
- **3 existing scenarios changed slightly (all explained, none regressed):**
  1. **`constraints_soft_rta`:** Round 0 is identical (`62 it`, `J = 37,489.34 kg`, `94` intervals); replay-guided refinement splits 3 extra intervals around a replay-caught margin on round 1 (`101` vs `98` intervals, `11` vs `8` warm iterations), improving max crossing error from `0.100 s` to `0.028 s` with identical replayed fuel (`1,203.46 kg`, −55.8 kg) and objective (`37,090.6 kg` vs native `36,883.4 kg`, fallback kept).
  2. **`sgn_han_b738`:** Widening the `bank_limited` `cruise_mach_min` release margin from `0.25°` to `1.0°` with local gravity (needed to fix the `TOSCA` 24.5° turn-bank / M0.740 infeasibility on `mid_cruise` round 2) also drops `cruise_mach_min >= 0.74` on `cruise[BIVIM>TOSCA]` from the default start. That lets the NLP decelerate smoothly into the `TOSCA` arc, improving replayed fuel by **−4.1 kg** (`3,066.51 kg` vs `3,070.62 kg`, now −62.9 kg / −2.0 % vs native) with max crossing error `0.653 s`.
  3. **`sgn_han_b738_gfs`:** Refining straight-leg weather spacing to `5 NM` for 2D `time_affine` gridded weather (which cut `native - smooth` GFS drift 5–6.6× across arbitrary start stations) preserves replayed fuel to `0.01 kg` (`2,956.24 kg` vs `2,956.25 kg`, −65.1 kg / −2.2 % vs native) while converging in 2 rounds (`179 + 31 it`, `256.9 s` solve / `280 s` total) instead of 3 (`216 + 26 + 16 it`, `297.2 s` solve / `322 s` total), 42 s faster overall (`xerr = 0.952 s`).
- **2 new synthetic climb scenarios verify cleanly from their default start (`t0 = 0`, no cruise level):**
  - `partial_climb_gate` (departure climb ending mid-climb at `CLB2 >= 11,000 ft`): `26 + 3 it`, `2.8 s` solve, `xerr = 0.015 s`, fuel `418.51 kg` vs native `657.74 kg` (−239.2 kg / −36.4 % by optimizing the climb schedule rather than holding full climb thrust to 22,700 ft).
  - `partial_short_hop` (104.9 NM climb straight into descent, no cruise level, `FULL+GEAR` gate): `47 + 12 it`, `19.3 s` solve, `xerr = 0.261 s`, fuel `606.50 kg` vs native `688.58 kg` (−82.1 kg / −11.9 %).
