# Batch 2026-11-28 14:14: NLP on every scenario (after matrix fixes)

Re-run of the sparse multiphase NLP across all 13 scenarios in `data/scenarios/` after the Group 1 (phase derivation), Group 2 (soft constraints), and Group 3 (gridded weather surrogate and sparse phase times) fixes on `fix/nlp-matrix` (`c26499f`), compared directly against the baseline batch [2026-11-28_1200_nlp_scenario_matrix](../2026-11-28_1200_nlp_scenario_matrix/README.md). Replay acceptance tolerances, hard margins, soft-constraint shortfall checks, and same-flight fallback selection are unchanged.

```
# MinGW build (preset windows-mingw-nlp) of fix/nlp-matrix c26499f; CasADi directory first on PATH
# STRANGETIDE_AIRAC_DIR=<repo>/airac/airac (licensed data, not committed)
bash agy/run_matrix.sh output/2026-11-28_1414_nlp_matrix_fixes
# runs: strangetide_nlp_experiments sgn-han --scenario data/scenarios/<name>.json --refine 1 --out <batch>/<name>
```

[batch.log](batch.log) records exit codes and wall times (exit 0: NLP replay-verified, 2: rejected or failed). Each scenario directory contains `RESULTS.md`, the full `stdout.txt`, `results.json`, `native.csv`, and `nlp_replay.csv`. Full technical report: [2026-11-28_gemini_nlp_matrix_fixes.md](../../docs/reviews/2026-11-28_gemini_nlp_matrix_fixes.md).

Every scenario has `time_cost` 0: the objective is fuel alone (plus native soft-constraint penalties on `constraints_soft_*`). Fuel and time columns compare the replayed NLP trajectory with the native optimum over the same span (from the NLP start `t0` to the gate).

| Scenario | Native | Before (`1200`) | After (`1414`) | Ipopt iterations | Solve s | Crossing err s | Fuel vs native | Time vs native |
|---|---|---|---|---|---|---|---|---|
| [app_vvts_d07l_arc](app_vvts_d07l_arc/RESULTS.md) | verified_feasible, 0.4 s | failed (MaxIter, 800 it, 270 s) | **verified** | 51 + 27 | 18.9 | 0.038 | −7.8 kg (−3.1 %) | +1 s |
| [constraints_forms](constraints_forms/RESULTS.md) | verified_feasible, 4.7 s | **verified** (72 + 16 it, 43 s) | **verified** | 72 + 16 | 42.9 | 0.422 | −95.6 kg (−6.5 %) | +81 s |
| [constraints_soft_altitude](constraints_soft_altitude/RESULTS.md) | verified_with_slack, 7.0 s | failed (Infeasible, 53 it, 26 s) | **verified** (with slack) | 55 + 5 | 31.1 | 0.718 | −254.1 kg (−13.5 %; obj −52.7 %) | +582 s |
| [constraints_soft_rta](constraints_soft_rta/RESULTS.md) | verified_with_slack, 5.5 s | failed (Infeasible, 147 it, 59 s) | **verified** (fallback kept)¹ | 62 + 8 | 28.9 | 0.100 | −55.8 kg (−4.4 %; obj +0.6 %) | +161 s |
| [legs_inline_friendly](legs_inline_friendly/RESULTS.md) | verified_feasible, 0.1 s | failed (Infeasible, 244 it, 72 s) | **verified** | 13 + 6 | 4.4 | 0.031 | −74.0 kg (−14.1 %) | +164 s |
| [partial_climb](partial_climb/RESULTS.md) | verified_feasible, 1.1 s | failed (Infeasible, 54 it, 10 s) | **verified** (tie, fallback kept)² | 9 + 9 | 2.2 | 0.032 | +0.0 kg (0.0 %) | +0 s |
| [partial_descent](partial_descent/RESULTS.md) | verified_feasible, 3.2 s | failed (Infeasible, 312 it, 108 s) | **verified** | 140 + 6 | 50.1 | 0.114 | −127.9 kg (−9.9 %) | +561 s |
| [partial_hold](partial_hold/RESULTS.md) | verified_feasible, 4.9 s | **verified** (70 + 13 it, 64 s) | **verified** | 35 + 17 | 42.7 | 0.111 | −134.8 kg (−6.9 %) | +557 s |
| [partial_two_points](partial_two_points/RESULTS.md) | verified_feasible, 0.8 s | failed (Infeasible, 51 it, 9 s) | **verified** (tie, fallback kept)² | 5 | 0.5 | 0.015 | +0.0 kg (0.0 %) | +0 s |
| [sgn_han_b738](sgn_han_b738/RESULTS.md) | verified_feasible, 7.2 s | **verified** (142 + 28 it, 159 s) | **verified** | 149 + 29 | 165.3 | 0.173 | −58.8 kg (−1.9 %) | +17 s |
| [sgn_han_b738_gfs](sgn_han_b738_gfs/RESULTS.md) | verified_feasible, 8.5 s | failed (WallTime 300 s, 115 it) | **verified** | 216 + 26 + 16 | 297.2 | 0.436 | −65.1 kg (−2.2 %) | +70 s |
| [sid_vvts_xoba1p](sid_vvts_xoba1p/RESULTS.md) | verified_feasible, 0.8 s | failed (Infeasible, 154 it, 21 s) | **verified** | 129 + 3 | 4.8 | 0.025 | −39.8 kg (−14.7 %) | +38 s |
| [vvts_n500_baom1s](vvts_n500_baom1s/RESULTS.md) | verified_feasible, 3.3 s | **verified** (73 + 6 it, 34 s) | **verified** | 73 + 6 | 33.7 | 0.478 | −27.1 kg (−1.9 %) | +10 s |

¹ `constraints_soft_rta`: NLP is replay-verified (crossing error 0.100 s, fuel error 0.002 kg, SYNB shortfall 184.55 s vs native 183.8 s), saving 55.8 kg of fuel, but the steep quadratic RTA penalty makes its replayed objective 37,090.6 kg vs native 36,883.4 kg (native cuts the fly-by corner slightly and holds exact M0.80 without the 0.002 M NLP back-off), so `compare_with_fallback` retains the native trajectory.
² `partial_climb` and `partial_two_points`: single-phase level cruise at FL350 bounded below by M0.74; the NLP matches the native optimum to 0.01–0.02 kg (inside the 5 kg tie tolerance), so `compare_with_fallback` retains the native fallback.

## Findings

- **Acceptance 13 / 13 (100 %), up from 4 / 13 (31 %).** Every scenario exits 0 with replay-verified crossing-time error `0.015–0.718 s` (≤ 1.0 s), fuel error `0.001–0.575 kg` (≤ 5 kg / 0.1 %), and zero hard margin violations. All 201 ctests pass (`bash agy/test.sh`). Total batch wall time is 14.6 min (878 s).
- **Group 1 (6 scenarios fixed):** All six were model/phase-derivation inconsistencies exposed by `seed-check`: spurious flap/gear transits on clean-gate flights (`app_vvts_d07l_arc`, `legs_inline_friendly`, `partial_climb`, `partial_two_points`, `sid_vvts_xoba1p`), infeasible `cruise_mach_min >= 0.74` below crossover or against a tighter speed window (`app_vvts_d07l_arc`, `legs_inline_friendly`, `partial_descent`, `sid_vvts_xoba1p`), starting climb-to-cruise mid-pullout (`legs_inline_friendly`, `sid_vvts_xoba1p`), and applying a 30 ft descent altitude inset to a level cruise fix (`legs_inline_friendly`). Dropping `cruise_mach_min` below crossover also improved `partial_hold` (−134.8 kg vs baseline −111.1 kg, solve 42.7 s vs 63.9 s).
- **Group 2 (2 scenarios fixed):** Modelling soft constraints with one nonnegative slack variable per soft margin id and the native `w(s² + a s)` penalty, paired with `ReplayTolerances`-equivalent shortfall agreement in `replay.cpp`, makes both soft scenarios replay-verified. On `constraints_soft_altitude`, the NLP cuts the XRAY shortfall from ~2,190 ft to 1,476.6 ft and saves 254.1 kg of fuel (−52.7 % total objective).
- **Group 3 (`sgn_han_b738_gfs` fixed):** Combining (a) bank-limited `cruise_mach_min` release on `cruise[BIVIM>TOSCA]` (resolving a hidden 26.5° vs 24.5° turn-bank infeasibility), (b) top-6 weather kink capping + exact 2D `time_affine` weather reduction (build 23.8 s → 2.9 s, intervals 249 → 207), (c) explicit sparse phase-start time variables (~2.4× faster per iteration), and (d) `max_intervals_per_phase = 96` with up to 2 extra unverified refinement rounds brings GFS SGN-HAN to `Solve_Succeeded` (216 + 26 + 16 it, 297.2 s solve, 0.436 s max crossing error, −65.1 kg fuel vs native).
- **No regressions on baseline-passing scenarios:** `constraints_forms` and `vvts_n500_baom1s` reproduce baseline metrics identically; `partial_hold` and `sgn_han_b738` both improve in accuracy (`0.252 → 0.111 s` and `0.221 → 0.173 s` crossing error).
