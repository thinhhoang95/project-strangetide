# Batch 2026-11-28 12:00: NLP on every scenario (generalization check)

The sparse multiphase NLP of [2026-11-28_1007_nlp_review3](../2026-11-28_1007_nlp_review3/README.md) had been verified on two flights only (the first build and SGN-HAN). This batch runs it unchanged on all 13 files of `data/scenarios/`, each seeded cold from that scenario's native optimum, to measure acceptance, fallback and savings on cases it was not tuned on (a first cut of item 5 of the [Codex consult](../../docs/reviews/2026-11-28_codex_nlp_consult.md) roadmap).

```
# MinGW build (preset windows-mingw-nlp) of main b84e20e; CasADi directory first on PATH
# STRANGETIDE_AIRAC_DIR=<repo>/airac/airac (licensed data, not committed)
strangetide_nlp_experiments sgn-han --scenario data/scenarios/<name>.json --refine 1 --out <batch>/<name>
```

[run_matrix.sh](run_matrix.sh) runs the loop (900 s timeout per scenario); [batch.log](batch.log) has the exit codes and wall times (exit 0: NLP verified, 2: rejected or failed, so the native trajectory is kept). Each scenario directory has `RESULTS.md`, the full `stdout.txt`, `results.json` and the native and replayed trajectories. The `sgn-han` command is generic: it takes the scenario's native optimum, starts the NLP at its top of climb (or at t = 0 for partial flights that start in cruise or descent) and solves the remaining flight.

Every scenario has `time_cost` 0: the objective is fuel alone, for the native optimizer and the NLP alike. Fuel and time columns compare the replayed NLP trajectory with the native one over the same span.

| Scenario | Native | NLP outcome | Ipopt iterations | Solve s | Fuel vs native | Time vs native |
|---|---|---|---|---|---|---|
| [app_vvts_d07l_arc](app_vvts_d07l_arc/RESULTS.md) | verified_feasible, 0.4 s | failed (Maximum_Iterations_Exceeded) | 800 | 270 | — | — |
| [constraints_forms](constraints_forms/RESULTS.md) | verified_feasible, 4.8 s | **verified** | 72 + 16 | 43 | −95.6 kg (−6.5 %) | +81 s |
| [constraints_soft_altitude](constraints_soft_altitude/RESULTS.md) | verified_with_slack, 7.1 s | failed (Infeasible_Problem_Detected) | 53 | 26 | — | — |
| [constraints_soft_rta](constraints_soft_rta/RESULTS.md) | verified_with_slack, 5.7 s | failed (Infeasible_Problem_Detected) | 147 | 59 | — | — |
| [legs_inline_friendly](legs_inline_friendly/RESULTS.md) | verified_feasible, 0.1 s | failed (Infeasible_Problem_Detected) | 244 | 72 | — | — |
| [partial_climb](partial_climb/RESULTS.md) | verified_feasible, 1.2 s | failed (Infeasible_Problem_Detected) | 54 | 10 | — | — |
| [partial_descent](partial_descent/RESULTS.md) | verified_feasible, 3.3 s | failed (Infeasible_Problem_Detected) | 312 | 108 | — | — |
| [partial_hold](partial_hold/RESULTS.md) | verified_feasible, 5.2 s | **verified** | 70 + 13 | 64 | −111.1 kg (−5.7 %) | +464 s |
| [partial_two_points](partial_two_points/RESULTS.md) | verified_feasible, 0.9 s | failed (Infeasible_Problem_Detected) | 51 | 9 | — | — |
| [sgn_han_b738](sgn_han_b738/RESULTS.md) | verified_feasible, 7.3 s | **verified** | 142 + 28 | 159 | −58.9 kg (−1.9 %) | +28 s |
| [sgn_han_b738_gfs](sgn_han_b738_gfs/RESULTS.md) | verified_feasible, 8.6 s | failed (Maximum_WallTime_Exceeded, 300 s) | 115 | 301 | — | — |
| [sid_vvts_xoba1p](sid_vvts_xoba1p/RESULTS.md) | verified_feasible, 1.0 s | failed (Infeasible_Problem_Detected) | 154 | 21 | — | — |
| [vvts_n500_baom1s](vvts_n500_baom1s/RESULTS.md) | verified_feasible, 3.4 s | **verified** | 73 + 6 | 34 | −27.1 kg (−1.9 %) | +10 s |

## Findings

- **Acceptance 4 / 13 (31 %); fallback 9 / 13.** Every rejection was caught by Ipopt's status or the replay; no wrong trajectory was accepted. The fallback costs the NLP's solve time (9–301 s) on top of the native solve (0.1–8.6 s).
- **Savings where accepted:** 27–111 kg (1.9–6.5 %). Against Codex's meaningful-win bar, max(20 kg, 1 % of fuel), all four pass on fuel, but the two largest (`constraints_forms` +81 s, `partial_hold` +464 s) come from flying slower under a fuel-only objective that the native parametrization cannot reach; with a nonzero cost index they would shrink or vanish.
- **Infeasible from a feasible seed (6 cases: legs_inline_friendly, partial_climb, partial_descent, partial_two_points, sid_vvts_xoba1p, and app_vvts_d07l_arc by iteration limit):** the native optimum flies these without slack, yet the NLP declares infeasibility. Its last iterates violate the envelope and bank limits in replay (`envelope.vfe`, `envelope.vmo`, `turn.bank`), and on the approach the station sequence runs backwards across the 0.5 s configuration phases. Likely causes (not yet tested): NLP path constraints stricter than the native model at the seed (the dynamic 250 kt floor, Vfe per configuration, the arc bank limit), and degenerate very short phases. Discriminating test: evaluate the NLP constraints at the seed itself and list the violated ones.
- **Soft constraints (2 cases):** the native optimum uses slack; the NLP enforces soft constraints as hard, so infeasibility is the expected outcome until it models them as penalties.
- **Gridded weather (sgn_han_b738_gfs):** the surrogate grows to 227 × 224 × 8 samples with 28 clustered kinks; build 24 s, and Ipopt hits the 300 s wall time at 115 iterations. The analytic-weather SGN-HAN converges in 142 iterations (129 s).
- **Time:** where it converges the NLP takes 34–159 s against 3–7 s native. (The 0.22 s quoted for SGN-HAN in batch 1007 is the replay's maximum crossing-time error, not the solve time.)

Conclusion: on this matrix the NLP is a fragile, opt-in refinement, safe only because of the replay gate and the native fallback.
