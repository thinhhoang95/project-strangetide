# Batch 2026-11-28 10:07: sparse multiphase NLP after the review-3 fixes

Rerun of every experiment of [2026-11-28_0609_nlp_casadi](../2026-11-28_0609_nlp_casadi/README.md) on branch `fix/nlp-review3`, after the fixes for [Gemini's review 3 of the NLP module](../../docs/reviews/2026-11-28_gemini_review_3_nlp.md) and the [Codex consult on SGN-HAN](../../docs/reviews/2026-11-28_codex_nlp_consult.md). Disposition: [review_3_nlp_disposition.md](../../docs/reviews/2026-11-28_review_3_nlp_disposition.md). Code: [docs/src/nlp](../../docs/src/README.md).

```
# MinGW build with -DSTRANGETIDE_WITH_CASADI=ON (preset windows-mingw-nlp); casadi directory first on PATH
strangetide_nlp_experiments solve --refine 2 --out <batch>/01_nlp_vs_native
strangetide_nlp_experiments compare          --out <batch>/02_ms_vs_collocation
strangetide_nlp_experiments warm-small       --out <batch>/03_warm_small_changes
strangetide_nlp_experiments warm-structure   --out <batch>/04_warm_structure_changes
strangetide_nlp_experiments sgn-han --scenario data/scenarios/sgn_han_b738.json --refine 1 --out <batch>/05_sgn_han_b738
```

- **Build:** MinGW g++ 13.2 Release, CasADi 3.8.2, Ipopt 3.14.19 with MUMPS, exact Hessian. [batch.log](batch.log) has the exit codes and wall times.
- **Timing:** the executable opts out of Windows EcoQoS throttling. The machine is shared; iteration counts and results are deterministic.
- **Seeds:** the native optimizer of the integration tip (VNAV PATH descent by default), so the native references differ from the previous batch (first build 1249.66 kg, was 1268.91; SGN-HAN 4346.35 kg, was 4351.6).

| # | Experiment | Key result | Previous batch |
|---|---|---|---|
| 1 | [01_nlp_vs_native](01_nlp_vs_native/RESULTS.md) | NLP 1193.35 kg against the native optimum 1249.66 kg (**−4.5 %**), replay-verified: 0.31 s, 0.02 kg. 92 + 13 + 15 iterations. | −6.0 % against a 19 kg worse native optimum; 37 + 4 iterations |
| 2 | [02_ms_vs_collocation](02_ms_vs_collocation/RESULTS.md) | One optimum (1193.3–1193.7 kg). Without refinement MS RK4×1 and HS (also on a 2× mesh) are now **rejected** (≈1.1 s): the turn and the wind-shear steps fall inside intervals once the solution moves them; with two refinement rounds all verify (0.12–0.42 s). | all 8 verified |
| 3 | [03_warm_small_changes](03_warm_small_changes/RESULTS.md) | The wind-perturbed **cold** solves now converge (103 / 84 iterations) and verify; warm 18–19. RTA shift: warm 24 against 76; 5 on the same instance. | cold hit 800 iterations; warm 9–10 |
| 4 | [04_warm_structure_changes](04_warm_structure_changes/RESULTS.md) | Partial splices with moderate Ipopt options: warm 30–40 against cold 54–73, every run verified; distance mapping for the TOD change is now the fastest (30). | warm 9–43 (116 for distance mapping) against cold 53–132 |
| 5 | [05_sgn_han_b738](05_sgn_han_b738/RESULTS.md) | **Replay-verified** now: 0.22 s, 0.48 kg; −58.9 kg (−1.9 %) from the start, −1.35 % whole flight (spliced behind the native climb). Drift attribution: the uniform height grid alone gives 6.2 s, missing frame terms 21 s. | rejected: 4.7 s gate drift |

What changed the results (details in the disposition):
- **Reduced model:** exact frame terms of the local-level frame and `ModelOptions`; the coordinated turn on every arc (banked load and drag, exact path curvature); the crab limited as `full_state`; `max(T_max, idle)`; the two-branch barometric altitude.
- **Surrogates:** height samples clustered around every weather slope kink (the tropopause 25 m above SGN-HAN's cruise: +0.196 K before); station samples at every arc end, ≥ 4 intervals per arc; inputs clamped to the padded knot range in the CasADi stage as in its twin.
- **Transcription:** no duplicated boundary constraints (the level equality made every multi-phase cruise rank-deficient); buffet with both controls at interior nodes; HS midpoint constraints; the dynamic floor of the 250 kt limit; the bank limit on arcs; mesh nodes at arc ends and kink crossings; refinement also by interval length, with a tenfold tighter speed tolerance.
- **Acceptance:** replay events from the route's crossings, persistence in the replay's own state, soft constraints rejected, NaN-safe; same-flight comparison with the fallback (spliced when the fallback starts earlier); every converged refinement round replayed.
- **Warm starts:** partial splices use moderate options; spans rescale their multipliers; stale linkage multipliers dropped; remapped controls clamped.

Not done here: a native (12-state) re-flight of the NLP schedules, actuator/spool/gamma dynamics, event-aligned mesh nodes, Fatrop, compiled kernels.
