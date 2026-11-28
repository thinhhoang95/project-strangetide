# Batch 2026-11-28 06:09: sparse multiphase NLP (CasADi/Ipopt), warm starts

> **Superseded** after the review-3 fixes: every experiment was rerun in [2026-11-28_1007_nlp_review3](../2026-11-28_1007_nlp_review3/README.md), which lists what changed. SGN-HAN (05) is now replay-verified.

Milestone 5 of [the plan](../../docs/plans/1127_flight_trajectory_implementation_plan.md):
- a fixed-sequence multiphase NLP on a reduced along-path model;
- multiple shooting vs Hermite–Simpson collocation, and local mesh refinement;
- replay acceptance;
- warm starts after small and structural changes.

Code: [docs/src/nlp](../../docs/src/README.md). Driver: `strangetide_nlp_experiments` ([docs/tools/nlp.md](../../docs/tools/nlp.md)).

```
# MinGW build with -DSTRANGETIDE_WITH_CASADI=ON (preset windows-mingw-nlp); casadi directory first on PATH
strangetide_nlp_experiments solve --refine 2 --out <batch>/01_nlp_vs_native
strangetide_nlp_experiments compare          --out <batch>/02_ms_vs_collocation
strangetide_nlp_experiments warm-small       --out <batch>/03_warm_small_changes
strangetide_nlp_experiments warm-structure   --out <batch>/04_warm_structure_changes
strangetide_nlp_experiments sgn-han --scenario data/scenarios/sgn_han_b738.json --refine 1 --out <batch>/05_sgn_han_b738
```

- **Build:** MinGW g++ 13.2 Release, CasADi 3.8.2, Ipopt 3.14.19 with MUMPS, exact Hessian.
- **Timing:** the experiment executable opts out of Windows EcoQoS throttling (`SetProcessInformation(ProcessPowerThrottling)`, EXECUTION_SPEED off). The machine is shared, so wall times vary run to run; iteration counts and results are deterministic.
- **Common setup:** the first-build arrival (`make_first_build_scenario(40)`), seeded from the native optimizer's verified optimum, unless stated otherwise.

| # | Experiment | Key result |
|---|---|---|
| 1 | [01_nlp_vs_native](01_nlp_vs_native/RESULTS.md) | NLP 1192.6 kg against the native optimum 1268.9 kg (**−6.0 %**), replay-verified: 0.22 s, 0.08 kg. 37 + 4 Ipopt iterations, 8.5 s solve. |
| 2 | [02_ms_vs_collocation](02_ms_vs_collocation/RESULTS.md) | All 8 configurations verified at the same optimum. Hermite–Simpson: 18 iterations / 2.0 s against MS RK4×2: 37 / 9.4 s. Refinement cuts the MS transcription error 20× (0.009 s). |
| 3 | [03_warm_small_changes](03_warm_small_changes/RESULTS.md) | Wind ±5 kt: warm 9–10 iterations (2 s) against more than 800 cold. RTA shift: 9 against 32; 5 on the same solver instance (`set_window`). |
| 4 | [04_warm_structure_changes](04_warm_structure_changes/RESULTS.md) | Hold inserted: 16 against 68 (and a better optimum). Direct-to: 9 against 53. TOD moved: 43 against 132. |
| 5 | [05_sgn_han_b738](05_sgn_han_b738/RESULTS.md) | The NLP converges (−77 kg, 103 iterations), but replay **rejects** it (4.7 s gate drift over a 66-minute open-loop cruise), so the **verified native trajectory is kept**. |

Findings that changed the code during the batch (each in the RESULTS of the experiment that exposed it):
- **Wind as a vector:** fitting along/cross-track wind components made a fly-by turn act like wind shear: a spurious 3 m/s TAS change, and 7–25 s replay drift. Now the east/north/up wind and the path azimuth are fitted, and `e_V·DW/Dt` is formed as in `prepare_stage`.
- **Surrogates of the multilinear tables:**
  - an interpolating spline through the table nodes sat 0.2 % off the native multilinear thrust between nodes, giving a 17 s replay drift under open-loop throttle;
  - fitted through 8 samples of the multilinear interpolant per cell: 0.22 s.
- **Load factor:** the transport-rate (centrifugal) relief and the shear projection on e_γ, as in `required_load_factor`.
- **Replay:** each crossing is checked against its own leg. At a fly-by bisector the RTA had been skipped; a CasADi test caught it.
- **Hold infeasibility:** the cruise Mach range against the holding speed made every hold infeasible; it is now dropped next to holds. A hold without an altitude is sized by the route compiler for 10,000 ft and is not flyable at FL350, which replay's `turn.bank` check reports.
- **Selection by replayed objective:** a verified NLP iterate that does not beat the verified fallback keeps the fallback. Before the final surrogate settings, Hermite–Simpson on a 2× mesh had converged to a 1460 kg local optimum.
- **Ipopt's acceptable stop:** with the default acceptable dual tolerance (1e10), a baseline-seeded solve stopped "acceptable" after 581 iterations, and a warm restart from its multipliers diverged. Acceptable criteria are now tight; duals are reused only from optimal solves.
- **B-spline fit:** the LU solve interleaved row interchanges with substitution; grids that pivot (SGN-HAN) got garbage weather near the gate.

Not done here: Fatrop and other linear solvers; JIT-compiled kernels in the timed runs (see `arrival_nlp.md`); a 12-state cross-check of the NLP schedules.
