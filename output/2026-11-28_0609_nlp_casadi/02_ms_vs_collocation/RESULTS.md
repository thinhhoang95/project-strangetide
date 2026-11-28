# 02: Multiple shooting vs Hermite–Simpson, and mesh refinement

Command: `strangetide_nlp_experiments compare --out .../02_ms_vs_collocation`. Files: [run.log](run.log), [results.json](results.json) (per-run phase summaries).

The arrival of [01](../01_nlp_vs_native/RESULTS.md), constrained by the RTA at SYNB and the gate windows. Every run starts cold from the native optimum on the same phase sequence, and accepts by the same replay.
- MS: direct multiple shooting, M RK4 steps per interval. HS: Hermite–Simpson, separated form.
- Piecewise-constant controls in both: the replay's control interpolation.
- Base mesh: cruise 100 s, descent 40 s, configured 12 s intervals, 2 per transit.

| Run | Intervals | Variables | Ipopt iterations | Solve s | Replay fuel kg | Replay crossing err s | Transcription err s (smooth replay) | Transcription s defect m |
|---|---|---|---|---|---|---|---|---|
| MS RK4×1, base | 72 | 574 | 87 | 27.0 | 1192.64 | 0.29 | 0.061 | 3.9 |
| MS RK4×2, base | 72 | 574 | 37 | 9.4 | 1192.63 | 0.41 | 0.176 | 11.3 |
| MS RK4×4, base | 72 | 574 | 32 | 13.7 | 1192.63 | 0.21 | 0.020 | 1.3 |
| **HS, base** | 72 | 862 | **18** | **2.0** | 1192.64 | 0.30 | 0.065 | 4.2 |
| HS, 2× mesh | 122 | 1412 | 78 | 13.3 | 1192.64 | 0.43 | 0.199 | 13.2 |
| MS RK4×2, ½ mesh + refinement | 47 | 399 | 39 | 5.5 | 1193.10 | 0.28 | 0.054 | 3.5 |
| MS RK4×2, base + refinement | 73 | 581 | 37 + 4 | 8.8 | 1192.63 | 0.22 | **0.009** | 1.1 |
| HS, base + refinement | 72 | 862 | 18 | 1.9 | 1192.64 | 0.30 | 0.065 | 4.2 |

- **All verified, one optimum:** every run converges to the same trajectory, within 0.5 kg; replay fuel agrees to 0.1 kg.
  - The replay crossing error (0.2–0.43 s) is mostly surrogate error. The transcription error, measured by replaying on the NLP's own smooth model, is 0.01–0.2 s.
  - Its largest share comes from the interval that holds the SYNB fly-by arc. That interval's position moves with the solution's durations, so the error is not monotone in M or in the mesh.
- **At equal replay accuracy, Hermite–Simpson is cheapest here:**
  - 18 iterations and 2.0 s, against 37 iterations and 9.4 s for MS RK4×2. Each HS iteration costs about 0.1 s for 3 stage evaluations per interval; MS costs about 0.12 / 0.21 / 0.41 s for RK4×1/×2/×4, measured on an unloaded run.
  - The machine is shared with other jobs, so wall times vary run to run (MS RK4×1: 10.4 s in the previous run, 27.0 s here). Iteration counts and results are deterministic. The executable opts out of EcoQoS throttling.
  - HS has 50 % more variables (the midpoint states), but its derivatives are cheaper, and Ipopt needed fewer iterations.
  - MS RK4×4 reaches the smallest single-mesh transcription error at 3.5× the cost per iteration.
- **Mesh refinement:**
  - It splits intervals whose smooth-model local error (32 RK4 steps from the node) exceeds 5 m, 1 m, 0.02 m/s or 0.05 kg.
  - On the base MS mesh it splits the fly-by interval and cuts the transcription error 20× (0.176 → 0.009 s) for 4 warm iterations.
  - The ½ mesh (47 intervals) is already below the tolerances, so it is not refined, and verifies with 0.5 kg more fuel.
  - The HS solution needs no split.
- **Earlier run of this batch** (before the final surrogate settings, under background throttling):
  - HS on the 2× mesh converged to a different local optimum, 1460 kg against 1192.6. Replay verified it.
  - That led to the selection rule in `solve_arrival`: a verified iterate that does not beat the verified fallback's replayed objective keeps the fallback.
