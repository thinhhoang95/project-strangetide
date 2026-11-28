# 02: Multiple shooting vs Hermite–Simpson, and mesh refinement

Command: `strangetide_nlp_experiments compare --out .../02_ms_vs_collocation`. Files: [run.log](run.log), [results.json](results.json) (per-run phase summaries).

The arrival of [01](../01_nlp_vs_native/RESULTS.md). Every run starts cold from the native optimum on the same phase sequence, and accepts by the same replay. MS: multiple shooting, M RK4 steps per interval; HS: Hermite–Simpson (separated), now with every path inequality at the midpoints too. Base mesh: cruise 100 s, descent 40 s, configured 12 s, 2 per transit, plus nodes across the fly-by arc and where the descent crosses the wind-profile break.

| Run | Intervals | Ipopt iterations | Solve s | Replay fuel kg | Replay crossing err s | Transcription err s (smooth replay) | Outcome |
|---|---|---|---|---|---|---|---|
| MS RK4×1, base | 96 | 94 | 23.6 | 1193.40 | 1.15 | 1.10 | unverified |
| MS RK4×2, base | 96 | 92 | 39.2 | 1193.49 | 0.57 | 0.63 | verified |
| MS RK4×4, base | 96 | 85 | 65.7 | 1193.41 | 0.36 | 0.42 | verified |
| HS, base | 96 | 72 | 18.4 | 1193.40 | 1.16 | 1.11 | unverified |
| HS, 2× mesh | 161 | 218 | 92.6 | 1193.50 | 1.06 | 1.12 | unverified |
| MS RK4×2, ½ mesh + 2 refinements | 69 | 83 (3 solves) | 23.1 | 1193.71 | 0.18 | 0.12 | verified |
| MS RK4×2, base + 2 refinements | 105 | 120 (3 solves) | 52.3 | 1193.35 | 0.31 | 0.24 | verified |
| HS, base + 2 refinements | 105 | 95 (3 solves) | 24.9 | 1193.41 | 0.36 | 0.42 | verified |

- **One optimum:** every run converges to the same trajectory within 0.4 kg (1193.3–1193.7 kg replayed).
- **Change since the previous batch:** without refinement, the transcription error grew from 0.01–0.2 s to 0.4–1.1 s, and three single-mesh runs are now rejected (all eight were verified before).
  - The cause is the more faithful model: the coordinated turn steps the load factor at the fly-by arc ends, and the kink-clustered weather makes the wind shear step where the descent crosses 10 km. Both are steps of the right-hand side in time.
  - The mesh places nodes at those steps at the *native* trajectory's times; the NLP moves them (TOD 6 NM earlier, a slower cruise), so each step falls inside an interval, where every transcription has an O(step × offset) error that a uniformly finer mesh does not remove (HS 2×: 1.12 s).
  - Local refinement does remove it: it splits exactly those intervals. With two rounds every configuration verifies (0.12–0.42 s).
  - Use `refine_rounds` ≥ 1 with this model (the experiments do; the library default stays 0). Event-aligned nodes (re-placed at the solution's own crossing times) would make it unnecessary; not done here.
- **Cost:** HS remains cheapest per iteration (18.4 s for 72 iterations against 39.2 s for 92 with RK4×2), but needs the refinement here. The machine is shared; iteration counts and results are deterministic.
- **Refinement tolerances** are tighter than before (2 m, 0.5 m, 0.002 m/s, 0.02 kg per interval): a speed error persists over a long cruise, and the SGN-HAN case needed the speed tolerance tightened tenfold.
