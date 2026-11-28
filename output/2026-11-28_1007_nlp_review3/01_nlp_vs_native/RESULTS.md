# 01: NLP vs native optimizer (first-build arrival, 40 kt)

Command: `strangetide_nlp_experiments solve --refine 2 --out .../01_nlp_vs_native`. Files: [run.log](run.log), [results.json](results.json), [nlp_replay.csv](nlp_replay.csv) (replayed NLP trajectory), [native.csv](native.csv) (native optimum, 1 s samples).

- **Problem:** as in [the previous batch](../../2026-11-28_0609_nlp_casadi/01_nlp_vs_native/RESULTS.md): synthetic twinjet, SYNA FL350 M0.78 → SYNB (fly-by, RTA 1380–1440 s) → SYNG gate (2700–3300 ft QNH, 130–155 kt IAS, FULL, gear down); westerly 16–40 kt; c_t = 0.
- **Seed:** the native optimizer's verified optimum. It is not the previous batch's: the integration tip descends in VNAV PATH by default, and the optimizer found 1249.66 kg (was 1268.91 kg).
- **NLP:** 14 phases, 96 intervals (72 before: arc nodes across the SYNB fly-by, kink nodes where the descent crosses the 10 km wind-profile break); multiple shooting RK4 ×2; two refinement rounds (96 → 100 → 105 intervals).

| | Native optimizer (12-state) | Native schedule in the reduced model | NLP (replay-verified) |
|---|---|---|---|
| Fuel | 1249.66 kg | 1247.54 kg | **1193.35 kg** (NLP 1193.37) |
| Gate time | 3350.3 s | 3350.5 s | 3526.7 s (NLP 3527.0) |
| SYNB crossing | 1411.5 s | – | 1439.0 s (RTA latest 1440 s, 1 s back-off, active) |
| TOD | 117.3 NM before the gate | – | 123.4 NM before the gate |
| Work | 71 rollouts, 3.4 s | 1 replay | 92 + 13 + 15 Ipopt iterations, 39.5 + 5.9 + 7.1 s solve, 1.8–1.9 s build per round |

- **Fuel:** −56.3 kg (−4.5 %) against the verified native optimum, whole flight (same start).
  - The NLP slows the cruise to the M0.74 lower bound, crosses SYNB at the latest RTA time and descends 6 NM earlier at low speed; it arrives 176 s later (c_t = 0 makes time free).
- **Replay** (Dormand–Prince 5(4), native stage functions, route crossings) **accepted:** max crossing-time error 0.31 s (SYNG), fuel error 0.02 kg; node defects s 20 m, V 0.03 m/s.
  - A replay on the NLP's own smooth model: 0.24 s, 16 m. The rest is surrogate error.
  - Tightest margins: RTA +1.0 s, min speed +1.0 kt, gate altitude +28 ft, gate speed +2.4 kt, buffet +0.29 g, buffet reserve +0.17 g; the fly-by is flown at 18.2° bank (load 1.05), now in both models.
- **Changes since the previous batch** (review-3 fixes): the reduced model now flies the coordinated turn on the arc (turn load and drag), the exact frame terms, the two-branch barometric altitude and kink-clustered height samples; the NLP has the dynamic floor of the 250 kt limit, the buffet check with both controls at every interior node, and the bank limit. The result differs mainly through the new seed and the turn: −56.3 kg against −76.3 kg before (a 19 kg better native optimum is most of it).
- **Cost:** 92 cold iterations against 37 before; the callbacks are 76 % Hessian of the Lagrangian (30.2 s of 39.5 s), as before.
