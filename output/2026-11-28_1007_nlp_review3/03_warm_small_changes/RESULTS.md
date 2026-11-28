# 03: Warm vs cold after small changes (same structure)

Command: `strangetide_nlp_experiments warm-small --out .../03_warm_small_changes`. Files: [run.log](run.log), [results.json](results.json).

- **Base:** the first-build NLP solved cold from the native optimum with one refinement round and verified: 1193.37 kg, 105 iterations (2 solves), with its multipliers.
- **Change:** one input at a time; the phase sequence and the identities do not change.
- **Cold:** a rollout of the previous native schedule in the changed problem, interpolated onto the mesh, cold Ipopt options.
- **Warm:** the previous NLP solution spliced onto the new spec (all phases matched, so `partial` = false), with its multipliers and the strong warm options (`mu_init` 1e-6, bound push 1e-9, monotone mu).
- Both get one refinement round (warm-started) and the same replay acceptance.

| Change | Cold: iterations (round 0 + 1) | Cold solve s | Cold result | Warm: iterations | Warm solve s | Warm result |
|---|---|---|---|---|---|---|
| Wind 40 → 35 kt | 95 + 8 | 42.9 | verified, 1173.67 kg, 0.37 s | **8 + 10** | **7.9** | verified, 1173.61 kg, 0.03 s |
| Wind 40 → 45 kt | 62 + 22 | 36.1 | verified, 1213.78 kg, 0.38 s | **12 + 7** | **8.5** | verified, 1213.76 kg, 0.13 s |
| RTA 1380–1440 → 1350–1410 s | 64 + 12 | 32.6 | verified, 1197.54 kg | **10 + 14** | **10.8** | verified, 1197.55 kg |
| RTA shift on the same solver instance (`set_window`, no rebuild) | – | – | – | **5** (the record re-converges in 0) | **2.4** | verified, 1197.54 kg |

- **Change since the previous batch:** the cold wind-perturbed solves, which hit the 800-iteration limit before, now converge (103 and 84 iterations) and verify, to the same optimum as the warm runs (within 0.06 kg).
  - Likely contributors (not isolated one by one): the duplicate level equality at every cruise phase link is gone (a rank-deficient Jacobian before, finding 2.2), duplicated boundary inequalities likewise, and the seed is the new native optimum. The previous failure mode, `config F1` stretched to 435–454 s on 2 intervals (finding 2.6), did not recur.
- **Warm starts** still converge 4–6× faster than cold (18–24 against 76–103 iterations, two rounds each), and the same-instance RTA shift takes 5 iterations without a rebuild. Warm per-round counts are higher than before (5 + 4): the tighter refinement tolerance splits more intervals in round 1, and the model has more structure (turn, kinks).
- Every verified replay agrees within 0.38 s at the crossings and 0.07 kg in fuel. The machine is shared; iteration counts and results are deterministic.
