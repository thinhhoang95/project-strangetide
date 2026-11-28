# 03: Warm vs cold after small changes (same structure)

Command: `strangetide_nlp_experiments warm-small --out .../03_warm_small_changes`. Files: [run.log](run.log), [results.json](results.json).

- **Base:** the verified NLP solution of [01](../01_nlp_vs_native/RESULTS.md): 1192.6 kg, 41 iterations, with its multipliers.
- **Change:** one input at a time; the phase sequence and the identities do not change.
- **Cold:** the "fresh seed": a rollout of the previous native schedule in the changed problem, interpolated onto the mesh, with Ipopt's cold options.
- **Warm:** the previous NLP solution spliced onto the new spec. All 14 phases matched; it was re-meshed where the mesh differs. Its `lam_x`/`lam_g` are passed with `warm_start_init_point`, bound push/frac 1e-9, `mu_init` 1e-6 and monotone mu.
- Both get one refinement round (warm-started) and the same replay acceptance.

| Change | Cold: Ipopt iterations (solves) | Cold solve s | Cold result | Warm: iterations (solves) | Warm solve s | Warm result |
|---|---|---|---|---|---|---|
| Wind 40 → 35 kt | 800 (1), iteration limit | 164.9 | not converged; 1178.4 kg iterate | **5 + 5** | **2.2** | verified, 1172.87 kg, 0.18 s |
| Wind 40 → 45 kt | 800 (1), iteration limit | 164.8 | not converged; 1218.9 kg iterate | **5 + 4** | **2.0** | verified, 1213.02 kg, 0.27 s |
| RTA 1380–1440 → 1350–1410 s | 28 + 4 | 6.7 | verified, 1196.79 kg | **5 + 4** | **2.0** | verified, 1196.79 kg (same) |
| RTA shift on the same solver instance (`set_window`, no rebuild) | – | – | – | **5** (after a 3-iteration re-converge) | **1.1** | verified, 1196.79 kg |

- **Result:** warm starts converge in 4–5 iterations per solve against 28 to more than 800 cold. The solve time drops 3–80×, at about 0.21 s per iteration (EcoQoS throttling off; wall times vary somewhat on this shared machine).
  - Build time (surrogates plus the CasADi graph, about 1.8 s per instance) is the same for both and is excluded from "solve s".
  - The same-instance RTA shift needs no rebuild: only `lbg`/`ubg` change.
- **Where the solutions differ:**
  - Under the wind changes the warm and the (non-converged) cold iterates differ: 1172.9 vs 1178.4 kg at 35 kt. From the rollout seed, Ipopt wanders for 800 iterations; the warm start stays near the previous optimum, which is close to the new one.
  - The RTA shift makes the previous crossing (1439 s) late. Both runs reach the same verified optimum: cruise faster, cross SYNB at 1409 s (window back-off 1 s), +4.2 kg.
- **Ipopt's acceptable stop:**
  - In an earlier run of this batch, with Ipopt's default acceptable criteria (dual tolerance 1e10), the cold solves stopped at "acceptable" after 125 iterations (35 kt) and 36 (45 kt).
  - Their multipliers were unusable for warm starts: a warm restart from such a point diverged, which a CasADi test caught.
  - The final settings require near-optimality for an acceptable stop, and use duals for a warm start only from an optimal solve.
- Every verified replay agrees within 0.27 s at the crossings and 0.12 kg in fuel.
