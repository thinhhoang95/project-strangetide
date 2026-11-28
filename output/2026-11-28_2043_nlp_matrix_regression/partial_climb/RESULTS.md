# partial_climb

Scenario `data/scenarios/partial_climb.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 11 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 2041.66 kg, gate t 2945.8 s, solve 1.2 s. From the NLP start (t = 1144.2 s): 890.28 kg, 1801.5 s.
- **NLP:** verified (replay accepted, but the replayed objective 2041.68 kg (spliced behind the fallback's prefix) does not beat the verified fallback's 2041.66 kg by the tie tolerance 5 kg).
  - `ipopt Solve_Succeeded, 9 it, solve 1.17 s, build 1.89 s, J 890.30 kg, 187 vars, 391 cons, 26 intervals [cold]`
  - `ipopt Solve_Succeeded, 9 it, solve 1.31 s, build 1.80 s, J 890.30 kg, 215 vars, 451 cons, 30 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 890.30 / replay 890.30 kg, gate t 2945.78 / 2945.75 s, max crossing err 0.032 s (SYNA), defects s 6.87 m, h 0.00 m, V 0.015 m/s, m 0.020 kg`
- **Against native (same span, replayed):** fuel +0.0 kg (+0.0 %), time -0 s.
- **Fallback comparison:** replayed objective 2041.68 kg vs native fallback 2041.66 kg (tie tol 5.0 kg) — native fallback retained.
