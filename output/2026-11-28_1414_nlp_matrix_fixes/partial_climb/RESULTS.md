# partial_climb

Scenario `data/scenarios/partial_climb.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 10 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 2041.66 kg, gate t 2945.8 s, solve 1.1 s. From the NLP start (t = 1144.2 s): 890.28 kg, 1801.5 s.
- **NLP:** verified (replay accepted; tie within 5 kg: spliced 2041.68 kg vs native 2041.66 kg, so the native fallback is kept).
  - `ipopt Solve_Succeeded, 9 it, solve 1.04 s, build 1.67 s, J 890.30 kg, 187 vars, 391 cons, 26 intervals [cold]`
  - `ipopt Solve_Succeeded, 9 it, solve 1.21 s, build 1.72 s, J 890.30 kg, 215 vars, 451 cons, 30 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 890.30 / replay 890.30 kg, gate t 2945.78 / 2945.75 s, max crossing err 0.032 s (SYNA), defects s 6.87 m, h 0.00 m, V 0.015 m/s, m 0.020 kg`
- **Against native (same span, replayed):** fuel +0.0 kg (0.0 %, tie), time +0 s.
