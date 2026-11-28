# partial_two_points

Scenario `data/scenarios/partial_two_points.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 7 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1758.81 kg, gate t 2787.0 s, solve 0.8 s. From the NLP start (t = 680.2 s): 1040.42 kg, 2106.8 s.
- **NLP:** verified (replay accepted; tie within 5 kg: spliced 1758.82 kg vs native 1758.81 kg, so the native fallback is kept).
  - `ipopt Solve_Succeeded, 5 it, solve 0.53 s, build 1.64 s, J 1040.42 kg, 159 vars, 309 cons, 22 intervals [cold]`
- **Replay:** `replay accepted: accepted; fuel nlp 1040.42 / replay 1040.43 kg, gate t 2787.01 / 2786.99 s, max crossing err 0.015 s (P2), defects s 3.08 m, h 0.00 m, V 0.002 m/s, m 0.015 kg`
- **Against native (same span, replayed):** fuel +0.0 kg (0.0 %, tie), time +0 s.
