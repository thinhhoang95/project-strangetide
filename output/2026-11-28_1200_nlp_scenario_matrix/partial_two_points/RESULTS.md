# partial_two_points

Scenario `data/scenarios/partial_two_points.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 15 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1758.81 kg, gate t 2787.0 s, solve 0.9 s. From the NLP start (t = 640.2 s): 1063.25 kg, 2146.8 s.
- **NLP:** failed (Ipopt (round 0): Infeasible_Problem_Detected).
  - `ipopt Infeasible_Problem_Detected, 51 it, solve 8.52 s, build 1.72 s, J 1190.44 kg, 342 vars, 525 cons, 41 intervals [cold]`
- **Replay:** `replay REJECTED: replay found 2 violated constraint(s), first envelope.vfe; fuel nlp 1190.08 / replay 1301.89 kg, gate t 3593.80 / 3607.47 s, max crossing err 13.666 s (P2), defects s 1538.74 m, h 1202.90 m, V 4.901 m/s, m 104.615 kg`
- **Fallback:** the native trajectory is kept.
