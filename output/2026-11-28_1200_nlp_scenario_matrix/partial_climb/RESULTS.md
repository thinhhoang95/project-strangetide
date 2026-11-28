# partial_climb

Scenario `data/scenarios/partial_climb.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 16 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 2041.66 kg, gate t 2945.8 s, solve 1.2 s. From the NLP start (t = 1104.2 s): 913.11 kg, 1841.5 s.
- **NLP:** failed (Ipopt (round 0): Infeasible_Problem_Detected).
  - `ipopt Infeasible_Problem_Detected, 54 it, solve 9.82 s, build 1.73 s, J 950.43 kg, 370 vars, 606 cons, 45 intervals [cold]`
- **Replay:** `replay REJECTED: replay found 1 violated constraint(s), first envelope.vfe; fuel nlp 950.14 / replay 1028.48 kg, gate t 3466.32 / 3480.58 s, max crossing err 14.260 s (SYNA), defects s 1490.75 m, h 1207.52 m, V 5.256 m/s, m 71.747 kg`
- **Fallback:** the native trajectory is kept.
