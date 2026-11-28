# partial_descent

Scenario `data/scenarios/partial_descent.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 116 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1295.49 kg, gate t 2841.0 s, solve 3.3 s. From the NLP start (t = 0.0 s): 1295.49 kg, 2841.0 s.
- **NLP:** failed (Ipopt (round 0): Infeasible_Problem_Detected).
  - `ipopt Infeasible_Problem_Detected, 312 it, solve 107.75 s, build 1.90 s, J 1383.66 kg, 623 vars, 967 cons, 79 intervals [cold]`
- **Replay:** `replay REJECTED: replay found 8 violated constraint(s), first turn.bank; fuel nlp 1381.21 / replay 1572.97 kg, gate t 2446.11 / 2386.56 s, max crossing err 59.546 s (SYNG), defects s 5267.65 m, h 78.63 m, V 18.754 m/s, m 4.852 kg`
- **Fallback:** the native trajectory is kept.
