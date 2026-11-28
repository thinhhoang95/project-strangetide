# constraints_soft_rta

Scenario `data/scenarios/constraints_soft_rta.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 70 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_with_slack, 1259.22 kg, gate t 3309.5 s, solve 5.7 s. From the NLP start (t = 0.0 s): 1259.22 kg, 3309.5 s.
- **NLP:** failed (Ipopt (round 0): Infeasible_Problem_Detected).
  - `ipopt Infeasible_Problem_Detected, 147 it, solve 59.34 s, build 1.96 s, J 2273.96 kg, 728 vars, 1097 cons, 94 intervals [cold]`
- **Replay:** `replay REJECTED: replay did not reach the gate; fuel nlp 2273.38 / replay 2365.64 kg, gate t 3823.14 / 0.00 s, max crossing err 194.626 s (SYNB), defects s 41499.31 m, h 3.44 m, V 0.502 m/s, m 0.383 kg`
- **Fallback:** the native trajectory is kept.
