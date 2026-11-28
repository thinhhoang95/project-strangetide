# constraints_soft_altitude

Scenario `data/scenarios/constraints_soft_altitude.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 39 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_with_slack, 1885.72 kg, gate t 3377.9 s, solve 7.1 s. From the NLP start (t = 0.0 s): 1885.72 kg, 3377.9 s.
- **NLP:** failed (Ipopt (round 0): Infeasible_Problem_Detected).
  - `ipopt Infeasible_Problem_Detected, 53 it, solve 25.95 s, build 1.82 s, J 3043.46 kg, 877 vars, 1217 cons, 116 intervals [cold]`
- **Replay:** `replay REJECTED: replay missed soft constraint alt.LEG 1 XRAY (penalty 23249.728556 kg); the NLP enforces it as hard; fuel nlp 3042.77 / replay 3014.52 kg, gate t 3977.52 / 3931.02 s, max crossing err 46.501 s (SYNG), defects s 3745.36 m, h 0.03 m, V 0.322 m/s, m 0.034 kg`
- **Fallback:** the native trajectory is kept.
