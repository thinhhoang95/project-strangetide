# legs_inline_friendly

Scenario `data/scenarios/legs_inline_friendly.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 78 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 952.77 kg, gate t 1068.2 s, solve 0.1 s. From the NLP start (t = 191.9 s): 580.64 kg, 876.2 s.
- **NLP:** failed (Ipopt (round 0): Infeasible_Problem_Detected).
  - `ipopt Infeasible_Problem_Detected, 244 it, solve 72.03 s, build 1.85 s, J 496.09 kg, 557 vars, 1002 cons, 71 intervals [cold]`
- **Replay:** `replay REJECTED: replay did not reach the gate; fuel nlp 495.63 / replay 662.39 kg, gate t 900.94 / 0.00 s, max crossing err 0.000 s (), defects s 105510.43 m, h 348.83 m, V 75.035 m/s, m 16.744 kg`
- **Fallback:** the native trajectory is kept.
