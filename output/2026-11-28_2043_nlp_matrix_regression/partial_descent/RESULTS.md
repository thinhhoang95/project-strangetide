# partial_descent

Scenario `data/scenarios/partial_descent.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 65 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1295.49 kg, gate t 2841.0 s, solve 3.4 s. From the NLP start (t = 0.0 s): 1295.49 kg, 2841.0 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 140 it, solve 52.00 s, build 1.91 s, J 1167.83 kg, 623 vars, 942 cons, 79 intervals [cold]`
  - `ipopt Solve_Succeeded, 6 it, solve 2.42 s, build 1.97 s, J 1167.80 kg, 630 vars, 956 cons, 80 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1167.60 / replay 1167.60 kg, gate t 3402.40 / 3402.29 s, max crossing err 0.114 s (SYNG), defects s 7.33 m, h 0.07 m, V 0.014 m/s, m 0.016 kg`
- **Against native (same span, replayed):** fuel -127.9 kg (-9.9 %), time +561 s.
