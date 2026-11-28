# constraints_soft_altitude

Scenario `data/scenarios/constraints_soft_altitude.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 47 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_with_slack, 1885.72 kg, gate t 3377.9 s, solve 7.1 s. From the NLP start (t = 0.0 s): 1885.72 kg, 3377.9 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 55 it, solve 29.58 s, build 2.00 s, J 25805.84 kg, 879 vars, 1218 cons, 116 intervals [cold]`
  - `ipopt Solve_Succeeded, 5 it, solve 3.13 s, build 1.93 s, J 25805.85 kg, 907 vars, 1258 cons, 120 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1631.56 / replay 1631.61 kg, gate t 3960.49 / 3959.78 s, max crossing err 0.718 s (SYNG), defects s 52.48 m, h 0.39 m, V 0.020 m/s, m 0.179 kg`
- **Against native (same span, replayed):** fuel -254.1 kg (-13.5 %), time +582 s.
