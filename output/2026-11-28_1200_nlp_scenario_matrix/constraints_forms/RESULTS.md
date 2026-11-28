# constraints_forms

Scenario `data/scenarios/constraints_forms.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 55 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1459.51 kg, gate t 3723.9 s, solve 4.8 s. From the NLP start (t = 0.0 s): 1459.51 kg, 3723.9 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 72 it, solve 34.28 s, build 1.85 s, J 1364.74 kg, 836 vars, 1310 cons, 108 intervals [cold]`
  - `ipopt Solve_Succeeded, 16 it, solve 8.34 s, build 1.83 s, J 1364.19 kg, 885 vars, 1390 cons, 115 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1363.90 / replay 1363.93 kg, gate t 3804.71 / 3805.13 s, max crossing err 0.422 s (SYNG), defects s 27.16 m, h 0.88 m, V 0.030 m/s, m 0.044 kg`
- **Against native (same span, replayed):** fuel -95.6 kg (-6.5 %), time +81 s.
