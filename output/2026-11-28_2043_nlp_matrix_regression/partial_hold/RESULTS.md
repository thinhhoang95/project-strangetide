# partial_hold

Scenario `data/scenarios/partial_hold.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 59 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1942.82 kg, gate t 4272.0 s, solve 4.9 s. From the NLP start (t = 0.0 s): 1942.82 kg, 4272.0 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 35 it, solve 27.38 s, build 2.09 s, J 1808.71 kg, 1258 vars, 1977 cons, 169 intervals [cold]`
  - `ipopt Solve_Succeeded, 17 it, solve 17.14 s, build 2.19 s, J 1808.44 kg, 1517 vars, 2392 cons, 206 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1807.99 / replay 1808.01 kg, gate t 4828.91 / 4829.02 s, max crossing err 0.111 s (SYNG), defects s 8.38 m, h 0.01 m, V 0.024 m/s, m 0.005 kg`
- **Against native (same span, replayed):** fuel -134.8 kg (-6.9 %), time +557 s.
