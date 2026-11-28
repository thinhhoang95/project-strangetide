# sgn_han_b738_gfs

Scenario `data/scenarios/sgn_han_b738_gfs.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 280 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 4293.26 kg, gate t 6905.3 s, solve 8.8 s. From the NLP start (t = 871.2 s): 3021.36 kg, 6034.2 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 179 it, solve 214.14 s, build 3.16 s, J 2956.63 kg, 1587 vars, 2681 cons, 207 intervals [cold]`
  - `ipopt Solve_Succeeded, 31 it, solve 42.76 s, build 3.20 s, J 2956.23 kg, 1867 vars, 3194 cons, 247 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 2955.56 / replay 2956.24 kg, gate t 6971.99 / 6972.94 s, max crossing err 0.952 s (NB361), defects s 74.48 m, h 0.83 m, V 0.109 m/s, m 0.466 kg`
- **Against native (same span, replayed):** fuel -65.1 kg (-2.2 %), time +68 s.
