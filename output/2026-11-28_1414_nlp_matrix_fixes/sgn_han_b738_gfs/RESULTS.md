# sgn_han_b738_gfs

Scenario `data/scenarios/sgn_han_b738_gfs.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 322 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 4293.26 kg, gate t 6905.3 s, solve 8.5 s. From the NLP start (t = 871.2 s): 3021.36 kg, 6034.2 s.
- **NLP:** verified (replay accepted).
  - Weather surrogate: `227 x 97 x 5 (s, h, t) samples (6 slope kinks clustered in h) (time-affine: fitted on (s, h)); off-grid error: wind 0.463 m/s, T 0.131 K, p 0.0052 %, Hp 0.438 m`
  - `ipopt Solve_Succeeded, 216 it, solve 238.98 s, build 2.92 s, J 2956.71 kg, 1587 vars, 2681 cons, 207 intervals [cold]`
  - `ipopt Solve_Succeeded, 26 it, solve 34.66 s, build 2.93 s, J 2956.21 kg, 1867 vars, 3188 cons, 247 intervals [warm]`
  - `ipopt Solve_Succeeded, 16 it, solve 23.56 s, build 3.24 s, J 2956.31 kg, 2042 vars, 3499 cons, 272 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 2955.68 / replay 2956.25 kg, gate t 6975.13 / 6975.57 s, max crossing err 0.436 s (NB361), defects s 34.18 m, h 0.89 m, V 0.122 m/s, m 0.520 kg`
- **Against native (same span, replayed):** fuel -65.1 kg (-2.2 %), time +70 s.
