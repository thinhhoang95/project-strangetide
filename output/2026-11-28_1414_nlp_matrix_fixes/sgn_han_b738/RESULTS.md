# sgn_han_b738

Scenario `data/scenarios/sgn_han_b738.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 183 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 4346.35 kg, gate t 7071.8 s, solve 7.2 s. From the NLP start (t = 831.9 s): 3129.41 kg, 6239.9 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 149 it, solve 134.09 s, build 2.35 s, J 3070.86 kg, 1536 vars, 2634 cons, 203 intervals [cold]`
  - `ipopt Solve_Succeeded, 29 it, solve 31.24 s, build 2.46 s, J 3070.57 kg, 1788 vars, 3074 cons, 239 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 3070.14 / replay 3070.62 kg, gate t 7088.42 / 7088.56 s, max crossing err 0.173 s (NB502), defects s 37.04 m, h 1.24 m, V 0.059 m/s, m 0.450 kg`
- **Against native (same span, replayed):** fuel -58.8 kg (-1.9 %), time +17 s.
