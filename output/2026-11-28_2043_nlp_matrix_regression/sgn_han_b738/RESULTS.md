# sgn_han_b738

Scenario `data/scenarios/sgn_han_b738.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 261 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 4346.35 kg, gate t 7071.8 s, solve 7.6 s. From the NLP start (t = 831.9 s): 3129.41 kg, 6239.9 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 185 it, solve 180.38 s, build 2.67 s, J 3066.37 kg, 1536 vars, 2624 cons, 203 intervals [cold]`
  - `ipopt Solve_Succeeded, 28 it, solve 33.74 s, build 2.57 s, J 3066.62 kg, 1858 vars, 3189 cons, 249 intervals [warm]`
  - `ipopt Solve_Succeeded, 19 it, solve 25.16 s, build 2.78 s, J 3066.47 kg, 2040 vars, 3510 cons, 275 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 3065.96 / replay 3066.51 kg, gate t 7097.51 / 7096.86 s, max crossing err 0.653 s (NB361), defects s 81.50 m, h 0.30 m, V 0.079 m/s, m 0.717 kg`
- **Against native (same span, replayed):** fuel -62.9 kg (-2.0 %), time +25 s.
