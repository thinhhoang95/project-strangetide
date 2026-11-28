# app_vvts_d07l_arc

Scenario `data/scenarios/app_vvts_d07l_arc.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 27 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 248.60 kg, gate t 495.7 s, solve 0.4 s. From the NLP start (t = 0.0 s): 248.60 kg, 495.7 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 51 it, solve 12.22 s, build 1.76 s, J 240.87 kg, 379 vars, 730 cons, 52 intervals [cold]`
  - `ipopt Solve_Succeeded, 27 it, solve 7.09 s, build 1.88 s, J 240.81 kg, 407 vars, 782 cons, 56 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 240.73 / replay 240.77 kg, gate t 496.41 / 496.45 s, max crossing err 0.038 s (FF07L), defects s 6.86 m, h 0.04 m, V 0.024 m/s, m 0.030 kg`
- **Against native (same span, replayed):** fuel -7.8 kg (-3.1 %), time +1 s.
