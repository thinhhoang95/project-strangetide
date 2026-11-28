# legs_inline_friendly

Scenario `data/scenarios/legs_inline_friendly.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 12 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 952.77 kg, gate t 1068.2 s, solve 0.1 s. From the NLP start (t = 243.9 s): 524.65 kg, 824.2 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 13 it, solve 3.04 s, build 1.87 s, J 450.75 kg, 360 vars, 707 cons, 50 intervals [cold]`
  - `ipopt Solve_Succeeded, 6 it, solve 1.77 s, build 1.82 s, J 450.76 kg, 423 vars, 833 cons, 59 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 450.70 / replay 450.70 kg, gate t 1232.31 / 1232.34 s, max crossing err 0.031 s (), defects s 5.55 m, h 0.00 m, V 0.010 m/s, m 0.001 kg`
- **Against native (same span, replayed):** fuel -73.9 kg (-14.1 %), time +164 s.
