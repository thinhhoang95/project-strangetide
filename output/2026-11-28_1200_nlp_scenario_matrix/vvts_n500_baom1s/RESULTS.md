# vvts_n500_baom1s

Scenario `data/scenarios/vvts_n500_baom1s.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 47 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1419.85 kg, gate t 3703.3 s, solve 3.4 s. From the NLP start (t = 0.0 s): 1419.85 kg, 3703.3 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 73 it, solve 31.37 s, build 2.00 s, J 1392.87 kg, 754 vars, 1172 cons, 97 intervals [cold]`
  - `ipopt Solve_Succeeded, 6 it, solve 2.84 s, build 1.86 s, J 1392.88 kg, 782 vars, 1219 cons, 101 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1392.72 / replay 1392.72 kg, gate t 3713.33 / 3712.85 s, max crossing err 0.478 s (TSH), defects s 41.10 m, h 1.05 m, V 0.085 m/s, m 0.079 kg`
- **Against native (same span, replayed):** fuel -27.1 kg (-1.9 %), time +10 s.
