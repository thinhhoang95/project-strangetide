# partial_short_hop

Scenario `data/scenarios/partial_short_hop.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 29 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 688.58 kg, gate t 1245.4 s, solve 2.6 s. From the NLP start (t = 0.0 s): 688.58 kg, 1245.4 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 47 it, solve 14.94 s, build 1.92 s, J 606.90 kg, 523 vars, 729 cons, 64 intervals [cold]`
  - `ipopt Solve_Succeeded, 12 it, solve 4.36 s, build 2.00 s, J 606.80 kg, 586 vars, 822 cons, 73 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 606.46 / replay 606.50 kg, gate t 1405.18 / 1405.44 s, max crossing err 0.261 s (HOP2), defects s 20.60 m, h 0.92 m, V 0.029 m/s, m 0.011 kg`
- **Against native (same span, replayed):** fuel -82.1 kg (-11.9 %), time +160 s.
