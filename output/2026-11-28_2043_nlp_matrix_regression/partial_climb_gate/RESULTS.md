# partial_climb_gate

Scenario `data/scenarios/partial_climb_gate.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 10 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 657.74 kg, gate t 410.6 s, solve 0.3 s. From the NLP start (t = 0.0 s): 657.74 kg, 410.6 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 26 it, solve 2.45 s, build 1.80 s, J 419.00 kg, 148 vars, 262 cons, 19 intervals [cold]`
  - `ipopt Solve_Succeeded, 3 it, solve 0.34 s, build 1.74 s, J 418.96 kg, 162 vars, 288 cons, 21 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 418.50 / replay 418.51 kg, gate t 477.09 / 477.08 s, max crossing err 0.015 s (CLB1), defects s 3.02 m, h 0.35 m, V 0.027 m/s, m 0.010 kg`
- **Against native (same span, replayed):** fuel -239.2 kg (-36.4 %), time +66 s.
