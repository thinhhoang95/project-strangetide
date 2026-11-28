# partial_hold

Scenario `data/scenarios/partial_hold.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 78 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1942.82 kg, gate t 4272.0 s, solve 5.2 s. From the NLP start (t = 0.0 s): 1942.82 kg, 4272.0 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 70 it, solve 52.46 s, build 2.01 s, J 1833.52 kg, 1258 vars, 1988 cons, 169 intervals [cold]`
  - `ipopt Solve_Succeeded, 13 it, solve 11.42 s, build 2.09 s, J 1832.20 kg, 1440 vars, 2260 cons, 195 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1831.70 / replay 1831.74 kg, gate t 4735.69 / 4735.95 s, max crossing err 0.252 s (SYNG), defects s 18.67 m, h 0.01 m, V 0.043 m/s, m 0.010 kg`
- **Against native (same span, replayed):** fuel -111.1 kg (-5.7 %), time +464 s.
