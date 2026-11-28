# sid_vvts_xoba1p

Scenario `data/scenarios/sid_vvts_xoba1p.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 14 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 814.15 kg, gate t 664.0 s, solve 0.8 s. From the NLP start (t = 264.6 s): 270.84 kg, 399.3 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 129 it, solve 5.12 s, build 1.88 s, J 231.10 kg, 61 vars, 113 cons, 8 intervals [cold]`
  - `ipopt Solve_Succeeded, 3 it, solve 0.17 s, build 1.89 s, J 231.07 kg, 75 vars, 141 cons, 10 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 231.04 / replay 231.09 kg, gate t 702.41 / 702.39 s, max crossing err 0.025 s (XOBAV), defects s 1.92 m, h 0.00 m, V 0.018 m/s, m 0.054 kg`
- **Against native (same span, replayed):** fuel -39.8 kg (-14.7 %), time +38 s.
