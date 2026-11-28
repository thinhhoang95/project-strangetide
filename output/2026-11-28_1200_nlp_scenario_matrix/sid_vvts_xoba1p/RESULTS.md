# sid_vvts_xoba1p

Scenario `data/scenarios/sid_vvts_xoba1p.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 28 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 814.15 kg, gate t 664.0 s, solve 1.0 s. From the NLP start (t = 212.6 s): 336.01 kg, 451.3 s.
- **NLP:** failed (Ipopt (round 0): Infeasible_Problem_Detected).
  - `ipopt Infeasible_Problem_Detected, 154 it, solve 21.37 s, build 1.75 s, J 394.09 kg, 303 vars, 410 cons, 34 intervals [cold]`
- **Replay:** `replay REJECTED: replay found 4 violated constraint(s), first envelope.vmo; fuel nlp 393.83 / replay 386.42 kg, gate t 629.93 / 587.01 s, max crossing err 42.920 s (XOBAV), defects s 4883.25 m, h 204.90 m, V 54.578 m/s, m 5.819 kg`
- **Fallback:** the native trajectory is kept.
