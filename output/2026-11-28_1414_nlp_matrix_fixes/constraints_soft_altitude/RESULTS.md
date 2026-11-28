# constraints_soft_altitude

Scenario `data/scenarios/constraints_soft_altitude.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 46 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_with_slack, 1885.72 kg (objective 52571.0 kg), gate t 3377.9 s, solve 7.0 s. From the NLP start (t = 0.0 s): 1885.72 kg, 3377.9 s.
- **NLP:** verified (replay accepted; improved on fallback: replayed objective 24881.3 kg vs native 52571.0 kg).
  - `ipopt Solve_Succeeded, 55 it, solve 28.31 s, build 1.85 s, J 25805.84 kg, 879 vars, 1218 cons, 116 intervals [cold]`
  - `ipopt Solve_Succeeded, 5 it, solve 2.78 s, build 1.88 s, J 25805.85 kg, 907 vars, 1258 cons, 120 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1631.56 / replay 1631.61 kg, gate t 3960.49 / 3959.78 s, max crossing err 0.718 s (SYNG), defects s 52.48 m, h 0.39 m, V 0.020 m/s, m 0.179 kg`; soft shortfall `alt.LEG 1 XRAY` 1476.6 ft high.
- **Against native (same span, replayed):** fuel -254.1 kg (-13.5 %), objective -27689.7 kg (-52.7 %), time +582 s.
