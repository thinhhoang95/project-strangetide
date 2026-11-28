# constraints_soft_rta

Scenario `data/scenarios/constraints_soft_rta.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 41 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_with_slack, 1259.22 kg (objective 36883.4 kg), gate t 3309.5 s, solve 5.5 s. From the NLP start (t = 0.0 s): 1259.22 kg, 3309.5 s.
- **NLP:** verified (replay accepted; native fallback kept because replayed objective 37090.6 kg does not beat fallback 36883.4 kg by the tie tolerance 5 kg).
  - `ipopt Solve_Succeeded, 62 it, solve 25.34 s, build 1.85 s, J 37489.34 kg, 729 vars, 1097 cons, 94 intervals [cold]`
  - `ipopt Solve_Succeeded, 8 it, solve 3.54 s, build 1.83 s, J 37493.21 kg, 757 vars, 1151 cons, 98 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1203.46 / replay 1203.47 kg, gate t 3471.01 / 3470.91 s, max crossing err 0.100 s (SYNG), defects s 12.38 m, h 0.19 m, V 0.030 m/s, m 0.022 kg`; soft shortfall `rta.LEG 1 SYNB` 184.55 s late.
- **Against native (same span, replayed):** fuel -55.8 kg (-4.4 %), objective +207.2 kg (+0.6 %), time +161 s. Native fallback is kept.
