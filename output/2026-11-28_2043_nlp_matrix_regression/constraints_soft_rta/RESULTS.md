# constraints_soft_rta

Scenario `data/scenarios/constraints_soft_rta.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 46 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_with_slack, 1259.22 kg, gate t 3309.5 s, solve 5.7 s. From the NLP start (t = 0.0 s): 1259.22 kg, 3309.5 s.
- **NLP:** verified (replay accepted, but the replayed objective 37090.6 kg does not beat the verified fallback's 36883.4 kg by the tie tolerance 5 kg).
  - `ipopt Solve_Succeeded, 62 it, solve 26.93 s, build 1.90 s, J 37489.34 kg, 729 vars, 1097 cons, 94 intervals [cold]`
  - `ipopt Solve_Succeeded, 11 it, solve 5.49 s, build 2.11 s, J 37493.17 kg, 778 vars, 1196 cons, 101 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 1203.45 / replay 1203.46 kg, gate t 3469.07 / 3469.10 s, max crossing err 0.028 s (SYNG), defects s 8.02 m, h 0.37 m, V 0.024 m/s, m 0.020 kg`
- **Against native (same span, replayed):** fuel -55.8 kg (-4.4 %), time +160 s.
- **Fallback comparison:** replayed objective 37090.56 kg vs native fallback 36883.35 kg (tie tol 5.0 kg) — native fallback retained.
