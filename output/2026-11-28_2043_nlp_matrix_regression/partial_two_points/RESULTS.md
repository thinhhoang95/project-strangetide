# partial_two_points

Scenario `data/scenarios/partial_two_points.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 6 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 1758.81 kg, gate t 2787.0 s, solve 0.8 s. From the NLP start (t = 680.2 s): 1040.42 kg, 2106.8 s.
- **NLP:** verified (replay accepted, but the replayed objective 1758.82 kg (spliced behind the fallback's prefix) does not beat the verified fallback's 1758.81 kg by the tie tolerance 5 kg).
  - `ipopt Solve_Succeeded, 5 it, solve 0.60 s, build 1.76 s, J 1040.42 kg, 159 vars, 309 cons, 22 intervals [cold]`
- **Replay:** `replay accepted: accepted; fuel nlp 1040.42 / replay 1040.43 kg, gate t 2787.01 / 2786.99 s, max crossing err 0.015 s (P2), defects s 3.08 m, h 0.00 m, V 0.002 m/s, m 0.015 kg`
- **Against native (same span, replayed):** fuel +0.0 kg (+0.0 %), time +0 s.
- **Fallback comparison:** replayed objective 1758.82 kg vs native fallback 1758.81 kg (tie tol 5.0 kg) — native fallback retained.
