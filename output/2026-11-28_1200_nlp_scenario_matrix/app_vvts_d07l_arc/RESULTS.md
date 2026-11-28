# app_vvts_d07l_arc

Scenario `data/scenarios/app_vvts_d07l_arc.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 276 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 248.60 kg, gate t 495.7 s, solve 0.4 s. From the NLP start (t = 0.0 s): 248.6 kg, 495.7 s.
- **NLP:** failed (Ipopt (round 0): Maximum_Iterations_Exceeded).
  - `ipopt Maximum_Iterations_Exceeded, 800 it, solve 270.27 s, build 1.84 s, J 432.31 kg, 607 vars, 1073 cons, 76 intervals [cold]`
- **Replay:** `replay REJECTED: crossing-time disagreement exceeds tolerance (BUNVI); fuel nlp 431.58 / replay 294.41 kg, gate t 524.49 / 511.90 s, max crossing err 32.310 s (BUNVI), defects s 6758.80 m, h 129.62 m, V 0.709 m/s, m 131.788 kg`
- **Fallback:** the native trajectory is kept.
