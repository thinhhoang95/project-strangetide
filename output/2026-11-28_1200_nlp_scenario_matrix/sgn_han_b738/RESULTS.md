# sgn_han_b738

Scenario `data/scenarios/sgn_han_b738.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 0, wall 177 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 4346.35 kg, gate t 7071.8 s, solve 7.3 s. From the NLP start (t = 791.9 s): 3158.49 kg, 6279.9 s.
- **NLP:** verified (replay accepted).
  - `ipopt Solve_Succeeded, 142 it, solve 128.78 s, build 2.40 s, J 3099.67 kg, 1536 vars, 2634 cons, 203 intervals [cold]`
  - `ipopt Solve_Succeeded, 28 it, solve 30.28 s, build 2.46 s, J 3099.61 kg, 1774 vars, 3048 cons, 237 intervals [warm]`
- **Replay:** `replay accepted: accepted; fuel nlp 3099.14 / replay 3099.62 kg, gate t 7099.73 / 7099.51 s, max crossing err 0.221 s (NB361), defects s 20.99 m, h 0.48 m, V 0.038 m/s, m 0.532 kg`
- **Against native (same span, replayed):** fuel -58.9 kg (-1.9 %), time +28 s.
