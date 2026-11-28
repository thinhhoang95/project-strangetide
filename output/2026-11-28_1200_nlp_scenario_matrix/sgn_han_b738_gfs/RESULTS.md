# sgn_han_b738_gfs

Scenario `data/scenarios/sgn_han_b738_gfs.json`, NLP from the native optimum (`strangetide_nlp_experiments sgn-han --scenario ... --refine 1`). Exit 2, wall 354 s. Full log: [stdout.txt](stdout.txt).

- **Native:** verified_feasible, 4293.26 kg, gate t 6905.3 s, solve 8.6 s. From the NLP start (t = 831.2 s): 3050.81 kg, 6074.2 s.
- **NLP:** failed (Ipopt (round 0): Maximum_WallTime_Exceeded).
  - `ipopt Maximum_WallTime_Exceeded, 115 it, solve 300.69 s, build 23.78 s, J 3455.12 kg, 1858 vars, 3130 cons, 249 intervals [cold]`
- **Replay:** `replay REJECTED: replay found 16 violated constraint(s), first turn.bank; fuel nlp 3451.62 / replay 3596.78 kg, gate t 7061.33 / 6628.76 s, max crossing err 432.563 s (NB361), defects s 27957.10 m, h 1702.19 m, V 34.799 m/s, m 990.175 kg`
- **Fallback:** the native trajectory is kept.
