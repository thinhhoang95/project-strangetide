# 01: NLP vs native optimizer (first-build arrival, 40 kt)

Command: `strangetide_nlp_experiments solve --refine 2 --out .../01_nlp_vs_native`. Files: [run.log](run.log), [results.json](results.json), [nlp_replay.csv](nlp_replay.csv) (replayed NLP trajectory), [native.csv](native.csv) (native optimum, 1 s samples).

- **Problem:** synthetic twinjet, SYNA FL350 M0.78 → SYNB (fly-by, RTA 1380–1440 s) → SYNG gate (2700–3300 ft QNH, 130–155 kt IAS, FULL, gear down); westerly 16–40 kt; pure fuel objective (c_t = 0).
- **NLP:**
  - 14 phases: 2 cruise, 2 descent, 5 flap/gear transits, 5 configured;
  - multiple shooting, RK4 ×2 per interval;
  - cold start from the native optimum (rollout interpolated onto the mesh);
  - one mesh-refinement round, warm-started; it split the interval that holds the SYNB fly-by arc.

| | Native optimizer (12-state) | Native schedule in the reduced model | NLP (replay-verified) |
|---|---|---|---|
| Fuel | 1268.91 kg | 1267.33 kg | **1192.63 kg** (NLP 1192.55) |
| Gate time | 3164.6 s | 3166.1 s | 3526.7 s (NLP 3526.4) |
| SYNB crossing | 1411.5 s | – | 1439.1 s (RTA latest 1440 s, active; 1 s back-off) |
| TOD | 102.7 NM before the gate | – | 124.2 NM before the gate |
| Work | 517 rollouts, 7.7 s | 1 replay, 0.3 s | 37 + 4 Ipopt iterations, 7.6 + 0.9 s solve, 1.8 + 1.7 s build, 0.3 s replay |

- **Fuel:** −76.3 kg (−6.0 %) against the verified native optimum.
  - The NLP cruises slower: M0.78 at the start, about M0.754 when the cruise settles, against M0.785; the RTA's latest time is active.
  - It descends 21 NM earlier, along a long, shallow idle descent at low speed. The native search fixes the descent speed schedule (280 kt / M0.78), the NLP does not.
  - It decelerates level at 2728 ft QNH over the last 2.5 NM with the configuration steps, and crosses the gate at 131.7 kt IAS.
  - It arrives 362 s later; c_t = 0 makes time free.
- **Model reduction** (the native schedule replayed in the reduced model): −1.6 kg and +1.5 s against the 12-state rollout.
  - That replay flags `envelope.speed_limit`: the open-loop controls interpolated from the closed-loop native trajectory overshoot 250 kt briefly. It is a guess, not a candidate.
- **Replay** (Dormand–Prince 5(4), rtol 1e-9, native stage functions and multilinear tables) **accepted**:
  - max crossing-time error 0.22 s (at SYNG); fuel error 0.08 kg;
  - node defects: s 24 m, h 0.4 m, V 0.035 m/s, m 0.04 kg;
  - a replay on the NLP's own smooth model agrees to 0.009 s and 1.1 m, so the 0.22 s is surrogate error, not transcription;
  - tightest margins: RTA +0.91 s, gate altitude +28 ft, gate speed +1.7 kt (window back-offs 1 s, 30 ft and 2 kt), minimum speed +2.6 kt, buffet +0.30 g, buffet reserve +0.17 g (initial state).
- **Time split:** the Hessian of the Lagrangian takes 5.8 s of the 7.6 s cold solve and the constraint Jacobian 1.6 s, in the MX virtual machine at about 0.2 s per iteration. The executable opts out of Windows EcoQoS throttling.
- **Fixes this experiment drove** (earlier iterations, see the batch README):
  - wind fitted as an east/north/up vector: path-frame components had injected a spurious 3 m/s TAS change in the fly-by;
  - tables fitted to the multilinear interpolant, 8 samples per cell: before, a 65 N thrust bias gave a 17 s gate offset, and 4 samples gave 0.84 s;
  - the transport-rate term in the load factor;
  - replay checks each crossing against its own leg: the RTA at the fly-by bisector had been skipped.
