# 04: Warm vs cold after structure changes

Command: `strangetide_nlp_experiments warm-structure --out .../04_warm_structure_changes`. Files: [run.log](run.log), [results.json](results.json) (splice reports, phase summaries).
- Replayed trajectories: [hold_cold.csv](hold_cold.csv), [hold_warm.csv](hold_warm.csv), [direct_to_cold.csv](direct_to_cold.csv), [direct_to_warm_from_rollout.csv](direct_to_warm_from_rollout.csv), [tod_moved_cold.csv](tod_moved_cold.csv), [tod_moved_warm_by_distance.csv](tod_moved_warm_by_distance.csv).

- **Base:** the verified first-build NLP solution of [01](../01_nlp_vs_native/RESULTS.md), with its multipliers.
- **Each change alters the route or the restrictions, hence the phase sequence and the identities.**
  - The new phase spec is derived from a rollout of the previous native schedule on the new problem, with its stations shifted or re-estimated.
  - **Cold:** that rollout as the primal seed, with cold Ipopt options.
  - **Warm:** `splice_warm_start(previous NLP, new spec, rollout guess)`:
    - phases with the same identity: re-meshed, stations mapped onto the new span, every multiplier carried over;
    - new phases: either the rollout segment (`FromGuess`) or the previous trajectory by distance to the gate (`DistanceToGate`), with zero duals.
  - Both get the same replay acceptance and one refinement round; none was needed.

| Change | Spliced phases | Cold: iterations / solve s | Warm: iterations / solve s | Cold fuel (replay) | Warm fuel (replay) |
|---|---|---|---|---|---|
| **Hold inserted** at SYNB (1 lap, at or above FL340) | 13 matched; filled: `hold[SYNB>SYNB/exit]`, `cruise[SYNB/exit>TOD]`; dropped `cruise[SYNB>TOD]` | 68 / 19.6 | **16 / 4.6** | 1503.79 kg | **1494.12 kg** |
| **Direct-to** SYNA → SYNG (SYNB and its RTA removed), new cruise by distance to the gate | 12 matched, 1 remapped, 2 dropped | 53 / 9.7 | **21 / 3.9** | 1072.93 kg | 1072.93 kg |
| Direct-to, new cruise from the rollout | 12 matched, 1 filled | 53 / 9.7 | **9 / 1.7** | 1072.93 kg | 1072.93 kg |
| **TOD moved** before SYNB ("at or below FL250" there), new phases from the rollout | 11 matched (10,000 ft to the gate), 3 filled, 3 dropped | 132 / 35.0 | **43 / 11.5** | 1278.81 kg | 1278.81 kg |
| TOD moved, new phases by distance to the gate | 11 matched, 3 remapped | 132 / 35.1 | 116 / 30.6 | 1278.81 kg | 1278.81 kg |

Every run is replay-verified: crossing errors 0.14–0.60 s, fuel errors under 0.13 kg.

- **Hold:**
  - The NLP enters the hold at 257 kt IAS and slows to 237 kt inside it (limit 265 kt IAS), level at FL350 for 575 s, then accelerates. Next to a hold, the cruise phases have no lower Mach bound.
  - From the spliced start Ipopt converges 4× faster, and to a better local optimum, 9.7 kg less, than from the rollout.
  - The first attempt had the hold without an altitude. The route compiler then sizes the racetrack for 10,000 ft (230 kt, radius for 306 kt ground speed), and replay rejected the result on `turn.bank`, 44° required at FL350. This is the fixed-path turn check at work.
- **Direct-to:** the descent and configuration phases keep their identities and their distance to the gate, so only the cruise is new.
  - Filling the cruise from the rollout (9 iterations) beats mapping it by distance from the old cruise (21). The old cruise is level at FL350 too, but its duration and speed belong to the old route and RTA.
- **TOD moved:** the new early descent must reach FL250 by SYNB.
  - Its primal from the rollout plus the spliced approach phases converges 3× faster than cold.
  - Mapping the new descent phases by distance to the gate takes the old *level cruise* states there, which is a poor primal: 116 iterations, barely better than cold. Distance mapping suits phases whose physics does not change, as in the direct-to; the rollout suits genuinely new segments.
- **Splicing rule:** match by identity where the meaning of states and multipliers is unchanged; fill the rest from a rollout segment, with zero duals.
