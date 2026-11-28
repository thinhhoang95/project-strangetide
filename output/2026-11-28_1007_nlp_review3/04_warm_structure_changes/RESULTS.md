# 04: Warm vs cold after structure changes

Command: `strangetide_nlp_experiments warm-structure --out .../04_warm_structure_changes`. Files: [run.log](run.log), [results.json](results.json) (splice reports, phase summaries), replayed trajectories as `<label>_cold.csv` / `<label>_warm_<n>.csv` (names now derived from the run labels).

- **Base:** the verified first-build NLP solution of [03](../03_warm_small_changes/RESULTS.md) (1193.37 kg), with its multipliers.
- Each change alters the route or the restrictions, hence the phase sequence. The spec is derived from a rollout of the previous native schedule on the new problem.
  - **Cold:** that rollout as the primal seed, cold options (one solve per variant, shared by both warm modes).
  - **Warm:** `splice_warm_start(previous NLP, new spec, rollout guess)`. Every warm start here is a *partial* splice (phases filled, remapped or dropped), so round 0 runs with the moderate options (`mu_init` 1e-3, adaptive mu, push 1e-5); new: before, every splice used the strong options (`mu_init` 1e-6, monotone).
  - Both get one refinement round and the same replay acceptance.

| Change | Spliced phases | Cold: iterations / solve s | Warm: iterations / solve s | Cold fuel (replay) | Warm fuel (replay) |
|---|---|---|---|---|---|
| **Hold inserted** at SYNB (1 lap, at or above FL340) | 13 matched; filled `hold[SYNB>SYNB/exit]`, `cruise[SYNB/exit>TOD]`; dropped `cruise[SYNB>TOD]` | 54 / 39.1 | **40 / 29.1** | 1503.92 kg | 1503.89 kg |
| **Direct-to** SYNA → SYNG, new cruise by distance to the gate | 12 matched, 1 remapped, 2 dropped | 73 / 28.3 | **31 / 12.3** | 1072.94 kg | 1072.90 kg |
| Direct-to, new cruise from the rollout | 12 matched, 1 filled, 2 dropped | 73 / 28.3 | 40 / 15.6 | 1072.94 kg | 1072.90 kg |
| **TOD moved** before SYNB ("at or below FL250"), new phases from the rollout | 11 matched, 3 filled, 3 dropped | 70 / 35.1 | **36 / 18.2** | 1278.43 kg | 1278.43 kg |
| TOD moved, new phases by distance to the gate | 11 matched, 3 remapped, 3 dropped | 70 / 35.1 | **30 / 15.2** | 1278.43 kg | 1278.51 kg |

Every run is replay-verified (crossing errors 0.02–0.21 s, fuel errors under 0.04 kg). Iterations are totals of two solves.

- **Changes since the previous batch:**
  - Cold starts converge in 54–73 iterations (68–132 before); with the hold, cold and warm now reach the same optimum (1503.9 kg; before, the warm start found a 9.7 kg better one).
  - Warm starts take 30–40 iterations: about 2× faster than cold, where before the best splices were 4–6× faster (hold 16, direct-to 9) and distance mapping for the TOD change was barely better than cold (116). The moderate options trade the best cases for robustness: a partial splice no longer starts at `mu_init` 1e-6 next to bounds with zero multipliers, and distance mapping of the TOD change is now the fastest variant (controls clamped into the new phases' bounds, holding laps excluded from the distances, the stale linkage multipliers dropped).
  - The hold leg's own windows now apply at the hold exit in the NLP (here "at or above FL340", met).
- **Splicing rule** (unchanged): match by identity where the meaning of states and multipliers is unchanged; fill or remap the rest with zero duals.
