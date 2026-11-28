# 05: SGN-HAN cruise + descent (B737-800 prior, AIRAC route)

Command: `strangetide_nlp_experiments sgn-han --scenario data/scenarios/sgn_han_b738.json --refine 1 --out .../05_sgn_han_b738` with `STRANGETIDE_AIRAC_DIR` set. Files: [run.log](run.log), [results.json](results.json) (with `drift_attribution`), [nlp_replay.csv](nlp_replay.csv) (the verified NLP trajectory, replayed), [native.csv](native.csv).

- **Problem:** as in [the previous batch](../../2026-11-28_0609_nlp_casadi/05_sgn_han_b738/RESULTS.md): VVTS TSH Q2 BIVIM BISO1A(BIV1A) → VVNB, ILS 11R, gate NB361 (2000–2600 ft QNH, 150–185 kt, flap 15, gear down); B737-800 public-data prior; ISA+8, three wind layers. NLP start at the native top of climb (t = 792 s, 89 NM).
- **Phases:** 23; 203 intervals (arc nodes on every fly-by, kink nodes on the descent), 237 after one refinement round.

| | Native optimizer, from the same start | NLP (replay-verified) |
|---|---|---|
| Fuel to the gate | 3158.49 kg | **3099.62 kg** (−58.9 kg, −1.9 %); NLP 3099.14 |
| Time to the gate | 6279.9 s | 6307.6 s (+27.7 s) |
| Whole flight (spliced behind the native climb) | 4346.35 kg | **4287.47 kg** (−58.9 kg, −1.35 %) |
| Work | 7.3 s for the whole flight | 142 + 28 Ipopt iterations, 130.0 + 30.7 s solve, 5.1 s build, 0.23 s replay |
| Outcome | verified | **verified**, `improved` (returned spliced behind the native climb) |

- **Replay accepted** (unchanged acceptance): max crossing-time error **0.22 s** (NB361; was 4.69 s), fuel error 0.48 kg (tolerance 5 kg), node defects s 21 m, V 0.04 m/s; every hard margin met (tightest: turn bank +0.22° at the TOSCA turn, 24.1° flown; STAR altitudes +25–28 ft against 30 ft insets; gate speed 152.2 kt IAS).
- **Comparison over the same flight** (finding 4.1): the native optimizer's verified trajectory starts at t = 0, so the NLP trajectory is spliced behind its climb at t = 792 s and the whole flights are compared (`compare_with_fallback`). The previous driver compared the NLP's cruise+descent objective with the native whole flight, which would have accepted a candidate up to about 1180 kg worse than the native suffix (the climb burns 1188 kg).
- **The native seed changed** with the integration (VNAV PATH by default): 4346.35 kg whole flight (was 4351.6).

## Drift attribution (Codex consult, §1 and roadmap item 1)

The verified solution's controls, durations and mesh, replayed on smooth models that differ in one ingredient each. Crossing time minus the NLP's own, s:

| Fix | Native replay (acceptance) | Smooth model of the NLP | Smooth, uniform 250 m height grid (as before) | Smooth, no frame terms |
|---|---|---|---|---|
| BIVIM (after 4004 s of cruise) | −0.03 | +0.04 | −1.47 | +3.77 |
| TOSCA | −0.03 | +0.04 | −1.53 | +3.93 |
| NB502 | −0.01 | +0.07 | −2.06 | +5.42 |
| BISON | −0.05 | +0.01 | −2.74 | +7.48 |
| HOBIN | −0.09 | −0.02 | −3.61 | +9.98 |
| SONTA | −0.12 | −0.06 | −3.76 | +10.81 |
| DONMO | −0.14 | −0.07 | −4.00 | +11.50 |
| NB362 | −0.18 | −0.19 | −4.73 | +14.81 |
| NB361 (gate) | −0.22 | −0.26 | −6.20 | +21.47 |

- **Thermodynamics (consult rank 1) confirmed:** the uniform height grid, as in the previous batch, puts the aircraft 1.47 s (about 340 m) ahead by BIVIM and 6.2 s by the gate. It reads the cruise temperature 0.195 K off at the flown height (the off-grid check now samples every height cell and reports it; the clustered grid: 0.013 K). The consult's estimate was +315 m by BIVIM.
- **Frame terms (consult rank 2, Gemini 1.2) matter more than the partial estimate:** dropping them entirely (including the centrifugal relief of the load factor, not only `frame_v`) puts the aircraft 3.8 s behind by BIVIM. The previous smooth stage had an approximate relief and no `frame_v`; with the exact terms the smooth model and the native stage now agree to 0.05 s at the gate.
- **What remains** is transcription (smooth model vs NLP, −0.26 s at the gate), not surrogate error (native vs smooth, +0.04 s). It needed the tighter speed tolerance of the refinement (0.002 m/s per interval): a 4000 s open-loop cruise turns a small speed error into seconds.
- **Things that were tried and reverted:** curvature ramps of 1 km at the arc ends (to smooth the turn-load step) drifted the replay by 13.6 s: the turn load is quadratic in the curvature, so a wide ramp under-reads it over the ~30 arcs of this route. The curvature is exact (50 m ramps).
- **Hard failures of the previous run** (gate speed −2.9 kt, minimum speed −1.1 kt, HOBIN −63 ft) came from holding the last control past the planned end while the late aircraft decelerated (consult rank 5); with the drift gone they do not occur.
- Not addressed (consult roadmap items 2–7): a native re-flight of the schedule, actuator/spool/gamma dynamics, template search, performance. The verified schedule is a reduced-model, open-loop one.
