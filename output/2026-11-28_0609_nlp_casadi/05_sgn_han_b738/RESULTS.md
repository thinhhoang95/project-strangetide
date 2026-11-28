# 05: SGN-HAN cruise + descent (B737-800 prior, AIRAC route)

Command: `strangetide_nlp_experiments sgn-han --scenario data/scenarios/sgn_han_b738.json --refine 1 --out .../05_sgn_han_b738` with `STRANGETIDE_AIRAC_DIR` set. Files: [run.log](run.log), [results.json](results.json), [nlp_replay.csv](nlp_replay.csv) (the rejected iterate, replayed), [native.csv](native.csv).

- **Problem:** VVTS TSH Q2 BIVIM BISO1A(BIV1A) → VVNB, ILS 11R, gate NB361 (2000–2600 ft QNH, 150–185 kt, flap 15, gear down); B737-800 public-data prior; ISA+8, winds from 3 layers.
- **NLP start:** the native top of climb (t = 792 s, 89 NM).
- **Phases:** 23 in all, 130 intervals after refinement.
  - cruise, with BIVIM and TOSCA as restricted STAR fixes;
  - 7 STAR descent segments ending at restricted fixes (NB502, BISON, HOBIN, SONTA, DONMO, NB362) and the 10,000 ft capture;
  - flaps 1 → 5 (two transits through detent 2), 5 → 15 (two transits through detent 10), and the gear.
- **Constraints:** STAR altitude and speed windows, persisting STAR speed caps, the 250 kt limit, the gate windows.

| | Native optimizer, from the same start | NLP iterate | Replay of the NLP iterate |
|---|---|---|---|
| Fuel to the gate | 3163.75 kg | 3086.83 kg (−76.9 kg, −2.4 %) | 3087.47 kg |
| Time to the gate | 6258.2 s | 6292.2 s | 6296.9 s |
| Work | 7.9 s for the whole flight | 91 + 12 Ipopt iterations, 33.0 + 4.5 s solve, 4.0 s build | 1 replay |
| Outcome | verified | **unverified**: replay rejected it, so the **verified native trajectory is returned** (`fallback` = true) | 3 violations |

- **Why replay rejects it:** the open-loop controls drift by the gate.
  - crossing time 4.7 s late at NB361 (tolerance 1 s); station 374 m behind;
  - minimum speed −1.1 kt and gate speed −2.9 kt at the late gate, after decelerating 4.7 s longer;
  - HOBIN 63 ft low, because it is crossed later along the descent.
- **What it is not:**
  - not transcription: a replay on the NLP's own smooth model agrees to 0.09 s and 7 m;
  - not the table surrogates: 16 samples per cell instead of 8 gives 4.97 s.
- **What remains:** about 0.07 m/s of along-track speed difference between the weather and model surrogates and the native stage, over a 66-minute open-loop cruise. Candidates:
  - the wind profile's kinks at the layer heights: cruise FL350 sits about 300 m above the 35,000 ft layer;
  - more turns with crab angles along the airway.
  - Next steps: weather knots at the column's layer heights, or closed-loop speed tracking in the control interpolation.
- **Bug found by this experiment:** the B-spline fit's LU solve interleaved row interchanges with forward substitution while swapping whole rows.
  - On this 203-point station grid, which pivots, the weather surrogate was garbage over the last 12 NM (T from −163 K to +427 K), and Ipopt stopped at iteration 0 on a NaN.
  - Fixed in `smooth_table.cpp`, with a regression test.
  - The surrogate check now covers every station cell.
  - The first-build results are unchanged: those grids never pivot.
