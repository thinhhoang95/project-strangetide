# SGN-HAN B737-800 4D Trajectory Figures — Results

Scenario: [sgn_han_b738.json](../../data/scenarios/sgn_han_b738.json) (`VVTS TSH Q2 BIVIM`, STAR `BISO1A(BIV1A)` for `VVNB` runway `11R`, gate `NB361`). Optimizer settings match `tests/test_sgn_han.cpp` (`bounds.sequences = [0, 1]`).

## Key numbers (Python binding vs C++ Catch2 test)

| Metric | C++ `test_sgn_han` | Python `test_sgn_han_figures` | Check / Status |
|---|---|---|---|
| Outcome | `verified_feasible` | `VerifiedFeasible` | Pass |
| Replay accepted | `true` | `True` | Pass |
| Best schedule | FL350 M0.740, desc 280 kt, TOD 161.6 NM, decel 3.0 NM, `F1>F5>F15>GEAR` | FL350 M0.740, desc 280 kt, TOD 161.6 NM, decel 3.0 NM, `F1>F5>F15>GEAR` | Exact match |
| Rollouts | 306 | 306 | Exact match |
| Solve wall time | 2.7 s | 2.8 s | < 300 s budget |
| Air time | 117.5 min | 117.5 min | Within 105–130 min |
| Trip fuel | 4351.6 kg | 4351.6 kg | Within 3500–5200 kg |
| Top of climb (TOC) | 13.2 min | 13.2 min | Within 12–30 min |
| Max pressure altitude | 35000.0 ft | 35000.0 ft | Within 35000 ± 150 ft |
| Cruise fuel flow | 2215.7 kg/h | 2215.7 kg/h | Within 1800–2800 kg/h |
| TOD before NB361 | 161.6 NM | 161.6 NM | Within 120–220 NM |
| Gate state (NB361) | 2000.0 ft QNH, 174.7 kt IAS, Flap 15, Gear 1.0 | 2000.0 ft QNH, 174.7 kt IAS, Flap 15, Gear 1.0 | Within 2000–2600 ft QNH, 150–185 kt IAS, ≥Flap 15, Gear down |
| Max bank | 23.8° | 23.8° | ≤ 25.0° |
| Min corridor margin | +1.0 NM | +1.0 NM | > 0 (track stays inside corridor) |
| Min speed margin | +3.0 kt | +3.0 kt | > 0 |
| Reserve margin | +1198.4 kg | +1198.4 kg | > 0 |
| Replay crossing error | 0.212 s | 0.212 s | ≤ 1.0 s |
| Replay fuel error | 0.043 kg | 0.043 kg | ≤ 0.1% of trip fuel (4.35 kg) |

## What each figure shows

1. **`01_lateral_map.png`** — Two-panel geographic map (aspect-corrected for mean latitude): left shows the full 751 NM track from `TSH` to `NB361` coloured by pressure altitude with TOC/TOD/Decel markers; right zooms into the final 75 NM (`HOBIN` → `SONTA` → `DONMO` → `NB366` → `NB365` → `NB361`) so the ±1 NM corridor and fly-by turn arcs are clearly visible by eye. The flown track remains centered inside the corridor throughout every turn.
2. **`02_vertical_profile.png`** — Pressure altitude (STD 1013.25 hPa) vs along-track distance. All six altitude restrictions (`BIVIM` FL230A, `BISON` FL150B, `HOBIN` FL130A, `SONTA` 6000A QNH, `DONMO` 4000–5000 QNH, `NB361` 2000–2600 QNH) are converted via `pressure_altitude_of` to STD pressure altitude so curve and limits share one datum (with the scenario QNH 1015.0 hPa offset ≈ +36 ft stated explicitly). Every restriction is met cleanly, with a brief level-off before `NB361` at the gate altitude floor.
3. **`03_speeds.png`** — CAS, TAS, ground speed (left axis, kt) and Mach (right axis) vs distance, together with VMO (340 kt CAS), MMO (M0.82), the regulatory 250 kt limit below 10,000 ft QNH (shown only over the climb and descent segments below 10,000 ft QNH), and the published speed restrictions (`TOSCA`, `NB502`, `SONTA`, `NB362`, and `NB361` gate 150–185 kt). Every speed restriction and placard is respected.
4. **`04_time_distance.png`** — Elapsed time (min) vs along-track distance with all 32 route crossings plotted and well-spaced fix times labelled, plus start/end UTC timestamps (`01:00:00Z` to `02:57:30Z`).
5. **`05_mass_thrust_config.png`** — Three stacked time-series panels: aircraft mass (65.0 t → 60.6 t) & cumulative fuel burned (0 → 4351.6 kg); total thrust & fuel flow (max climb thrust tapering to ~35 kN / ~2216 kg/h in cruise, idle descent, level-off thrust); and configuration (clean enroute, two brief automatic speedbrake extensions around 100–106 min during the STAR descent for "DRAG REQUIRED", then `F1>F5>F15>GEAR` in the final deceleration segment).
6. **`06_4d_view.png`** — 3D (longitude, latitude, pressure altitude) trajectory coloured by elapsed time with ground-track shadow and vertical drop pins at `TSH`, `TOC`, `TOD`, `Decel`, and `NB361`.
7. **`07_summary.png`** — One-page summary sheet combining lateral map, vertical profile, speed profile, and verified replay header metrics.

## Visual inspection & findings

- **Initial visual review caught and fixed:**
  1. In the first pass of `01_lateral_map.png`, an embedded inset overlapped the route around 13–14°N and eastern fix labels clipped at the right axis spine. Switching to a dedicated two-panel layout (full route + 75 NM terminal zoom) with wider longitude margins resolved all clipping and made the ±1 NM STAR corridor clearly legible.
  2. In `02_vertical_profile.png`, `NB361` originally drew two overlapping labels because both the leg and gate carry altitude windows at `NB361`. Deduplicating per-fix annotations with leader arrows removed all overlap.
  3. In `04_time_distance.png` and `06_4d_view.png`, `NB363`/`Decel` labels crowded `NB361`; adjusting minimum label spacing and 3D text offsets separated them cleanly.
- **Note on sample timestamps:** `Engine::start()` records both a pre-settle and post-settle sample at `t = 0.0 s` (per `docs/src/simulator.md`), so `t[0] == t[1] == 0.0` and `t[1:]` is strictly increasing for all subsequent samples. All trajectory physics, corridor bounds, and crossing restrictions look operationally sound with no anomalies.
