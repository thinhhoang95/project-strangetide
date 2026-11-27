# 01: SGN-HAN, B737-800 prior, optimized

**Setup.** `data/scenarios/sgn_han_b738.json`, aircraft `data/aircraft/b737_800_prior.json`.

- **Route.** VVTS TSH Q2 BIVIM, then STAR BISO1A via transition BIV1A for VVNB runway 11R. The gate is NB361, the IF of ILS 11R. That is 32 fixes and 754 NM, including the STAR's point-merge detour and trombone.
- **Start.** Airborne over TSH at 5,000 ft QNH, 245 kt IAS, +2,000 ft/min. ZFW 58 t plus 7 t fuel.
- **Weather.** QNH 1015 hPa, ISA+8 K. Wind 040/10 kt at MSL, 250/15 at 10,000 ft, 270/40 at FL350.
- **Gate.** 2,000-2,600 ft QNH, 150-185 kt IAS, flaps 15, gear down.
- **Objective.** Fuel only, c_t = 0.

| Run | Schedule | Fuel kg | Air time | Result |
|---|---|---|---|---|
| baseline (TOD from the constraint-aware estimate minus 8 NM, decel 25 NM) | M0.78, TOD 159.3 NM, F1>F5>GEAR>F15 | 4,472 | 114.9 min | 1 violation: speed persistence -1.35 kt after NB502 |
| optimized | M0.740, TOD 161.6 NM, decel 3.0 NM, F1>F5>F15>GEAR | 4,352 | 117.5 min | verified feasible. 190 rollouts, 29.7 s. Replay error 0.16 s, 0.11 kg. |

**Vertical profile (optimized).**

| | |
|---|---|
| Climb | top of climb at 13.2 min, before PATMA |
| Cruise | FL350 at M0.74, 2,216 kg/h |
| TOD | 161.6 NM before NB361 (between TOSCA and NB501) |
| STAR crossings | BISON FL150 (restriction at or below FL150, met exactly); HOBIN FL130 (floor); SONTA 7,332 ft at 218 kt (at or below 220 kt, persisted); DONMO 4,964 ft (window 4,000-5,000) |
| Drag management | two "DRAG REQUIRED" episodes: 320 against 278 ft/NM, and 272 against 247 ft/NM |
| Gate | NB361 at 2,000 ft, 174.7 kt IAS, flaps 15, gear down |

**Judging the trajectory.**

- *Plausible:*
  - The total and cruise fuel flow are in the expected range for a 737-800 on a 750 NM sector.
  - The climb takes 13 min from 5,000 ft to FL350.
  - Every STAR restriction is met in its published basis. Bank stays at or below 23.8 deg, and the corridor margin is at least 1.0 NM.
- *Limitation 1: level segment.* After DONMO the guidance descends straight to the gate floor. It then flies about 27 NM level at 2,000 ft (NB367-NB361). A path-based VNAV would stay higher and save fuel.
- *Limitation 2: late configuration.* The deceleration onset sits at the 3 NM search bound. Speed persistence (200 kt after NB362) already keeps the aircraft slow, so flaps 1-5-15 and gear fit in the last 3 NM. That is valid in the model but later than airline practice.
- *Model caveat.* This is an uncalibrated public-data prior; see the aircraft provenance.
