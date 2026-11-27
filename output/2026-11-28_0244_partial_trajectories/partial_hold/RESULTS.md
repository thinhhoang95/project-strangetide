# partial_hold

Scenario: [partial_hold.json](../../../data/scenarios/partial_hold.json).
- **Start:** SYNA at FL250, M0.70, level.
- **At SYNB:** "at or below FL150", and an HM hold (right turns, 1-minute legs, 2 laps; inbound course defaulted to the arriving course).
- **End:** gate SYNG, 2700–3300 ft QNH, 130–155 kt, flaps FULL, gear down.

**Planned inputs:**
- ZFW 54,540 kg; fuel 3,835 kg;
- a level start, so cruise stays at FL250;
- TOD 262.6 NM before the end, set by the FL150 restriction at SYNB.

| | Baseline (planned) | Optimized |
|---|---|---|
| Profile | FL250 M0.780, TOD 262.6 NM, decel 30 NM | FL250 M0.740, TOD 261.5 NM, decel 3.0 NM, F1>F2>F3>GEAR>FULL |
| SYNB arrival | 1383 s, FL147 | 1431.1 s, FL150 |
| Lap 1 / lap 2 passages | FL147, 225 kt | 1784.9 s / 2138.8 s, FL150, 225 kt |
| Gate SYNG | 4602.7 s, 2700 ft, 140.0 kt | 4481.0 s, 2700 ft, 147.8 kt |
| Fuel | 2367.0 kg | **2167.4 kg** |
| Constraints | all satisfied | all satisfied |

- **Hold geometry:** each lap takes 354 s at about 280 kt TAS (25° bank limit). The hold is flown level at the entry altitude, within the 230 kt ICAO holding speed (`procedure.hold_speed` satisfied). The descent resumes at the exit passage.
- **Optimizer:** 428 rollouts in 60.9 s. The replay error is 0.188 s and 0.00 kg, with a 1.04 s replay wall time.
- **Observation:** before the hold-level rule was added, the HM hold kept descending toward the gate floor (to 2700 ft in the second lap). FMS holds are flown level; only HA holds change altitude in the pattern.
