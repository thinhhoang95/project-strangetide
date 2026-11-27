# 02: VVTS arrival from the real AIRAC cycle

**Setup.** `data/scenarios/vvts_n500_baom1s.json`, AIRAC 2501. Route PANDI N500
BAOMY then STAR BAOM1S (runway 07L) to TSH: 10 fixes, 436 NM, three fly-by
transitions. STAR restrictions as published: D086R at or above 4000 ft and TSH
at or above 3000 ft, both QNH 1009 hPa. RTA at BAOMY 3000-3180 s. Gate at TSH
requires 3000-3500 ft QNH, 130-160 kt IAS, FULL and gear down. ISA+10 K. Wind
from 060-070 deg at 12-35 kt (a tailwind westbound). Synthetic aircraft loaded
from `data/aircraft/synthetic_twinjet.json`.

| Run | Schedule | Fuel kg | ETA (+s) | RTA margin | Result |
|---|---|---|---|---|---|
| baseline | M0.780, TOD 125.3 NM, decel 30 NM, F1>F2>GEAR>F3>FULL | 1498.6 | 3627.7 | 1.9 s | all margins satisfied, replay-verified |
| optimized | M0.740, TOD 125.4 NM, decel 15.9 NM, F1>F2>F3>GEAR>FULL | 1437.1 | 3656.5 | 53.4 s | verified feasible, -4.1 % fuel, 206 rollouts, 15.0 s |

**Observations**
- The AIRAC import keeps the STAR restrictions in their published QNH basis. Both are checked at the actual crossing events.
- Lateral tracking: max cross-track 5.5 m, max bank 4.6 deg (N500's course changes are small).
- Idle descent from about 2,390 s with no level segment: crossed D086R at 6,668 ft, against its 4,000 ft floor.
- Replay agreement: 0.054 s at crossings, 0.01 kg fuel.
- Approach D07L could not be appended: its `CI` leg is reported as the first unsupported leg (`route` command). An IF/TF-only RNAV final (R07L) compiles.
