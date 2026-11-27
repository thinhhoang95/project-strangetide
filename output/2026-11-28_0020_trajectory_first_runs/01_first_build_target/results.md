# 01: First build target

**Setup.** Synthetic twinjet at FL350 M0.78, 64 t. Route SYNA -TF-> SYNB (fly-by,
46 deg right turn, RTA 1380-1440 s) -TF-> SYNG (332 NM). The gate at SYNG requires
2700-3300 ft QNH 1010 hPa, 130-155 kt IAS, FULL and gear down. ISA+5 K. A
westerly wind of 40 kt at 10 km, falling linearly to 16 kt at MSL. Fuel-only
objective (c_t = 0).

| Step | Schedule | Fuel kg | ETA (+s) | Result |
|---|---|---|---|---|
| 1 baseline (heuristic: 3:1 TOD minus 8 NM, decel 30 NM) | M0.780, TOD 105.0 NM, decel 30.0 NM, F1>F2>GEAR>F3>FULL | 1357.5 | 3354.5 | all margins satisfied. Replay accepted (crossing error 0.011 s, fuel 0.08 kg, 73 ms). |
| 2 optimized, 40 kt wind | M0.785, TOD 105.6 NM, decel 4.3 NM, F1>F2>F3>GEAR>FULL | 1259.3 | 3163.4 | verified feasible, -7.2 % fuel, 191 rollouts, 9.1 s |
| 3 same schedule, wind set to 0 | as step 2 | 1154.1 | 2882.6 | **3 violations**: RTA -58.2 s (early at SYNB), gate altitude -3146 ft (high), gate speed -4.4 kt |
| 4 re-optimized, wind 0 | M0.740, TOD 114.6 NM, decel 15.1 NM, F1>F2>F3>GEAR>FULL | 1118.9 | 3068.9 | verified feasible, 206 rollouts, 19.1 s |

**Observations**
- The RTA binds in both winds. With the headwind, the root search moves Mach up to M0.785. Without it, the earliest-window bound drives Mach down to M0.74.
- With 40 kt less headwind, the same top-of-descent station leaves the aircraft about 3,100 ft high at the gate. The re-plan starts the descent 9 NM earlier.
- In step 2 the deceleration starts only 4.3 NM out. The descent arrives slow enough that the five configuration steps fit. Gate speed is 153.1 kt IAS, a 1.9 kt margin to 155 kt: the optimizer uses the window.
- Accepted candidates agree with independent replay within 0.012 s at crossings and 0.05 kg fuel, well inside the plan's 1 s / 0.1 % release gate.
