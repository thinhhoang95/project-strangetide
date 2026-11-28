# Batch 2026-11-28 16:00: NLP start points outside the scenario matrix

Probe of where the NLP can take over from the native optimum. The 13-scenario matrix ([2026-11-28_1414_nlp_matrix_fixes](../2026-11-28_1414_nlp_matrix_fixes/README.md)) always starts the NLP at t = 0 in cruise or descent, or at the native top of climb, and ends at the gate. Here `strangetide.nlp.refine(..., start_time=t0, refine_rounds=1, max_wall_time=150)` starts it elsewhere along the same native trajectory ([probe.py](probe.py), main 3455d09, MinGW + CasADi + Python build; raw results in [probe_results.json](probe_results.json)).

| Scenario | Start | Native state at t0 | Outcome | Ipopt it | Wall s |
|---|---|---|---|---|---|
| sid_vvts_xoba1p | mid-climb, t = 60 s | 4,632 ft, climbing | **Failed** (Infeasible_Problem_Detected) | 147 | 17.0 |
| legs_inline_friendly | mid-climb, t = 120 s | 9,586 ft, climbing | **Failed** (Infeasible_Problem_Detected) | 110 | 27.7 |
| partial_climb | mid-climb, FL200 | 20,016 ft, climbing | **Failed** (Infeasible_Problem_Detected) | 52 | 8.5 |
| constraints_forms | mid-cruise, t = 600 s | FL350 cruise | verified, improved | 12 | 42.7 |
| vvts_n500_baom1s | exactly at TOD | FL350 | verified, improved | 5 | 43.9 |
| vvts_n500_baom1s | mid-descent, TOD + 120 s | 31,813 ft, VNAV PATH | verified, improved | 6 | 30.6 |
| vvts_n500_baom1s | below 10,000 ft, clean | 8,964 ft | verified, improved | 8 | 13.4 |
| vvts_n500_baom1s | mid-approach, 10 s after the first flap step | 6,404 ft, flap 1 | verified, improved | 33 | 5.7 |
| partial_hold | inside the hold, first passage + 60 s | 14,970 ft, altitude hold | **Unverified** (replay: `procedure.hold_speed` violated) | 12 | 61.1 |

## Findings

- **No climb phase.** `derive_arrival_spec` (src/nlp/phases.cpp) builds cruise -> holds -> descent -> 10,000 ft capture -> configuration -> gate, and starts in cruise mode unless TOD is already behind; every cruise phase is level at the cruise pressure altitude. A start below the cruise level while climbing is infeasible by construction, and Ipopt spends 8-28 s proving it. The same structure rules out a flight that climbs and descends without a cruise level (short hops) and a gate that is reached in climb (an end mid-climb or at a SID fix before the cruise level).
- **Starting inside a hold fails replay** on the hold speed: a bug in the phase derivation or the hold-speed cap for a start after the hold entry.
- **Everything from cruise onward works:** mid-cruise, at TOD, mid-descent, below 10,000 ft and with flaps already extended are all replay-verified and better than native.
- Not probed yet: a start during a flap/gear transit, at a restricted fix crossing, after the last hold, in the last minute before the gate; two holds; ends at a descent fix with no configuration other than app_vvts_d07l_arc.
