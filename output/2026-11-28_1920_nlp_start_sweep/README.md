# Batch 2026-11-28 19:20: NLP Start-Point Sweep (Before vs After)

Systematic start-point sweep across all 17 start kinds on every scenario in `data/scenarios/`, comparing the pre-fix baseline (`841a496`, 13 scenarios) against the final implementation on `feat/nlp-start-points` (`120d664`, 15 scenarios including `partial_short_hop` and `partial_climb_gate`).

## Commands

```bash
# Baseline (at commit 841a496, merged from 3 shards into before/)
bash agy/exp.sh start-sweep --out output/_scratch/before_fast ...
bash agy/exp.sh start-sweep --only sgn_han_b738 --out output/_scratch/before_sgnhan
bash agy/exp.sh start-sweep --only sgn_han_b738_gfs --out output/_scratch/before_gfs

# After (at commit 120d664, merged from 3 shards into after/)
bash agy/exp.sh start-sweep --only app_vvts_d07l_arc,constraints_forms,constraints_soft_altitude,constraints_soft_rta,legs_inline_friendly,partial_climb,partial_climb_gate,partial_descent,partial_hold,partial_short_hop,partial_two_points,sid_vvts_xoba1p,vvts_n500_baom1s --out output/_scratch/after_fast13
bash agy/exp.sh start-sweep --only sgn_han_b738 --max-wall 450 --out output/_scratch/after_sgnhan
bash agy/exp.sh start-sweep --only sgn_han_b738_gfs --max-wall 450 --out output/_scratch/after_gfs
```

## Files

- **Before (`841a496`, 13 scenarios, 221 slots):** [before/summary.md](before/summary.md), [before/results.json](before/results.json)
  - Verified: **106**, Unsupported: **0**, Unverified: **6**, Failed: **27**, Skipped: **82**
- **After (`120d664`, 15 scenarios, 255 slots):** [after/summary.md](after/summary.md), [after/results.json](after/results.json)
  - Verified: **154**, Unsupported: **5** (all `< 1 ms`, `slow >= 1 s: 0`), Unverified: **0**, Failed: **0**, Skipped: **96**
  - Original 13 scenarios only: **134** verified, **5** fast unsupported, **0** unverified, **0** failed (up from 106 verified, 6 unverified, 27 failed).
- **Per-scenario notes:** [scenarios/](scenarios/) (`<scenario>.md` for every scenario)
- **Full technical report:** [2026-11-28_gemini_nlp_start_points.md](../../docs/reviews/2026-11-28_gemini_nlp_start_points.md)

## Per-Scenario Catalog

| Scenario | End kind | Before (`841a496`) | After (`120d664`) | Skipped |
|---|---|---|---|---:|
| [app_vvts_d07l_arc](scenarios/app_vvts_d07l_arc.md) | Gate clean in descent | 7/7 verified | **7/7 verified** | 10 |
| [constraints_forms](scenarios/constraints_forms.md) | Gate in approach config | 11/11 verified | **11/11 verified** | 6 |
| [constraints_soft_altitude](scenarios/constraints_soft_altitude.md) | Gate in approach config | 9/10 verified, 1 unv | **10/10 verified** | 7 |
| [constraints_soft_rta](scenarios/constraints_soft_rta.md) | Gate in approach config | 10/11 verified, 1 unv | **11/11 verified** | 6 |
| [legs_inline_friendly](scenarios/legs_inline_friendly.md) | Gate in cruise | 4/9 verified, 5 fail | **9/9 verified** | 8 |
| [partial_climb](scenarios/partial_climb.md) | Gate in cruise | 4/9 verified, 5 fail | **9/9 verified** | 8 |
| [partial_climb_gate](scenarios/partial_climb_gate.md) | Gate in climb | *(new)* | **7/7 verified** | 10 |
| [partial_descent](scenarios/partial_descent.md) | Gate in approach config | 11/11 verified | **11/11 verified** | 6 |
| [partial_hold](scenarios/partial_hold.md) | Gate in approach config | 11/13 verified, 2 unv | **13/13 verified** | 4 |
| [partial_short_hop](scenarios/partial_short_hop.md) | Gate in approach config | *(new)* | **13/13 verified** | 4 |
| [partial_two_points](scenarios/partial_two_points.md) | Gate in cruise | 4/8 verified, 4 fail | **8/8 verified** | 9 |
| [sgn_han_b738](scenarios/sgn_han_b738.md) | Gate in approach config | 10/15 verified, 1 unv, 4 fail | **15/15 verified** | 2 |
| [sgn_han_b738_gfs](scenarios/sgn_han_b738_gfs.md) | Gate in approach config | 10/15 verified, 1 unv, 4 fail | **15/15 verified** | 2 |
| [sid_vvts_xoba1p](scenarios/sid_vvts_xoba1p.md) | Gate in cruise | 4/9 verified, 5 fail | **4/9 verified**, 5 unsup (`0.000 s`) | 8 |
| [vvts_n500_baom1s](scenarios/vvts_n500_baom1s.md) | Gate in approach config | 11/11 verified | **11/11 verified** | 6 |

## Coverage Matrix (Start Kind × End Kind)

Legend: `V` = Verified (improved or fallback kept), `U` = Unsupported (`< 1 s`, zero Ipopt runs), `UV` = Unverified, `F` = Failed, `—` = start kind does not occur on any scenario in that column.

### Before (`841a496`, 13 existing scenarios)

| Start kind | Approach config (8) | Clean descent (1) | Cruise (4) | Climb (0) | Total |
|---|---|---|---|---|---|
| `t0` | 6/8 V, 2 F | 1/1 V | 0/4 V, 4 F | — | 7/13 V, 6 F |
| `default` | 8/8 V | 1/1 V | 4/4 V | — | 13/13 V |
| `climb_25` | 0/2 V, 2 F | — | 0/4 V, 4 F | — | 0/6 V, 6 F |
| `climb_50` | 0/2 V, 2 F | — | 0/4 V, 4 F | — | 0/6 V, 6 F |
| `climb_75` | 0/2 V, 2 F | — | 0/4 V, 4 F | — | 0/6 V, 6 F |
| `cruise_capture` | 2/2 V | — | 3/4 V, 1 F | — | 5/6 V, 1 F |
| `mid_cruise` | 6/7 V, 1 UV | 1/1 V | 4/4 V | — | 11/12 V, 1 UV |
| `at_tod` | 8/8 V | 1/1 V | — | — | 9/9 V |
| `mid_descent` | 8/8 V | 1/1 V | — | — | 9/9 V |
| `at_restricted_fix` | 4/8 V, 4 UV | 1/1 V | 1/3 V, 2 F | — | 6/12 V, 4 UV, 2 F |
| `after_10k_capture` | 8/8 V | — | — | — | 8/8 V |
| `flap_transit` | 8/8 V | — | — | — | 8/8 V |
| `gear_transit` | 8/8 V | — | — | — | 8/8 V |
| `steady_config` | 8/8 V | — | — | — | 8/8 V |
| `in_hold` | 0/1 V, 1 UV | — | — | — | 0/1 V, 1 UV |
| `after_hold_exit` | 1/1 V | — | — | — | 1/1 V |
| `before_gate_60s` | 8/8 V | 1/1 V | 4/4 V | — | 13/13 V |
| **Total** | **83/97 V, 6 UV, 8 F** | **7/7 V** | **16/35 V, 19 F** | **—** | **106/139 V, 6 UV, 27 F** |

### After (`120d664`, all 15 scenarios)

| Start kind | Approach config (9) | Clean descent (1) | Cruise (4) | Climb (1) | Total |
|---|---|---|---|---|---|
| `t0` | 9/9 V | 1/1 V | 3/4 V, 1 U | 1/1 V | **14/15 V, 1 U** |
| `default` | 9/9 V | 1/1 V | 4/4 V | 1/1 V | **15/15 V** |
| `climb_25` | 3/3 V | — | 3/4 V, 1 U | 1/1 V | **7/8 V, 1 U** |
| `climb_50` | 3/3 V | — | 3/4 V, 1 U | 1/1 V | **7/8 V, 1 U** |
| `climb_75` | 3/3 V | — | 3/4 V, 1 U | 1/1 V | **7/8 V, 1 U** |
| `cruise_capture` | 2/2 V | — | 4/4 V | — | **6/6 V** |
| `mid_cruise` | 7/7 V | 1/1 V | 4/4 V | — | **12/12 V** |
| `at_tod` | 9/9 V | 1/1 V | — | — | **10/10 V** |
| `mid_descent` | 9/9 V | 1/1 V | — | — | **10/10 V** |
| `at_restricted_fix` | 9/9 V | 1/1 V | 2/3 V, 1 U | 1/1 V | **13/14 V, 1 U** |
| `after_10k_capture` | 9/9 V | — | — | — | **9/9 V** |
| `flap_transit` | 9/9 V | — | — | — | **9/9 V** |
| `gear_transit` | 9/9 V | — | — | — | **9/9 V** |
| `steady_config` | 9/9 V | — | — | — | **9/9 V** |
| `in_hold` | 1/1 V | — | — | — | **1/1 V** |
| `after_hold_exit` | 1/1 V | — | — | — | **1/1 V** |
| `before_gate_60s` | 9/9 V | 1/1 V | 4/4 V | 1/1 V | **15/15 V** |
| **Total** | **110/110 V** | **7/7 V** | **30/35 V, 5 U** | **7/7 V** | **154/159 V, 5 U** |

The only 5 `Unsupported` entries in the entire sweep are pre-`D102J` starts on `sid_vvts_xoba1p` (`t0`, `at_restricted_fix`, `climb_25`, `climb_50`, `climb_75`), where shrunk 80%-radius SID turns (`plan.transition_radius`) require `24.87–35.69°` bank on the fixed centreline even at minimum clean operating speed (`Vmin + 5 kt`), exceeding the NLP's `24.5°` / `25°` bank ceiling (the native 3D rollout flies them at ~20° bank by using `0.735 NM` of the `1 NM` corridor). All 5 reject fail-fast in `0.000 s` with `nlp.spec.unsupported_start` and return the verified native fallback.
