# Review 3 disposition

Review: [2026-11-28_gemini_review_3.md](2026-11-28_gemini_review_3.md). It was produced by Gemini 4 Neon XHigh through the Antigravity CLI (`agy`), as a read-only review of commit 3cbbba1, using the brief in [review_request_3.md](review_request_3.md). The review skipped the CasADi/Ipopt NLP module, which was still being written; that module is reviewed separately.

Every finding was checked against the code before any change.
- **Verdicts:** CONFIRMED, PARTLY (part of it holds), or FALSE POSITIVE.
- **Scope:** every confirmed critical, high or medium finding is fixed with a regression test; lows are optional.

## 4. Warm start and restarts (commit 1e4f905)

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 4.1 initial state, TOD estimate, datum conversions and auto-flap sample the weather at the epoch, not at epoch + elapsed; JSON objective time term | critical | CONFIRMED (7 call sites) | weather at `epoch + initial.elapsed` in `h_ell_for_altitude`, `make_initial_state`, `estimate_tod_station`, `pressure_altitude_of`, `auto_flap_detent`; start log at the start time; `Trajectory::t_start`; JSON `time_s = t_end - t_start` | "An initial state with elapsed time samples the weather at its own time": two-time gridded weather, pressure altitude within 1 ft at 0, 3600, 7200 s |
| 4.2.1 speedbrake out at a restart never retracts | critical | CONFIRMED | at the start, a speedbrake is managed drag (descending, automatic speedbrake) or retracted | "A speedbrake out at the start is retracted or managed, never stuck" |
| 4.2.2 a mid-descent restart can climb back to cruise | critical | CONFIRMED | `InitialState::descending`, set by `restart_problem` from the previous TOD event | "A restart mid-descent keeps descending...": no sample above the restart altitude |
| 4.2.3 restart inside a hold takes the first lap | critical | CONFIRMED | `InitialState::station_hint` (the sample's station), used when its projection is as close as the nearest one | covered through `station_hint` in the mid-descent restart; a multi-lap restart test is still open |
| 4.2.4 persisting caps rebuilt from the new route's crossings | critical | PARTLY: right when the route is unchanged behind the restart (an in-flight re-plan); wrong only when the part already flown is edited | documented as a limitation | - |
| 4.2.5 `t_restart` after the previous end accepted | critical | CONFIRMED | refused (`restart.time`) | same test |
| 4.3 splice: prefix violations after the split, soft penalty/UNABLE, sample fuel, paths, counters | high | CONFIRMED (counters are by design: the work of both runs, now documented) | fuel continuous; penalty and UNABLE recomputed over the whole flight (`soft` argument); only paths built before the split; a violated prefix minimum after the split kept with a warning | fuel monotonic across the split, paths chronological, final fuel consistent |
| 4.4.1 cold fallback after a final outcome; budget | high | CONFIRMED | no fallback after `invalid_input` / `demonstrably_unreachable`; local pass capped at half the budget when a fallback may follow | invalid problem: `warm_start == "local"` |
| 4.4.2 half of the Mach half-width; Mach before descent CAS in path mode | high | CONFIRMED (other sequences are by design: a warm start keeps its sequence; the cold fallback and a cold run remain) | full half-width with step-out while the objective improves; the warm RTA block now runs after the path-mode descent-CAS lever | warm RTA test (secant path) |
| 4.4.3 warm parameters overwritten by the baseline | high | CONFIRMED | the warm schedule is the template (`params_for`, mode) | warm tests |
| 4.4.4 baseline bypasses the decision bounds | high | CONFIRMED (also for cold runs) | a baseline outside the Mach / descent-CAS bounds is a reference only | existing suite |
| 4.4.5 replay pruning against the winner without the tie | high | CONFIRMED (dated from review 2) | prune on `objective - tie >= J_win` | existing suite |
| 4.5 remap with added/removed descents; negative estimate | medium | CONFIRMED | TOD/decel added or cleared with `descent_required` / `configuration_required`; `distance_to_gate` counts stations before the start | remap test |
| 5.4 test gaps | high | CONFIRMED | four new test cases above | 145 cases pass |

## 2. VNAV (commit a556a3e, branch fix/vnav-review3)

| Finding | Severity | Verdict | Fix | Test (`[vnav][review3]`) |
|---|---|---|---|---|
| 2.1.1 intermediate "at or below" with an unconstrained end ignored | high | CONFIRMED (the claimed 15,000 ft bust is overstated: the climb-ceiling hold descended, then climbed back) | such a window builds a path ending level at the lowest pin; while still climbing, a window at or above the present altitude stays a climb constraint (`PathBuildContext::present_altitude`); the optimizer's `path_descent_required` uses the same rule | intermediate restriction with an unconstrained end |
| 2.1.2 overlapping tolerant AT windows dropped | high | CONFIRMED | pinned at the centre of the overlap; disjoint windows still dropped, with a note | overlapping tolerant AT windows |
| 2.1.3 upstream ceiling below the end breaks station order | high | CONFIRMED | flown level at the end altitude, with a note | ceiling upstream below the end |
| 2.2 floor capture traps a capture from above | high | CONFIRMED (about 1.6 NM at default gains) | no `DescentCapture` while capturing a valid path in path mode | capture from above |
| 2.3 path-mode RTA search tries one Mach | high | CONFIRMED (SearchExhausted reproduced) | the descent CAS is bracketed at every Mach (smallest residual first), then Mach is bisected at the helpful descent-CAS bound; a hit must meet everything else | gate RTA reachable only at another Mach (`mach_grid` 3) |
| 2.4 exit/capture chatter, hidden deviation | medium | CONFIRMED (65 mode changes at one instant; a 375 ft deviation reported as 71 ft) | capture band at most 0.75 × the exit band; a recapture after an exit is not a capture transient; censoring lasts at most 120 s | soft path gain (fails if either half is reverted) |
| 2.5.1 `skipped_time` on restarts | medium | CONFIRMED (6857 s instead of 3257 s) | counted from `initial.elapsed` | prefix cache |
| 2.5.2 stale `samples[].path_altitude` | medium | FALSE POSITIVE in practice (family members share the cruise prefix) | samples refreshed in `resume_with` anyway | prefix cache |
| 2.5.3 family key splits above the climb CAS | medium | CONFIRMED | the cap is ignored when the cruise Mach never reaches the climb CAS (bit-identical) | prefix cache (1 miss, 3 prefix hits) |
| 2.6 frozen height on level steps; `config_at` CAS | low | CONFIRMED | height re-solved on tilted isobaric surfaces; the TAS deceleration converted to CAS | existing suite |
| 5.2 test gaps | high | addressed (the FL/QNH/MSL test passed before the fixes) | 8 new cases, including QNH 970 hPa across the transition altitude | 149 cases on the branch |

Changed results (`output/2026-11-28_0800_vnav_review3`): speed mode identical everywhere.
- `partial_descent` in path mode: 1296.6 → 1295.5 kg, from the `config_at` fix.
- `constraints_soft_rta`: the same answer, in 144 rollouts instead of 136.
- More prefix reuse with identical results: SGN-HAN resumes 61 rollouts instead of 49.
- The warm-start batch is unchanged.

## 1. Weather (commit 75cc8bd, branch fix/weather-review3)

Every regression test was checked by reverting its fix: 18 of 19 reversions fail their test. The 19th, the 32-bit group-width limit, is also caught by a second guard in the bit reader.

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 1.1 `ival1`/`ival2` signed; no width limits | critical | PARTLY: NCEP g2c and ecCodes read the first values unsigned and only the minimum signed. NCEP encoders leave the sign bit clear, so on NCEP data both readings agree, which is why the real GFS sample stays bit-exact. The missing width limits are CONFIRMED | first values read unsigned; extra descriptors over 4 octets unsupported; group width/length fields over 32 bits corrupt | exact 5.2/5.3 round trips (orders 1 and 2) with first values ≥ 32768; width rejection |
| 1.2 `nbits == 0` short-circuit for 5.2/5.3 | critical | CONFIRMED (the claim about the missing-value code at `nbits == 0` is a FALSE POSITIVE: g2c and ecCodes do the same) | the constant shortcut is limited to 5.0/5.42; NG = 0 is a constant field; zero values return early | single-group round trips, NG = 0, all points bit-mapped out |
| 1.3 second surface ignored; missing scale, NaN keys | high | CONFIRMED (whether the scaled value is signed is PARTLY: g2c signed, ecCodes unsigned; irrelevant for pressure levels) | `level_type2`/`level2`; a missing scale gives NaN; layers and NaN/non-positive levels ignored by the gridded build, with warnings | layer listed before its real level; scaled, negative and missing scales |
| 1.4 Lo1 = Lo2 grids, wind orientation, La1/La2 | high | items 1, 2, 4 CONFIRMED; item 3 FALSE POSITIVE (the grid's +i/+j are east/north whatever the scanning direction) | the repeated column is dropped so the grid wraps; a row direction that contradicts La1/La2 is refused | Lo1 = Lo2 with spacing given and derived; crop across 0°; contradicting rows |
| 1.5 bit-map 254/predefined/truncated; signed CCSDS | high | CONFIRMED | 254 reuses the message's last bit-map (an error without one); predefined bit-maps skip the field; a short bit-map is an error; signed CCSDS samples are sign-extended | the four bit-map cases; exact CCSDS round trips at 7–32 bits, both byte orders, 3- and 4-byte samples, signed (libaec's encoder linked into the tests only) |
| 1.6 partial or mixed vertical velocity; T ≤ 0 | high | CONFIRMED | vertical velocity chosen per time and level, used only with full coverage (otherwise zero everywhere, with a warning); non-positive temperatures refused | mixed `wz`/`w`, one level missing, T = 0 |
| 1.7 +15 K allowance in the ground-speed bound | high | CONFIRMED (counter-example: a 500–100 hPa grid, a Mach-limited aircraft near sea level) | `max_temperature_above(-1000 m)` includes the warming below each column's lowest level | bound vs every sample down to −1000 m; bound vs the fastest ground speed of a GFS flight |
| 1.8 coverage only at the epoch; crop before resolution; steady grids clamped | medium | CONFIRMED | one rollout after full parsing checks the predicted path and arrival under the "outside" policy; a single-time grid is not counted as clamped in time | a late departure refused by default and only warned with "clamp"; steady grid |
| 5.1 test gaps | high | CONFIRMED | 15 new cases (also scan modes 0x10/0x20, extrapolation, a 0.1 % hydrostatic check) | — |
| (found while fixing) the "heights must rise" check ran before the grid size was set, so it only checked row 0 of the first time | — | real bug | the grid is set first | a bad column in the last row of the second time |

- The GFS 5.3 cross-check is now held to 5e-5 K (it was 0.02 K).
- Performance rank 3 item 2: the per-layer constants gave no measurable gain and cost about 40 % more memory on a global grid. Only the free layer-index hint was kept (bit-identical).
- Experiments: byte-identical apart from wall times (none of the flights has an RTA).

## 3. ARINC 424 path terminators (commit a63ad93, branch fix/legs-review3)

11 of the 12 new test cases fail on the base commit 3cbbba1. The Dubins closure case passes there too, because that error was only centimetres.

| Finding | Severity | Verdict | Fix | Test (`[review3]`) |
|---|---|---|---|---|
| 3.1 FC after a turn ends at a point computed from the fix (the leg kinks) | high | CONFIRMED | the remaining along-course distance is flown on the course after the turn | FC after 90° and 180° fly-over turns |
| 3.2 PI course reversal: wrong side, sideways displacement counted as outbound, intercept past the fix, stale heading | high | CONFIRMED (all four) | turns toward the protected side, with a 45° return when displaced; outbound measured along the course; inbound intercept required before the fix; geodesic end azimuth | PI from 0/90/180/270° arrivals |
| 3.3.1 terminations resolved at the provisional 50 % fuel | high | CONFIRMED | resolved at a provisional planned fuel, re-checked after the final `plan_fuel` (up to 3 more rollouts) | planned-fuel departure |
| 3.3.2 `leg.termination` one-sided | high | CONFIRMED | `tolerance - |offset|`; the alert says before or after | a start 1000 ft higher ends early and now fails |
| 3.3.3 non-convergence only warned | high | PARTLY (warning plus a hard margin in flight already existed) | also re-checked at the final fuel | same |
| 3.4.1 published turn direction ignored on TF / aligned CF | high | CONFIRMED | flown the long way as a fly-over when it opposes the shorter turn by more than 10° (`plan.published_turn`) | TF/CF with a published right turn |
| 3.4.2 CI/VI intercept past the CF fix | high | CONFIRMED | the intercept ends early with room for the turn, and the CF joins its course (`plan.intercept_past_fix`) | VI past the CF fix |
| 3.4.3 near-station radials and grazing DME roots missed | high | CONFIRMED (edge cases) | analytic seed refined on the ellipsoid; the 0.1 NM march only as a fallback | stations between march samples |
| 3.5.1 fix role dropped on DF/RF/AF/FA | high | PARTLY (only RF records carry a role, field 14: 208 FINAL RF legs, 3 MAPts) | RF role read | RF MAPt; every layout parses |
| 3.5.2 co-located DME shadows the VOR; far VOR | high | CONFIRMED | a VOR within 1 NM wins; warning when the nearest VOR is over 100 NM away, or there is none | same |
| 3.5.3 inline fix without a position at (0, 0) | high | CONFIRMED | looked up earlier on the route, else `schema.position` | inline/magnetic case |
| 3.5.4 magnetic vs true in scenario JSON | high | CONFIRMED | hold inbound course and initial heading follow the declared variation; "T"/"M" suffixes honoured | same |
| 3.5.5 AF, PI and course-with-manual not inferred | high | CONFIRMED | inferred from their keys | same |
| 3.6.1 merged short CF/DF breaks the following hold | medium | CONFIRMED | the hold is placed where the route arrives (`plan.hold_fix_moved`) | merged CF/DF and hold |
| 3.6.2 AF sweep check; misleading join error | medium | CONFIRMED | degenerate-sweep check; `plan.af_join` / `plan.turn_tangent` | AF after a hold, a left arc, CI onto an arc |
| 3.6.3 Dubins final arc; no heading check at joints | medium | PARTLY (closure error of centimetres) | heading-continuity warning `plan.heading_jump` | Dubins closure |
| 3.7 short heading legs skipped; banking bias | medium | CONFIRMED | drift sampled only with bank under 2° and before the next turn begins; otherwise `leg.heading_unmeasured` | short heading leg |
| 5.3 test gaps | medium | CONFIRMED | 12 new cases; `airac_mini` extended with SID VA/VM, FD, CD, CR, VR, AF, PI, FM, VM, and an RF MAPt | — |
| performance rank 7 | — | done | resolution rollouts after the first stop 120 s after the last conditional leg; analytic roots | no measurable speed-up |

Changed results (`output/2026-11-28_0815_legs_review3`):
- sid_vvts_xoba1p: 664.2 → 664.0 s and 814.3 → 814.2 kg.
- legs_inline_friendly: 1068.3 → 1068.2 s and 952.9 → 952.8 kg.
- Sampled sweep (500 airports): 97.0 % → 97.2 % compile; no case newly fails.
- The sweep's new warnings are real. `airac.magnetic_variation` fires 352 times; for example NZWD was taking its variation from a VOR 1,895 NM away.
- Open (pre-existing, outside these findings): a hold at a plan's first fix has no transition onto the first leg (`plan.heading_jump` fires 38 times in the sweep).

## 5. CasADi/Ipopt NLP

Reviewed separately: [review](2026-11-28_gemini_review_3_nlp.md), [disposition](2026-11-28_review_3_nlp_disposition.md) (commit d74f8e7), and the [Codex consult](2026-11-28_codex_nlp_consult.md) on what the NLP still needs.
