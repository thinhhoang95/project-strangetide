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
