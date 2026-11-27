# Review 1 disposition

Review: [2026-11-28_codex_review_1.md](2026-11-28_codex_review_1.md) (Codex CLI, gpt-6.2-sol, reasoning xhigh, commit 87c2cf7). The user substituted Codex for the Gemini/Antigravity review.

Sprint scope: every High and Medium finding. The two Low findings are performance work and are scheduled for the performance pass (stage 8).

Status key:
- **Fixed** — code changed; the test named in the row exercises the fix.
- **Fixed, untested** — code changed; no dedicated regression test yet (residual risk).
- **Partly fixed** — part of the finding remains; the remainder is stated.

## High

| Finding | Status | Change | Evidence |
|---|---|---|---|
| A projected station can count as a fix passage or gate arrival | Fixed | Each crossing records where it happened and its miss distance: distance from the fix for passages and gates, cross-track at a fly-by bisector. A `passage.<leg>` margin checks it against the leg corridor or `GateSpec::passage_tolerance`. | `Crossings record where they happened and enforce the passage tolerance` |
| Replay can miss an entire violation or the final part of one | Partly fixed | The state before an event is recorded, so both sides of a discrete boundary are sampled. Interior search runs at quarter steps plus parabolic extrema. `ReplayReport` states its sampling `resolution` and a `verification_note` saying this is a sampled check, not an interval bound. **Remains:** a certified interval bound; an excursion shorter than the resolution can still be missed. | `A violation between nodes is found by replay extremum search` |
| Simultaneous events can fire after their preconditions have changed | Fixed, untested | Fired events are re-validated after each discrete transition. `settle()` processes newly enabled events at the same instant until the state is stable, both at initialization and after every event. | Covered only indirectly (actuator event-order tests). No coincident crossing/capture fixture yet. |
| A flap command can wait forever for a spoiler arrival that was never scheduled | Fixed | The flap waits only while the speedbrake is physically retracting. A commanded-but-unmoved extension is cancelled. After retraction the sequencer re-evaluates the flap permission. | `Speedbrake commanded and flap selected at the same instant…`, `Speed gate and spoiler/flap conflict…` |
| The RTA proof uses centreline station as a lower bound on distance flown | Fixed | `distance_lower_bound` subtracts corridor × swept angle on every curved segment. The start offset is included, only crossings up to the gate count, and a verified baseline that meets the window overrides the proof (`rta.proof_conflict`). | `Distance lower bound on a curved route…`, `Provably unreachable RTA uses a certified ground-speed bound` |
| The derived groundspeed cap is a sample maximum, not a bound | Fixed | `ground_speed_bound` is now certified for a plain column, per 100 m band. TAS is bounded from the band's lowest pressure and highest temperature, VMO is taken through every detent's calibration, and MMO is applied. The wind bound is the largest knot wind. A linear field or other weather model returns `nullopt`, and the proof is skipped unless the user supplies a cap. | Same test: the bound exceeds the flown maximum and is withheld for a linear field |
| The RTA Mach bisection cannot run | Fixed, untested | The search now brackets the signed crossing-time residual of one window (late vs early) between candidates with identical ordered crossings. It bisects Mach with the nearer end's stations held fixed, stops if the crossing sequence changes, then re-solves the descent at the root. All windows are checked on the final profile. | Not reached by the first-build fixtures (a fully feasible candidate exists). |
| The TOD and deceleration bisections can discard a feasible interior | Fixed, untested | `solve_descent` samples a 6 × 3 TOD × deceleration grid first; the route start is a legal TOD. Bisection runs only inside brackets the samples established (feasible next to infeasible), up to two distinct brackets. The estimate-centred monotone search is now only a fallback. | First-build and SGN-HAN optimizer tests pass; no disjoint-island fixture. |
| Replay can verify a different guidance law | Fixed | `replay()` takes the rollout settings (gains, durations) and changes only the numerics. The optimizer passes `&S.rollout`. | Optimizer tests |
| Coincident procedure joins drop mandatory restrictions | Fixed | `merge_restrictions` / `add_*_window`: windows in the same datum/setting or basis are intersected; different ones become separate checks; an empty intersection is a `plan.contradictory_restrictions` error. Used by the AIRAC builder and the route compiler. | `Coincident procedure joins keep and intersect both restrictions` |
| AIRAC airway expansion can invent a connection | Fixed | Block counts and endpoint connectivity are validated. Expansion follows the record direction; reversal requires `RouteRequest::allow_airway_reversal`. | `Route builder: airways…` (reversal refused, then allowed) |
| Unrecognized AIRAC restriction codes can become unrestricted legs | Fixed | Strict per-record field counts and code ranges. An unknown record or code fails the procedure explicitly. | `A window straddling the transition altitude…` (unknown code), `Procedure file parsing` |
| Persisted speed limits lose constraints when the speed bases differ | Fixed, untested | Persistent caps are kept per basis, with their source leg. Guidance converts each at the current state; a ground-speed cap goes through the wind triangle. Each cap has its own margin, `procedure.speed_persistence.<leg>`. | SGN-HAN run (IAS caps only) |
| An accepted IAS calibration can understate the indicated speed | Fixed | `ias_from_cas` inverts by bisection of the monotone map (identity fast path when uncalibrated). | `IAS from CAS inverts a steep calibration…` |

## Medium

| Finding | Status | Change | Evidence |
|---|---|---|---|
| Mach flap and gear permission use a buffer in the wrong unit | Fixed, untested | One basis-aware `permission_margin` serves both guard localization and command execution. | — |
| Already-active events can be missed at initialization | Fixed | An admissibility pass (`settle`) runs at t = 0. | `Zero usable fuel terminates at the start without negative fuel` |
| Adaptive integration can commit a rejected state | Fixed | Below a 1e-4 s step the run stops with `IntegrationFailure` and an `integration.step` error. A non-finite error estimate is always a rejection. A wall-clock limit (`SimSettings::max_wall_time`) was added for solver deadlines. | `Integration failure is reported, never committed` |
| QNH altitude uses a constant offset from pressure altitude | Fixed | QNH altitude follows the ISA law referenced to the setting. The inverse and the datum rate factor use it too. | `QNH altitude at a far-from-standard setting…` |
| A mixed-datum AIRAC altitude window is assigned one datum | Fixed | `altitude_windows_from_code` returns one window per datum when the bounds straddle the transition altitude. | `A window straddling the transition altitude keeps one datum per bound` |
| Spoiler lift loss is absent from the buffet check | Fixed, untested | The buffet load uses the wing coefficient including the spoiler increment. | — |
| Initial trim uses a different load balance from the RHS | Fixed, untested | Initial trim uses `required_load_factor(ctx, 0)`. | — |
| The analytic wind field's derivative is inconsistent with its sampled wind | Fixed | Linear field in the reference ENU frame mapped by GeographicLib `LocalCartesian` (`Mᵀ W`, `Mᵀ G M`, `Mᵀ rate`). It is the Earth-fixed derivative; the transport term rotates the full ground velocity. | `Linear wind field derivatives match finite differences away from the reference and across the dateline` |
| Drag management drops the demand during the last kilometre | Fixed, untested | Demand is the maximum over every upper window through the gate. Release happens on energy margin or a configuration interlock, with a separate small-denominator guard. | SGN-HAN run |
| RF geometry can start off the preceding fix and ignore the radius | Fixed | Radial tolerance at both joins, published-radius agreement, a sweep check, and a joint-gap check over the whole compiled route. | `RF published radius must agree…`, `RF leg uses its published centre…` |
| Segment hinting can make station jump at a route joint | Fixed, untested | Projection is clamped at kinks in the direction of motion and warm-started with `station_guess`. | Route continuity tests |
| Per-leg RNP from the AIRAC record is discarded | Fixed, untested | The source RNP sets the leg's corridor half-width; otherwise the procedure default applies. | — |
| An alternate runway's approach can be selected by name | Fixed, untested | Approach lookup matches the runway, rejects ambiguity and checks the transition/final join. | — |
| The optimizer can return a sequence outside its admissible set | Fixed | Seed, Phase B, replay ranking and the baseline fallback all use the admissible set. An inadmissible baseline is a reference only. | `Only admissible configuration sequences can be returned` |
| Replay agreement can pass with different crossing identities | Fixed | Ordered, one-to-one comparison of leg, fix and kind, and the candidate must be feasible. | Replay tests |
| The reported improvement can reverse in replay | Fixed | Selection uses replayed objectives. Differences within `tie_tolerance` (replay fuel tolerance + time cost × clock tolerance) are ties and keep the verified baseline. | `First build target: verified candidate…` (`replay_objective ≤ baseline_replay_objective`) |
| The wall-time budget excludes expensive work | Fixed | One deadline covers search, replay and the final rollout. Search stops at `1 - verification_reserve` of the budget. Every rollout and replay carries the remaining time as `max_wall_time`. Verification stops when one more replay does not fit and a verified result is already in hand. | `First build target…` (`wall_time ≤ time_budget`) |
| Some flagship tests provide weaker evidence than their names suggest | Partly fixed | Wind-only perturbation (automatic speedbrake off in both runs). The clock fixture simulates the 120 km crossing and checks the time against (a + h)/a × 600 s. The certified bound is tested. The fuel test was renamed and its tautology removed. **Remains:** SGN-HAN plausibility uses the prior; calibration against external observations needs data we do not have. | Tests named above |

## Low (deferred to the performance pass)

| Finding | Status |
|---|---|
| The optimizer repeats identical prefixes and duplicate schedules | Deferred: memoization and prefix checkpointing |
| Hot-path evaluation repeats work with the same inputs | Deferred: endpoint-derivative reuse (FSAL), scratch buffers |
