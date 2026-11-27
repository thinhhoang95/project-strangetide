# Review 2 disposition (Codex and Gemini)

Two independent read-only reviews used [review_request_2.md](review_request_2.md), each asking for correctness findings and ranked performance optimizations:
- [Codex CLI, gpt-6.2-sol xhigh](2026-11-28_codex_review_2.md): 9 High, 18 Medium;
- [Antigravity, Gemini 4 Neon High](2026-11-28_gemini_review_2.md): 2 Critical, 8 High, 12 Medium, 1 Low.

Most findings overlap, so this table merges them. Sprint scope: every Critical, High and Medium finding.

Status key:
- **Fixed:** code changed and a test pins it. The tests are in `tests/test_review2.cpp` (tag `[review2]`) unless another test is named.
- **Fixed, untested:** code changed, no dedicated test.
- **Partly fixed:** part of the finding remains, stated in the row.

## Correctness

| Finding (source) | Status | Change |
|---|---|---|
| Partial start drops persisting speed limits (Codex H) | Fixed | Crossings behind the start are not evaluated, but their persistence and clearance effects are applied at initialization. |
| Persisted CAS/Mach caps lose a branch or mix units (Codex H, Gemini C) | Fixed | A cap is dropped only when another in the same basis dominates both branches. A margin that changes unit becomes its own record `<id> [Mach]`, with its own tolerance. |
| RTA proof counts skippable hold laps; kinks; tolerance (Codex H, Gemini C) | Fixed | Laps between the first and last passage of a timed or HA hold are excluded from the bound as whole intervals. Kinked joints subtract corridor × turn. The tolerance is max(0.05 s, the window's), as in the margin check. |
| HA exit test disagrees with the constraint check (Codex H, Gemini H) | Fixed | One predicate covers every window of the HA leg, with each margin's tolerance. The HA target is 20 ft inside the bound. Reaching the lap limit unmet records a hard `hold.termination.<leg>` failure. |
| Replay discards margins activated inside a step (Codex H, Gemini H) | Partly fixed | Every interior sample is recorded, including margins inactive at the left end. **Remains:** replay is a sampled check, not an interval bound (stated in `verification_note`). |
| Replay accepts a new soft miss; outcome from the coarse rollout (Codex H, Gemini H) | Fixed, untested | Soft margins are compared over the union of ids; met vs missed must agree; units must match. `verified_with_slack` and `unable` come from the replayed trajectory. |
| Coordinate end erases a fix's restrictions; geographic gate (Codex H) | Fixed | A point within 50 m (along the route) of a fix ends at that fix and keeps its restrictions. A snap is now a warning that gives the distance. An explicit gate passage tolerance is measured as distance from the fix, even at a fly-by. |
| Window joins reject feasible AT pairs; RTA tolerance; overwrite (Codex H, Gemini M) | Fixed | Windows with a tolerance stay separate checks, and a join fails only if their effective intervals do not overlap. RTAs intersect effective intervals (`add_time_window`). A root-level RTA intersects an inline one instead of overwriting it. |
| CAS/Mach parser: basis and tolerance (Codex H, Gemini H/M) | Fixed (`[constraints]`) | Pair knots are CAS; a non-CAS pair is rejected. The Mach tolerance applies only to AT. Pair bounds must be ordered. `crossover_pressure` is guarded against M ≤ 0. |
| Start inside a hold; hold hidden after a merged IF (Codex M, Gemini M) | Fixed | A start inside a pattern enters the hold (`initial.in_hold`; the lap is the nearest occurrence). A hold is found from the next route crossing, not leg + 1. |
| Upcoming HA levels the aircraft early (Codex M) | Fixed, untested | An HA window is a target only inside its own pattern (`enter_hold`): climb or descend to it, then resume at the exit. It is no longer a floor before the pattern. |
| Climb ceilings bypassed at start and resume (Codex M) | Fixed | `climb_or_cruise` resolves the active climb constraint at the start, at a hold exit and after a constraint. |
| Automatic TOD ignores terminal-leg restrictions (Codex M, Gemini H) | Fixed | Descent is needed if the end fix's own windows or the gate window are below cruise. The estimate uses the end target in pressure altitude, skips restrictions behind the start, and steps over level holds (Gemini H). `solve_without_descent` keeps an explicit TOD as a candidate. |
| Lower speed bounds never targeted (Codex M) | Fixed | Approaching a restriction with a minimum speed (within 20 NM), guidance aims 1 kt inside it, capped by the maxima in force without tracking buffers. |
| Partial ends inherit landing checks (Codex M) | Fixed | `GateSpec::landing` gates the MLW check. From JSON, landing and speedbrake checks apply when the end requires a configuration, unless stated (`landing`, `speedbrake_retracted`). |
| Fuel plan returns a starving guess (Codex M, Gemini M) | Fixed, untested | `plan_fuel` retries fuel-limited runs at capacity and converges. It reports insufficient capacity or a failed baseline (`initial.fuel_plan`). |
| Auto-flap at a provisional mass; FULL fallback (Codex M, Gemini M) | Fixed | The fallback is the cleanest detent with a feasible initial state (−1 → error if none). The choice is redone after fuel planning. |
| Predicted turn sizing can't tighten; 260 kt floor (Codex M, Gemini M) | Fixed, untested | Sizing goes both ways (floor 120 kt). If the first compile fails, it is retried at 200/160/130 kt. A failing re-size keeps the first sizing, with a warning. |
| `nearest` returns stations off the route (Codex M, Gemini M) | Fixed | Each finite segment is projected independently and clamped; the station, point and distance agree. |
| AIRAC joins widen containment / lose actions; RNP; join coordinates (Codex M, Gemini M) | Fixed (corridor and actions tested) | A join keeps the tighter corridor and either leg's speed clearance or persistence. A malformed non-blank RNP field is a leg problem. The approach transition and final must join within 50 m as well as by name. |
| Friendly inputs change datums; speed-limit datum (Codex M, Gemini M) | Fixed | A bare range bound takes the unit and datum words of the second bound but never an FL datum. The `speed_limit.below` altitude is converted to QNH (FL accepted; MSL/ELL rejected). |
| Friendly: metre ranges, bare speed range crash, lenient time (Gemini M) | Fixed | |
| Descent search discards RTA-feasible grid points (Codex M) | Fixed, untested | Fully feasible grid points (best six) are kept as replay candidates. |
| Descent search walks away from the best grid point (Gemini H) | Fixed, untested | Every flown point (grid cells, walk steps, bisection results) is a candidate; the objective decides. |
| RTA bisection invalid bracket; zero-tolerance root; owning crossing (Codex M, Gemini M) | Fixed, untested | Both ends are re-flown with the same fixed stations before bisecting. The residual includes the 0.05 s floor, and it is measured at the leg's last crossing (a hold's exit passage). |
| Relaxed pass prefers slack over a zero-slack schedule (Codex M) | Fixed, untested | Replay ranking and selection order schedules by class first (all met before slack), then by objective, including against the baseline. |
| Replay pruning skips better objectives; penalty uncertainty (Codex M, Gemini M) | Fixed, untested | Prune within a class only when the rollout objective ≥ the incumbent's replayed objective. Candidates with slack are never pruned on objective. |
| Wall-time budget excludes the final rollout (Codex M) | Fixed, untested | One absolute deadline covers both passes; pass 2 is skipped if no time remains. The output rollout gets the remaining time and falls back to the verified search rollout. Rollout floors drop from 0.5 s to 0.05 s. |
| Guidance ignores deployed VFE/VLE; low cruise runs to VMO (Gemini H) | Fixed | The speed target is capped by the deployed flap's VFE and the VLE. Below the crossover, cruise follows max(climb CAS, descent CAS). |
| Partial start with flaps out retracts them (Gemini M) | Fixed | The sequencer passes over steps the configuration already satisfies. |
| Datum switch mixes altitudes; capture band setting (Gemini M) | Fixed, untested | The held altitude is measured in the new floor's datum. `capture_band` uses the floor's altimeter setting. |
| Regression fixtures miss their boundaries (Codex M, Gemini M) | Partly fixed | Added `[review2]`, `[constraints]` and `[performance]` tests. **Remains:** a same-sign excursion visible only inside a step; a continuous climb through a crossover with nonzero IAS calibration. |
| Fuel-flow out-of-domain clamping not reported (Gemini L) | Deferred | Low severity, outside the sprint scope. |

## Performance

Both reviews rank the same top items. Implemented:

| Optimization | Status | Effect |
|---|---|---|
| Prefix checkpointing of shared climb/cruise prefixes (both #2) | **Done** (`RolloutCache`) | Identical results (`tests/test_performance.cpp`). SGN-HAN 53 s → 5.7 s; the full test suite 2 min 42 s → 29 s. |
| Exact schedule memoization (Codex #5, Gemini #4) | **Done** (inside `RolloutCache`) | 130–220 repeats per solve served from the cache. |
| Projection cost (Gemini #3, Codex #4) | **Partly done** | The azimuth comes from the projection iteration (one geodesic position call fewer). The seed is extrapolated from the last committed step (one Newton iteration fewer). Changes are within the 0.1 mm convergence. |
| Parallel rollouts (both #1) | Deferred | Needs a thread-safe cache (per-worker caches) and deterministic merge order; not started. |
| FSAL / endpoint reuse (both #3/#6) | Deferred | Requires invalidation on every discrete change. |
| Per-step allocations, weather/air-data reuse, replay dense output, bracket dedup (rest) | Deferred | Each is a few percent of the remaining solve time. |
