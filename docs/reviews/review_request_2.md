# Code review request 2 (paste into the reviewing agent)

You are reviewing **strangetide**, a C++20 library for 4D airliner trajectory prediction and fixed-route schedule optimization, in this repository.

**Read first:**
- `AGENTS.md`
- `docs/plans/1127_flight_trajectory_implementation_plan.md` and `docs/plans/1127_additional_constraints.md`
- `docs/implementation_status.md` and `docs/src/README.md` (feature map)
- the first review, [2026-11-28_codex_review_1.md](2026-11-28_codex_review_1.md), and its [disposition](2026-11-28_codex_review_1_disposition.md)

Then read the code in `include/strangetide/`, `src/` and `tests/`.

**What changed since review 1** (commit 87c2cf7, then 783eeaa and the uncommitted working tree):
- the review-1 fixes;
- partial trajectories:
  - start anywhere and in any phase; end at a fix or any position (`CompiledRoute::nearest`, `truncate_plan_at`);
  - automatic cruise level, TOD and deceleration (`plan_vertical_profile`, `solve_without_descent`);
  - climb constraints; FMS holds (HM/HF/HA/timed, flown level except HA);
  - minimal initial state with planned mass, fuel and flaps; turns sized from the predicted ground speed;
  - friendly input (`src/friendly.cpp`, `src/scenario.cpp`);
- additional constraints:
  - RTA, altitude and speed restrictions in the four FMS forms with tolerances;
  - CAS/Mach pairs that switch at the crossover altitude;
  - the 250 kt limit raised to Vmin clean + 10 kt;
  - speed persistence until cleared;
  - hard vs soft constraints with penalized slack, `UNABLE` reporting, and a two-pass optimizer with the `verified_with_slack` outcome.

Review for **correctness and threats to validity** (results that look right but are not), not style. In particular:

1. **New logic.** Can any of these make a violated constraint look satisfied, or a feasible schedule look infeasible?
   - Climb-ceiling capture and resume; hold level/exit logic; the HA floor.
   - `nearest` / truncation; datum inference; auto-flap; `plan_fuel`; predicted-speed turn sizing.
   - The CAS/Mach crossover; tolerance handling in margins and window intersection.
   - Soft-constraint flags, penalties and replay agreement; the two-pass optimizer.
2. **Review-1 fixes.** Are they complete and correct? Do any of them introduce new defects?
3. **Event handling, route geometry, AIRAC import, optimizer** as in review 1. Look especially for edge cases opened by partial runs: a start past the TOD, a start inside a hold, an end inside a transition, a route with no cruise.
4. **Tests.** Do they test what they claim, with tolerances that could hide errors?
5. **Performance (required section).** The optimizer runs hundreds of rollouts per solve: SGN-HAN takes 53 s and 306 rollouts after review 1. List concrete optimizations, ranked by expected speed-up, that keep results identical or within the replay tolerances. For each, name the code location and estimate the gain. Candidates to assess, and add your own:
   - prefix checkpointing of rollouts that share a climb/cruise prefix;
   - memoization of identical schedules;
   - FSAL / endpoint derivative reuse in RK4 and Dormand-Prince;
   - per-step allocations (events, margins, strings);
   - weather and air-data recomputation;
   - projection cost;
   - the replay cost;
   - search-structure changes (fewer grid points, early termination);
   - parallel rollouts.

**Output.** One finding per heading, each with:
- severity: critical / high / medium / low
- file:line
- what is wrong
- a concrete failure scenario
- a suggested fix

Then the ranked performance section. Write the review to `docs/reviews/<YYYY-MM-DD>_<reviewer>_review_2.md`, or print it as your final message if you cannot write files. Do not modify any other file.
