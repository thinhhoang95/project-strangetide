# Code review request 3 (paste into the reviewing agent)

You are reviewing **strangetide**, a C++20 library for 4D airliner trajectory prediction and fixed-route schedule optimization, in this repository. **This is a read-only review: do not modify, create or delete any file.** Print the whole review as your final answer.

**Read first:**
- `AGENTS.md`
- `docs/plans/1127_flight_trajectory_implementation_plan.md` and `docs/plans/1127_additional_constraints.md`
- `docs/implementation_status.md` and `docs/src/README.md` (the feature map, one page per source file)
- review 2 and its disposition: `docs/reviews/2026-11-28_codex_review_2.md`, `docs/reviews/2026-11-28_gemini_review_2.md`, `docs/reviews/2026-11-28_review_2_disposition.md`

Then read the code in `include/strangetide/`, `src/`, `tests/` and `tools/nlp/`.

**What is new since review 2** (commit 2662ec5):
- **Gridded forecast weather.**
  - `src/grib2.cpp`: GRIB2 decoding with simple, complex, complex + spatial-differencing and CCSDS (libaec) packing, plus bit-maps, scanning modes and cropping.
  - `src/gridded_weather.cpp`: isobaric columns with hypsometric pressure, bilinear and time interpolation with wind derivatives, omega → w, edge clamping.
  - `src/scenario.cpp`: `weather.grib`, auto-crop and coverage checks; the certified ground-speed bound in `src/optimizer.cpp`.
- **Geometric-path VNAV** (`src/vnav.cpp`; `VerticalMode::Path` in `src/guidance.cpp`; `src/simulator.cpp`), now the default descent mode.
  - A backward path builder: idle, deceleration and geometric segments, pinned restrictions, final-approach angle.
  - Path tracking, captures from above and below, path rebuilds.
  - The path-mode optimizer: Mach, descent CAS and sequence.
- **The remaining ARINC 424 leg types** (CF, DF, FA, FC, FD, FM, CA, CD, CI, CR, VA, VD, VI, VM, VR, AF, PI): AIRAC parsing and SIDs, the route compiler, conditional (performance- and wind-dependent) terminations resolved by prediction, magnetic variation.
- **Native optimizer warm start** (`src/optimizer.cpp`): `remap_schedule`, `WarmStart` local search with cold fallback, `restart_problem` with `InitialState::elapsed`, `splice_trajectory`, and the `replan` CLI.
- **CasADi/Ipopt multiphase NLP with warm start** (optional, MinGW-only build): see `docs/milestone5_setup.md` and `docs/src/` for its files.

Review for **correctness and threats to validity** (results that look right but are not), not style. In particular:

1. **Weather.** Decoding errors that still produce plausible numbers:
   - bit order, sign-and-magnitude fields, group lengths, spatial differencing with missing values, CCSDS sample width/byte order, scanning modes;
   - pressure interpolation and the extrapolation below and above the levels;
   - wind-derivative consistency (the dynamics use the material derivative);
   - the antimeridian, crop edges, time clamping;
   - the ground-speed bound's validity.
2. **VNAV.** Datum handling (FL vs QNH vs MSL) along the path:
   - segments across the transition altitude, pinned restrictions and AT windows;
   - path rebuilds, and captures that could chatter or skip a restriction;
   - the optimizer's path mode: RTA levers, cache family keys that could reuse a prefix that is not identical.
3. **Leg types.**
   - Field mapping per leg type, and true vs magnetic courses;
   - the geometry of each terminator (intercepts, DME arcs, procedure turns, course to radial/DME);
   - conditional terminations: convergence, and the `leg.termination` margin;
   - continuity and tangency at joints; SID start states.
4. **Warm start and restarts.**
   - Can `remap_schedule` or the local search return a schedule that was not verified, or miss a better verified one the cold search would find?
   - Is the `complete` / fallback logic right?
   - `InitialState::elapsed`: places that still assume t0 = 0.
   - Restart state fidelity (actuators, guidance mode, persisting caps), and splice accounting.
5. **NLP.**
   - Agreement of its model with the native model;
   - scaling and smoothness;
   - warm-start splicing of primal and dual variables when phases change;
   - acceptance: an unverified iterate must never be reported as a solution.
6. **Tests.** Do they test what they claim, with tolerances that could hide errors? Which important behaviours are untested?
7. **Performance (required section).** List concrete optimizations, ranked by expected speed-up, that keep results identical or within the replay tolerances. For each, name the code location and estimate the gain. Cover the weather sampling, the VNAV path builds, the leg prediction iterations, the warm start, and the remaining items from review 2: parallel rollouts, FSAL, per-step allocations, replay dense output.

**Output.** One finding per heading, each with:
- **severity:** critical / high / medium / low;
- **file:line;**
- what is wrong;
- a concrete failure scenario;
- a suggested fix.

Then the ranked performance section. Print the review as your final message; do not write any file.
