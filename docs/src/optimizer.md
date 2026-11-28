# optimizer

- `optimize` runs, in one wall-time budget (search stops at `1 - verification_reserve` of it):
  1. Baseline rollout and replay; the replay time sets the verification cost estimate.
  2. RTA unreachability proof, only with a certified ground-speed cap. A verified baseline that meets the window overrides it (`rta.proof_conflict`).
  3. Mach grid with an admissible seed sequence. For each Mach, `solve_descent`:
     - samples a TOD × deceleration grid (`tod_grid` × `decel_grid`, route start included);
     - refines up to `refine_brackets` distinct feasible brackets: latest feasible deceleration, then latest feasible TOD, each bisected only between a feasible and an infeasible sample;
     - runs golden section on fuel below that TOD (`tod_refine_window`), then refines the deceleration again;
     - if no sample is feasible, falls back to the estimate-centred monotone search.
  4. RTA root search, only if no candidate is fully feasible: brackets the signed crossing-time residual of one window between candidates with identical ordered crossings, then bisects Mach.
  5. Half-step Mach refinement; the other admissible sequences at the best Mach.
  6. Replay acceptance in rollout-objective order, chosen by *replayed* objective. Differences within `tie_tolerance` are ties and keep the verified baseline. A candidate that cannot beat the reference after replay is skipped.
  7. Fallbacks: the baseline (only if admissible), else the closest diagnostic result.
- Path mode (`ProfileParams::descent_mode` of the baseline): `solve_path` replaces `solve_descent` in every phase.
  - A descent is needed when `descent_required`, or when an "at or below" window below the cruise level lies after the top-of-climb estimate (and, still climbing, below the start altitude): `path_descent_required`, the path builder's own test.
  - The TOD and deceleration point are outputs of the path; the decisions are cruise Mach (grid, refinement, RTA root), the descent CAS (`descent_cas_min` 250 kt .. `descent_cas_max` 310 kt, `descent_cas_grid` 4, then golden section to `descent_cas_tolerance` 2 kt between the best sample's neighbours) with the descent Mach tied to the cruise Mach, and the configuration sequence.
  - RTAs through speeds: the Mach root search as in speed mode; then, if still unmet, every Mach's best schedule that meets everything else (in order of the smallest residual) brackets one window's residual between the descent CAS bounds and bisects it. If no Mach brackets the window, the Mach is bisected between adjacent Machs with opposite residuals, with the descent CAS at the bound that moves the arrival toward the window (the descent Mach tied, the climb Mach at most the cruise Mach). A hit must meet everything else too.
  - Replay acceptance, outcome classes, hard/soft passes and the deadline are unchanged. The result's `best.tod_station` / `decel_station` are the TOD and deceleration onset the verified trajectory flew (from its events).
- Every search rollout goes through a `RolloutCache`. Trials that move only the TOD or the deceleration onset resume from a snapshot on the shared climb/cruise prefix, and exact repeats are free. `OptimizationResult::cache` reports the counts.
  - SGN-HAN: 53 s → 5.8 s for the same verified schedule.
- Warm start and re-planning (a direct-to, a hold, a new forecast, a moved RTA):
  - `remap_schedule(previous, from, to)` carries Mach, speeds and the sequence over.
    - Speed mode: the deceleration onset keeps its distance to the gate (`distance_to_gate`: along the path, holding patterns excluded, so a level hold does not move the descent), and the TOD keeps its offset from `estimate_tod_station`, so it follows a changed descent requirement (a skipped restriction, a hold altitude).
    - Path mode: the TOD and deceleration are outputs and are left unset.
  - `OptimizerSettings::warm_start` (`WarmStart{params}`) makes `optimize` search locally first:
    - the previous sequence only (no phase B);
    - the previous Mach; with an RTA it misses, the window end (`mach_half_width` 0.01) in the residual's direction, then up to two secant steps on the crossing-time residual (15 % overshoot) and a least-change bisection with the descent held;
    - speed mode: a 3 × 3 TOD × deceleration grid within `tod_half_width` 8 NM / `decel_half_width` 6 NM, with the same bracket refinement and golden section;
    - path mode: the descent CAS and `descent_cas_half_width` 12 kt either side, then golden section.
  - A local result verified with every constraint met is returned (`warm_start` = "local"). Otherwise, with `cold_fallback`, the cold search runs on the remaining budget and the better verified result is returned (`warm_start` = "cold fallback"; `warm_rollouts` counts the local part).
  - `restart_problem(to, previous, t)` starts the rest of a flight from the last sample of `previous` at or before `t`: position, ellipsoidal height, TAS, heading, flight-path angle, bank, mass, configuration and thrust, with `InitialState::elapsed` = the sample time. Only the remaining flight is simulated and optimized; a flap or gear in transit is rounded (warning).
  - `splice_trajectory(prefix, suffix, t_split, time_cost, soft)` joins the flown prefix with the re-planned suffix:
    - samples, with the fuel counted from the prefix's start; crossings and events; the paths built before the split;
    - mass, fuel, soft penalty, UNABLE list and objective over the whole flight;
    - each margin the smaller of the two. A prefix minimum after the split is dropped when met and kept, with a warning, when violated.
  - `restart_problem` also sets `descending` (the previous flight had passed its TOD) and `station_hint` (the sample's station), and refuses a time after the previous end.
  - Warm details:
    - no cold fallback after `invalid_input` or `demonstrably_unreachable`, and the local pass gets half the budget when a fallback may follow;
    - the warm schedule, not the caller's baseline, is the search template;
    - without RTAs: the full Mach half-width either side, stepping out while the objective improves;
    - with RTAs in path mode: the descent-CAS lever before the Mach secant;
    - a baseline outside the decision bounds is a reference only.
  - `remap_schedule` adds or clears the TOD and deceleration when the new problem adds or removes a descent or a configuration.
  - SGN-HAN (`output/2026-11-28_0541_warm_start`): about 80 % fewer rollouts than a cold re-plan for a direct-to, a hold or a moved RTA, with the same verified answer within the tie tolerance.
- Outcomes: `verified_feasible`, `verified_with_slack`, `invalid_input`, `demonstrably_unreachable`, `search_exhausted`.
- Hard vs soft (when `Problem::soft` declares any kind):
  - Pass 1 uses half the budget and treats every constraint as hard. If it verifies a schedule, the slack is exactly zero, just as an NLP with penalized slacks drives s to 0.
  - Otherwise pass 2 relaxes the declared kinds: the objective includes the penalty, and the RTA search also runs when the best candidate is late or early. A soft RTA proven unreachable is flown with the least lateness instead of being reported unreachable.
  - The result is `verified_with_slack`, with `unable` (FMS-style shortfalls) and the `optimizer.relaxed` diagnostic.
- RTA windows use `earliest_met` / `latest_met`, which include the tolerance.
- Result fields:
  - `replay_objective`, `baseline_replay_objective`, `tie_tolerance`;
  - `baseline_admissible`, `replays`;
  - `replay_objective` on each candidate.
- Helpers:
  - `ground_speed_bound`: certified for a plain `ColumnWeather` (per-band VMO/MMO with lowest p and highest T, plus the largest knot wind) and for `GriddedWeather` (VMO/MMO TAS at the ceiling pressure and the warmest temperature a sample from −1000 m up can return, `max_temperature_above(-1000 m)`: nodes or the standard-lapse extrapolation below the lowest level; plus the largest node wind); `nullopt` for a linear field or other weather.
  - `distance_lower_bound`: centreline minus corridor × swept angle on curves.
  - `earliest_arrival_bound`, `prove_rta_unreachable` (crossings up to the gate).
- `estimate_tod_station`: backward estimate from the gate and every "at or below" restriction ahead (3 NM per 1000 ft, wind-corrected); the most restrictive wins.
- Robustness (review 2):
  - the RTA proof excludes hold laps a timed/HA exit can skip and kinked-joint corners, and uses max(0.05 s, the window's tolerance);
  - every flown descent point (grid cells, walk steps, bisections) is a candidate; fully feasible grid points (best six) go to replay;
  - the RTA bisection re-flies both bracket ends with the same stations, and the residual uses the owning (last) crossing;
  - replay selection ranks schedules that meet everything ahead of schedules with slack, then by replayed objective; pruning is valid within a class and never applies to slack candidates;
  - one absolute deadline covers both passes and the output rollout, which falls back to the verified search rollout.
- Partial runs:
  - `descent_required`: the gate window or the end fix's own windows lie below the cruise level. `estimate_tod_station` aims at the end's level (in pressure altitude), skips restrictions behind the start, and steps over level holds. `configuration_required`: the end needs a flap detent or the gear.
  - When no descent is required, `solve_descent` flies with no TOD and searches only the deceleration onset (if a configuration is needed), scanning from the end.
  - `plan_vertical_profile` gives the default profile for a run that starts and ends in any phase:
    - the cruise level is FL350 (capped 2000 ft below the ceiling) and lowered until the climb and descent fit, but only for a climbing start (VS > +300 fpm); a level or descending start keeps its level;
    - the TOD is `estimate_tod_station` less 8 NM and never before the start; a start past it descends at once;
    - the deceleration onset is `decel_distance` before the end, only if the end needs a configuration.
  - `pressure_altitude_of` converts a value in any datum through the weather column.
