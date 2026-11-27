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
- Outcomes: `verified_feasible`, `invalid_input`, `demonstrably_unreachable`, `search_exhausted`.
- Result fields:
  - `replay_objective`, `baseline_replay_objective`, `tie_tolerance`;
  - `baseline_admissible`, `replays`;
  - `replay_objective` on each candidate.
- Helpers:
  - `ground_speed_bound`: certified for a plain `ColumnWeather` (per-band VMO/MMO with lowest p and highest T, plus the largest knot wind); `nullopt` for a linear field or other weather.
  - `distance_lower_bound`: centreline minus corridor × swept angle on curves.
  - `earliest_arrival_bound`, `prove_rta_unreachable` (crossings up to the gate).
- `estimate_tod_station`: backward estimate from the gate and every "at or below" restriction ahead (3 NM per 1000 ft, wind-corrected); the most restrictive wins.
- Partial runs:
  - `descent_required`: the end's altitude window lies below the cruise level. `configuration_required`: the end needs a flap detent or the gear.
  - When no descent is required, `solve_descent` flies with no TOD and searches only the deceleration onset (if a configuration is needed), scanning from the end.
  - `plan_vertical_profile` gives the default profile for a run that starts and ends in any phase:
    - the cruise level is FL350 (capped 2000 ft below the ceiling) and lowered until the climb and descent fit, but only for a climbing start (VS > +300 fpm); a level or descending start keeps its level;
    - the TOD is `estimate_tod_station` less 8 NM and never before the start; a start past it descends at once;
    - the deceleration onset is `decel_distance` before the end, only if the end needs a configuration.
  - `pressure_altitude_of` converts a value in any datum through the weather column.
