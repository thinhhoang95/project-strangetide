# main (CLI)

- `demo [--out DIR] [--descent-mode path|speed]`: the first build target. Baseline, optimize, remove the headwind, re-plan.
- `fly SCENARIO.json [--optimize] [--descent-mode path|speed] [--out DIR]`: `--descent-mode` is written into the scenario before it is planned (fuel and turn sizing use that mode's baseline). Path mode also prints `vertical_path_report`.
- `route --airac DIR --route ... [--star --runway --approach --approach-transition --gate --missed-approach --departure --departure-runway --sid --sid-transition --magvar --segments]`: build and compile an AIRAC plan; prints the true and published courses and, with `--segments`, every segment.
- `sweep --airac DIR [--airports A,B | --sample N --seed S] [--out DIR]`: compile every procedure ([leg_sweep](leg_sweep.md)).
- `bench [--runs N] [--descent-mode path|speed]`: bare RHS, full rollout p50/p95/p99, replay.
- `aircraft-dump OUT.json`
- `replan BEFORE.json AFTER.json [--restart-at S] [--no-cold] [--descent-mode M] [--out DIR]`: optimizes BEFORE, then re-plans AFTER (an edited route, a new forecast, a moved RTA) cold and warm-started from that solution; with `--restart-at`, also restarts from the previous trajectory at that elapsed time and optimizes only the rest, spliced into a whole flight. Prints outcome, fuel, ETA, rollouts and wall time for each.
- `grib FILE.grib2... [--point "LAT,LON" [--time ISO] [--vertical-wind]]`: GRIB2 inventory (offset, parameter, level, run, lead time, grid and packing templates). With `--point`, the gridded weather's vertical profile there (p, pressure altitude, T, ISA deviation, wind, w every 1000 ft).
- Experiment runs go to a timestamped batch under `output/` (see `AGENTS.md`).
