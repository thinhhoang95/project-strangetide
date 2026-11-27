# main (CLI)

- `demo [--out DIR] [--descent-mode path|speed]`: the first build target. Baseline, optimize, remove the headwind, re-plan.
- `fly SCENARIO.json [--optimize] [--descent-mode path|speed] [--out DIR]`: `--descent-mode` is written into the scenario before it is planned (fuel and turn sizing use that mode's baseline). Path mode also prints `vertical_path_report`.
- `route --airac DIR --route ... [--star --runway --approach --approach-transition --gate]`: build and compile an AIRAC plan.
- `bench [--runs N] [--descent-mode path|speed]`: bare RHS, full rollout p50/p95/p99, replay.
- `aircraft-dump OUT.json`
- `grib FILE.grib2... [--point "LAT,LON" [--time ISO] [--vertical-wind]]`: GRIB2 inventory (offset, parameter, level, run, lead time, grid and packing templates). With `--point`, the gridded weather's vertical profile there (p, pressure altitude, T, ISA deviation, wind, w every 1000 ft).
- Experiment runs go to a timestamped batch under `output/` (see `AGENTS.md`).
