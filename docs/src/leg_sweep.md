# leg_sweep (CLI only)

- `run_leg_sweep(airac_dir, airports, sample, seed, out_dir)`, behind `strangetide sweep`.
- For each airport with a procedure file (a list, a seeded random sample, or all), cases cover every block at least once:
  - SIDs: each runway part (with `ALL`), and each enroute transition (with the first runway part);
  - STARs: each transition and each runway part, starting at the block's first fix;
  - approaches: each transition with its final, and each final on its own; again with the missed approach (`APPROACH+MA`).
- Each case is built with `airac::build_flight_plan` and compiled with default `CompileOptions` (the builder's design speeds; no prediction rollout).
- Output: cases and compile rate per kind; per leg type the legs seen, the share in compiled cases, and the failures whose first error is at that leg type; the failure reasons (first error code @ leg type) with an example; warning counts. `--out` writes `summary.txt` and `failures.csv`.
