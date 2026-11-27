# main (CLI)

- `demo [--out DIR]`: the first build target. Baseline, optimize, remove the headwind, re-plan.
- `fly SCENARIO.json [--optimize] [--out DIR]`
- `route --airac DIR --route ... [--star --runway --approach --approach-transition --gate --missed-approach --departure --departure-runway --sid --sid-transition --magvar --segments]`: build and compile an AIRAC plan; prints the true and published courses and, with `--segments`, every segment.
- `sweep --airac DIR [--airports A,B | --sample N --seed S] [--out DIR]`: compile every procedure ([leg_sweep](leg_sweep.md)).
- `bench [--runs N]`: bare RHS, full rollout p50/p95/p99, replay.
- `aircraft-dump OUT.json`
- Experiment runs go to a timestamped batch under `output/` (see `AGENTS.md`).
