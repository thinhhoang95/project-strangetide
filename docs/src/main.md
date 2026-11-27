# main (CLI)

- `demo [--out DIR]`: the first build target. Baseline, optimize, remove the headwind, re-plan.
- `fly SCENARIO.json [--optimize] [--out DIR]`
- `route --airac DIR --route ... [--star --runway --approach --approach-transition --gate]`: build and compile an AIRAC plan.
- `bench [--runs N]`: bare RHS, full rollout p50/p95/p99, replay.
- `aircraft-dump OUT.json`
- Experiment runs go to a timestamped batch under `output/` (see `AGENTS.md`).
