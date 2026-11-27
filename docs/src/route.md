# route

- `compile_plan(plan, options)` supports IF/TF/RF:
  - Fly-by: arcs sized from design ground speed and bank, crossing at the bisector.
  - Fly-over: overfly, turn, intercept geodesic, turn back. The intercept angle shrinks when the nominal one would overshoot.
  - RF: radius-consistency and tangency checks.
- Each transition is sized from its fix leg's `design_ground_speed` (default: `CompileOptions::design_ground_speed`). Enroute and terminal turns therefore get realistic radii on one route.
- Explicit diagnostics: first unsupported leg, unresolved discontinuity, degenerate leg, transition fit, polar operation.
- `CompiledRoute`:
  - stations; segments (geodesic or geodesic-circle arc); crossings
  - `point_at`, `segment_at`
  - `project` (segment hint plus station warm start)
