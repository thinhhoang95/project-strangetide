# nlp/warm_start

Solver-side warm start (plan §3, "Scaling and initialization"). CasADi-free, tested in every toolchain (`tests/test_nlp_support.cpp`).

- `PhaseRecord`, per phase:
  - identity, normalized mesh, start time and duration, stations, anchor;
  - states at the nodes (and collocation midpoints), controls;
  - Ipopt multipliers: `lam_x` of the duration, sparse phase-start time (`lam_t0`), states and controls; `lam_g` of the defects (end and midpoint), the state and time linkages (`lam_link`, `lam_tlink`), every path constraint by name and node (`lam_path`) and at the midpoints (`lam_path_mid`), every event by name.
  - Multipliers are kept in the solver's scaled space; the scales are fixed per quantity, so they stay meaningful across solves.
- `WarmStart`: the records, transcription, gate station, objective, plus soft-constraint state (`SoftSlack`, `soft_slacks` keyed by native margin id in physical units for replay agreement, `soft_slack_vars` and `lam_soft_slack` in penalty units for warm starts; seeded from `native.margins` in `guess_from_trajectory`).
  - `duals_optimal`: the multipliers come from an optimal solve; those of an acceptable stop or a failure are never used for a dual warm start. A record of another transcription is never a dual warm start either.
  - `partial`: spliced across a structure change (phases filled, remapped or dropped, spans rescaled by more than 2 %); a dual warm start from it uses moderate Ipopt options.
- `remesh(record, tau)`: states are interpolated linearly in normalized time; controls are taken at the new interval midpoints.
  - Defect and linkage multipliers are treated as costates: interpolated, not scaled.
  - Interior node multipliers (path constraints, state bounds) are interpolated as densities per trapezoidal node weight, then re-weighted; the two end nodes are copied unscaled (an O(1) impulse such as the level-off at TOD), and their densities are taken from the neighbours for the interpolation.
  - Control-bound and midpoint multipliers scale with the interval ratio.
- `splice_warm_start(prev, spec, guess, options)` maps a previous solution onto a new structure:
  - same identity: re-meshed with every multiplier. Stations map affinely onto the new span; fixed ends sit on the new event stations, and floating ends keep their distance to the anchor fix, or to the gate, never past the anchor. The duration scales with the span, and every length-proportional multiplier with it. The linkage multiplier is kept only when the predecessor is the same phase, matched as well.
  - new identity: the primal comes from `guess` (a rollout segment, for example an inserted hold), mapped onto the span its predecessor left, or by distance to the gate from the previous trajectory (`Unmatched::DistanceToGate`, for a direct-to), with the controls clamped to the phase's bounds. Duals start at zero.
  - distances to the gate exclude holding laps on both sides.
  - `SpliceReport` lists the matched, remapped, filled and dropped phases.
- `compatible(w, spec)` (an empty spec is never compatible), `primal_only(w)`.
