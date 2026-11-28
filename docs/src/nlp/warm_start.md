# nlp/warm_start

Solver-side warm start (plan §3, "Scaling and initialization"). CasADi-free, tested in every toolchain (`tests/test_nlp_support.cpp`).

- `PhaseRecord`, per phase:
  - identity, normalized mesh, start time and duration, stations, anchor;
  - states at the nodes (and collocation midpoints), controls;
  - Ipopt multipliers: `lam_x` of the duration, states and controls; `lam_g` of the defects (end and midpoint), the linkage, every path constraint by name and node, every event by name.
  - Multipliers are kept in the solver's scaled space; the scales are fixed per quantity, so they stay meaningful across solves.
- `WarmStart`: the records, transcription, gate station, objective.
  - `duals_optimal`: the multipliers come from an optimal solve; those of an acceptable stop or a failure are never used for a dual warm start.
- `remesh(record, tau)`: states and node duals are interpolated linearly in normalized time; controls are taken at the new interval midpoints.
  - Defect and linkage multipliers are treated as costates: interpolated, not scaled.
  - Path multipliers are interpolated as densities per trapezoidal node weight, then re-weighted.
  - Control-bound and midpoint multipliers scale with the interval ratio.
- `splice_warm_start(prev, spec, guess, options)` maps a previous solution onto a new structure:
  - same identity: re-meshed with every multiplier. Stations map affinely onto the new span; fixed ends sit on the new event stations, and floating ends keep their distance to the anchor fix, or to the gate. The duration scales with the span.
  - new identity: the primal comes from `guess` (a rollout segment, for example an inserted hold) or by distance to the gate from the previous trajectory (`Unmatched::DistanceToGate`, for a direct-to). Duals start at zero.
  - `SpliceReport` lists the matched, remapped, filled and dropped phases.
- `compatible(w, spec)`, `primal_only(w)`.
