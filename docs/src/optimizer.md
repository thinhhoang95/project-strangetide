# optimizer

- `optimize` runs:
  1. baseline rollout and replay
  2. RTA unreachability proof
  3. Mach grid with nested bisections: latest gate-feasible deceleration, then latest altitude-feasible TOD, then a golden-section search of fuel over `tod_refine_window` below it (with reactive drag the latest TOD is not the optimum), then a deceleration refinement
  4. RTA root search on Mach, then golden refinement
  5. the other configuration sequences at the best Mach
  6. replay acceptance in objective order, with baseline fallback and the closest diagnostic
- Outcomes: `verified_feasible`, `invalid_input`, `demonstrably_unreachable`, `search_exhausted`.
- Helpers: `ground_speed_bound`, `earliest_arrival_bound`, `prove_rta_unreachable`.
- `estimate_tod_station`: a backward estimate from the gate and from every "at or below" restriction ahead (3 NM per 1000 ft, wind-corrected). The most restrictive estimate wins.
