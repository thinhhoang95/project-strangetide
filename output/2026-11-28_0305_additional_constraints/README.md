# Batch 2026-11-28 03:05 — additional constraints

Additional constraints from [docs/plans/1127_additional_constraints.md](../../docs/plans/1127_additional_constraints.md):
- RTA, altitude and speed restrictions in the four FMS forms, with tolerances;
- CAS below the crossover altitude and Mach above it;
- speed persistence until cleared;
- hard vs soft constraints, with slack and UNABLE reporting.

Command, per scenario:

```
strangetide fly data/scenarios/<scenario>.json --optimize --out output/2026-11-28_0305_additional_constraints/<scenario>
```

- **Build:** g++ Release, before the prefix cache. A re-run of `constraints_forms` with the cache reproduces the same verified result (1515.01 kg, same profile) in 15.3 s instead of 30.5 s.
- **Common inputs:** synthetic twinjet, the SYNA → SYNB → SYNG geometry of the first-build target, start at SYNA at FL350 M0.78, ZFW 56 t, fuel 8 t. The end is the stabilized gate (2700–3300 ft QNH, 130–155 kt, FULL, gear down).

| # | Experiment | Constraints | Outcome | Fuel | Solve |
|---|---|---|---|---|---|
| 1 | [constraints_forms](constraints_forms/RESULTS.md) | AT RTA ±30 s; 290 kt/M0.76 pair; AT FL110 (±100 ft); 250 kt persisting until cleared | `verified_feasible`, all met (baseline missed the AT altitude) | 1515.0 kg | 30.5 s |
| 2 | [constraints_soft_rta](constraints_soft_rta/RESULTS.md) | "at or before 06:20Z" at SYNB, declared soft | `verified_with_slack`: **UNABLE RTA SYNB: 183.8 s late** | 1300.3 kg | 27.9 s |
| 3 | [constraints_soft_altitude](constraints_soft_altitude/RESULTS.md) | FL150B at XRAY, 25 NM after the FL350 start, declared soft | `verified_with_slack`: **UNABLE ALT XRAY: 2862 ft high** | 2148.0 kg | 12.6 s |

- **Hard vs soft:** experiments 2 and 3 first search with every constraint hard (`search_exhausted`), then relax only the declared soft kind (`optimizer.relaxed`).
- **Shortfall:** the returned schedule minimizes fuel plus `w(s² + a s)`. For the RTA that means the fastest admissible Mach (M0.80); for the altitude, the steepest descent from the start. Replay reproduces each shortfall within 1 s and 50 ft.
