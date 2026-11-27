# flight_plan

- `PlanLeg`: source id, ARINC path terminator, fix, fly-over flag, turn direction, RF centre and published radius, corridor half-width.
  - Restrictions: altitude/speed windows, plus extras in other datums or bases; RTA; `HoldSpec`; `design_ground_speed`.
  - Speed rules: `speed_persists` (a maximum speed persists outside a procedure); `clears_speed_limits` (persisting limits end at this fix).
  - `vertical_angle` (rad, positive descending): a published final-approach angle the VNAV path flies along the leg down to its fix (AIRAC FINAL, or `vertical_angle` on a JSON leg).
- Constraints use the four FMS / ARINC 424 descriptors (`ConstraintForm`: AT, AT OR ABOVE, AT OR BELOW, BETWEEN), each one box `lower <= x <= upper`:
  - AT has `lower == upper` and is met within ± `tolerance`; for an RTA, AT OR ABOVE reads AT OR AFTER and AT OR BELOW reads AT OR BEFORE.
  - `AltitudeWindow`: datum (FL, QNH with setting, MSL, ellipsoidal), `tolerance` (m), published text.
  - `SpeedWindow`: basis, `tolerance`, and an optional CAS/Mach pair (`mach_lower`, `mach_upper`, `mach_tolerance`). `lower_at(p)` / `upper_at(p)` give the bound in force at static pressure p: CAS below the pair's crossover altitude, Mach above (`crossover_pressure(cas, mach)`, closed form).
  - `TimeWindow`: seconds from the declared epoch, `tolerance`; `earliest_met` / `latest_met` include it; `target()` is the aim point.
- `add_altitude_window` / `add_speed_window`:
  - zero-tolerance windows in the same datum or basis intersect;
  - windows with a tolerance stay separate checks, and are contradictory only if their effective intervals (tolerance included) do not overlap;
  - an empty intersection is `plan.contradictory_restrictions`.
- `add_time_window` intersects RTAs on their effective intervals.
- `merge_restrictions` merges a coincident join. It keeps the tighter corridor, either leg's `clears_speed_limits` / `speed_persists`, and a `vertical_angle`.
