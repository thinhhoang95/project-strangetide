# guidance

- `compute_guidance` is a pure function of the stage context, path projection, discrete state and profile.
- Lateral: cross-track convergence, curvature feed-forward with roll anticipation, wind-triangle conversion to bank. Bank is limited by the command limit and by `acos(cos(gamma)/n_avail)`, with a wings-level-infeasible flag.
- Vertical modes:
  - Climb: max climb thrust, energy law.
  - Cruise and AltitudeHold: hold the altitude in its own datum, autothrust on speed.
  - Descent: idle, speed on pitch, never climbs.
- `speed_target_cas` combines:
  - Mach/CAS schedules
  - configuration-step targets below placards
  - persisting procedure speed limits
  - planned deceleration to restrictions ahead: a TAS-rate plan converted through CAS/TAS and CAS/GS, ending one tracking time-constant early
  - 250 kt below 10,000 ft QNH, in climb and descent (target 5 kt below)
  - VMO/MMO
  - a floor at the current configuration's minimum speed
- `ProfileParams` options: `persist_procedure_speed_limits`, `automatic_speedbrake` (descent drag management, implemented in the simulator).
- `ProfileParams`: the decision variables (cruise Mach, TOD and deceleration stations, configuration sequence, ...).
