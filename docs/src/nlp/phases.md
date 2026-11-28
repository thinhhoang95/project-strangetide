# nlp/phases

The NLP's fixed legal phase sequence (plan §3). CasADi-free.

- `derive_arrival_spec(problem, profile, native, options)` builds the sequence from the route and a dense native trajectory:
  - when `start_time` is `NaN` (default for flights with a climb), starts at `[mode] CRUISE (cruise level capture)` and advances along `native.samples` until settled at the cruise level (`|Hp - cruise_pressure_altitude| <= 10 ft` and `|gamma| <= 0.25°`, stopping before any later event);
  - cruise phases, level at the cruise pressure altitude;
  - holds, level at the entry altitude, between hold entry and exit. The hold after a crossing is the next route crossing's leg (a merged IF can sit in between). Only holds flown for their compiled laps (HM/HF) are modelled: a timed (EFC) or HA hold leaves at a lap decided in flight, and is refused (`nlp.spec.hold_exit`);
  - TOD, then a clean descent;
  - the 10,000 ft QNH speed-limit capture (an altitude event);
  - one fixed-duration transit phase per flap detent or gear extension, each followed by a steady configured phase — only when `configuration_required(problem)` is true or `native.events` records a `"config"` event at or after the NLP start (clean-gate flights stay clean);
  - the gate.
- Boundaries:
  - Restricted fixes (altitude, speed, RTA), hold entry and exit, and the gate are station events, with the crossing's own leg (`end_leg`). Every crossing time is a phase-end time.
  - Configuration steps start at the native selection times, in sequence. The fixes are sorted first; a transit never straddles a fix; the sequence ends `min_final` (10 s) before the gate, and a transit compressed onto a fix moves before it. A sequence that cannot fit, or a boundary before the previous one, is refused (`nlp.spec.transits`, `nlp.spec.order`).
- `PhaseSpec`:
  - identity `kind[from>to]` (for example `descent[TOD>10000ft]`, `config F2+GEAR[GEAR>F3]`, `transit[FULL]`);
  - `PhaseConfig`, gamma bounds, speedbrake permission;
  - normalized mesh `tau`, duration bounds (fixed for transits, at least 10 s for the stabilized final phase), `max_interval` (twice the kind's target) for mesh refinement;
  - end event and end windows;
  - path caps; `max_bank` (the commanded bank less 1°) when the phase can reach an arc;
  - level, buffet, buffet reserve and ceiling flags;
  - anchor: the next fixed-station boundary, used by warm-start splicing.
- `WindowSpec`: RTA, altitude in its datum, and speed. The lower and upper bounds of one restriction in one basis are one window; insets that would cross (an AT or narrow window) collapse it to its centre. IAS is converted to CAS with the phase-end calibration. Upper bounds of a CAS/Mach pair give both a CAS and a Mach window (exact: the tighter applies at any altitude); a lower bound takes the branch in force at the native crossing pressure.
  - The windows are tightened by `SpecOptions` back-offs sized to the replay agreement: 2 kt, 0.003 M, 30 ft, 1 s. Level phases (`Cruise` and `Hold`) use zero altitude inset so an at-or-below/above window at the cruise level does not contradict the `level` equality.
  - Soft restrictions (`Problem::soft`) set `soft = true` and carry the un-insetted met bounds (`met_lower`, `met_upper`, using the simulator's minimum tolerances) so the NLP reports exact shortfalls matching `MarginRecord::slack()`.
- `SpeedCapSpec`:
  - VMO, MMO, VFE (higher detent in transit), VLE, VLO extend;
  - the speed limit below the capture: the limit IAS as CAS (tighter calibration over the phase) with `speed_limit_floor`, so the NLP applies `max(limit, Vmin clean + 10 kt)` at every node;
  - persisting procedure caps, with the simulator's semantics (`persist_speed_limits`, shared with replay): kept in their published basis, including those of crossings behind a mid-route start, converted per phase with its flap calibration, one name per cap (`#n`, ` [Mach]`); carry `soft`, `soft_id` and `tolerance` when `Problem::soft.speed` is enabled;
  - the holding speed, the cruise Mach range (`SpecOptions::cruise_mach_lo/hi`, unbounded by default: pass the native search bounds; `cruise_mach_min` is dropped on a cruise phase when adjacent to a hold, when `cruise_mach_lo` at the cruise altitude exceeds `max(climb_cas, descent_cas)` (below crossover), when tighter than any upper cap or end/previous speed window, or when holding a turn arc at `cruise_mach_lo` exceeds `max_bank - 0.25°` — also dropped on the immediate successor cruise phase so deceleration into the arc is not blocked);
  - each with a back-off (1 kt, 0.002 M) that replay adds back.
- `surrogates_for(problem, spec, options, diags)`: sets `t_fit_lo` / `t_fit_hi` to the nominal flight span `[t0, t0 + dur]` so the time-affine linearity probe tests the actual flight window rather than the post-landing padding.
- Mesh sizing: target intervals of 100 s (cruise), 20 s (hold), 40 s (descent), 12 s (configured), with per-kind minimum counts; transits get 2 intervals. Extra nodes, at the native times: the ends of every arc inside the phase and 3 intervals across it (`arc_intervals`), and a weather slope kink crossed by a descent with nodes 10 s either side (`kink_node_offset`).
