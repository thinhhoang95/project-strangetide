# nlp/phases

The NLP's fixed legal phase sequence (plan §3). CasADi-free.

- `derive_arrival_spec(problem, profile, native, options)` builds the sequence from the route and a dense native trajectory:
  - cruise phases, level at the cruise pressure altitude;
  - holds, level at the entry altitude, between hold entry and exit;
  - TOD, then a clean descent;
  - the 10,000 ft QNH speed-limit capture (an altitude event);
  - one fixed-duration transit phase per flap detent or gear extension, each followed by a steady configured phase;
  - the gate.
- Boundaries:
  - Restricted fixes (altitude, speed, RTA), hold entry and exit, and the gate are station events, with the crossing's own leg (`end_leg`). Every crossing time is a phase-end time.
  - Configuration steps start at the native selection times, in sequence, never inside a fix window.
- `PhaseSpec`:
  - identity `kind[from>to]` (for example `descent[TOD>10000ft]`, `config F2+GEAR[GEAR>F3]`, `transit[FULL]`);
  - `PhaseConfig`, gamma bounds, speedbrake permission;
  - normalized mesh `tau`, duration bounds (fixed for transits, at least 10 s for the stabilized final phase);
  - end event and end windows;
  - path caps;
  - level, buffet, buffet reserve and ceiling flags;
  - anchor: the next fixed-station boundary, used by warm-start splicing.
- `WindowSpec`: RTA, altitude in its datum, and speed (IAS converted to CAS with the phase-end calibration; a CAS/Mach pair takes the bound in force at the native crossing pressure).
  - The windows are tightened by `SpecOptions` back-offs sized to the replay agreement: 2 kt, 0.003 M, 30 ft, 1 s.
- `SpeedCapSpec`:
  - VMO, MMO, VFE (higher detent in transit), VLE, VLO extend;
  - the speed limit, `max(250 kt, Vmin clean + 10 kt)`, below the capture;
  - persisting procedure caps, the holding speed, the cruise Mach range (its lower bound is dropped in a cruise phase next to a hold, which must slow to the holding speed);
  - each with a back-off (1 kt, 0.002 M) that replay adds back.
- Mesh sizing: target intervals of 100 s (cruise), 20 s (hold), 40 s (descent), 12 s (configured), with per-kind minimum counts; transits get 2 intervals.
