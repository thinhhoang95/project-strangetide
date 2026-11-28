# nlp/arrival_model

Reduced along-path point-mass model of the NLP. CasADi-free; the stage kernel is a template shared with the CasADi build.

- States `(s, h, V, m)`: route station, ellipsoidal height, TAS, mass. Controls `(gamma, eta, sb)`: air-relative flight-path angle, throttle between idle (0) and max climb (1), speedbrake.
- `stage_eval<Math, Lookup>`:
  - `ds/dt = (V cos g cos d + w_a) R/(R+h)` with crab `sin d = -w_c/(V cos g)`;
  - `dh/dt = V sin g + w_u`;
  - `dV/dt = (T-D)/m - g sin g - e_V·DW/Dt`;
  - `dm/dt = -FF`.
  - `DW/Dt` is the material derivative of the wind *vector* (east/north/up), not of path-frame components; turning in a uniform wind adds no shear.
  - Load factor `n = cos g + (A_gamma - cos g GS²/(R+h))/g`, as `required_load_factor` with gamma-dot 0 and wings level.
  - Drag: the same shifted polar, signed spoiler lift, wave drag `max(0, M-Mcrit)^4` (C3) and gear/speedbrake increments. Thrust `T = idle + eta (max - idle)`; fuel flow per engine at T/N with the sqrt(theta) correction.
  - Configuration: the two detents' coefficients interpolated by the phase-local travel fraction (`PhaseConfig`, as `aero_at`).
- `Surrogates` / `build_surrogates`:
  - weather sampled through `WeatherModel::sample` along the route on (s, h, t): ln p, T, Hp, wind E/N/U, the fuel-flow temperature ratio, the thrust lapse;
  - route fields on s: geoid, normal-section radius, unwrapped azimuth;
  - engine and buffet tables as splines;
  - wind-derivative tables (exact spline derivatives);
  - a time-invariant weather is fitted on (s, h) only;
  - station spacing is 10 NM on legs and 1 NM on arcs and holds; the height grid is 250 m.
  - Off-grid errors at the midpoint of every station cell are reported (first build: wind 0.05 m/s at the 10 km profile kink, T 0.03 K). `Surrogates::s_grid` keeps the station samples.
- `smooth_stage`: the native (double) twin of the CasADi stage function.
- `native_stage`: the same reduced dynamics through the simulator's stage functions (`prepare_stage`, multilinear tables, exact weather samples with gradients, transport-rate terms, `aero_forces`). Used by replay.

Simplifications relative to the 12-state model:
1. Lateral: on the centreline, zero cross-track error, wings level. No bank or roll dynamics; turn load factor and turn drag are neglected (replay checks the bank an arc needs, `turn.bank`).
2. Flight-path angle is a control: gamma-dot = 0 and no tau_gamma lag.
3. Thrust follows the throttle instantly (no spool lag).
4. Speedbrake: a piecewise-constant deflection without rate limits.
5. Flap and gear transits are phases of fixed travel time, run in sequence; the native sequencer can overlap the gear with a flap transit.
6. Earth rotation is neglected, as in the 12-state model; the transport-rate term enters only through the load factor (`frame_v` is about 0 here).
7. Tables and weather are B-spline surrogates; replay uses the native ones.
