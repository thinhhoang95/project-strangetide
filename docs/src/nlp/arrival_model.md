# nlp/arrival_model

Reduced along-path point-mass model of the NLP. CasADi-free; the stage kernel is a template shared with the CasADi build.

- States `(s, h, V, m)`: route station, ellipsoidal height, TAS, mass. Controls `(gamma, eta, sb)`: air-relative flight-path angle, throttle between idle (0) and max climb (1), speedbrake.
- `stage_eval<Math, Lookup>`:
  - `ds/dt = (V cos g cos d + w_a) R/(R+h)` with crab `sin d = -w_c/(V cos g)`, limited to ±0.9 as `full_state` (the radicand stays ≥ 0.19 for any trial iterate);
  - `dh/dt = V sin g + w_u`;
  - `dV/dt = (T-D)/m - g sin g - e_V·DW/Dt + F_V`;
  - `dm/dt = -FF`.
  - `DW/Dt` is the material derivative of the wind *vector* (east/north/up), not of path-frame components; turning in a uniform wind adds no shear.
  - Frame terms as `prepare_stage`: `c = omega × v_g` with `omega = (-v_n/(M+h), v_e/(N+h), v_e tan(lat)/(N+h))`, projected on `e_V` (`F_V`) and `e_gamma` (`F_gamma`). Route fields supply M, N and tan(lat). `ModelConstants` carries `ModelOptions`: no frame terms without `earth_frame_terms`, g = g0 without `gravity_varies_with_height`.
  - Load factor `n = (cos g + (A_gamma - F_gamma)/g) / cos(bank)`, as `required_load_factor` with gamma-dot 0. On an arc, the bank is the coordinated turn that holds the path at this ground speed, as the lateral guidance commands it: `tan(bank) = kappa sdot GS / (g cos d)`. `kappa` is the path curvature, exact on every arc and zero on the legs, piecewise linear with 50 m ramps at the arc ends (wider ramps under-read the turn load: 1 km ramps drifted SGN-HAN's replay by 13 s) (`Surrogates::route_curvature`, degree 1); `tan_bank` and `turn_load` are outputs.
  - Drag: the same shifted polar, signed spoiler lift, wave drag `max(0, M-Mcrit)^4` (C3) and gear/speedbrake increments. Thrust `T = idle + eta (max(T_max, idle) - idle)`; fuel flow per engine at T/N with the sqrt(theta) correction.
  - Configuration: the two detents' coefficients interpolated by the phase-local travel fraction (`PhaseConfig`, as `aero_at`).
- `baro_altitude_std<Math>(p, setting)`: barometric altitude, the troposphere power law below 11 km and the isothermal layer above (C1 across 11 km), as `atmosphere::baro_altitude`.
- `Surrogates` / `build_surrogates`:
  - weather sampled through `WeatherModel::sample` along the route on (s, h, t): ln p, T, Hp, wind E/N/U, the fuel-flow temperature ratio, the thrust lapse;
  - route fields on s: geoid, normal-section radius, unwrapped azimuth, meridian and prime-vertical radii, tan(lat); `route_curvature` the path curvature (piecewise linear);
  - engine and buffet tables as splines (8 samples of the multilinear table per cell); shape checks sample between the dense nodes (a subdivision count coprime with the table's), and fuel flow must stay positive;
  - wind-derivative tables (exact spline derivatives);
  - cheap probes classify weather before full sampling:
    - `time_invariant`: fitted on 2D (s, h) only, `weather_dt` empty;
    - `time_affine`: when weather is linear in time over `[t_fit_lo, t_fit_hi]` within `time_affine_{wind,temp,hp}_tol` (exact on a single gridded-forecast interval), fitted as a 2D (s, h) spline with `2*kWeatherFields` outputs `[w(t_ref), dw/dt]` and `2*kWindDerivFields` outputs on `weather_ds`/`weather_dh` (`weather_dt` empty); `stage_eval` uses `look.weather_and_dt`;
    - general 3D (s, h, t): uses synoptic `ds_weather` (10 NM), `dt` (3600 s), and per-axis degrees `{3, 3, time_degree}` (`time_degree = 2`).
  - station grid: 10 NM on legs and 1 NM on arcs and holds, with a point at every arc start and end and at least 4 intervals across each arc (kept for route fields and time-invariant weather); `time_affine` gridded weather refines straight-leg weather spacing to `min(ds, 5 NM)` so spatial grid-cell kinks (e.g. 0.25° GFS) resolve cleanly independent of the start-station offset;
  - height grid: 250 m, plus clusters (±25, 60, 125 m) around the strongest weather slope kinks (`weather_kink_heights`, ranked by normalized second-difference spike and capped at `max_kinks = 6` so a 28-level gridded forecast stays compact);
  - off-grid errors at the midpoint of every station, height and (time-varying weather) time cell are reported. `Surrogates::s_grid` keeps the station samples.
- `weather_kink_heights(problem, stations, times, options)`: the kink heights, also used for mesh nodes where a descent crosses one (`phases`).
- `smooth_stage`: the native (double) twin of the CasADi stage function. Both evaluate every table with its inputs clamped to the padded knot range.
- `native_stage`: the same reduced dynamics through the simulator's stage functions (`prepare_stage`, multilinear tables, exact weather samples with gradients, frame terms, `aero_forces`), with the coordinated-turn bank set from the path curvature. Used by replay.

Simplifications relative to the 12-state model:
1. Lateral: on the centreline, zero cross-track error; the bank is the steady coordinated turn of the arc (turn load and induced drag included), without roll dynamics.
2. Flight-path angle is a control: gamma-dot = 0 and no tau_gamma lag.
3. Thrust follows the throttle instantly (no spool lag).
4. Speedbrake: a piecewise-constant deflection without rate limits.
5. Flap and gear transits are phases of fixed travel time, run in sequence; the native sequencer can overlap the gear with a flap transit.
6. Earth rotation is neglected, as in the 12-state model (the transport rate of the local-level frame is included).
7. Tables and weather are B-spline surrogates; replay uses the native ones.
8. General 3D time grids do not align with forecast valid times (`dt` 3600 s); a flight lying inside one linear forecast interval uses the exact 2D `time_affine` reduction instead.
