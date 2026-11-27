# gridded_weather

`GriddedWeather`: a `WeatherModel` from forecast grids of isobaric levels at one or more valid times (GFS or ECMWF GRIB2, see [grib2](grib2.md)).

- `load(files, options, diags)` reads the fields (they may be spread over files); `build(fields, options, diags)` takes decoded fields.
  - Inputs: isobaric `gh` (or `z` / g0), `t`, `u`, `v`, and optionally `w` (omega) or `wz`, on one grid.
  - The levels used are those present for every variable at every valid time; at least two are required.
  - Errors: grids that differ, missing values in the used levels, and columns whose height does not rise. Duplicates (ensemble members) and mixed runs give warnings.
- `GriddedWeatherOptions`:
  - `region`: crop while reading;
  - `vertical_wind`: off by default;
  - `geoid_undulation`: a constant N, with h_msl = h_ell − N.
- A sample at (t, lat, lon, h_ell) is built in these steps:
  - h_msl → geopotential altitude H = r0 z / (r0 + z), comparable with the gpm heights;
  - each of the 4 surrounding columns at H, within a layer:
    - T, u, v and w are linear in Z;
    - ln p is hypsometric: the integral of dZ/T scaled to hit both levels, exact for a linear temperature profile and continuous at the levels;
  - below the lowest level: the standard lapse rate (6.5 K/km) with the matching hydrostatic pressure; above the top level: isothermal; winds are held outside the levels;
  - bilinear in (lon, lat), linear in time.
- Derivatives are those of the same interpolant, so the dynamics' material derivative is consistent with the sampled wind:
  - wind gradient in local east/north/up metres (WGS-84 radii at the height; dH/dz for the vertical);
  - local `dW/dt` between the bracketing valid times.
- Vertical wind: omega → w = −ω R T / (p g0) at each level, or `wz` as is.
- Edges: outside the grid or the valid times a sample is clamped to the edge, with zero derivative across it, and counted in `clamped_samples()`. A single valid time is a steady field. Periodic grids wrap across the antimeridian and the 0/360 seam.
- Certified bounds for the optimizer (`ground_speed_bound`): `max_wind_speed()` and `max_temperature()` over every node. Interpolation is a convex combination of nodes, so no sample exceeds them.
- Diagnostics:
  - `coverage()` gives the times, grid, levels and vertical wind;
  - `covers(lat, lon)` and `covers_time(t)` are used by the scenario loader's route check;
  - `version()` reads e.g. "gridded-weather/1 NCEP run 2026-11-27T12:00Z valid ..12:00Z..18:00Z (3 times) 17 levels 1000-100 hPa grid 39x67 @0.25deg".
- Cost: about 0.3 µs more per RHS evaluation than the column (8 column evaluations with a binary search over the levels); a SGN-HAN rollout takes 27.4 ms instead of 24.6 ms.
- Tests (`tests/test_gridded_weather.cpp`):
  - node reproduction at the level heights, hydrostatic consistency (dp/dz = −ρg within 2 %);
  - time interpolation and its derivative;
  - wind gradient vs finite differences;
  - omega → w;
  - antimeridian on a synthetic global grid (an ISA column comes back as ISA);
  - clamping and coverage, the ground-speed bound;
  - a scenario flown through GFS winds.
