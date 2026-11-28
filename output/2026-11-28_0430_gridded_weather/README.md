# Batch 2026-11-28 04:30 — gridded forecast weather (GRIB2)

Gridded weather from GRIB2 forecast files: the GRIB2 decoder (simple, complex, complex with spatial differencing, CCSDS packing), and the gridded weather model built on it ([grib2](../../docs/src/grib2.md), [gridded_weather](../../docs/src/gridded_weather.md)).

Commands:

```
strangetide fly data/scenarios/sgn_han_b738.json --optimize --out output/2026-11-28_0430_gridded_weather/sgn_han_column
strangetide fly data/scenarios/sgn_han_b738_gfs.json --optimize --out output/2026-11-28_0430_gridded_weather/sgn_han_gfs
strangetide fly output/2026-11-28_0430_gridded_weather/<variant>/scenario.json --optimize --out output/2026-11-28_0430_gridded_weather/<variant>
strangetide grib data/weather/gfs_20261127_12z_f000.grib2 data/weather/gfs_20261127_12z_f003.grib2 --point "10.82,106.66" --time 2026-11-27T13:00:00Z --vertical-wind
```

**Build:** clang-cl Release (`windows-release`), one thread.

**Weather data:**
- NOAA GFS 0.25°, run 2026-11-27 12Z, analysis plus +3 h and +6 h, over 6–24°N / 100–114°E. It has 17 isobaric levels (1000–100 hPa) with geopotential height, temperature, u, v and omega. Source: NOMADS grib filter. Files: `data/weather/`.
- For decoder validation only: one original global GFS message and two ECMWF open-data messages, all at 250 hPa (`tests/data/weather/`).

**Flight:** SGN-HAN on the B737-800 prior. It uses the same AIRAC route, initial state, gate and optimizer settings as [the SGN-HAN batch](../2026-11-28_0052_sgn_han_b738/README.md), with the epoch moved to 2026-11-27T13:00Z to fall inside the forecast.

| # | Experiment | Weather | Outcome | Trip fuel | Time to gate | TOD | Solve |
|---|---|---|---|---|---|---|---|
| 1 | [decoder_validation](decoder_validation/RESULTS.md) | GFS 5.0 vs 5.3, ECMWF 5.42 vs GFS | complex packing bit-exact (3e-5 K); ECMWF vs GFS T bias 0.29 K, rms 0.49 K, u rms 2.3 m/s | | | | |
| 2 | [sgn_han_column](sgn_han_column/RESULTS.md) | column: ISA+8, 270°/40 kt at FL350 (reference) | `verified_feasible` | 4351.6 kg | 7050.2 s | 161.6 NM | 3.75 s |
| 3 | [sgn_han_gfs](sgn_han_gfs/RESULTS.md) | GFS f000–f006, interpolated in time | `verified_feasible` | 4288.4 kg | 6889.0 s | 164.4 NM | 4.34 s |
| 4 | [sgn_han_gfs_vertical_wind](sgn_han_gfs_vertical_wind/RESULTS.md) | as 3, plus vertical wind from omega | `verified_feasible` | 4288.3 kg | 6889.0 s | 164.5 NM | 4.37 s |
| 5 | [sgn_han_gfs_steady](sgn_han_gfs_steady/RESULTS.md) | the 12Z analysis only, held steady | `verified_feasible` | 4452.5 kg | 7059.3 s | 163.8 NM | 7.15 s |

**Findings:**
- **Decoders:**
  - The complex-packing decoder (GFS) reproduces the simple-packed copy of the same analysis to float rounding.
  - The CCSDS decoder (ECMWF, through libaec) gives fields that agree with an independent GFS analysis to meteorological accuracy.
- **GFS vs the column assumption:** the forecast is ISA+14 to +18 K with light winds along the route, instead of the assumed ISA+8 and 40 kt westerly. Results:
  - cruise TAS rises by 6 kt, and the cruise wind component goes from −10 kt to +6 kt;
  - the flight is 161 s shorter and burns 63 kg (1.5 %) less;
  - the optimizer picks the same Mach (M0.740) and a TOD 2.8 NM earlier.
- **Cost:** a gridded sample adds about 0.33 µs per RHS evaluation, about 13 %: 27.4 ms vs 24.6 ms per full rollout. The solve takes 4.34 s instead of 3.75 s.
- **Vertical wind:** converting omega to w changes the result by 0.1 kg; vertical velocities are below 0.03 m/s along this route.
- **Time interpolation:** holding the 12Z analysis steady barely changes the cruise. In the arrival, however, two procedure speed limits are missed by 1.0 kt and 0.1 kt at the 25 NM baseline deceleration. The optimizer then needs a 45 NM deceleration, which costs 164 kg. Arrival speed margins are sensitive to how the wind evolves over 2 h, so the forecast times matter.

**Re-check after the review-3 weather fixes (2026-11-28, branch `fix/weather-review3`):**
- The fixes cover the GRIB2 decoder edge cases, the gridded-weather validation, the certified temperature bound, and the scenario's check of the predicted flight against the forecast coverage.
- Cases 2–5, and the VVTS profile of case 1, were rerun with the clang-cl Release CLI, built once from this branch and once from its base commit.
- Every `baseline.csv` / `optimized.csv` and the profile are byte-identical between the two builds; the JSON files differ only in `wall_time_s`. A 2 M-sample checksum of `GriddedWeather::sample` along a GFS path is also bit-identical.
- So the numbers above are unchanged by these fixes:
  - none of these flights has an RTA, so the tighter certified ground-speed bound plays no part;
  - every flight stays inside the grid and the forecast times, so the new load-time check passes silently;
  - the steady case (one valid time) is no longer counted as clamped at every sample, which no artifact here reports.
- The artifacts in this folder come from an earlier commit than that base (even the column reference differs from it), so they are kept as the record of that run and were not regenerated.
- Decoder validation: the GFS 5.3 vs 5.0 difference (3.05e-5 K) and the ECMWF vs GFS statistics are unchanged; [the decoder feature map](../../docs/src/grib2.md) lists the synthetic coverage added since.
