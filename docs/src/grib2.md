# grib2

GRIB edition 2 decoder for forecast grids (`strangetide::grib2`).

- `read_file(path, options, diags)` / `decode(bytes, size, options, diags)` return one `Field` per supported message:
  - its parameter (discipline, category, number, short name `t`, `u`, `v`, `w` (omega), `wz`, `gh`, `z`, `r`, `q`, `pres`, `prmsl`, else `d.c.n`);
  - centre, reference time, lead time and valid time (unix s), level type and value (isobaric in Pa), ensemble member;
  - grid and values.
- Supported templates:

  | Section | Templates |
  |---|---|
  | grid (3) | 3.0 regular lat/lon (micro-degrees or basic angle / subdivisions, increments given or derived, every scanning mode) |
  | product (4) | 4.0 analysis/forecast at a level, 4.1 ensemble member; lead time in minutes to 12-hour units |
  | packing (5) | 5.0 simple, 5.2 complex, 5.3 complex with 1st/2nd-order spatial differencing (GFS), 5.42 CCSDS through libaec 1.1.3 (ECMWF) |
  | bit-map (6) | explicit bit-map and "previously defined" (254); missing points are NaN |

- Complex packing:
  - group references, widths and lengths are octet-aligned;
  - missing-value management 0/1/2 with primary and secondary missing values;
  - spatial differencing is undone over the non-missing values in order.
- CCSDS packing: libaec decodes samples of `ceil(bits/8)` bytes (3-byte samples only with `AEC_DATA_3BYTE`), MSB-first when the template's flag says so.
- Values come back in one canonical order whatever the scanning mode: rows from south to north, each row from west to east (`at(i, j)`, `lon_west + i di`, `lat_south + j dj`). `LatLonGrid::periodic()` marks grids that close around the globe.
- `ReadOptions` filters by short name and level type before unpacking, and crops while decoding. `crop(field, box)` keeps the box plus one cell and wraps periodic grids across the 0/360 seam and the antimeridian (a box from 175 to 185 or from −185 to −175).
- Unsupported templates (other grids, JPEG 2000 / PNG / IEEE packing, other products) give one `grib2.unsupported` warning per kind and file, and the message is skipped. Corrupt or truncated data gives `grib2.corrupt` / `grib2.truncated`, never garbage values. GRIB1 messages are skipped (`grib2.edition`).
- `inventory(bytes)`: a header-only listing (no unpacking) for `strangetide grib`.
- On regular lat/lon grids u/v are east/north components whatever the resolution-and-component flag says; latitude and longitude are taken as WGS-84 geodetic.
- Validation (`tests/test_grib2.cpp`, [batch](../../output/2026-11-28_0430_gridded_weather/decoder_validation/RESULTS.md)):
  - GFS complex packing reproduces the simple-packed copy to 3e-5 K;
  - ECMWF CCSDS fields agree with GFS (T rms 0.49 K, u rms 2.3 m/s);
  - synthetic messages cover the scanning modes, bit-maps and malformed input.
