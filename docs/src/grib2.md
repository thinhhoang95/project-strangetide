# grib2

GRIB edition 2 decoder for forecast grids (`strangetide::grib2`).

- `read_file(path, options, diags)` / `decode(bytes, size, options, diags)` return one `Field` per supported message:
  - its parameter (discipline, category, number, short name `t`, `u`, `v`, `w` (omega), `wz`, `gh`, `z`, `r`, `q`, `pres`, `prmsl`, else `d.c.n`);
  - centre, reference time, lead time and valid time (unix s), level type and value (isobaric in Pa; NaN when the scale or the value is missing), the second fixed surface (`level_type2`, `level2`: 255 / NaN for a single level, else the field is a layer), ensemble member;
  - grid and values.
- Supported templates:

  | Section | Templates |
  |---|---|
  | grid (3) | 3.0 regular lat/lon (micro-degrees or basic angle / subdivisions, increments given or derived, every scanning mode); a row direction that contradicts La1/La2 is refused |
  | product (4) | 4.0 analysis/forecast at a level, 4.1 ensemble member; lead time in minutes to 12-hour units |
  | packing (5) | 5.0 simple, 5.2 complex, 5.3 complex with 1st/2nd-order spatial differencing (GFS), 5.42 CCSDS through libaec 1.1.3 (ECMWF) |
  | bit-map (6) | explicit bit-map and "previously defined" (254: the last one in the message, dropped by a grid of another size); missing points are NaN |

- Complex packing:
  - group references, widths and lengths are octet-aligned;
  - octet 20 is the width of the group references (0 is valid: every reference is 0); a constant field has no groups (NG = 0) and decodes to R, as NCEP g2c does;
  - missing-value management 0/1/2 with primary and secondary missing values; a zero-width group is missing when its reference is all ones in octet-20 bits (as g2c and ecCodes decide it);
  - spatial differencing (5.3) is undone over the non-missing values in order. The first one or two original values are unsigned and only the overall minimum of the differences is sign-and-magnitude (data template 7.3 note 4), as NCEP g2c and ecCodes read them; g2c also writes the first values with a clear top bit, so for NCEP data the two readings agree;
  - descriptors of more than 4 octets are unsupported; group width/length fields over 32 bits are corrupt.
- CCSDS packing: libaec decodes samples of `ceil(bits/8)` bytes (3-byte samples only with `AEC_DATA_3BYTE`), MSB-first when the template's flag says so. With `AEC_DATA_SIGNED` the samples are two's complement and are sign-extended from the declared bit width.
- No values at all (every point bit-mapped out) decodes to an all-NaN field.
- Values come back in one canonical order whatever the scanning mode: rows from south to north, each row from west to east (`at(i, j)`, `lon_west + i di`, `lat_south + j dj`). `LatLonGrid::periodic()` marks grids that close around the globe.
- A global grid whose first and last columns lie on one meridian (Lo1 = Lo2, e.g. 0..360° in 1441 columns), with Di given or derived, loses the repeated column and is periodic, so crops across the seam keep both sides.
- `ReadOptions` filters by short name and level type before unpacking, and crops while decoding. `crop(field, box)` keeps the box plus one cell and wraps periodic grids across the 0/360 seam and the antimeridian (a box from 175 to 185 or from −185 to −175).
- Unsupported templates (other grids, JPEG 2000 / PNG / IEEE packing, other products, bit-maps predefined by the centre) give one `grib2.unsupported` warning per kind and file, and the field is skipped. Corrupt or truncated data gives `grib2.corrupt` / `grib2.truncated`, never garbage values: a bit-map shorter than the grid, a "previously defined" bit-map with none before it. GRIB1 messages are skipped (`grib2.edition`).
- `inventory(bytes)`: a header-only listing (no unpacking) for `strangetide grib`.
- On regular lat/lon grids u/v are east/north components whatever the resolution-and-component flag says: flag table 3.3 bit 5 resolves them along the grid's +i/+j (+x/+y) axes, which flag table 3.4 fixes as east and north whatever the scanning direction. Latitude and longitude are taken as WGS-84 geodetic.
- Validation (`tests/test_grib2.cpp`, [batch](../../output/2026-11-28_0430_gridded_weather/decoder_validation/RESULTS.md)):
  - GFS complex packing reproduces the simple-packed copy to 3e-5 K (the test holds it under 5e-5 K);
  - ECMWF CCSDS fields agree with GFS (T rms 0.49 K, u rms 2.3 m/s);
  - a synthetic writer (simple, complex 5.2/5.3 and CCSDS through libaec's encoder, linked into the tests only) round-trips exactly: 5.3 orders 1 and 2 with first values whose top bit is set, zero-width references, no groups, missing-value management 1 and 2, CCSDS at 7 to 32 bits, MSB/LSB, 3/4-byte samples, signed samples;
  - bit-maps (explicit, 254 across 255, 254 with none, predefined, truncated, stale after a new grid), every scanning mode (0x00, 0x40, 0xC0, 0x10, 0x20), a contradicting row order, layers and missing levels, a Lo1 = Lo2 global grid cropped across 0°, descriptor widths it cannot read, malformed input.
