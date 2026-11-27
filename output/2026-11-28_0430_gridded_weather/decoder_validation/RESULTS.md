# decoder_validation

**Purpose:** check the GRIB2 decoder on real messages from both producers, without a third-party reference decoder.

**Inputs:**
- `data/weather/gfs_20261127_12z_f000.grib2`: 86 messages, 57×73 at 0.25°. The NOMADS filter re-encodes them with simple packing (template 5.0).
- `tests/data/weather/gfs_20261127_12z_f000_tmp250_global.grib2`: the original global GFS T at 250 hPa, 1440×721, complex packing with second-order spatial differencing (template 5.3).
- `tests/data/weather/ecmwf_20261127_12z_0h_t250_u250.grib2`: ECMWF open-data T and u at 250 hPa, 1440×721, CCSDS packing (template 5.42).

**Artifacts:**
- [test_summary.txt](test_summary.txt): the `[grib2]` and `[gridded]` test cases (13 cases, 33459 assertions, all pass).
- [original_messages_inventory.txt](original_messages_inventory.txt) and [gfs_inventory_and_vvts_profile.txt](gfs_inventory_and_vvts_profile.txt): output of `strangetide grib`.

## Results

| Check | Result |
|---|---|
| GFS T 250 hPa, complex packing (5.3) vs the simple-packed copy (5.0), 4161 points | largest difference **3.05e-5 K** (float rounding): the two decodes are identical |
| Global 5.3 field range | 190–250 K, no unpacking artefacts |
| ECMWF T 250 hPa (5.42) vs GFS, 4161 points | bias **+0.29 K**, rms **0.49 K** |
| ECMWF u 250 hPa (5.42) vs GFS | rms **2.3 m/s** |
| Antimeridian crop of the global field (170–190°E) | 43 columns from 174.75°E; values at 175, 180 and 184°E identical to the global field |
| Synthetic messages | scanning modes 0x00, 0x40 and 0xC0 and a bit-map with missing points map to the canonical order; truncated, unterminated and junk input give `grib2.truncated` / `grib2.corrupt` and no fields |

## Profile at VVTS (10.82°N, 106.66°E), 2026-11-27T13:00Z

Interpolated between the 12Z analysis and the +3 h forecast (excerpt of [gfs_inventory_and_vvts_profile.txt](gfs_inventory_and_vvts_profile.txt)):

| h (ft) | p (hPa) | Hp (ft) | T (K) | ISA dev | wind | w (m/s) |
|---|---|---|---|---|---|---|
| 0 | 1013.1 | 5 | 300.8 | +12.7 | 149°/8 kt | −0.002 |
| 10000 | 711.4 | 9464 | 284.0 | +14.6 | 045°/11 kt | +0.014 |
| 25000 | 401.9 | 23466 | 260.1 | +18.5 | 073°/10 kt | −0.006 |
| 35000 | 265.0 | 32757 | 237.7 | +14.5 | 132°/5 kt | +0.009 |

In this warm tropical column, FL350 (pressure altitude 35000 ft) lies near 37,250 ft geometric height.
