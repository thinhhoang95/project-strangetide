# Forecast weather samples

| File | Content |
|---|---|
| `gfs_20261127_12z_f000.grib2`, `_f003`, `_f006` | NOAA NCEP GFS 0.25°, run 2026-11-27 12Z, analysis and +3 h / +6 h forecasts. Area 6–24°N, 100–114°E. 17 isobaric levels (1000–100 hPa): HGT, TMP, UGRD, VGRD, VVEL, plus PRMSL. Subset with the NOMADS grib filter (simple packing). |

Used by [sgn_han_b738_gfs.json](../scenarios/sgn_han_b738_gfs.json), `tests/test_grib2.cpp` and `tests/test_gridded_weather.cpp`.

**Source and terms:** NOAA/NCEP Global Forecast System, obtained from NOMADS (https://nomads.ncep.noaa.gov). U.S. government work, not subject to copyright in the United States.
