# GRIB2 decoder test messages

| File | Content | Packing |
|---|---|---|
| `gfs_20261127_12z_f000_tmp250_global.grib2` | NOAA NCEP GFS 0.25° global, run 2026-11-27 12Z analysis, temperature at 250 hPa: one original message, byte range of `gfs.t12z.pgrb2.0p25.f000` | 5.3 complex packing with spatial differencing |
| `ecmwf_20261127_12z_0h_t250_u250.grib2` | ECMWF IFS open data 0.25° global, run 2026-11-27 12Z, step 0: temperature and u wind at 250 hPa, two original messages | 5.42 CCSDS |

**Sources and terms:**
- GFS: NOAA/NCEP, from NOMADS (https://nomads.ncep.noaa.gov). U.S. government work, not subject to copyright in the United States.
- ECMWF: open data from https://data.ecmwf.int, Copyright © 2026 European Centre for Medium-Range Weather Forecasts (ECMWF). Licensed under Creative Commons Attribution 4.0 International (CC BY 4.0), https://creativecommons.org/licenses/by/4.0/. Messages are unmodified; this repository's code decodes them.
