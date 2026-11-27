# weather

- `WeatherModel::sample(t_unix, lat, lon, h_ell)` returns ambient (p, T, rho, a), ISA deviation, wind (ENU), `dW/dt`, wind gradient, geoid undulation and MSL height.
- `ColumnWeather` provides:
  - a hydrostatic column
  - a wind profile linear in height
  - an optional analytic linear shear field (gradient plus time rate)
  - a declared geoid undulation
- `wind_from(h, from_deg, speed)` converts the meteorological convention.
- [`GriddedWeather`](gridded_weather.md) implements the same interface from GRIB2 forecast grids. Consumers use only `WeatherModel`; the optimizer's certified ground-speed bound recognizes both models.
