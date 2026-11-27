# quantity

- JSON quantities are `{"value", "unit"}` or a compact `"<number> <unit>"` string (`"20 NM"`, `"1015 hPa"`, `"58 t"`), with dimension checks. A bare number is still an error.
  - Diagnostics: `units.malformed`, `units.unknown`, `units.wrong_dimension`.
- Units: length, speed, mass, force, time, angle, angular rate, rate, mass flow, pressure, temperature delta, area, dimensionless.
- `read_table` / `table_json`: tables with per-axis units, converted to SI.
