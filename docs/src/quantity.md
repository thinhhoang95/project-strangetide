# quantity

- JSON quantities are `{"value", "unit"}` with dimension checks. Diagnostics: `units.malformed`, `units.unknown`, `units.wrong_dimension`.
- Units: length, speed, mass, force, time, angle, angular rate, rate, mass flow, pressure, temperature delta, area, dimensionless.
- `read_table` / `table_json`: tables with per-axis units, converted to SI.
