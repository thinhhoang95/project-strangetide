# aircraft_io

- `parse_aircraft_json`, `load_aircraft_file`, `aircraft_to_json` for schema `strangetide.aircraft/1`.
- Schema errors are reported first. Physical validation runs only on a structurally complete package.
- Placards are `{"value", "unit", "basis"}`. Mach placards use unit `mach`.
- Example: [data/aircraft/synthetic_twinjet.json](../../data/aircraft/synthetic_twinjet.json).
