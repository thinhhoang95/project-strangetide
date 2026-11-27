# friendly

Human-friendly text forms for scenario input. Each parser returns SI values with the basis or datum kept explicit, or `nullopt` plus a `friendly.*` diagnostic.

| Parser | Accepts |
|---|---|
| `parse_altitude` | `FL350`, `5000 ft`, `5000ft QNH`, `1500 m MSL`, `3000 ft AMSL`, `STD`, `HAE` |
| `parse_speed` | `250 kt` (IAS), `250 KCAS`, `450 KTAS`, `M0.78`, `.78`, `Mach 0.8`, `130 m/s TAS`, `480 kt GS` |
| `parse_vertical_speed` | `+2000 fpm`, `-1500 ft/min`, `-8 m/s` |
| `parse_position` | `10.8183,106.6506`, `10.8183N 106.6506E`, `N10 49.10 E106 39.03`, `N1049.1 E10639.0`, `104906N1063902E`, `-33.9,151.2` |
| `parse_duration` | `90 s`, `1.5 min`, `1:30` |
| `parse_time` | `06:30Z` (on the epoch's date), ISO 8601 |
| `parse_angle_deg` | `266`, `266 deg`, `266T` |
| `parse_distance` | `20 NM`, `5 km`, `1500 m`, `3000 ft` |
| `parse_turn` | `L`, `LEFT`, `R`, `RIGHT` |

- Datum inference: `resolve_datum` with a `DatumContext` (transition altitude, QNH) treats an altitude with no written datum as a flight level at or above the transition altitude, and as QNH below it.
- `parse_altitude_window` returns one window per datum:
  - `FL100` and `at 5000 ft` mean ±100 ft;
  - at or above: `at or above X`, `above X`, `5000A`;
  - at or below: `at or below X`, `below X`, `FL150B`;
  - ranges: `between X and Y`, `X-Y`; a range straddling the transition altitude gives a QNH floor plus an FL ceiling.
- `parse_speed_window`:
  - a bare `250 kt` means at or below (the FMS default); `at X` means ±5 kt or ±0.01 M;
  - also `at or above`, `min` / `max`, `between X and Y`, `200-250 kt`;
  - both bounds must use one basis.
