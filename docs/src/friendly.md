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
| `parse_course` | `095`, `095M`, `095 MAG`, `113 deg M` (magnetic), `095T`, `095 TRUE`, radials `R095`, `R-095` |
| `parse_magnetic_variation` | `1.5W`, `W1.5`, `2E`, `-1.5` (east positive) |

- Datum inference: `resolve_datum` with a `DatumContext` (transition altitude, QNH) treats an altitude with no written datum as a flight level at or above the transition altitude, and as QNH below it.
- `parse_altitude_window` returns one window per datum:
  - `FL100` and `at 5000 ft` mean ±100 ft;
  - at or above: `at or above X`, `above X`, `5000A`;
  - at or below: `at or below X`, `below X`, `FL150B`;
  - ranges: `between X and Y`, `X-Y`; a bare first bound takes the unit and datum words of the second (`1000-2000 m MSL`) but never an FL datum; a range straddling the transition altitude gives a QNH floor plus an FL ceiling.
- AT forms collapse the box to the value with a tolerance: altitude ±100 ft (`DatumContext::at_tolerance`), speed ±5 kt / ±0.01 M.
- `parse_speed_window`:
  - a bare `250 kt` means at or below (the FMS default); `at X` is an AT;
  - also `at or above`, `min` / `max`, `between X and Y`, `200-250 kt`;
  - CAS/Mach pairs (`280 kt/M0.76`, `280/.76`, `between 250/.70 and 280/.76`): the knots are CAS; CAS below the crossover altitude, Mach above; a Mach tolerance only for AT;
  - both bounds must use one basis.
- `parse_time_window` (RTA, in elapsed seconds):
  - `at 06:30Z` (± the default tolerance), `at 06:30:00Z ±15 s`;
  - `at or after` / `not before` / `after`; `at or before` / `not after` / `before`; `between T1 and T2`;
  - times of day, ISO 8601, or elapsed durations (`at 1380 s +/- 6 s`).
