# Feature map: `src/`

One page per source file in [`src/`](../../src). Headers are in `include/strangetide/` with the same stem.

| Source | Feature | Depends on |
|---|---|---|
| [diagnostics](diagnostics.md) | machine-readable errors, warnings and info with source ids | - |
| [atmosphere](atmosphere.md) | USSA-1976, pressure altitude, QNH altimeter, hydrostatic column | units |
| [airdata](airdata.md) | pitot air data; IAS/CAS/EAS/TAS/Mach/GS kept distinct | units |
| [geodesy](geodesy.md) | WGS-84 geodesics (GeographicLib), radii, tangent plane | GeographicLib |
| [table](table.md) | 1-3-D multilinear tables with domain reporting and validation | diagnostics |
| [quantity](quantity.md) | unit-explicit JSON quantities and tables | table, nlohmann/json |
| [aircraft](aircraft.md) | aircraft model, validation, synthetic twinjet | table, airdata, atmosphere |
| [aircraft_io](aircraft_io.md) | aircraft package JSON (`strangetide.aircraft/1`) | aircraft, quantity |
| [weather](weather.md) | weather interface; column weather with wind gradient | atmosphere, geodesy |
| [grib2](grib2.md) | GRIB2 decoder: regular lat/lon, simple/complex/CCSDS packing, bit-maps, crop | libaec |
| [gridded_weather](gridded_weather.md) | forecast weather on isobaric lat/lon grids at several times | grib2, weather, atmosphere |
| [dynamics](dynamics.md) | 12-state point-mass right-hand side | aircraft, weather |
| [flight_plan](flight_plan.md) | typed legs and restrictions in published bases | airdata, geodesy |
| [route](route.md) | route compiler: every ARINC 424 path terminator, fly-by, fly-over, projection | flight_plan, geodesy |
| [airac](airac.md) | AIRAC text import and route-request builder (SIDs, STARs, approaches, magnetic variation) | flight_plan |
| [vnav](vnav.md) | VNAV path builder (backward, energy-exact), path queries, required gamma | dynamics, route |
| [guidance](guidance.md) | lateral/vertical guidance, VNAV PATH law, speed targets, config sequences | dynamics, route, vnav |
| [simulator](simulator.md) | event-driven rollout, margins, replay, UTC | guidance |
| [optimizer](optimizer.md) | fixed-route schedule search with replay acceptance | simulator |
| [scenario](scenario.md) | first-build scenario, JSON scenario loader | optimizer, airac |
| [report](report.md) | text, CSV and JSON reports | optimizer |
| [platform](platform.md) | process performance: opt out of Windows power throttling (EcoQoS) | - |
| [main](main.md) | `strangetide` CLI | all |
| [leg_sweep](leg_sweep.md) | `strangetide sweep`: compile every procedure of a set of airports | airac, route |
