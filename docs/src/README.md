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
| [python](python.md) | optional nanobind Python binding, batch thread pool and plotting (`python/`) | strangetide_core, nanobind |

**Experimental, unsupported, off by default:** sparse-NLP backend (milestone 5), in [`src/nlp/`](../../src/nlp). Replay-verified on all 13 scenarios ([matrix batch](../../output/2026-11-28_1414_nlp_matrix_fixes/README.md); 4 before the [matrix fixes](../reviews/2026-11-28_gemini_nlp_matrix_fixes.md)), but 0.5–300 s per solve. `-DSTRANGETIDE_EXPERIMENTAL_NLP=ON` builds the CasADi-free library `strangetide_nlp_support` (every toolchain); `arrival_nlp` (`strangetide_nlp`) also needs `-DSTRANGETIDE_WITH_CASADI=ON`.

| Source | Feature | Depends on |
|---|---|---|
| [nlp/smooth_table](nlp/smooth_table.md) | C2 tensor B-spline surrogates in CasADi's coefficient layout; shape checks | table |
| [nlp/arrival_model](nlp/arrival_model.md) | reduced along-path model (template stage kernel), surrogates, native stage | simulator |
| [nlp/phases](nlp/phases.md) | fixed legal phase sequence, events, windows, caps, mesh | optimizer |
| [nlp/initial_guess](nlp/initial_guess.md) | primal guess from a native trajectory | phases |
| [nlp/warm_start](nlp/warm_start.md) | per-phase primal/dual record, remesh, structure splicing | phases |
| [nlp/replay](nlp/replay.md) | independent replay acceptance (route crossings, simulator margins), same-flight fallback comparison, interval errors, mesh refinement | arrival_model |
| [nlp/arrival_nlp](nlp/arrival_nlp.md) | CasADi/Ipopt transcription (multiple shooting, Hermite–Simpson), solve, outcome | CasADi |
| [nlp/msvcrt_heap](nlp/msvcrt_heap.md) | MinGW (UCRT) runtime bridge to the CasADi wheel: MSVCRT heap for every C++ allocation | - |
