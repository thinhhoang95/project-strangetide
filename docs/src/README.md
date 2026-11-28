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
| [dynamics](dynamics.md) | 12-state point-mass right-hand side | aircraft, weather |
| [flight_plan](flight_plan.md) | typed legs and restrictions in published bases | airdata, geodesy |
| [route](route.md) | route compiler: TF/RF, fly-by, fly-over, projection | flight_plan, geodesy |
| [airac](airac.md) | AIRAC text import and route-request builder | flight_plan |
| [guidance](guidance.md) | lateral/vertical guidance, speed targets, config sequences | dynamics, route |
| [simulator](simulator.md) | event-driven rollout, margins, replay, UTC | guidance |
| [optimizer](optimizer.md) | fixed-route schedule search with replay acceptance | simulator |
| [scenario](scenario.md) | first-build scenario, JSON scenario loader | optimizer, airac |
| [report](report.md) | text, CSV and JSON reports | optimizer |
| [main](main.md) | `strangetide` CLI | all |

Sparse-NLP backend (milestone 5), in [`src/nlp/`](../../src/nlp). The CasADi-free part is the library `strangetide_nlp_support` (every toolchain). `arrival_nlp` is the optional `strangetide_nlp` (`-DSTRANGETIDE_WITH_CASADI=ON`).

| Source | Feature | Depends on |
|---|---|---|
| [nlp/smooth_table](nlp/smooth_table.md) | C2 tensor B-spline surrogates in CasADi's coefficient layout; shape checks | table |
| [nlp/arrival_model](nlp/arrival_model.md) | reduced along-path model (template stage kernel), surrogates, native stage | simulator |
| [nlp/phases](nlp/phases.md) | fixed legal phase sequence, events, windows, caps, mesh | optimizer |
| [nlp/initial_guess](nlp/initial_guess.md) | primal guess from a native trajectory | phases |
| [nlp/warm_start](nlp/warm_start.md) | per-phase primal/dual record, remesh, structure splicing | phases |
| [nlp/replay](nlp/replay.md) | independent replay acceptance, interval errors, mesh refinement | arrival_model |
| [nlp/arrival_nlp](nlp/arrival_nlp.md) | CasADi/Ipopt transcription (multiple shooting, Hermite–Simpson), solve, outcome | CasADi |
| [nlp/msvcrt_heap](nlp/msvcrt_heap.md) | MinGW runtime bridge to the CasADi wheel | - |
