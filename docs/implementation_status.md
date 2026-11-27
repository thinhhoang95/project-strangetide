# Implementation status

Status of [plans/1127_flight_trajectory_implementation_plan.md](plans/1127_flight_trajectory_implementation_plan.md)
as of 2026-11-28.

## Milestones

| Milestone | Status | Where |
|---|---|---|
| 1. Contract and analytic core | **Done** | typed plan/weather/aircraft schemas, 12-state model, synthetic aircraft, air data, physical actuators |
| 2. First complete 4D flight | **Done** | route compiler, event-driven guidance and rollout, RTA/metering fix, stabilized gate, reserve accounting, result/replay format |
| 3. One calibrated variant | Not started | needs FCOM/FPPM or flight data and the Python batch binding |
| 4. Fixed-route optimization | **Done (first version)** | bounded Mach/TOD/deceleration search, configuration enumeration, RTA root search, replay acceptance, timeout fallback |
| 5. Sparse optimization and tuning | Not started | needs the optional CasADi/Ipopt backend |

The plan's **first build target** runs as `strangetide demo` and is covered by
`tests/test_optimizer.cpp`.

**Real-route check: SGN-HAN on a 737-800 prior** (`tests/test_sgn_han.cpp`,
batch `output/2026-11-28_0052_sgn_han_b738`).
- **Route:** TSH Q2 BIVIM, then BISO1A/BIV1A to the VVNB 11R IF, 754 NM. The search is verified feasible in 19 s (Release, two sequences).
- **Trajectory:** air time 117.5 min, trip fuel 4,352 kg, cruise fuel flow 2,216 kg/h. All STAR restrictions are met in their published basis.
- **Known limitations:** the guidance descends straight to the next floor and then levels (it is not a path VNAV). The deceleration onset can sit at the 3 NM search bound when speed persistence keeps the aircraft slow.

## Module map

| Plan component | Header | Notes |
|---|---|---|
| Atmosphere, vertical coordinates | `atmosphere.hpp` | USSA-1976 layers; pressure altitude; QNH altimeter; hydrostatic column with stated MSL pressure and ISA deviation |
| Air data | `airdata.hpp` | isentropic pitot (subsonic + Rayleigh), `log1p`/`expm1`; IAS, CAS, EAS, TAS, Mach and GS kept distinct |
| Geodesy | `geodesy.hpp` | GeographicLib geodesics behind a pimpl; WGS-84 radii; local tangent plane |
| Aircraft package | `aircraft.hpp`, `quantity.hpp` | unit-explicit JSON (`strangetide.aircraft/1`), schema and physical validation, per-engine tables, placards with basis, IAS calibration per detent |
| Weather | `weather.hpp` | column weather: wind profile in height and analytic linear shear field, with gradient and time derivative for `A_W` |
| Dynamics | `dynamics.hpp` | one realized load for C_L, induced drag, gamma-dot and psi-dot; lift and command clipping; Earth-frame transport terms selectable |
| Flight plan and route compiler | `flight_plan.hpp`, `route.hpp` | IF/TF/RF, fly-by (bisector crossing), fly-over (S-turn rejoin); first unsupported leg or discontinuity reported with source id |
| AIRAC import | `airac.hpp` | fixes, navaids, airports, airways (both directions), SID/STAR/APPTR/FINAL; restrictions keep published basis (FL vs QNH, IAS) |
| Guidance | `guidance.hpp` | path following with curvature feed-forward and roll anticipation; climb/cruise/idle-descent/altitude-hold; speed schedules, restriction planning, configuration sequencing |
| Events, rollout, replay | `simulator.hpp` | RK4 (event-aligned) and adaptive Dormand-Prince 5(4); scheduled and state events; priority order; margins; interior extremum search |
| Optimizer | `optimizer.hpp` | see "Fixed-route optimizer" below |
| Scenarios, reports, CLI | `scenario.hpp`, `report.hpp`, `src/main.cpp` | `demo`, `fly`, `route`, `bench`, `aircraft-dump` |

## Plan section 5 fixtures to tests

| Fixture | Test | Result |
|---|---|---|
| Air data and source units (FL350 M0.78: p 23,842 Pa, TAS 231.30 m/s, CAS 136.03 m/s / 264.42 kt; independent inverse; both sides of the tropopause) | `test_airdata.cpp` | pass |
| IAS placard with synthetic nonzero IAS-CAS calibration moves its extension event | `test_actuators.cpp` "IAS placard with nonzero calibration" | pass: moves by the predicted 3 kt amount (~7 s) |
| Constant-wind turn: R 8,747.15 m, quarter turn 68.70 s, 10 m/s east wind shifts endpoint 687.0 m | `test_dynamics.cpp` | pass |
| Transient pull-up: gamma 5 deg, gamma-dot 0.01 rad/s, psi-dot 0.02755 rad/s | `test_dynamics.cpp` | pass, plus the clipped (unattainable) case |
| Descent deceleration: 0 at 40.79 kN, +0.0966 at 35 kN, -0.1534 m/s^2 at 50 kN; geometric -3 deg path in wind | `test_dynamics.cpp` | pass |
| Clock and infeasible RTA: 600 s, bound 545.45 s, a 530 s window provably unreachable | `test_simulator.cpp` | pass: optimizer returns `demonstrably_unreachable` |
| Transit: 0 to 1 at 0.05/s reaches 0.5 at 10 s and 1 at 20 s for steps 1.0, 0.7 and 0.25 s | `test_actuators.cpp` | pass (exact to 1e-9) |
| Speed gate plus spoiler/flap conflict inside one outer step; order, margins, travel, repeatability | `test_actuators.cpp` | pass |
| Physics: `(T-D)V = m(g h-dot + V V-dot)`; `m0 - mf = integral of FF dt`; analytic shear in all three projections; buffet-infeasible wings-level state | `test_dynamics.cpp`, `test_simulator.cpp` | pass |
| Whole-flight replay: TF fly-by and fly-over, RF, dateline, deliberately inserted between-node violation, RK4 step halving against Dormand-Prince | `test_route.cpp`, `test_simulator.cpp` | pass |

Not yet covered from that table:
- bank lag at a shrinking limit
- gear-in-transit overspeed
- reserve exhaustion as a scenario (the reserve margin is computed)
- AD directional derivatives (no AD backend yet)
- a short route with no cruise
- an arrival with no legal deceleration

## Design decisions and stated approximations

- **Frame.** Lat/lon/ellipsoidal height state with the local-level frame's transport rate (`earth_frame_terms`). Earth rotation (Coriolis) is neglected. Wings-level flight then follows the ellipsoidal geodesic (tested over 500 km). The plan's flat fixtures run with the terms off. Polar operation (|lat| > 89 deg) is rejected explicitly.
- **Gravity.** `g0 (r0/(r0+z))^2`, consistent with geopotential altitude. Can be switched to constant.
- **Geoid.** Each weather model declares a constant undulation. A gridded geoid (EGM) is not bundled.
- **ISA deviation.** Temperature offset by geopotential height, with closed-form hydrostatic pressure from a stated MSL boundary pressure. Standard ISA is the explicit fallback.
- **Actuators.** Constant physical rates per transition. Detent arrivals are scheduled events at exact analytic times, so the integrator step never sets a response time. Commanded detent, transit and actual position are separate. Placards are not interpolated: in transit the higher detent's VFE applies. A flap selection waits for speedbrake retraction where the two would overlap.
- **Lift.** Guidance commands gamma-dot. `n_req` is clipped to the commanded authority and then to C_Lmax (including the signed spoiler increment), and the realized n drives C_L, drag, gamma-dot and psi-dot. The bank limit uses `acos(cos(gamma)/n_avail)` and reports wings-level infeasibility.
- **Margins.** Each margin is signed and stays in the constraint's own unit and basis:
  - QNH altitude at the QNH setting, flight levels as pressure altitude.
  - IAS restrictions through the configuration's calibration.
  - RTA at the actual crossing event, and fly-by restrictions at the bisector.

  Continuous margins are evaluated at every accepted step and every event. Replay adds an interior extremum search.
- **Fixed-route optimizer.** A backward energy/distance estimate brackets the top of descent. The deceleration onset is the latest gate-feasible station (bisection). The top of descent is the latest altitude-feasible station (bisection). An RTA root search on Mach is used only between grid points that bracket the window. Sequences are compared at the best Mach. Acceptance requires replay with adaptive Dormand-Prince plus extremum search, agreeing within 1 s at crossings and 0.1 % of trip fuel. On a deadline, the best verified candidate or the verified baseline is returned. Otherwise the outcome is `search_exhausted` with the closest diagnostic.
- **Restriction coding from AIRAC.** "At" restrictions get a +/-100 ft modelling window. See [airac_format.md](airac_format.md).

## Performance (this machine, g++ 13.2 -O2, single thread)

`strangetide bench` (first-build route, 332 NM, RK4 4 s cruise / 2 s terminal):

| Unit of work | Time |
|---|---|
| bare dynamics RHS (weather, air data, forces, no guidance or projection) | 0.84 us |
| full rollout, 1,197 steps, 4,936 RHS evaluations | p50 25.4 ms, p95 25.8 ms |
| full independent replay (Dormand-Prince 5(4), extremum search) | 74 ms |
| fixed-route optimization, first build target (about 190-210 rollouts plus replays) | 9-18 s Release, 18-28 s Debug (g++), 45-57 s Debug (MSVC) |

Profiling has not been done yet. Per-stage cost is about 5x the bare RHS. A projection warm start helped only about 6 %, so the remaining cost is spread across guidance, the weather column and table lookups.

## Not done yet

- Milestone 3: aircraft calibration, the Python (nanobind) batch API, holdout reports.
- Milestone 5: a CasADi/Ipopt multiple-shooting or collocation backend (kept optional per the license notes).
- Gridded forecast (GRIB) decoding, bundled geoid grid, terrain/AGL, ground effect (the model ends above its region of influence).
- Leg types other than IF/TF/RF (CF, DF, holds, vectors) and climb-phase SIDs.
- Engine-out, takeoff/landing, drift-down.
- Checkpointed rollouts to reuse the cruise prefix across optimizer candidates (the next easy speed-up).
