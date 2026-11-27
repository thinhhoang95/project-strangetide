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
- **Route:** TSH Q2 BIVIM, then BISO1A/BIV1A to the VVNB 11R IF, 754 NM.
- **Solve time:**
  - 19 s before review 1 (Release, two sequences);
  - 53 s after it: the joint TOD × deceleration grid that fixes the bisection finding costs about 2.3× the rollouts (306);
  - **5.8 s** with the prefix cache (same 306 rollouts, mostly resumed).
- **Trajectory:** air time 117.5 min, trip fuel 4,352 kg, cruise fuel flow 2,216 kg/h; the same verified result before and after review 1. All STAR restrictions are met in their published basis.
- **Known limitations:** the guidance descends straight to the next floor and then levels (it is not a path VNAV). The deceleration onset can sit at the 3 NM search bound when speed persistence keeps the aircraft slow.

**Review 1** (Codex CLI, gpt-6.2-sol xhigh): [findings](reviews/2026-11-28_codex_review_1.md) and [disposition](reviews/2026-11-28_codex_review_1_disposition.md). Every High and Medium finding is fixed; 11 have no dedicated regression test yet, and two are partly fixed (replay is a sampled check; calibration against flight data).

**Review 2** (Codex gpt-6.2-sol xhigh and Antigravity Gemini 4 Neon High, in parallel): [Codex](reviews/2026-11-28_codex_review_2.md), [Gemini](reviews/2026-11-28_gemini_review_2.md), [disposition](reviews/2026-11-28_review_2_disposition.md).
- Every Critical, High and Medium finding is fixed. Two are partly fixed: replay remains a sampled check, and two boundary fixtures are still missing.
- Regression tests: `tests/test_review2.cpp`.
- Re-run of every example on the final code: batch `output/2026-11-28_0334_after_review2`.

## Additional constraints

From [plans/1127_additional_constraints.md](plans/1127_additional_constraints.md) (`tests/test_constraints.cpp`, batch `output/2026-11-28_0305_additional_constraints`).
- **RTA, altitude and speed** restrictions use the four FMS forms (AT, AT OR ABOVE/AFTER, AT OR BELOW/BEFORE, BETWEEN). Each is one box `lower <= x <= upper`; AT has `lower == upper` and an explicit tolerance:
  - RTA ±30 s (configurable per constraint or scenario);
  - altitude ±100 ft;
  - speed ±5 kt / ±0.01 M.
- **Altitude** keeps its datum: QNH below the transition altitude, flight levels above it, evaluated through the non-ISA column.
- **Speed:**
  - CAS/Mach pairs (`280/.76`) apply CAS below the pair's crossover altitude and Mach above it, in guidance, in the margins and in persisting caps;
  - the 250 kt limit below 10,000 ft becomes max(250 kt, Vmin clean + 10 kt) for an aircraft whose minimum clean speed exceeds it;
  - cumulative persistence runs until a fix clears it (`clear_speed`), and can be extended to every restriction (`speed_persistence: all`).
- **Hard vs soft:**
  - physics, masses, placards, buffet, reserve and the corridor are always hard; RTA, altitude and speed restrictions may be declared soft;
  - a strict pass first, so a feasible plan carries zero slack; only if it finds nothing are the soft kinds relaxed with a penalty `w(s² + a s)`;
  - the result is `verified_with_slack`, with FMS-style shortfalls ("UNABLE RTA SYNB: 183.8 s late", "UNABLE ALT XRAY: 2862 ft high"); replay must reproduce each shortfall.

## Performance

- **Prefix cache.** Optimizer trials that differ only in the TOD or the deceleration onset resume from engine snapshots on their shared climb/cruise prefix, and exact repeats are memoized. Results are identical to uncached rollouts (`tests/test_performance.cpp`).
- **Projection.** The geodesic projection returns its azimuth (one position call fewer) and is seeded from the last committed station extrapolated at the ground speed.
- **Measured, g++ Release:**
  - SGN-HAN: 53 s → **5.7 s** for the same verified schedule;
  - `constraints_forms`: 30.5 s → 15.0 s;
  - the full test suite (99 cases): 2 min 42 s → 29 s.
- **Deferred** (ranked by both reviewers, see the review-2 disposition): parallel rollouts, FSAL derivative reuse, per-step allocations, replay dense output.

## Partial trajectories

A run can start anywhere along the route in any phase and end at any fix or position (`tests/test_partial.cpp`, `tests/test_holds.cpp`, `tests/test_friendly.cpp`, batch `output/2026-11-28_0244_partial_trajectories`).
- **Minimal input:** position (coordinates in any common form, or a route fix), altitude and airspeed; the vertical speed is optional.
- **Planned when absent, each with an info diagnostic:** mass, fuel (from the model's own burn), initial flaps, altitude datum (from the transition altitude), cruise level, top of descent, deceleration onset, and each turn radius (from the predicted ground speed).
- **Phases:**
  - a climbing start climbs to an automatic level that fits the distance; a level or descending start keeps its level;
  - "at or below" windows before the TOD are climb constraints (level off, then resume);
  - a start past the TOD descends at once;
  - an end with no altitude below cruise needs no descent at all.
- **FMS holds:** HM (laps), HF, HA (climb/descend to an altitude in the pattern) and timed (EFC) exits. Dubins entries from any arrival direction. Level at the entry altitude. ICAO holding speeds or a stated limit.
- **Friendly forms:** `FL350`, `250 kt`, `M0.78`, `+2000 fpm`, `N10 49.10 E106 39.03`, `at or below FL150`, `130-155 kt`, `06:35Z`, `"20 NM"`. See [src/friendly.md](src/friendly.md).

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
| Clock and infeasible RTA: 600 s, bound 545.45 s, a 530 s window provably unreachable | `test_simulator.cpp` | pass: the 120 km crossing is simulated at (a + h)/a × 600 s ± 0.05 s; the proof uses a certified bound; a wrong cap is overruled by a verified baseline |
| Transit: 0 to 1 at 0.05/s reaches 0.5 at 10 s and 1 at 20 s for steps 1.0, 0.7 and 0.25 s | `test_actuators.cpp` | pass (exact to 1e-9) |
| Speed gate plus spoiler/flap conflict inside one outer step; order, margins, travel, repeatability | `test_actuators.cpp` | pass |
| Physics: `(T-D)V = m(g h-dot + V V-dot)`; `m0 - mf = integral of FF dt`; analytic shear in all three projections; buffet-infeasible wings-level state | `test_dynamics.cpp`, `test_simulator.cpp` | pass |
| Whole-flight replay: TF fly-by and fly-over, RF, dateline, deliberately inserted between-node violation, RK4 step halving against Dormand-Prince | `test_route.cpp`, `test_simulator.cpp` | pass |

Not yet covered from that table:
- bank lag at a shrinking limit
- gear-in-transit overspeed
- reserve exhaustion as a scenario (the reserve margin is computed)
- AD directional derivatives (no AD backend yet)
- an arrival with no legal deceleration

The short route with no cruise is now covered by `test_partial.cpp`.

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
- **Fixed-route optimizer.**
  - A backward energy/distance estimate centres the descent window. A TOD × deceleration grid is sampled first, and bisection runs only inside brackets the samples established. The latest feasible TOD is then refined on fuel by golden section.
  - The RTA root search on Mach brackets one window's signed crossing-time residual. Sequences are compared at the best Mach.
  - Acceptance requires replay (adaptive Dormand-Prince plus extremum search) agreeing within 1 s at crossings and 0.1 % of trip fuel. The winner is chosen by *replayed* objective, with a tie tolerance.
  - One wall-time budget covers search, replay and output. On the deadline, the best verified candidate or the verified baseline is returned; otherwise the outcome is `search_exhausted` with the closest diagnostic.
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
