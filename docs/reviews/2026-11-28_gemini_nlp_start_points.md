# Sparse NLP Start Points & Climb Phase (2026-11-28)

## Executive Summary

Starting from `e85c2fe` on branch `feat/nlp-start-points` (after the 13/13 default-start matrix sprint), we extended the experimental sparse multiphase NLP so that it verifies from any flight phase and start point—including low-altitude `t = 0`, mid-climb, cruise capture, mid-cruise, exact restricted-fix crossings, in-hold starts, mid-flap/gear transits, and the final 60 s before the gate—while rejecting structurally unrepresentable starts fail-fast in `< 1 ms` with zero Ipopt calls.

- **Start-point sweep (17 start kinds × all scenarios):**
  - **Before (`841a496`, 13 existing scenarios, 139 non-skipped starts):** `106` verified (`76.3 %`), `0` unsupported, **`6` unverified**, **`27` failed** (82 skipped).
  - **After (`120d664`, all 15 scenarios including `partial_short_hop` and `partial_climb_gate`, 159 non-skipped starts):** **`154` verified (`96.9 %`)**, **`5` fast `Unsupported` (`0.000 s`, zero Ipopt calls)**, **`0` unverified**, **`0` failed** (96 skipped). Batch: [2026-11-28_1920_nlp_start_sweep](../../output/2026-11-28_1920_nlp_start_sweep/README.md).
  - On the original 13 scenarios alone: `134 / 139` verified + `5 / 139` fast `Unsupported` (`0` unverified, `0` failed).
- **Default-start matrix regression:** **15 / 15 verified (100 %, exit 0)** in [2026-11-28_2043_nlp_matrix_regression](../../output/2026-11-28_2043_nlp_matrix_regression/README.md) (10/13 existing scenarios bit-for-bit identical to `1414`; `constraints_soft_rta` same fuel / improved crossing error `0.100 → 0.028 s`; `sgn_han_b738` −4.1 kg better fuel; `sgn_han_b738_gfs` same fuel within `0.01 kg` and 42 s faster; both new climb scenarios verified).
- **Test suite:** **203 / 203 ctests passed (100 %)** (`bash agy/test.sh`), zero compiler warnings in `bash agy/build.sh`.
- **Hard constraints honoured:** Replay acceptance tolerances, hard margins, soft-constraint shortfall checks, and same-flight fallback selection were untouched; no existing scenario or aircraft file was modified; zero native-side edits were required.

### Commits on `feat/nlp-start-points`

1. `841a496` — Add `start-sweep` subcommand to `tools/nlp/nlp_experiments.cpp`.
2. `886eb16` — Add `NlpOutcome::Unsupported`, `unsupported_result`, empty-spec fail-fast, and fail-fast start validation in `derive_arrival_spec`; update Python bindings and experiment driver.
3. `c16d62a` — Fix hold-start bug, exact-crossing start bug (`start_windows`, persisting speed limits, CA/FA/VA `alt.*`), and mid-flap/gear transit start derivation, plus unit and CasADi tests.
4. `3fb6f34` — Implement `PhaseKind::Climb` (all 4 topologies + TOC level-off + ascending 10,000 ft speed-limit release), fixed-path turn bank fail-fast, `TOSCA` `bank_limited` release, replay-guided violation/shifted-arc refinement, 5 NM `time_affine` gridded weather spacing, `--start` CLI option, and new synthetic climb scenarios (`partial_short_hop.json`, `partial_climb_gate.json`).
5. `120d664` — Add CasADi-free (`tests/test_nlp_support.cpp`) and CasADi end-to-end (`tests/nlp/test_nlp_casadi.cpp`) tests for all 4 climb topologies and fail-fast tight-turn rejection.

---

## Coverage Matrix (Start Kind × End Kind)

The 15 scenarios partition cleanly across the four gate end kinds:
- **Gate in approach config (9 scenarios; 8 in baseline):** `constraints_forms`, `constraints_soft_altitude`, `constraints_soft_rta`, `partial_descent`, `partial_hold`, `partial_short_hop` *(new)*, `sgn_han_b738`, `sgn_han_b738_gfs`, `vvts_n500_baom1s`.
- **Gate clean in descent (1 scenario):** `app_vvts_d07l_arc`.
- **Gate in cruise (4 scenarios):** `legs_inline_friendly`, `partial_climb`, `partial_two_points`, `sid_vvts_xoba1p`.
- **Gate in climb (1 scenario; 0 in baseline):** `partial_climb_gate` *(new)*.

Legend: `V` = Verified (improved or native fallback kept), `U` = Unsupported (`< 1 s`, zero Ipopt calls), `UV` = Unverified, `F` = Failed, `—` = start kind does not occur in that column.

### Before (`841a496`, 13 existing scenarios)

| Start kind | Approach config (8) | Clean descent (1) | Cruise (4) | Climb (0) | Total |
|---|---|---|---|---|---|
| `t0` | 6/8 V, 2 F | 1/1 V | 0/4 V, 4 F | — | 7/13 V, 6 F |
| `default` | 8/8 V | 1/1 V | 4/4 V | — | 13/13 V |
| `climb_25` | 0/2 V, 2 F | — | 0/4 V, 4 F | — | 0/6 V, 6 F |
| `climb_50` | 0/2 V, 2 F | — | 0/4 V, 4 F | — | 0/6 V, 6 F |
| `climb_75` | 0/2 V, 2 F | — | 0/4 V, 4 F | — | 0/6 V, 6 F |
| `cruise_capture` | 2/2 V | — | 3/4 V, 1 F | — | 5/6 V, 1 F |
| `mid_cruise` | 6/7 V, 1 UV | 1/1 V | 4/4 V | — | 11/12 V, 1 UV |
| `at_tod` | 8/8 V | 1/1 V | — | — | 9/9 V |
| `mid_descent` | 8/8 V | 1/1 V | — | — | 9/9 V |
| `at_restricted_fix` | 4/8 V, 4 UV | 1/1 V | 1/3 V, 2 F | — | 6/12 V, 4 UV, 2 F |
| `after_10k_capture` | 8/8 V | — | — | — | 8/8 V |
| `flap_transit` | 8/8 V | — | — | — | 8/8 V |
| `gear_transit` | 8/8 V | — | — | — | 8/8 V |
| `steady_config` | 8/8 V | — | — | — | 8/8 V |
| `in_hold` | 0/1 V, 1 UV | — | — | — | 0/1 V, 1 UV |
| `after_hold_exit` | 1/1 V | — | — | — | 1/1 V |
| `before_gate_60s` | 8/8 V | 1/1 V | 4/4 V | — | 13/13 V |
| **Total** | **83/97 V, 6 UV, 8 F** | **7/7 V** | **16/35 V, 19 F** | **—** | **106/139 V, 6 UV, 27 F** |

### After (`120d664`, all 15 scenarios)

| Start kind | Approach config (9) | Clean descent (1) | Cruise (4) | Climb (1) | Total |
|---|---|---|---|---|---|
| `t0` | 9/9 V | 1/1 V | 3/4 V, 1 U | 1/1 V | **14/15 V, 1 U** |
| `default` | 9/9 V | 1/1 V | 4/4 V | 1/1 V | **15/15 V** |
| `climb_25` | 3/3 V | — | 3/4 V, 1 U | 1/1 V | **7/8 V, 1 U** |
| `climb_50` | 3/3 V | — | 3/4 V, 1 U | 1/1 V | **7/8 V, 1 U** |
| `climb_75` | 3/3 V | — | 3/4 V, 1 U | 1/1 V | **7/8 V, 1 U** |
| `cruise_capture` | 2/2 V | — | 4/4 V | — | **6/6 V** |
| `mid_cruise` | 7/7 V | 1/1 V | 4/4 V | — | **12/12 V** |
| `at_tod` | 9/9 V | 1/1 V | — | — | **10/10 V** |
| `mid_descent` | 9/9 V | 1/1 V | — | — | **10/10 V** |
| `at_restricted_fix` | 9/9 V | 1/1 V | 2/3 V, 1 U | 1/1 V | **13/14 V, 1 U** |
| `after_10k_capture` | 9/9 V | — | — | — | **9/9 V** |
| `flap_transit` | 9/9 V | — | — | — | **9/9 V** |
| `gear_transit` | 9/9 V | — | — | — | **9/9 V** |
| `steady_config` | 9/9 V | — | — | — | **9/9 V** |
| `in_hold` | 1/1 V | — | — | — | **1/1 V** |
| `after_hold_exit` | 1/1 V | — | — | — | **1/1 V** |
| `before_gate_60s` | 9/9 V | 1/1 V | 4/4 V | 1/1 V | **15/15 V** |
| **Total** | **110/110 V** | **7/7 V** | **30/35 V, 5 U** | **7/7 V** | **154/159 V, 5 U** |

---

## Root Causes and Fixes

### 1. Start-Point Sweep Harness (`841a496`)

- **File / functions:** `tools/nlp/nlp_experiments.cpp` (`cmd_start_sweep`, `compute_start_points`).
- Computes all 17 start kinds directly from the dense native optimum re-flight (`t0`, `default`, `climb_25/50/75`, `cruise_capture`, `mid_cruise`, `at_tod`, `mid_descent`, `at_restricted_fix`, `after_10k_capture`, `flap_transit`, `gear_transit`, `steady_config`, `in_hold`, `after_hold_exit`, `before_gate_60s`), skipping any start that does not occur on that flight and recording why.
- For each active start, calls `derive_arrival_spec` (returning `unsupported_result` immediately on spec rejection) and `solve_arrival` with the verified native fallback; writes `results.json` and `summary.md`. Exits non-zero if any non-skipped start is `Unverified`, `Failed`, or `Unsupported` taking `>= 1 s`.

### 2. Fail-Fast Spec Rejection & `NlpOutcome::Unsupported` (`886eb16`, extended in `3fb6f34`)

- **Root cause:** Previously, `derive_arrival_spec` only rejected timed/HA holds ahead and transit-order overlaps; unsupported starts (mid-climb before `PhaseKind::Climb`, starts above cruise before TOD, starts inside timed/HA holds, starts with flap/gear retraction, starts on/ahead of turns exceeding fixed-centreline bank authority, or starts within `min_steady` of the gate) either fell through to an infeasible 10–300 s Ipopt run or returned an ambiguous `NlpOutcome::Failed`.
- **Files / functions:**
  - `include/strangetide/nlp/arrival_nlp.hpp`, `src/nlp/arrival_nlp.cpp`: added `NlpOutcome::Unsupported`, `unsupported_result(diags, reason, fallback)` (0 rounds, 0 s wall time, verified fallback preserved), and an immediate empty-spec guard at the top of `solve_arrival`.
  - `python/src/bindings_nlp.cpp`, `python/strangetide/nlp.py`, `tools/nlp/nlp_experiments.cpp`: updated every `NlpOutcome` switch and exposed `NlpOutcome.Unsupported` in Python, returning `unsupported_result` on empty spec without calling Ipopt.
  - `src/nlp/phases.cpp` (`derive_arrival_spec`): added explicit diagnostic-ID fail-fast checks (`nlp.spec.unsupported_start`, `nlp.spec.hold_exit`, `nlp.spec.transits`, `nlp.spec.order`) for:
    - non-finite or out-of-range `start_time`, or start within `min_steady` (`0.5 s`) / `1 m` of the gate;
    - flap or gear retraction after `t_start`;
    - starting above `cruise_pressure_altitude` before TOD;
    - timed (EFC) or HA holds both ahead and when starting inside one;
    - fixed-path turns whose coordinated-turn bank at `x0` exceeds `bank_max_cmd + 0.05°`, or any arc ahead in climb/cruise/hold whose minimum-operating-speed (`Vmin + placard_backoff`) bank at `h_lo = s0.h_ell` across a 9-point arc azimuth sweep (`0.05..0.95`) exceeds `bank_max_cmd - bank_backoff`.

### 3. Hold-Start, Exact-Crossing Start, and Mid-Transit Start Bugs (`c16d62a`)

Running the baseline sweep uncovered three distinct bugs on non-climb starts:

1. **Hold-start bug (`partial_hold` `in_hold` & `at_restricted_fix`):**
   - *Root cause:* `derive_arrival_spec` only recognized a hold when its entry crossing lay strictly after `t_start`. Starting at hold entry (`1517.3 s`) or mid-hold (`1871.4 s`) caused phase 0 to be emitted as `Descent` (no `hold_speed` cap) instead of `PhaseKind::Hold`, so Ipopt accelerated past `230 kt` and replay rejected `procedure.hold_speed`. In addition, `segment_at(s_entry)` could miss a hold segment when a leg boundary sat adjacent to `s_entry`, and a TOD occurring during the hold could collide with the hold span.
   - *Fix (`src/nlp/phases.cpp`, `derive_arrival_spec`):* Detect active hold at `t_start` via `holding` flag / crossing pair spanning `t_start`, reject timed/HA holds when starting inside one (`nlp.spec.hold_exit`), defer any TOD inside the hold to hold exit, emit `PhaseKind::Hold` from `t_start` to hold exit, and scan all route segments overlapping the hold's station span for `hold_speed` (never missing the cap).
2. **Exact-crossing start bug (`constraints_soft_altitude` & `constraints_soft_rta` `at_restricted_fix`):**
   - *Root cause:* Starting at the exact native crossing time of a restricted fix (`XRAY` at `216.6 s`, `SYNB` at `1383.9 s`) dropped that crossing from future boundaries (already at `s0`), so the NLP omitted its persisting speed limit and omitted its soft shortfall (`soft_slacks` predicted zero slack while replay evaluated `at_start` and found the missed soft constraint). Separately, `add_windows` emitted `alt.*` on altitude-terminated CA/FA/VA legs where the simulator checks `leg.termination` instead.
   - *Fix (`include/strangetide/nlp/phases.hpp`, `src/nlp/phases.cpp`, `src/nlp/arrival_nlp.cpp`):* Added `ArrivalSpec::start_windows` populated for soft windows on crossings within `[s0 - 1 m, s0 + 1 m]` and evaluated into `soft_eval_fn` at node 0 of phase 0; carried persisting speed limits from crossings behind or coincident with `s0` onto phase 0 (`persist_speed_limits`); skipped `alt.*` on CA/FA/VA legs in `add_windows`.
3. **Mid-transit start derivation (`flap_transit`, `gear_transit`):**
   - *Root cause:* Starting mid-transit (`0 < frac < 1`, e.g. `F0.5/G0.0` or `F2.8/G0.5`) previously ignored the partial initial actuator travel and snapped or re-scheduled transitions from discrete detents.
   - *Fix (`src/nlp/phases.cpp`, `derive_arrival_spec`):* When `(s0.flap, s0.gear)` is mid-transit at `t_start`, emit immediate pinned `PhaseKind::Transit` phase(s) from the actual initial fractional positions at the physical actuator rates (`flap_rate`, `gear_rate`), splitting at the earlier arrival when both move simultaneously with different remaining travel times. Relax `min_final` on the gate phase to `min(min_final, duration_guess)` only when no transit precedes it.

### 4. Climb Phase (`PhaseKind::Climb`) & New Synthetic Scenarios (`3fb6f34`, `120d664`)

- **Root cause:** `PhaseKind` had no `Climb` phase; every pre-TOD start was forced into level `Cruise` at `prof.cruise_pressure_altitude`, causing 100 % failure (`Infeasible_Problem_Detected` or 300 s wall-time exhaustion) on all `t0`, `climb_25`, `climb_50`, `climb_75`, climb-side `at_restricted_fix`, and mid-pullout `cruise_capture` starts (27 failures in the baseline sweep).
- **Files / functions:**
  - `include/strangetide/nlp/phases.hpp`, `src/nlp/phases.cpp` (`derive_arrival_spec`, `add_windows`, `mesh_for`):
    - Added `PhaseKind::Climb` (`gamma ∈ [0°, 12°]`, `level = false`, `ceiling = true`, `speedbrake = false`, `buffet_reserve = false`), `End::PressureAltitude` (TOC level-off at `cruise_pressure_altitude`), `climb_dt = 40 s` (capped to `15 s` when `below_limit == true` to keep midpoint concave-CAS bows inside the `1 kt` speed-limit back-off), `min_climb = 4`.
    - Added ascending 10,000 ft QNH speed-limit release (`End::BaroAltitude` at `speed_limit_altitude + window_altitude_inset`), nudging `t_rel` around coincident fixes so it is never silently dropped.
    - Enforced climb schedule caps (`climb_cas`, `climb_mach` with crossover via the tighter branch) on `Climb` phases, dropping them during cruise-capture pullouts or when conflicting with tighter fix windows / successor `cruise_mach_min`.
    - Supported all four required topologies while leaving the default (`NaN`) start on flights with a cruise capture completely unchanged:
      - **(a) Mid-climb → TOC → cruise → rest** (`legs_inline_friendly`, `partial_climb`, `partial_two_points`, `sgn_han_b738`, `sgn_han_b738_gfs`);
      - **(b) Short hop climb straight into descent, no cruise level** (new `data/scenarios/partial_short_hop.json`: 104.9 NM, `HOP0` 3,000 ft → `HOP1 >= 10,000 ft` → `HOP2` `FULL+GEAR` gate, peak FL162);
      - **(c) Gate reached mid-climb** (new `data/scenarios/partial_climb_gate.json`: 38.4 NM, `DEP0` 1,500 ft → `CLB1 >= 5,000 ft / <= 245 kt` → `CLB2 >= 11,000 ft`, ending at ~22,700 ft in `CLIMB`);
      - **(d) Low-altitude `t = 0` climbing start** (all climb scenarios).
    - Suppressed altitude inset on an initial `Climb` phase already at a climb ceiling (e.g. `partial_climb` `at_restricted_fix` at FL150) so the window does not contradict fixed `h0`.
  - `src/nlp/arrival_nlp.cpp` (`ArrivalNlp::Impl`): handled `End::PressureAltitude` (`level_off` event) and propagated `end_level` so the succeeding `Cruise` phase omits its redundant node-0 `"level"` equality (avoiding Jacobian rank deficiency).
  - `src/nlp/replay.cpp` (`replay_nlp`): mapped `PhaseKind::Climb` to `VerticalMode::Climb` so replayed sample modes match the native climb.

### 5. Sweep-Uncovered Robustness Fixes (`3fb6f34`)

Running the full sweep on the 754 NM SGN-HAN flights (analytic and GFS) exposed three subtle accuracy/conditioning issues at non-default starts:

1. **`TOSCA` turn-bank / `cruise_mach_min` razor-edge conflict (`sgn_han_b738` `mid_cruise`):**
   - *Root cause:* On `sgn_han_b738`, holding `cruise[BIVIM>TOSCA]` at `M = 0.740` requires `~24.47°` bank vs the `24.5°` NLP limit—just `0.03°` inside the previous `0.25°` `bank_limited` trigger, so `cruise_mach_min` stayed active and made round-2 refinement infeasible (`mid_cruise` unverified in baseline).
   - *Fix (`src/nlp/phases.cpp`, `derive_arrival_spec`):* Widened the `bank_limited` margin from `0.25°` to `1.0°` using local gravity `g_loc`, cleanly releasing `cruise_mach_min` on `cruise[BIVIM>TOSCA]`. This fixed `mid_cruise` and also improved `sgn_han_b738` default-start fuel by `−4.1 kg`.
2. **Start-offset-dependent GFS grid-cell drift (`sgn_han_b738_gfs` `climb_25` & `at_restricted_fix`):**
   - *Root cause:* In `build_surrogates`, straight legs used `10–20 NM` station knots (`wsgrid`), so `0.25°` GFS bilinear cell kinks shifted relative to knot positions depending on `t_start`, creating `1.1–1.5 s` `native - smooth` drift at `NB361`.
   - *Fix (`src/nlp/arrival_model.cpp`, `build_surrogates`):* Refined straight-leg station spacing for 2D `time_affine` gridded weather to `min(ds, 5 NM)`, cutting `native - smooth` GFS drift by 5–6.6× independent of start station (and speeding up `sgn_han_b738_gfs` default by 42 s).
3. **Shifted-arc RK4 drift & replay-caught interior violations (`sgn_han_b738_gfs` `t0`, `partial_climb_gate` `t0`):**
   - *Root cause:* When a free-station `TOC` shifted `~0.36 NM`, downstream route arcs moved off the native `tau` nodes in `cruise[TOC>BIVIM]`, causing `1.18 s` crossing drift at `NB361` even though smooth error was modest. Also, tight dual warm starts (`mu_init = 1e-6`) occasionally declared infeasibility after mesh refinement.
   - *Fix (`src/nlp/arrival_nlp.cpp`, `solve_arrival`):* On `!reports.back().accepted` rounds only, mark intervals containing replay-caught path violations, re-align shifted arc entry/midpoint/exit `tau` nodes to the converged solution's actual station profile when `max_crossing_time_error > crossing_time`, and retry a non-walltime warm-start failure once cold from the same primal iterate.

---

## What Remains Unsupported (and Why)

### Observed in the Sweep (5 / 159 non-skipped starts)

All 5 `Unsupported` entries in the 15-scenario sweep are pre-`D102J` starts on `sid_vvts_xoba1p` (`t0`, `at_restricted_fix`, `climb_25`, `climb_50`, `climb_75`), all rejected fail-fast in `0.000 s` with `nlp.spec.unsupported_start` and returning the verified native fallback:

| Start kind | `t0` s | Diagnostic reason (returned in `0.000 s`) |
|---|---:|---|
| `t0` | `0.0` | Fixed-path turn on `SID XOBA1P[07R] #4` requires `>= 24.98°` bank even at `Vmin` (`> 24.5°` NLP limit) |
| `at_restricted_fix` | `9.0` | Fixed-path turn on `SID XOBA1P[07R] #3 D102J` requires `>= 24.87°` bank even at `Vmin` (`> 24.5°`) |
| `climb_25` | `51.3` | Fixed-path turn on `SID XOBA1P[07R] #3 D102J` requires `>= 28.34°` bank even at `Vmin` (`> 24.5°`) |
| `climb_50` | `103.9` | Initial state on route turn requires `31.46°` bank on fixed centreline (`> 25°` cmd limit) |
| `climb_75` | `161.6` | Initial state on route turn requires `35.69°` bank on fixed centreline (`> 25°` cmd limit) |

- **Physical justification:** On `SID XOBA1P[07R]`, the compiled route shrinks the tight `SG`/`D102J` departure turns to 80 % of design turn radius (`R ≈ 1.36 NM`, emitting `warning [plan.transition_radius]`). The 12-state native rollout flies them at ~20° bank by using `0.735 NM` of the `1 NM` lateral corridor (`route.corridor = 0.265 NM` margin). Because the reduced NLP is strictly fixed-centreline (`cross_track == 0`), no feasible speed/altitude schedule on the centreline can stay within `25°` bank—even at `Vmin_clean + 5 kt` and sea level. All 4 post-`D102J` starts on `sid_vvts_xoba1p` (`cruise_capture`, `default`, `mid_cruise`, `before_gate_60s`) verify and improve on native.

### Structural Fail-Fast Categories (Tested in `tests/test_nlp_support.cpp`)

In addition to fixed-centreline tight turns, `derive_arrival_spec` rejects the following unrepresentable inputs immediately (`< 1 ms`, `NlpOutcome::Unsupported`) rather than launching a futile Ipopt run:
1. **Timed (EFC) and HA holds** (`nlp.spec.hold_exit`) — lap count is decided in flight rather than fixed by the compiled route.
2. **Flap or gear retraction** (`nlp.spec.unsupported_start`) — the NLP only models monotonic extension sequences toward the approach gate.
3. **Start above cruise pressure altitude before TOD** (`nlp.spec.unsupported_start`) — step-down cruise is not modelled.
4. **Start within `min_steady` (`0.5 s`) or `1 m` of the gate, or out-of-range/NaN `start_time`** (`nlp.spec.unsupported_start`).
5. **Transit/boundary ordering conflicts** (`nlp.spec.transits`, `nlp.spec.order`).

---

## Verification Summary

- **Start-point sweep (`output/2026-11-28_1920_nlp_start_sweep`):** `154 / 159` verified, `5 / 159` fast `Unsupported` (`0.000 s`), `0` unverified, `0` failed across all 15 scenarios (up from `106 / 139` verified, `6` unverified, `27` failed).
- **Default-start matrix (`output/2026-11-28_2043_nlp_matrix_regression`):** `15 / 15` verified (`exit 0`), 10/13 existing scenarios bit-for-bit identical to `1414`, 3 minor explained improvements/refinements (`constraints_soft_rta`, `sgn_han_b738`, `sgn_han_b738_gfs`), 2/2 new synthetic climb scenarios verified (`partial_climb_gate` −36.4 % fuel, `partial_short_hop` −11.9 % fuel).
- **CTest (`bash agy/test.sh`):** **203 / 203 passed (100 %)**, including all new CasADi-free phase-derivation & fail-fast tests in `tests/test_nlp_support.cpp` and CasADi end-to-end hold/crossing/transit/climb tests in `tests/nlp/test_nlp_casadi.cpp`.
