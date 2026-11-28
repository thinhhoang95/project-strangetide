# Sparse NLP Scenario Matrix Fixes (2026-11-28)

## Executive Summary

Starting from baseline `f8db094` on branch `fix/nlp-matrix` (batch [2026-11-28_1200_nlp_scenario_matrix](../../output/2026-11-28_1200_nlp_scenario_matrix/README.md), where 4 of 13 scenarios passed), we diagnosed and fixed all 9 failing scenarios across Groups 1, 2, and 3 without loosening replay acceptance tolerances, modifying scenario or aircraft data, or making native-side optimizer/simulator changes.

- **Verification rate:** **4 / 13 (31 %) → 13 / 13 (100 %)** replay-verified (`exit 0` on every scenario in batch [2026-11-28_1414_nlp_matrix_fixes](../../output/2026-11-28_1414_nlp_matrix_fixes/README.md), total wall time 14.6 min).
- **Test suite:** **201 / 201 ctests passed (100 %)** (`bash agy/test.sh`, 163.09 s), including `nlp_casadi_ipopt_smoke`, all 13 test cases in `nlp_casadi_tests`, and 3 new regression tests covering Groups 1–3; zero compiler warnings in `bash agy/build.sh`.
- **Commits on `fix/nlp-matrix`:**
  1. `283ae0b` — Seed-constraint evaluator (`ArrivalNlp::evaluate`) and `seed-check` CLI diagnostic.
  2. `5d90fb0` — Group 1 phase derivation fixes + CasADi-free regression test.
  3. `d4ba2c2` — Group 2 soft constraints (`Problem::soft` slack variables, penalty, replay shortfall agreement, class-0/class-1 ranking) + CasADi-free & CasADi tests.
  4. `c26499f` — Group 3 gridded weather fixes (bank-limited `cruise_mach_min` release, kink capping, 2D `time_affine` weather surrogate, sparse phase-start time variables, refinement cap & unverified extra rounds) + CasADi-free & CasADi tests.

### Before vs After Summary

| Scenario | Group | Before (`1200`) | After (`1414`) | Iterations | Solve s | Crossing err s | Fuel vs native |
|---|---|---|---|---|---|---|---|
| `app_vvts_d07l_arc` | 1 | failed (`MaxIter`, 800 it, 270 s) | **verified** | 51 + 27 | 18.9 | 0.038 | −7.8 kg (−3.1 %) |
| `legs_inline_friendly` | 1 | failed (`Infeasible`, 244 it, 72 s) | **verified** | 13 + 6 | 4.4 | 0.031 | −74.0 kg (−14.1 %) |
| `partial_climb` | 1 | failed (`Infeasible`, 54 it, 10 s) | **verified** (tie, fallback kept) | 9 + 9 | 2.2 | 0.032 | +0.0 kg (0.0 %) |
| `partial_descent` | 1 | failed (`Infeasible`, 312 it, 108 s) | **verified** | 140 + 6 | 50.1 | 0.114 | −127.9 kg (−9.9 %) |
| `partial_two_points` | 1 | failed (`Infeasible`, 51 it, 9 s) | **verified** (tie, fallback kept) | 5 | 0.5 | 0.015 | +0.0 kg (0.0 %) |
| `sid_vvts_xoba1p` | 1 | failed (`Infeasible`, 154 it, 21 s) | **verified** | 129 + 3 | 4.8 | 0.025 | −39.8 kg (−14.7 %) |
| `constraints_soft_altitude` | 2 | failed (`Infeasible`, 53 it, 26 s) | **verified** (with slack) | 55 + 5 | 31.1 | 0.718 | −254.1 kg (−13.5 %; obj −52.7 %) |
| `constraints_soft_rta` | 2 | failed (`Infeasible`, 147 it, 59 s) | **verified** (fallback kept) | 62 + 8 | 28.9 | 0.100 | −55.8 kg (−4.4 %; obj +0.6 %) |
| `sgn_han_b738_gfs` | 3 | failed (`WallTime` 300 s, 115 it) | **verified** | 216 + 26 + 16 | 297.2 | 0.436 | −65.1 kg (−2.2 %) |
| `constraints_forms` | base | **verified** (72 + 16 it, 43 s) | **verified** | 72 + 16 | 42.9 | 0.422 | −95.6 kg (−6.5 %) |
| `partial_hold` | base | **verified** (70 + 13 it, 64 s) | **verified** | 35 + 17 | 42.7 | 0.111 | −134.8 kg (−6.9 %) |
| `sgn_han_b738` | base | **verified** (142 + 28 it, 159 s) | **verified** | 149 + 29 | 165.3 | 0.173 | −58.8 kg (−1.9 %) |
| `vvts_n500_baom1s` | base | **verified** (73 + 6 it, 34 s) | **verified** | 73 + 6 | 33.7 | 0.478 | −27.1 kg (−1.9 %) |

---

## First Discriminating Diagnostic (`seed-check`)

Before editing any formulation code, we added `ArrivalNlp::evaluate(const WarmStart& point, double tol)` (`include/strangetide/nlp/arrival_nlp.hpp`, `src/nlp/arrival_nlp.cpp`, using a `clamp_bounds` flag on `Impl::pack`) and a `seed-check` subcommand to `tools/nlp/nlp_experiments.cpp` (commit `283ae0b`). Running `seed-check --all` on the unmodified baseline immediately separated every failure into concrete, phase-localized constraint violations at the native seed itself (rather than numerical solver issues).

---

## Group 1: Infeasible or Stalled from a Feasible Native Seed (6 Scenarios)

All six Group 1 failures were caused by four phase-derivation bugs in `derive_arrival_spec` (`src/nlp/phases.cpp`), committed together in `5d90fb0` with CasADi-free regression coverage in `tests/test_nlp_support.cpp` (`"Phase derivation handles clean gates, low-altitude/capped cruise, level windows and climb capture"`).

### Shared Group 1 Fixes in `src/nlp/phases.cpp`

1. **Fix 1A — Gate configuration scheduling on `configuration_required(P)` or actual native config events:** `scenario.cpp` populates default `P.config_sequences` even on clean-gate flights (`min_flap_detent <= 0 && !gear_down`). Previously `derive_arrival_spec` unconditionally emitted all 10–12 flap/gear transit and steady config phases near the gate, enforcing `VFE` 40–100 kt below cruise/approach speed. Fixed by setting `has_config = configuration_required(P) || <any native "config" event at/after t_start - 1e-9>`.
2. **Fix 1B — Drop inconsistent `cruise_mach_min` caps:** `SpecOptions::cruise_mach_lo` (0.74 from native search bounds) was unconditionally added to every non-hold-adjacent cruise phase even at low cruise altitudes (below crossover) or where a speed cap/window was tighter. Fixed in `derive_arrival_spec` by dropping `cruise_mach_min` whenever `cas_from_mach(opt.cruise_mach_lo, p_cruise) > std::max(climb_cas, descent_cas)` (below crossover), or tighter than any upper speed cap in `ph.caps` (ignoring `cruise_mach` when `>= cruise_mach_lo`), or tighter than any speed window upper bound in `ph.end_windows` or the preceding phase's `end_windows`.
3. **Fix 1C — Advance climb-to-cruise start until settled at cruise level:** When `opt.start_time` is `NaN`, `[mode] CRUISE (cruise level capture)` fires during the pullout ~800–900 ft below `cruise_pressure_altitude` at `gamma ~ +7°`. Enforcing `level == Hp_cruise` at node 1 with `gamma <= +3°` was physically unreachable. Fixed by advancing `t_start` along `native.samples` until `|Hp - cruise_pressure_altitude| <= 10 ft` and `|gamma_deg| <= 0.25°`, capped before `t_cap_end - 1.0` (the earliest later mode/phase event or restricted/gate/hold crossing).
4. **Fix 1D — Zero altitude inset on level phases (`Cruise` and `Hold`):** In `add_windows`, applying `window_altitude_inset = 30 ft` to a level cruise fix with `at or below FL150` tightened the upper bound to `14,971 ft`, directly contradicting the `level` equality at `15,000 ft`. Fixed by setting `inset = 0.0` when `ph.kind == PhaseKind::Cruise || ph.kind == PhaseKind::Hold`.

### Per-Scenario Analysis (Group 1)

#### 1. `app_vvts_d07l_arc`
- **Root cause & evidence:** `seed-check` showed `config_req=0`, `cruise_hp=3114 ft`, and zero native `"config"` events, yet `derive_arrival_spec` generated 15 phases (12 spurious flap/gear phases `F1..F15+GEAR`). At the seed, `cruise[START>TOD]` violated `cruise_mach_min` (`>= 0.74 M` at 3,114 ft while `speed_limit <= 249 kt`) at all 36 nodes (worst `-3.954` scaled = `-0.395 M`), and `transit[F15#2]` / `config F15+GEAR[F15#2>FF07L]` violated `vfe` (worst `+0.211` scaled). Fighting these contradictory bounds drove Ipopt to 800 iterations and ran station backwards across the 0.5 s config phases.
- **Fix:** Fixes 1A and 1B in `derive_arrival_spec` (`src/nlp/phases.cpp`) reduce the phase sequence to 3 clean phases (`cruise[START>TOD]`, `descent[TOD>BUNVI]`, `descent[BUNVI>FF07L]`) without `cruise_mach_min`.
- **Result:** Failed (`MaxIter`, 800 it, 270.3 s) → **verified** (`Solve_Succeeded`, 51 + 27 it, 18.9 s, fuel 240.77 kg vs native 248.60 kg [−7.8 kg, −3.1 %], crossing err `0.038 s`).

#### 2. `legs_inline_friendly`
- **Root cause & evidence:** `seed-check` exposed all four Group 1 defects simultaneously (`config_req=0`, `descent_req=0`, `cruise_hp=15000 ft`):
  1. 10 spurious flap/gear phases at FL150 violating `vfe` (worst `+5.170` scaled; seed replay `envelope.vfe -79.2 kt`, `envelope.vlo_extend -23.8 kt`);
  2. `cruise_mach_min >= 0.74` at FL150 violated at all 51 cruise nodes (worst `-2.862` scaled);
  3. Climb capture started at `t = 191.9 s` mid-pullout, violating `level` on `cruise[T+192>WPT2]` by `-1.659` scaled (`-166 m`);
  4. `WPT2` (`at or below FL150`) had a 30 ft inset (`upper = 4563.16 m = 14971 ft < 15000 ft`), violating `alt.LEG 6 WPT2@0` by `+0.088` scaled (`+8.8 m`) against the `level` equality.
- **Fix:** Fixes 1A, 1B, 1C, and 1D in `src/nlp/phases.cpp` (`derive_arrival_spec`, `add_windows`), giving 2 clean cruise phases starting at settled `t = 243.9 s`.
- **Result:** Failed (`Infeasible`, 244 it, 72.0 s) → **verified** (`Solve_Succeeded`, 13 + 6 it, 4.4 s, fuel 450.70 kg vs native 524.65 kg from `t=243.9 s` [−74.0 kg, −14.1 %], crossing err `0.031 s`).

#### 3. `partial_climb`
- **Root cause & evidence:** `seed-check` showed `config_req=0`, `descent_req=0`, `cruise_hp=35000 ft`, yet 10 spurious flap/gear phases were appended at FL350, violating `vfe` by up to `+3.604` scaled (seed replay `envelope.vfe -55.2 kt` at `t=2927.6 s`).
- **Fix:** Fixes 1A and 1C in `derive_arrival_spec` (`src/nlp/phases.cpp`), yielding 1 clean cruise phase `cruise[T+1144>SYNA]`.
- **Result:** Failed (`Infeasible`, 54 it, 9.8 s) → **verified** (`Solve_Succeeded`, 9 + 9 it, 2.2 s, fuel 890.30 kg vs native 890.28 kg, crossing err `0.032 s`; tie within 5 kg so native fallback is kept).

#### 4. `partial_two_points`
- **Root cause & evidence:** Identical to `partial_climb`: `config_req=0`, `descent_req=0`, `cruise_hp=35000 ft`, with 10 spurious flap/gear phases violating `vfe` by `+3.604` scaled (seed replay `envelope.vfe -55.2 kt` at `t=2768.8 s`).
- **Fix:** Fixes 1A and 1C in `derive_arrival_spec` (`src/nlp/phases.cpp`), yielding 1 clean cruise phase `cruise[T+680>P2]`.
- **Result:** Failed (`Infeasible`, 51 it, 8.5 s) → **verified** (`Solve_Succeeded`, 5 it, 0.5 s, fuel 1040.43 kg vs native 1040.42 kg, crossing err `0.015 s`; tie within 5 kg so native fallback is kept).

#### 5. `partial_descent`
- **Root cause & evidence:** `seed-check` showed `cruise_hp=24000 ft` with `speed.LEG 1 SYNB <= 280 kt CAS` (`143.02 m/s` after inset). At FL240, `M 0.740` equals `~303 kt CAS`, directly conflicting with the `280 kt` SYNB window and the `280 kt` descent schedule. At the seed, `cruise_mach_min` was violated at all 13 nodes of `cruise[START>SYNB]` (worst `-0.864` scaled) and all 12 nodes of `cruise[SYNB>TOD]` (worst `-0.824` scaled).
- **Fix:** Fix 1B in `derive_arrival_spec` (`src/nlp/phases.cpp`) drops `cruise_mach_min` on both cruise phases (both below crossover and tighter than `SYNB <= 280 kt`).
- **Result:** Failed (`Infeasible`, 312 it, 107.8 s) → **verified** (`Solve_Succeeded`, 140 + 6 it, 50.1 s, fuel 1167.60 kg vs native 1295.49 kg [−127.9 kg, −9.9 %], crossing err `0.114 s`).

#### 6. `sid_vvts_xoba1p`
- **Root cause & evidence:** `seed-check` showed `config_req=0`, `descent_req=0`, `cruise_hp=15000 ft`, with 12 spurious flap/gear phases violating `vfe` by `+4.167` scaled (seed replay `envelope.vfe -74.3 kt`, `envelope.vlo_extend -13.6 kt`), `cruise_mach_min >= 0.74` violated at all 10 cruise nodes (`-1.936` scaled), and climb capture starting mid-pullout at `t = 212.6 s`.
- **Fix:** Fixes 1A, 1B, and 1C in `derive_arrival_spec` (`src/nlp/phases.cpp`), yielding 1 clean cruise phase `cruise[T+265>XOBAV]`.
- **Result:** Failed (`Infeasible`, 154 it, 21.4 s) → **verified** (`Solve_Succeeded`, 129 + 3 it, 4.8 s, fuel 231.09 kg vs native 270.84 kg from `t=264.6 s` [−39.8 kg, −14.7 %], crossing err `0.025 s`).

---

## Group 2: Soft Constraints (2 Scenarios)

Both scenarios have `Problem::soft` enabled where the native optimizer finds `verified_with_slack`, while the baseline NLP enforced every window as hard and `replay.cpp` unconditionally rejected `!tr_.all_met()`. Fixed in commit `d4ba2c2` across:

- `include/strangetide/nlp/phases.hpp`, `src/nlp/phases.cpp` (`add_windows`, `derive_arrival_spec`): tagged `WindowSpec` with `soft`, `met_lower`, `met_upper` and `SpeedCapSpec` with `soft`, `soft_id`, `tolerance`, matching `Problem::soft` and simulator tolerances (`max(0.05 s, tol)`, `max(1 ft, tol)`, `max(0.05 kt / 1e-4 M, tol)`).
- `include/strangetide/nlp/warm_start.hpp`, `src/nlp/warm_start.cpp`, `src/nlp/initial_guess.cpp`: added `SoftSlack`, `WarmStart::soft_slacks`, `soft_slack_vars`, `lam_soft_slack`, seeded from `native.margins` in `guess_from_trajectory` and preserved across `splice_warm_start`.
- `src/nlp/arrival_nlp.cpp` (`ArrivalNlp::Impl`, `set_window`, `solve_arrival`): allocated one nonnegative scaled slack variable `s >= 0` (`10 s`, `100 ft`, `10 kt-eq`) per unique soft margin id, added exact native penalty `w (s² + a s)` to the objective, split two-sided soft windows into `:lo`/`:hi`, relaxed soft persisting speed caps, evaluated exact un-insetted shortfalls via `soft_eval_fn` into `WarmStart::soft_slacks`, and ranked class-0 (`all_met()`) ahead of class-1 (`feasible()` with slack).
- `include/strangetide/nlp/replay.hpp`, `src/nlp/replay.cpp` (`replay_nlp`, `compare_with_fallback`): added `slack_time = 1.0`, `slack_altitude = 50.0`, `slack_speed = 2.0` (matching native `ReplayTolerances`); replaced unconditional `!tr_.all_met()` rejection with native `verify_replay`-identical union shortfall agreement (met vs missed must agree and `|sr - sc| <= tol_slack`, preserving rejection of unmodeled misses); added class-0 ahead of class-1 ranking to `compare_with_fallback`.
- `tools/nlp/nlp_experiments.cpp`: passed native fallback to `solve_arrival` for both `VerifiedFeasible` and `VerifiedWithSlack`.
- Regression tests added in `tests/test_nlp_support.cpp` and `tests/nlp/test_nlp_casadi.cpp`.

#### 7. `constraints_soft_altitude`
- **Root cause & evidence:** `seed-check` showed `soft(t/a/s)=0/1/0` and `alt.LEG 1 XRAY@0` (`<= FL150`, physically unreachable 24.9 NM from FL350) violated at the seed by `+6.803` scaled (`+680 m` / `2,231 ft`); baseline replay rejected the missed soft constraint (`penalty 25,828 kg`).
- **Fix:** Group 2 soft-window slack + penalty + replay shortfall verification.
- **Result:** Failed (`Infeasible`, 53 it, 26.0 s) → **verified** (`Solve_Succeeded`, 55 + 5 it, 31.1 s, crossing err `0.718 s`). The NLP cuts the `alt.LEG 1 XRAY` shortfall to `1,476.6 ft` (vs native `~2,190 ft`) and reduces fuel from `1,885.72 kg` to `1,631.61 kg` (−254.1 kg, −13.5 %), cutting total replayed objective from `52,571.0 kg` to `24,881.3 kg` (**−52.7 %**).

#### 8. `constraints_soft_rta`
- **Root cause & evidence:** `seed-check` showed `soft(t/a/s)=1/0/0` and `rta.LEG 1 SYNB@0` (`<= 1200 s`, unreachable at `<= M0.80`) violated at the seed by `+18.486` scaled (`+184.9 s`).
- **Fix:** Group 2 soft-window slack + penalty + replay shortfall verification.
- **Result:** Failed (`Infeasible`, 147 it, 59.3 s) → **verified** (`Solve_Succeeded`, 62 + 8 it, 28.9 s, fuel `1,203.47 kg` vs native `1,259.22 kg` [−55.8 kg, −4.4 %], crossing err `0.100 s`, fuel err `0.002 kg`, `rta.LEG 1 SYNB` shortfall `184.55 s`). Because the quadratic RTA penalty is `~400 kg/s` at 184 s late and native flies exact `M 0.800` / slightly cuts the fly-by corner (~0.75 s earlier at SYNB than the NLP's `0.002 M` back-off on the exact centreline), the NLP's replayed objective (`37,090.6 kg`) does not beat the native fallback (`36,883.4 kg`), so `compare_with_fallback` properly retains the native trajectory.

---

## Group 3: Gridded GFS Weather (`sgn_han_b738_gfs`)

### 9. `sgn_han_b738_gfs`
- **Root cause & evidence:** Profiling and `seed-check` revealed **four** compounding causes behind the 300 s wall-time failure at 115 iterations:
  1. **Hidden turn-bank infeasibility on `cruise[BIVIM>TOSCA]`:** `seed-check` flagged `turn.bank` violated on `cruise[BIVIM>TOSCA]` (`+0.0776` scaled; seed replay `turn.bank -2.00°` at `t=4761 s`). In the GFS crosswind, holding the `TOSCA` turn arc centreline at `M = 0.740` requires up to `26.46°` bank, directly conflicting with `turn.bank <= 24.5°` while `cruise_mach_min >= 0.740` prevented slowing down. Native succeeded because 3D lateral tracking saturates at 25° bank inside the 1 NM corridor.
  2. **Dense cumulative-sum time coupling in `jac_g` / `hess_l`:** With time-varying weather, `t_node = t0 + Σ_{j<k} T_j + tau T_k` coupled every interval of phase `k` to all earlier durations `T_0..T_{k-1}`, forming a dense `23 × 1564` arrowhead in `hess_l` and multiplying CasADi's coloring sweeps (`2.63 s/it` vs `0.98 s/it` on analytic SGN-HAN).
  3. **28 isobaric-level kink explosion + 3D surrogate overhead:** `weather_kink_heights` flagged all 28 GFS isobaric levels, bloating the weather grid to `227 × 224 × 8` (407k samples, `23.78 s` build) and inserting 46 extra descent mesh intervals (`249` vs `203`). Yet the entire nominal flight (`13:14Z..14:55Z`) lies inside a single linear 3-hour GFS forecast interval `[12Z, 15Z]`.
  4. **Premature 64-interval cap and single refinement round:** `cruise[T+871>BIVIM]` (`51` intervals over 470 NM) hit `max_intervals_per_phase = 64` with unrefined local error `6.50`, leaving `1.54 s` crossing drift at `NB361` after one refinement round.

- **Fix (commit `c26499f`):**
  1. `src/nlp/phases.cpp` (`derive_arrival_spec`): check coordinated-turn bank at `M = opt.cruise_mach_lo` across arcs inside cruise phases (`bank > ph.max_bank - 0.25°`); drop `cruise_mach_min` on bank-limited cruise phases and their immediate successor cruise phase.
  2. `include/strangetide/nlp/smooth_table.hpp`, `src/nlp/smooth_table.cpp` (`SmoothTable::fit`): add per-axis `max_degrees` overload (`{3, 3, time_degree}` for general 3D weather).
  3. `include/strangetide/nlp/arrival_model.hpp`, `src/nlp/arrival_model.cpp` (`weather_kink_heights`, `build_surrogates`, `stage_eval`), `src/nlp/phases.cpp` (`surrogates_for`): rank weather kinks by normalized spike and cap at `max_kinks = 6`; pass nominal `[t_fit_lo, t_fit_hi]` from `surrogates_for`; probe for linear-in-time (`time_affine`) weather and fit it as a 2D `(s, h)` spline storing `[w(t_ref), dw/dt]` (retaining the turn-resolved `227`-point `s_grid`), reducing surrogate build from `23.78 s` to `2.92 s` (8.1× faster) and initial intervals from `249` to `207`.
  4. `include/strangetide/nlp/warm_start.hpp`, `src/nlp/warm_start.cpp`, `src/nlp/arrival_nlp.cpp` (`ArrivalNlp::Impl`, `MxLookup`): allocate explicit sparse phase-start time variables `t_k` linked by `t_k - t_{k-1} - T_{k-1} = 0` whenever `!sg.time_invariant` (leaving `time_invariant` formulations unchanged), cutting per-iteration time ~2.4× (`2.63 → 1.09 s/it`).
  5. `include/strangetide/nlp/arrival_nlp.hpp`, `src/nlp/arrival_nlp.cpp` (`ArrivalOptions`, `solve_arrival`): raise `max_intervals_per_phase` to `96` and allow `extra_refine_if_unverified = 2` additional warm refinement rounds only when no round has verified in replay yet.
  6. Regression tests added in `tests/test_nlp_support.cpp` and `tests/nlp/test_nlp_casadi.cpp`.

- **Result:** Failed (`Maximum_WallTime_Exceeded` at 300.7 s, 115 it, build 23.8 s) → **verified** (`Solve_Succeeded`, 216 + 26 + 16 it, cold solve `239.0 s < 300 s`, build `2.92 s`, total solve `297.2 s`, fuel `2,956.25 kg` vs native `3,021.36 kg` [−65.1 kg, −2.2 %], max crossing err `0.436 s` at `NB361`).

---

## Regression Check on Baseline-Passing Scenarios

All four scenarios that passed in baseline batch `1200` continue to pass with zero regressions:

- `constraints_forms`: identical `72 + 16 it`, `42.9 s`, −95.6 kg (−6.5 %), crossing err `0.422 s`.
- `vvts_n500_baom1s`: identical `73 + 6 it`, `33.7 s`, −27.1 kg (−1.9 %), crossing err `0.478 s`.
- `partial_hold`: improved by Fix 1B (dropping `cruise_mach_min` below crossover at FL250) from `70 + 13 it / 63.9 s / −111.1 kg / 0.252 s err` to `35 + 17 it / 42.7 s / −134.8 kg / 0.111 s err`.
- `sgn_han_b738`: Fix 1C advances `t0` +40 s to settled cruise (`831.9 s`); converges in `149 + 29 it / 165.3 s`, −58.8 kg (−1.9 %), crossing err improved from `0.221 s` to `0.173 s`.

---

## Remaining Limitations

No scenarios remain failing (13 / 13 verified). Notable residual engineering items:

1. **Cold solve wall time on long GFS flights:** `sgn_han_b738_gfs` cold solve takes `239 s` against the `300 s` Ipopt wall limit (`~1.1 s/it` in CasADi's MX Hessian VM). Enabling stage-level C codegen/JIT or switching to a structure-exploiting QP solver (e.g., Fatrop) would provide additional headroom for flights longer than 2 hours or crossing multiple 3-hour forecast intervals (where general 3D weather is used).
2. **Soft RTA fallback margin:** On `constraints_soft_rta`, the NLP's `0.002 M` speed back-off and strict centreline tracking cost ~0.75 s at SYNB (~300 kg quadratic penalty), keeping the native fallback despite saving 55.8 kg of fuel; this is expected conservative behavior of the unchanged acceptance gate.
3. **Reduced-model acceptance:** As documented in `docs/src/nlp/replay.md`, replay still verifies the reduced along-path dynamics rather than a 12-state closed-loop re-flight.
