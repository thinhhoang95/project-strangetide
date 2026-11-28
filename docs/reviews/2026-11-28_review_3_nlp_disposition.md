# Review 3 (NLP) disposition

Review: [2026-11-28_gemini_review_3_nlp.md](2026-11-28_gemini_review_3_nlp.md), Gemini 4 Neon XHigh on the milestone-5 CasADi/Ipopt module at the integration tip 75dc1c5. Also folded in: the Codex consult on the SGN-HAN replay rejection, [2026-11-28_codex_nlp_consult.md](2026-11-28_codex_nlp_consult.md) (§1 and roadmap item 1), under 1.2 and 1.6.

Every finding was checked against the code before any change.
- **Verdicts:** CONFIRMED, PARTLY (part of it holds), or FALSE POSITIVE.
- **Scope:** every confirmed critical, high or medium finding is fixed, with a regression test where feasible; a limitation is stated where the fix is a redesign (12-state flyability, performance ranks).
- **Tests:** CasADi-free cases are in `tests/test_nlp_support.cpp` (both toolchains); CasADi cases in `tests/nlp/test_nlp_casadi.cpp` (MinGW, ctest `nlp_casadi_tests`). "Fails before" marks a test that fails on 75dc1c5 (by the stated mechanism where the API changed).

## 4. Acceptance, replay independence and outcome logic (priority)

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 4.1 partial-flight NLP objective compared with a full-flight fallback; replay `t_start` and objective miss t0; tie tolerance misses the time cost | critical | CONFIRMED (`replay.cpp` objective `fuel + c_t t_end`, no `t_start`; `solve_arrival` compared `replay.objective` with `fallback->objective` directly; the SGN-HAN driver passed the full-flight native trajectory for a TOC-start NLP) | replay: `t_start = spec.t0`, objective `fuel + c_t (t_end - t0) + penalty`. `compare_with_fallback`: same start compared directly (mass checked); a fallback flown from earlier that passes through the NLP's initial state is compared, and returned, as `splice_trajectory(fallback, nlp, t0)` (whole-flight objective and penalty); otherwise not comparable and the fallback is kept. Tie `max(5 kg, 0.1 %) + c_t × 1 s` | "Replay objective counts from the NLP start; a fallback flown from earlier is compared spliced": t0 = 600 s, c_t = 0.5 kg/s; the native flight's own suffix is not an improvement (fails before: it was 1000+ kg "better") |
| 4.2 soft-constraint violations accepted with zero penalty | critical | CONFIRMED (`feasible()` ignores soft margins; no penalty) | replay computes the simulator's penalty and UNABLE list, and acceptance requires `all_met()`: the NLP enforces every window as hard, so a slack in replay is a disagreement | "A missed soft constraint rejects the replay": the verified solution against a soft gate speed window it misses (fails before: accepted) |
| 4.3 replay derives crossings and persisting caps from the spec; skips interior samples before the gate; `crossing()` drops table exits; NaN passes; no extremum search | critical | CONFIRMED (items 1–4); PARTLY (5) | events are every `CompiledRoute::crossings()` entry between the start and the gate, with the simulator's semantics (no windows at intermediate hold passages, no altitude window on CA/FA/VA legs, `hold.exit_time`); persisting caps kept by replay itself in their published basis (shared `persist_speed_limits`), from crossings behind the start too, switched at the replayed crossing; margins sampled per sub-interval between events and before the gate; table exits at crossings; every acceptance comparison NaN-safe, non-finite margins violated. The extremum search between samples is a stated limitation (0.5 s sampling) | "Persisting speed limits behind a mid-route start reach the NLP and the replay" (fails before: no cap, no margin); the existing first-build replay checks |
| 4.4 vacuous default `Trajectory` when not verified and no fallback; infeasible fallback reported | critical | CONFIRMED | without a feasible fallback the result is an explicit non-trajectory (`IntegrationFailure`, `status_detail`, margin `nlp.verified` = -1); an infeasible fallback is neither compared nor returned (warning `nlp.fallback.infeasible`) | "Without a feasible fallback a failed solve returns no trajectory" (fails before: `feasible()` true, 0 kg) |
| 4.5 reduced replay does not verify 12-state flyability | high | PARTLY | contained part fixed: the coordinated turn on arcs in both models (bank from the exact path curvature, banked load in lift/buffet/load and in the drag), `turn.bank` with the crab, `envelope.bank_available` and `envelope.bank` in replay, and a bank constraint in the NLP (0.5° back-off, mesh nodes across every arc at most 10 s apart). Not fixed (redesign, stated in `arrival_model.md` / `replay.md`): actuator, spool and gamma dynamics, and a native re-flight of the schedule (consult roadmap items 2–4) | "Smooth reduced model: ... turns" (both models bank; turn load within 1 %) |
| 4.6 refinement rollback keeps the wrong stats; a construction exception loses round 0; round 0 not replayed | high | CONFIRMED | every converged round is kept with its spec, solution and stats and replayed; the verified one with the lowest replayed objective is reported (`NlpResult::round`); a later failure, exception or rejection never discards a verified earlier round | covered by the first-build solve (two rounds); no forced-failure case |
| 4.7 empty spec UB | low | CONFIRMED | `compatible()` rejects an empty spec; `ArrivalNlp` throws on an empty spec or an empty phase; replay returns a non-feasible trajectory | "An empty spec is rejected" |

## 5. MinGW/MSVCRT runtime bridge (priority)

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 5.1 function-local static and `LoadLibraryA` inside `operator new`; unchecked pointers; no `new_handler` loop; missing aligned nothrow forms | critical | CONFIRMED | entry points in constant-initialized atomics (no guard); `GetModuleHandleA("msvcrt.dll")` first, `LoadLibraryA` only as fallback; null checks abort with a message; the C++ allocation loop calls the `new_handler`; all aligned nothrow forms defined | "MSVCRT heap bridge: new_handler loop, nothrow and aligned forms" (fails before: handler never called) |
| 5.2 dual libstdc++ hazards; bridge applied to every MinGW build; shared libraries | critical | PARTLY: the allocation bridge is sound for the API actually used (containers, strings, Dict, no streams); the hazards are real for streams, a shared library or a toolchain change | bridge only for a UCRT toolchain (`_UCRT` detected, `STRANGETIDE_NLP_MSVCRT_BRIDGE`); CMake error with `BUILD_SHARED_LIBS`; documented that no iostream/locale/`FILE*` may cross CasADi and containers cross only with the same layout. Long-term (stated): a CRT-matched CasADi build or code generation behind Ipopt's C interface (`milestone5_setup.md` option 3) | configuration |

## 1. Reduced model and surrogates

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 1.1 B-spline padding shrinks with subdivisions; CasADi returns 0 outside the knots, the native twin clamps | critical | CONFIRMED (the zero-return mismatch); the padding width is harmless once both clamp | every MX lookup clamps its inputs to the table's padded knot range, exactly as `SmoothTable::eval`; outside the data domain replay rejects anyway | "CasADi stage equals its twin beyond the tables' padded ranges": Mach 0.15, Mach 1.05, 2.5 km past the route end (fails before: buffet/thrust/temperature 0) |
| 1.2 no `frame_v`, `ModelOptions` ignored, approximate `frame_gamma` | high | CONFIRMED; the consult measured it on SGN-HAN | exact frame terms (`omega × v_g` projected on e_V and e_gamma, route fields M, N, tan(lat)); `ModelConstants` carries `ModelOptions` (gravity, frame terms) | "Smooth reduced model: model options ..." (g and n against `prepare_stage`, flat and default; fails before: g(h) under flat options); SGN-HAN attribution (results below) |
| 1.3 unguarded `sqrt(1 - sd²)` | high | CONFIRMED | crab sine limited to ±0.9 as `full_state` (radicand ≥ 0.19) | same test, a crosswind stronger than the airspeed (fails before: NaN) |
| 1.4 speed limit frozen at the phase start | high | CONFIRMED | the cap is the limit IAS as CAS (tighter calibration over the phase) with `speed_limit_floor`: the NLP enforces `max(limit, Vmin clean(m, air) + 10 kt)` at every node | phase-sequence test (cap present after the capture); the dynamic floor is exercised by every solve |
| 1.5 persisting caps behind the start missing; clean-wing IAS conversion frozen; duplicate ids | high | CONFIRMED | caps kept in their published basis with the simulator's semantics, from crossings behind the start; converted per phase with its flap calibration; names `#n`, ` [Mach]` | "Persisting speed limits behind a mid-route start ..." |
| 1.6 weather knots miss kinks; short arcs skipped; forecast valid times | high | CONFIRMED (kinks, arcs); PARTLY (valid times) | height points clustered (±25/60/125 m) around numerically detected slope kinks (tropopause, wind layers, isobaric levels, flat rating); a station point at every arc end and ≥ 4 intervals per arc; mesh nodes at arc ends and where a descent crosses a kink. Valid-time alignment of the time axis is a stated limitation | "Weather surrogate resolves the tropopause kink" (uniform grid > 0.05 K, clustered < 0.02 K); SGN-HAN attribution |
| 1.7 shape checks on the dense nodes; fuel flow positivity not required | medium | CONFIRMED | check subdivisions coprime with the table subdivisions; fuel flow must stay positive | "Surrogate checks sample between the dense interpolation nodes" (fails before: idle/max-climb deviation exactly 0) |
| 1.8 surrogate diagnostics dropped | medium | CONFIRMED | kept on the instance (`ArrivalNlp::diagnostics()`), appended to `NlpResult::diagnostics`; an error aborts construction | construction path of every CasADi test |
| 1.9 troposphere-only barometric altitude; off-grid check skips cells | medium | CONFIRMED | `baro_altitude_std`: two branches, C1 at 11 km; the off-grid check covers every station, height and time cell | "Barometric altitude is the standard atmosphere's on both sides of 11 km" |
| 1.10 `tmax < idle` unclamped | low | CONFIRMED | `max(T_max, idle)` as `native_stage` | twin-equality tests |

## 2. Transcription, events, windows

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 2.1 AT / narrow speed windows infeasible | critical | CONFIRMED | one window per restriction and basis; crossing insets collapse to the centre | "An AT speed window is one feasible window" (fails before: two windows, lower > upper) |
| 2.2 redundant level equality at phase links (LICQ) | high | CONFIRMED | a state-only constraint already imposed by phase k-1 at the shared node is not repeated at node 0 of phase k (level: when the previous phase ends at the same level) | every solve (the warm re-solve test) |
| 2.3 gate speedbrake not enforced | high | CONFIRMED | no speedbrake on the gate phase's last interval when the gate requires it retracted | bounds; replay `gate.speedbrake` |
| 2.4 `station_jump` dead; timed/HA holds; hold-exit windows; merged IF | high | CONFIRMED | `station_jump` removed; timed (EFC) and HA holds refused with `nlp.spec.hold_exit`; the hold leg's windows at its exit; the hold found through the next route crossing | "Timed (EFC) holds are rejected by the phase derivation" |
| 2.5 transit scheduling before sorting; compression to 0.5 s; fix inside a transit | high | CONFIRMED | fixes sorted first; compression to `min_final`; a transit moved onto a fix goes before it; an impossible sequence or a backwards boundary is refused | phase-sequence test (order) |
| 2.6 long intervals (2 intervals over 450 s) | high | CONFIRMED | `PhaseSpec::max_interval` (2 × the kind's target); refinement splits longer intervals with the solution's durations; non-finite errors split too | "Mesh refinement splits intervals longer than the phase's limit" |
| 2.7 wind derivatives only C1 | medium | CONFIRMED (the Hessian is discontinuous at weather knots) | stated limitation: a quartic/quintic wind fit would ring more at the kinks now resolved, and every solve here converges to Ipopt's optimal tolerance; revisit with the compiled-kernel work | - |
| 2.8 no midpoint path constraints (HS); interval-end controls; phase 0 node 0 | medium | CONFIRMED | HS: every inequality at the midpoints (`lam_path_mid`); buffet with the incoming control at interior nodes (`buffet_left`) and at node 0 of phase 0 | "Hermite-Simpson solves and verifies ..." (midpoint multipliers present) |
| 2.9 `set_window` duplicates two-sided windows, corrupts CAS/Mach pairs; insets undocumented | medium | CONFIRMED | one window per basis; `set_window(id, lo, hi, mach)` refuses an ambiguous or unknown id; documented that the bounds are as enforced | "set_window: one window per basis; a shifted RTA re-converges warm" |
| 2.10 hard-coded cruise Mach range; pair branch frozen | medium | CONFIRMED | default unbounded (callers pass the native search bounds: tests and drivers do); upper CAS/Mach pairs give both bounds (exact) | phase-sequence test |

## 3. Warm start

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 3.1 stale `lam_link`; duals not scaled with the span; ratio ≤ 0; filled phases jump | high | CONFIRMED | `lam_link` kept only for the same, matched predecessor; length-proportional multipliers scaled with the duration ratio; floating ends never past the anchor; filled phases mapped onto the span left by their predecessor | "a matched phase whose span changes scales its multipliers; a new predecessor drops the link" |
| 3.2 aggressive warm options after a partial splice; transcription mismatch; out-of-bounds remapped controls; holds in distance-to-gate | high | CONFIRMED | `WarmStart::partial` → moderate options (`mu_init` 1e-3, adaptive, push 1e-5); a dual warm start needs the same transcription; remapped controls clamped and the packed point clamped into the bounds; holding laps excluded from distances | same splice test (partial, clamped speedbrake); "Hermite-Simpson ... a multiple-shooting record is no dual warm start for it" |
| 3.3 remesh mis-scales interior `lam_x` and end impulses | medium | CONFIRMED | interior node multipliers re-weighted as densities, end nodes copied, end densities from the neighbours | "mesh refinement keeps values and re-weights path multipliers" (updated) |

## 6. Tests and drivers

| Finding | Severity | Verdict | Fix | Test |
|---|---|---|---|---|
| 6.1 CasADi-free gaps | high | CONFIRMED | the regression cases above: 10 new CasADi-free test cases and a new splice section (16 `[nlp]` cases, 6 before) | - |
| 6.2 CasADi gaps | high | CONFIRMED | HS solve, `set_window` shift, failed solve without fallback, soft constraint, transcription-mismatch warm start, beyond-range twin equality, heap bridge (6 new CasADi cases) | - |
| 6.3 driver reproducibility | low | CONFIRMED | surrogate note and smooth-model checks from the run's own options; CSV names sanitized; the cold solve run once for both splice modes; same-flight fallback comparison (4.1) | experiment reruns |

## 7. Performance

| Finding | Verdict | Disposition |
|---|---|---|
| Ranks 1–5 (MX Hessian cost, surrogate rebuilds, JIT of baked coefficients, parameterized instance, dense output) | CONFIRMED as measurements and directions | stated limitations; no change in this sprint (redesigns). |

## Codex consult on SGN-HAN (folded into 1.2 and 1.6)

The consult ranked the cruise temperature surrogate next to the tropopause first and the frame terms second, and asked for frozen-control substitutions, then a re-solve. Both fixes are in (1.2, 1.6); the `sgn-han` driver now prints the substitutions (the verified solution's controls on smooth models differing in one ingredient each). Results in [05_sgn_han_b738](../../output/2026-11-28_1007_nlp_review3/05_sgn_han_b738/RESULTS.md):

| At the gate (NB361), s late vs the NLP | Value |
|---|---|
| native-stage replay (acceptance) | −0.22 (was +4.69) |
| smooth model of the NLP (transcription only) | −0.26 |
| smooth, uniform 250 m height grid (the old thermodynamics) | −6.20 (−1.47 by BIVIM, about 340 m; consult: +315 m) |
| smooth, no frame terms | +21.47 (+3.77 by BIVIM) |

Exit criterion met: case 05 and case 01 pass the unchanged acceptance (every crossing ≤ 1 s: 0.22 s and 0.31 s; fuel ≤ max(5 kg, 0.1 %): 0.48 and 0.02 kg; every hard margin met; no table-domain exit). SGN-HAN: −58.9 kg against the native optimizer from the same start (−1.35 % whole flight, spliced behind the native climb), 27.7 s later.

Two further changes the case needed, beyond the consult's list: the refinement's speed tolerance was tightened tenfold (0.002 m/s per interval; a 4000 s open-loop cruise turns a small speed error into seconds), and the turn's path curvature is kept exact (50 m ramps): 1 km ramps drifted the replay by 13.6 s.

## Experiment reruns

All five experiments were rerun in [output/2026-11-28_1007_nlp_review3](../../output/2026-11-28_1007_nlp_review3/README.md); the previous batch's README points there. Changed results: 01 −4.5 % (new native seed), 02 three single-mesh configurations now need refinement, 03 cold wind solves now converge, 04 warm starts 30–40 iterations with the moderate partial-splice options, 05 verified.

## Test status

- clang-cl (`windows-release`): 196 test cases, 58125 assertions, all pass (186 before; the 10 new `[nlp]` cases).
- MinGW (`windows-mingw-nlp`): the same 196 cases pass; ctest `nlp_casadi_ipopt_smoke` and `nlp_casadi_tests` (11 cases, 841 assertions; 5 before) pass.
