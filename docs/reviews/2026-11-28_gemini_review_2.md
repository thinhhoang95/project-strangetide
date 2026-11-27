# Review 2: Gemini

Date: 2026-11-28. Read-only static review of the full codebase (`include/strangetide/`, `src/`, `tests/`) against [review_request_2.md](review_request_2.md), the design plans, and [Review 1](2026-11-28_codex_review_1.md) / [disposition](2026-11-28_codex_review_1_disposition.md).

The highest-risk defects are silent false feasibility on CAS/Mach speed restrictions (a persisted pair mixing Mach and kt into one `MarginRecord`, and an unconditional `0.01` Mach tolerance on all parsed speed windows), false `DemonstrablyUnreachable` proofs on routes with HA or timed holds, `descent_required` ignoring leg-level altitude limits, soft-constraint optimization walking away from the best grid point and reporting `VerifiedFeasible` when replay carries slack, `speed_target_cas` ignoring active flap/gear placards, and replay `extremum_search` skipping newly activated margins.

---

## Critical — Persisted CAS/Mach speed caps mix Mach and kt in one `MarginRecord` and overwrite tighter caps

- **Severity:** critical
- **Location:** [`src/simulator.cpp:682-688`](../../src/simulator.cpp#L682-L688), [`src/simulator.cpp:601-624`](../../src/simulator.cpp#L601-L624), [`src/simulator.cpp:1276-1288`](../../src/simulator.cpp#L1276-L1288)
- **What is wrong:**
  1. A persisted CAS/Mach pair (`GuidanceState::SpeedCap`) always records under the single margin ID `"procedure.speed_persistence." + leg_id(cap.leg_index)`, switching its unit between `"Mach"` above crossover and `"kt"` below crossover. `record_margin()` creates the `MarginRecord` on the first sample (fixing `unit` and `tolerance` forever) and thereafter only updates `margin` when `s.value < r.margin`. Crossing the crossover altitude therefore mixes Mach numbers and knots in the same field with the wrong unit and wrong tolerance.
  2. When a subsequent fix adds a persisting speed cap with the same `basis` (e.g., `IAS`), lines 1281–1287 replace the existing entry whenever `cap.value < it->value`—even if the old entry had a tighter `mach` cap—and discard the new entry whenever `cap.value > it->value`—even if the new entry has a tighter `mach` cap.
- **Concrete failure scenario:**
  - *Climbing across crossover (false feasibility):* Fix `P` imposes a persisting `"at or below 280 kt/M0.76"`. Below crossover, `procedure.speed_persistence.P` is initialized with `unit = "kt"`, `tolerance = 0.05`, `margin = +5.0`. After climbing above crossover, the aircraft flies at `M0.80` (`0.04 Mach`, roughly 24 kt overspeed). `s.value = -0.04` overwrites `r.margin`, but `r.tolerance` remains `0.05` (`kt`). `r.met()` evaluates `-0.04 >= -0.05` as **true**, so a ~24 kt overspeed passes both rollout and replay.
  - *Descending across crossover (corrupted penalty/alert):* Above crossover, `r` is initialized with `unit = "Mach"`, `tolerance = 1e-4`. Below crossover, a `2 kt` overshoot (`s.value = -2.0`) overwrites `r.margin = -2.0` while `r.unit` stays `"Mach"`. Under soft speed constraints (`src/simulator.cpp:1810`), `s *= 600.0` converts that 2 kt miss into a `1,200 kt` miss (`> 1.4e6 kg` penalty) and emits `UNABLE SPD ... 2.000 Mach`.
  - *Overwritten Mach cap:* Fix 1 persists `280 kt/M0.72` (`IAS`); Fix 2 (at FL330, where `260 kt IAS` is `M0.76`) persists `260 kt` (`IAS`, `mach = kInf`). Because `260 < 280`, Fix 2 overwrites Fix 1 and deletes the `M0.72` cap, allowing the aircraft to accelerate to `M0.76` without violation.
- **Suggested fix:** Split each persisted CAS/Mach pair into separate margin IDs per basis (e.g., `...<leg>.cas` / `...<leg>.mach`, or keep separate `SpeedCap` entries when `mach` differs rather than keying only on `basis`) so a `MarginRecord` never changes unit or tolerance across its lifetime, and retain all non-dominated caps across both CAS and Mach.

---

## Critical — `prove_rta_unreachable` counts all `max_laps` unrolled hold circuits in the distance lower bound

- **Severity:** critical
- **Location:** [`src/optimizer.cpp:76-124`](../../src/optimizer.cpp#L76-L124), [`src/route.cpp:229`](../../src/route.cpp#L229)
- **What is wrong:** For open-ended holds (`HoldSpec::Exit::Time` and `HoldSpec::Exit::Altitude`), `build_hold()` unrolls `max_laps` (default `8`) circuits into the compiled route. Every crossing after the hold has its `station` placed after all `max_laps` circuits. `prove_rta_unreachable()` calls `distance_lower_bound(route, s0, c.station, offset)`, which sums all straight legs and inner-arc distances across all 8 unrolled circuits even though the aircraft can exit the hold after 1 lap.
- **Concrete failure scenario:** Route `A -> B (HA hold, max_laps = 8, ~18 NM/lap) -> C (hard RTA at t <= 2000 s)`. The aircraft reaches the HA altitude on lap 1 and crosses `C` at `1600 s` easily. However, `distance_lower_bound` includes 7 unflown laps (~126 NM of ghost distance, >900 s at `gs_max`), computing `t_min > 2400 s > 2000 s`. If the baseline is infeasible (e.g., misses another constraint or uses the wrong Mach), `optimize_once()` (`src/optimizer.cpp:735-740`) immediately returns `OptimizationOutcome::DemonstrablyUnreachable` without searching.
- **Suggested fix:** In `distance_lower_bound()` (or `prove_rta_unreachable()`), for any `HoldSpec::Exit::Time` or `HoldSpec::Exit::Altitude` hold whose exit crossing lies before `s_to`, count only the entry plus the minimum required circuits (`1` lap, or `laps` for `Exit::Laps`), skipping the optional laps `2..max_laps` when lower-bounding flown distance.

---

## High — `parse_speed_window` sets `mach_tolerance = 0.01` on all constraint forms

- **Severity:** high
- **Location:** [`src/friendly.cpp:536-538`](../../src/friendly.cpp#L536-L538), [`src/simulator.cpp:1232`](../../src/simulator.cpp#L1232)
- **What is wrong:** `parse_speed_window()` initializes `w.mach_tolerance = 0.01` unconditionally before switching on `rel`. For `AtOrBelow`, `AtOrAbove`, and `Between` CAS/Mach pairs, `w.tolerance` stays `0`, but `w.mach_tolerance` remains `0.01`. Above crossover, `w.tolerance_for(SpeedBasis::Mach)` returns `0.01` (`src/flight_plan.hpp:91-93`), giving non-AT restrictions an unintended `±0.01 Mach` (~6 kt) slack.
- **Concrete failure scenario:** A leg carries `"at or below 280 kt/M0.76"`. The aircraft crosses at FL350 at `M0.769` (~5.5 kt above the published limit). `speed_margin` computes `m = -0.009` and `tol = max(1e-4, 0.01) = 0.01`. Because `-0.009 >= -0.01`, the violated restriction is marked `met() == true` in both rollout and replay.
- **Suggested fix:** Leave `w.mach_tolerance = 0.0` by default and set `w.mach_tolerance = 0.01` only inside `case Rel::At:` (line 585).

---

## High — `descent_required` ignores leg altitude restrictions and `estimate_tod_station` mishandles upper-only gate altitudes

- **Severity:** high
- **Location:** [`src/optimizer.cpp:126-163`](../../src/optimizer.cpp#L126-L163), [`src/optimizer.cpp:181-186`](../../src/optimizer.cpp#L181-L186)
- **What is wrong:**
  1. `descent_required()` checks only `P.gate.altitude`, ignoring both the gate leg's own `altitude` / `extra_altitudes` and any intermediate leg's upper altitude bound below cruise. Whenever a route carries its arrival altitude restriction on the leg itself (standard for AIRAC procedures and inline legs with `"end": "FIX"`) and leaves `gate.altitude` empty, `descent_required()` returns `false`. Both `plan_vertical_profile()` and `solve_descent()` (`src/optimizer.cpp:440`) then force `tod_station = kInf` (`solve_without_descent`).
  2. In `estimate_tod_station()`, `gate_alt` is initialized to `3000 ft` and updated only if `P.gate.altitude->has_lower()`. An upper-only gate (`"at or below FL150"`, like `tests/test_partial.cpp:194`) therefore estimates TOD down to `3000 ft` (~36 NM too early). Line 158 also compares `w->upper` directly against `cruise_pressure_altitude` without converting QNH/MSL/ELL to pressure altitude.
- **Concrete failure scenario:** Load an AIRAC STAR ending at `FOXXX` (where the STAR leg itself defines `at or below 5000 ft` or `at 3000 ft`) with `"end": "FOXXX"` and no redundant `gate.altitude`. `descent_required()` returns `false`, `tod_station = kInf`, the aircraft flies over `FOXXX` at FL350, and `optimize()` fails with `SearchExhausted` because `solve_without_descent` never searches for a TOD.
- **Suggested fix:** Have `descent_required()` inspect every upper altitude bound on crossings up to and including `gate_leg` (both leg windows and `P.gate.altitude`), converted via `pressure_altitude_of()`. In `estimate_tod_station()`, use `pressure_altitude_of()` for every upper bound (including `gate_leg` and `P.gate.altitude->upper` when `!has_lower()`).

---

## High — `solve_descent` walks away from the best grid point and maximizes soft-constraint shortfall

- **Severity:** high
- **Location:** [`src/optimizer.cpp:478-518`](../../src/optimizer.cpp#L478-L518)
- **What is wrong:**
  1. `descent_ok()` and `inner_ok()` check `m.satisfied()`, which is `true` for every soft constraint regardless of shortfall (`soft || met()`). When `P.soft.altitude` is enabled, every TOD on the grid is `descent_ok`. Starting from the best-objective grid cell `at(i, j)` (earliest TOD, smallest altitude miss), the loop at lines 494–505 walks `e` monotonically forward to `tods.back()` (latest TOD, huge altitude miss) while overwriting `e` without checking objective and without passing `at(i, j)` to `consider()`. `golden_tod()` then searches only `[t_star - tod_refine_window, t_star]` (`40 NM`), which cannot reach `tod_lo` across the `90 NM` grid span.
  2. When `P.soft.speed` is enabled, line 489 (`while (j + 1 < nD && at(i, j + 1)) ++j`) and line 514 (`solve_decel`) push `decel_station` as late as possible (`decel_hi = 3 NM` before the gate), actively *maximizing* speed shortfall because `descent_ok`/`inner_ok` never fail on soft speed violations.
  3. Even with all constraints hard, `at(i, j)` is never passed to `consider()`, so if the fuel minimum lies earlier than `t_star - tod_refine_window`, the refinement can return a worse trajectory than a grid point it already evaluated.
- **Concrete failure scenario:** A flight with a soft altitude ceiling at an arrival fix (impossible to make from the latest TOD, missed by 400 ft at `tod_lo = s_gate - 100 NM`, missed by 15,000 ft at `tod_hi = s_gate - 10 NM`). The grid finds the 400 ft miss at `tods[0]`, then lines 494–505 overwrite `e` with `tods[5]` (`s_gate - 10 NM`), and `golden_tod` stops at `s_gate - 50 NM` (~8,000 ft high), returning a solution ~7,600 ft worse than the grid point it threw away. Similarly, with soft speed constraints and no gate flap requirement, `solve_descent` always picks `decel_station = s_gate - 3 NM` and arrives far too fast.
- **Suggested fix:** Always call `consider(*at(i, j))` before refining a bracket. When `P.soft.altitude` or `P.soft.speed` is active (or whenever `at(i, j)` already carries soft slack), refine TOD and deceleration by minimizing `t.objective` (e.g., golden section / coordinate search over the bracketing grid neighbours `[tods[i-1], tods[i+1]]` and `[decels[j-1], decels[j+1]]`) rather than pushing `tod_station`/`decel_station` to the latest `descent_ok` boundary.

---

## High — `estimate_tod_station` and `solve_descent` treat unrolled level-hold distance as descent distance

- **Severity:** high
- **Location:** [`src/optimizer.cpp:126-163`](../../src/optimizer.cpp#L126-L163), [`src/optimizer.cpp:438-452`](../../src/optimizer.cpp#L438-L452), [`src/simulator.cpp:1074-1079`](../../src/simulator.cpp#L1074-L1079), [`src/simulator.cpp:1188-1195`](../../src/simulator.cpp#L1188-L1195)
- **What is wrong:** `estimate_tod_station()` subtracts descent distance directly from `s_gate` in compiled station coordinates. Because HM, HF, and timed holds are flown **level** at their entry altitude (`src/simulator.cpp:1076-1078`), subtracting across their unrolled station length assumes the aircraft descends during the hold when it actually stays level until the exit. For multi-lap or open-ended (`max_laps = 8`) holds, `est`—and the entire `±tod_window` search range—can land inside the hold. Additionally, exiting a timed hold early jumps `station` past unflown laps, skipping a `tod_station` placed inside those laps and delaying descent until the hold exit.
- **Concrete failure scenario:** Cruise at FL250 (`~75 NM` descent needed to a 3,000 ft gate). A 6-lap HM hold (or timed hold with `max_laps = 8`, `~140 NM` unrolled) sits at `SYNB`, `40 NM` before the gate. `s_gate - s_entry = 180 NM`, so `estimate_tod_station` puts `est = s_gate - 75 NM = s_entry + 105 NM` (inside lap 6). The entire `[est - 60 NM, est + 30 NM]` search window stays inside the hold (`>= s_entry + 45 NM`). Every candidate stays level at FL250 through the hold, begins descending only `40 NM` from the gate, misses the gate altitude, and returns `SearchExhausted` even though descending before `SYNB` is completely feasible.
- **Suggested fix:** When computing backward descent distance from a target station `s` in `estimate_tod_station()`, skip over (subtract out) the station intervals belonging to level-hold segments (`role == "hold" || role == "hold-entry"` for non-HA holds) so the estimated TOD moves upstream of the hold entry whenever the post-hold distance is insufficient. Also exclude interior level-hold stations from the TOD search grid (or map TOD across level holds).

---

## High — `speed_target_cas` ignores active flap/gear placards (`VFE`/`VLE`) and uncapped low-altitude cruise Mach accelerates to `VMO`

- **Severity:** high
- **Location:** [`src/guidance.cpp:106-113`](../../src/guidance.cpp#L106-L113), [`src/guidance.cpp:184-186`](../../src/guidance.cpp#L184-L186)
- **What is wrong:**
  1. `speed_target_cas()` caps target speed by `VMO` and `MMO`, but never caps it by the active flap detent's `VFE` or the gear's `VLE` / `VLO` when flaps or gear are already deployed prior to `decel_started`.
  2. In `VerticalMode::Cruise`, line 110 sets `target = cas_from_mach(prof.cruise_mach, p)` with no CAS cap (`climb_cas` / `descent_cas` are not applied). On partial runs or short routes cruising at low-to-mid altitudes (e.g., FL120–FL250), default `cruise_mach = 0.78` converts to `325–430 kt CAS`, driving the aircraft up to `VMO - 5 kt` (`345 kt`) and making `optimize()`'s Mach grid degenerate (all grid Machs clamp to the same `VMO - 5 kt` speed).
- **Concrete failure scenario:** Fly the scenario already constructed in `tests/test_partial.cpp:233` (which currently only calls `make_initial_state`, never `simulate`): start at `SYNB`, `4000 ft QNH`, `165 kt IAS`, `flap = "auto"` (auto-selects Flap 2, `VFE = 200 kt`), before `decel_station`. In `Cruise` mode, `speed_target_cas()` computes `cas_from_mach(0.78) ≈ 480 kt`, clamps to the 10,000 ft limit (`245 kt CAS`), and immediately accelerates straight through `VFE2 = 200 kt`, violating `envelope.vfe`.
- **Suggested fix:** In `speed_target_cas()`, clamp `target` below `to_cas(ctx, ac, ac.vfe_for_position(ctx.flap).value, ...) - 5 kt` whenever `ctx.flap > 1e-9` and below `VLE - 5 kt` whenever `ctx.gear > 1e-9`. For `Cruise` mode, add a cruise CAS cap (or cap by `std::max(prof.climb_cas, prof.descent_cas)` when below crossover) so low-altitude cruise stays on a sensible CAS/Mach schedule.

---

## High — Replay `extremum_search` only checks margins present at the start of the step

- **Severity:** high
- **Location:** [`src/simulator.cpp:1505-1514`](../../src/simulator.cpp#L1505-L1514)
- **What is wrong:** `extremum_search(a, b)` samples margins at `k = 0..4` (`ms[0..4]`) and then iterates exclusively over `for (const auto& s0 : ms[0])`. Any continuous margin that is inactive at point `a` (`ms[0]`) and becomes active during `(a, b]` (`ms[1..4]`) never has its quarter-step samples recorded and never undergoes parabolic extremum search.
- **Concrete failure scenario:**
  - *First step of flap/gear/speedbrake deployment:* At point `a`, flap 1 has just been selected (`x[kFlap] == 0.0`), so `c.flap > 1e-9` is false and `envelope.vfe` is absent from `ms[0]`. During the 4 s replay step, flaps move to `0.5` and a brief gust or transient causes IAS to exceed `VFE1` at `t = a.t + 2 s` and recover before `b.t`. Because `envelope.vfe` is missing from `ms[0]`, all interior samples `ms[1..3]` for `envelope.vfe` are skipped and replay accepts the violated trajectory.
  - *Crossing 10,000 ft QNH:* At `a`, `h_qnh = 10,050 ft` (`envelope.speed_limit` absent from `ms[0]`); at `a.t + 1 s`, the aircraft crosses `9,990 ft` at `254 kt` and slows to `249 kt` by `b`. The interior exceedance is completely missed.
- **Suggested fix:** Collect the union of margin IDs across `ms[0..kParts]` (or record every sample in `ms[1..kParts-1]` directly first, then run parabolic search for any ID present at consecutive interior samples `(k-1, k, k+1)`).

---

## High — HA hold exit uses a hardcoded 100 ft tolerance against a 1 ft margin check and ignores `extra_altitudes`

- **Severity:** high
- **Location:** [`src/simulator.cpp:1180-1182`](../../src/simulator.cpp#L1180-L1182), [`src/simulator.cpp:738-745`](../../src/simulator.cpp#L738-L745), [`src/simulator.cpp:1206-1219`](../../src/simulator.cpp#L1206-L1219)
- **What is wrong:**
  1. For an HA hold (`HoldSpec::Exit::Altitude`), line 1181 decides to exit when `altitude_within(*leg.altitude, pt, 100.0 * units::ft)` holds. However, `altitude_margin()` (line 1210) evaluates non-AT windows (`"at or below 9000 ft"`, `"at or above FL150"`) with `tol = tolerance_for("ft") = 1.0 ft`. Because `active_floor()` targets `w->upper` (`9000 ft`) directly and `AltitudeHold` approaches it exponentially from above, crossing the fix anywhere in `(9001, 9100] ft` triggers an immediate exit followed immediately by a hard `alt.HOLD` violation.
  2. Line 1181 checks only `leg.altitude`, ignoring `leg.extra_altitudes` (e.g., a mixed-datum `between 9000 ft and FL150` window split across two datums).
  3. On early exit (lines 1164 and 1194), `on_crossing()` records two identical `CrossingRecord`s at the exact same timestamp and fix (once for lap `j`, once for the jumped exit `jf`).
- **Concrete failure scenario:** Descending into an HA hold with `"at or below 9000 ft"` (`max_laps = 8`). On lap 2, the aircraft is leveling at `9000 ft` and crosses the hold fix at `9015 ft` QNH. `altitude_within(..., 100 ft)` returns `true`, the hold exits immediately instead of flying lap 3, and `on_crossing(jf, pt)` records `alt.HOLD` margin `-15 ft` (`tol = 1 ft`) — marking a feasible flight infeasible.
- **Suggested fix:** Check every window in `altitude_windows(leg)` in the HA exit test, using each window's actual margin tolerance (`std::max(tolerance_for("ft") * units::ft, w->tolerance)`) instead of a hardcoded 100 ft. In `active_floor()`, bias the HA hold target slightly inside an upper-only window (e.g., `w->upper - 50 ft` when there is no lower bound) so exponential capture settles inside the legal band. Avoid pushing a duplicate `CrossingRecord` on early exit.

---

## High — Two-pass `optimize()` decides `VerifiedFeasible` vs `VerifiedWithSlack` from the coarse rollout instead of the replay

- **Severity:** high
- **Location:** [`src/optimizer.cpp:640-647`](../../src/optimizer.cpp#L640-L647)
- **What is wrong:** After Pass 2 returns `r2`, lines 640–642 check `!r2.trajectory.all_met()` and populate `r2.unable = r2.trajectory.unable` from the coarse RK4 rollout rather than from `r2.replay->replay` (despite `include/strangetide/optimizer.hpp:90-91` stating `unable` comes from the replay-verified trajectory). Because `replay()` accepts a candidate whose soft slack disagrees by up to `slack_time = 1.0 s`, `slack_altitude = 50 ft`, or `slack_speed = 2 kt`, the coarse rollout can report zero slack while the replay misses the constraint.
- **Concrete failure scenario:** Pass 1 fails; Pass 2 runs with soft RTA. A candidate's RK4 rollout crosses the RTA fix `0.03 s` late (within `tolerance_for("s") = 0.05 s`, so `r2.trajectory.all_met() == true`, `r2.trajectory.unable` empty). Independent Dormand-Prince replay crosses `0.7 s` late (within `slack_time = 1.0 s`, so `replay()` accepts, with `r2.replay->replay.all_met() == false` and `"UNABLE RTA ...: 0.7 s late"`). `optimize()` checks `!r2.trajectory.all_met()` (false) and returns `OptimizationOutcome::VerifiedFeasible` with an empty `unable` list, hiding a verified shortfall.
- **Suggested fix:** Check `const Trajectory& verified = r2.replay ? r2.replay->replay : r2.trajectory;` at line 640, set `VerifiedWithSlack` whenever `!verified.all_met()`, and populate `r2.unable` from `verified.unable`.

---

## Medium — Replay ranking breaks out with the wrong sign on `tie` and omits soft-penalty uncertainty

- **Severity:** medium
- **Location:** [`src/optimizer.cpp:880-901`](../../src/optimizer.cpp#L880-L901), [`src/optimizer.cpp:936`](../../src/optimizer.cpp#L936)
- **What is wrong:**
  1. Line 900 stops replaying candidates when `winner && e->traj.objective >= J_win - tie`. Because `e->traj.objective` (rollout) can overestimate its own replay objective by up to `tie`, a candidate can still beat `J_win` whenever `e->traj.objective < J_win + tie`—the sign on `tie` is inverted (`-` instead of `+`).
  2. `tie_for()` accounts only for fuel and crossing-time tolerances (`fuel_tol + time_cost * crossing_time`), ignoring the objective change produced by replay slack differences (`slack_time = 1 s`, `slack_altitude = 50 ft`, `slack_speed = 2 kt`) inside the quadratic soft penalty `w (s^2 + a s)`.
- **Concrete failure scenario:**
  - *Hard constraints:* Candidate 1 has rollout `2996 kg` and replays at `J_win = 3000 kg` (`tie = 5 kg`). Candidate 2 has rollout `2997 kg` and would replay at `2992 kg` (8 kg better than Candidate 1). At line 900, `2997 >= 3000 - 5` (`2995`) is true, so the loop breaks and Candidate 2 is never replayed.
  - *Soft constraints:* Two schedules miss an RTA by `~60 s` (`w_time = 1, a_time = 10`). A `0.8 s` difference between RK4 and replay changes the penalty by `~104 kg`, while `tie_for()` is `5 kg`. A candidate whose rollout is `30 kg` above `J_base` can replay `74 kg` below `J_base`, yet `e->traj.objective >= J_base` skips it. Conversely, line 936 can declare a `10 kg` penalty difference to beat the baseline even though it is well inside the replay slack tolerance.
- **Suggested fix:** Change line 900 to `e->traj.objective >= J_win + tie` (and when `P.soft.any()`, add a conservative penalty sensitivity bound derived from `ReplayTolerances::slack_*` and the active slacks to `tie_for()`—or avoid early-breaking on `e->traj.objective >= J_base` within that margin).

---

## Medium — Starting inside a hold, or entering a hold after a merged `IF`, fails to hold level

- **Severity:** medium
- **Location:** [`src/simulator.cpp:1357-1366`](../../src/simulator.cpp#L1357-L1366), [`src/simulator.cpp:1622-1655`](../../src/simulator.cpp#L1622-L1655)
- **What is wrong:**
  1. `d_.holding_level` is set only inside `on_crossing()` when crossing the fix entering the hold. When a partial trajectory starts inside an HM, HF, or timed hold pattern, the entry fix crossing lies behind `cur.proj.station - 1.0` and is skipped at initialization (`src/simulator.cpp:1623-1626`), leaving `d_.holding_level = false`.
  2. Line 1358 looks up the hold at `next_leg = c.leg_index + 1` in `route_.plan().legs`. When a coincident `IF` procedure join sits between the arrival leg and the hold leg (`[TF B, IF B (merged), HM B]`), `plan.legs` still retains the merged `IF B` at `c.leg_index + 1` (`src/route.cpp:458, 702`), so `plan_legs[next_leg].hold` is empty and `d_.holding_level` is never set.
- **Concrete failure scenario:** Start a partial trajectory mid-hold on the outbound leg of an HM hold at FL150 with a 3,000 ft gate ahead (so `tod_station <= s_start` and `descent_started = true`). Because `d_.holding_level` is `false`, the aircraft descends continuously inside the HM hold instead of flying level at FL150. The same occurs if a STAR joins an approach at `B` via a coincident `IF B` followed by `HM B`.
- **Suggested fix:** At initialization, inspect `route_.segments()[cur.proj.segment]`: if `role == "hold" || role == "hold-entry"` and the segment's leg has a non-HA hold, set `d_.holding_level = true` and enter `AltitudeHold` at the initial pressure altitude. In `on_crossing()`, inspect the next route crossing (`j + 1 < cr.size() && cr[j + 1].kind == CrossingKind::HoldPassage`) to locate the hold leg (`cr[j + 1].leg_index`) instead of assuming `c.leg_index + 1`.

---

## Medium — Partial start with flaps extended causes `advance_config` to retract flaps backward

- **Severity:** medium
- **Location:** [`src/simulator.cpp:940-990`](../../src/simulator.cpp#L940-L990)
- **What is wrong:** `d_.g.next_config_step` always begins at `0`. When a partial run starts with flaps already extended (e.g., via `flap = "auto"` or an explicit detent) and enters `advance_config()`, any earlier `Flap` step in the sequence whose `step.detent < pt.x[kFlap]` is below its higher `VFE` and therefore permitted, causing `start_flap(pt.x[kFlap], step.detent)` to command **retraction** if a later step in the sequence is not yet permitted.
- **Concrete failure scenario:** Synthetic twinjet (`VFE1 = 230`, `VFE2 = 200`, `VFE3 = 185`, `VFE_FULL = 177 kt`, `placard_margin = 5 kt`, permission slack `4 kt`). Start on approach at Flap 3, `183 kt IAS` (valid: `< 185 kt`, `> 181 kt` permission for F3), `decel_started = true`, sequence `{F1, F2, GEAR, F3, FULL}`. In `advance_config()`: `F1` (`226 kt`), `F2` (`196 kt`), and `GEAR` (`246 kt`) are all permitted; `F3` (`181 kt`) is not, so the loop returns with `d_.flap` actively retracting from `3 -> 2` while decelerating toward landing. On `B737-800` starting at Flap 15 and `198 kt IAS`, it retracts from `15 -> 5`.
- **Suggested fix:** In `advance_config()` (or at initialization), skip any `Flap` step with `step.detent <= std::max(pt.x[kFlap], d_.flap.target) + 1e-9` and any `GearDown` step when `pt.x[kGear] >= 1.0 - 1e-9`.

---

## Medium — `auto_flap_detent` falls back to FULL flaps when clean fails the +5 kt margin, and runs before `plan_fuel`

- **Severity:** medium
- **Location:** [`src/scenario.cpp:528-541`](../../src/scenario.cpp#L528-L541), [`src/scenario.cpp:879-890`](../../src/scenario.cpp#L879-L890), [`src/scenario.cpp:987-993`](../../src/scenario.cpp#L987-L993)
- **What is wrong:**
  1. `auto_flap_detent()` returns the first detent where `make_initial_state()` succeeds **and** `cas >= min_operating_cas + 5 kt`. If no detent satisfies both, line 540 unconditionally returns `ac.detent_count() - 1` (`FULL`), even when detent `0` passed `make_initial_state()` and every extended detent violates `VFE`.
  2. In `parse_scenario_json()`, `auto_flap_detent()` runs at line 880 using a provisional 50%-capacity fuel mass, before `plan_fuel()` sets the actual initial fuel at line 988. A large mass change shifts stall and minimum operating speed by 5–10 kt.
- **Concrete failure scenario:** Heavy aircraft at `10,000 ft`, `232 kt IAS` where `min_operating_cas(clean) = 228 kt` and `VFE1 = 230 kt`. Detent `0` is valid (`make_initial_state` passes), but `232 < 228 + 5`; detents `1..FULL` all fail `VFE`. `auto_flap_detent()` returns `FULL`, and `simulate()`/`optimize()` immediately fail with `InvalidInitialState` (`initial speed exceeds VFE`).
- **Suggested fix:** Track the first detent that passes `make_initial_state()` (or the valid detent with the largest `cas - min_operating_cas` margin) as the fallback instead of `ac.detent_count() - 1`. Re-evaluate `auto_flap_detent()` after `plan_fuel()` when fuel was not given.

---

## Medium — `plan_fuel` abandons refinement when its heuristic first guess runs out of fuel

- **Severity:** medium
- **Location:** [`src/scenario.cpp:543-559`](../../src/scenario.cpp#L543-L559)
- **What is wrong:** `plan_fuel()` seeds iteration 0 with `reserves + dist_nm * (zfm + reserves) / 12500.0` (which underestimates burn in headwinds, climbs, holds, or on higher-burn airframes) and immediately `break`s on `if (!t.reached_gate()) break;`, returning the insufficient guess instead of retrying at higher fuel. It also uses `p.route.length()` rather than `gate_station(p)`.
- **Concrete failure scenario:** A 1,200 NM scenario (or a 750 NM flight with a 60 kt headwind and a 3-lap hold) with no `fuel` field. The heuristic guess exhausts fuel before the gate (`RunStatus::FuelExhausted`), `plan_fuel()` breaks out of the loop and returns that exact insufficient fuel mass, and the returned scenario fails to reach the gate even though `cap` easily covers the flight.
- **Suggested fix:** If `!t.reached_gate()` and `fuel < cap` (especially on `FuelExhausted`), retry with `fuel = cap` before giving up (or start iteration 0 at `cap` so the first burn is an upper bound, then converge in 2 iterations). Use `gate_station(p)` for `dist_nm`.

---

## Medium — Predicted-speed turn sizing overwrites tighter AIRAC procedure speeds with 260 kt and can fail `plan.transition_fit`

- **Severity:** medium
- **Location:** [`src/scenario.cpp:950-974`](../../src/scenario.cpp#L950-L974)
- **What is wrong:** When `compile.design_ground_speed` is not specified in JSON, `co.design_ground_speed` defaults to `260 kt` (`include/strangetide/route.hpp:80`). Line 957 sets `gs = std::max(co.design_ground_speed, 1.1 * c.ground_speed + 10 kt)` and line 958 overwrites any smaller `leg.design_ground_speed`—including tighter procedure turn speeds computed by `airac.cpp:622` for 180–210 kt STAR/approach legs. Enlarging the turn radius can make consecutive transitions overlap and cause `compile_plan()` at line 964 to fail with `plan.transition_fit`, aborting scenario loading entirely.
- **Concrete failure scenario:** An AIRAC STAR/approach scenario (with no explicit `compile.design_ground_speed`) has a 200 kt IAS turn at 4,000 ft between two legs 3.5 NM apart. `airac.cpp` sets `design_ground_speed ≈ 235 kt` (`R ≈ 3.2 NM`), which compiles cleanly. At line 957, `std::max(260 kt, ...)` raises it to `260 kt` (`R ≈ 3.9 NM`), exceeding the 3.5 NM leg and returning `std::nullopt` with `plan.transition_fit`.
- **Suggested fix:** Do not clamp `gs` upward to `co.design_ground_speed` when the leg already has a predicted or procedure speed (use `1.1 * c.ground_speed + 10 kt`, floored only by a modest minimum such as `120 kt`), and if re-compiling with enlarged radii fails `plan.transition_fit`, cap the offending leg's radius or retain the previously compiled route with a warning instead of failing load.

---

## Medium — `CompiledRoute::nearest` leaves end stations unclamped, and `"end"` truncation has a loop-direction bug and transition-snap flaws

- **Severity:** medium
- **Location:** [`src/route.cpp:345-412`](../../src/route.cpp#L345-L412), [`src/scenario.cpp:776-781`](../../src/scenario.cpp#L776-L781)
- **What is wrong:**
  1. In `parse_scenario_json()` (`src/scenario.cpp:778-780`), the loop resolving `"end": "FIX"` iterates backward from `plan.legs.size() - 1` down to `0` **without `break`**, so `idx` ends up as the **first** matching leg instead of the last.
  2. In `CompiledRoute::nearest()` (`src/route.cpp:360`), `best = project(p, k, q.station)` does not clamp `best.station` to `[0, length()]` when `k == 0` or `k == n - 1` (since `project` cannot walk off the route ends, `best.segment == k` remains true with `best.station < 0` or `> length()`). Calling `truncate_plan_at()` with a point slightly behind `legs[0]` or past the last fix extrapolates `end.fix` off the route—behind `legs[0]` it reverses the first leg.
  3. In `truncate_plan_at()` (`src/route.cpp:399-411`), snapping on an `"intercept"` or hold segment uses `seg.leg_index - 1` / `c.leg_index - 1`, which can land on a merged coincident `IF` leg (causing duplicate restriction merging on recompile) or on `leg = 0` (`truncate_plan_after(plan, 0)` produces a 1-leg plan that fails `compile_plan` with `plan.too_short`).
- **Concrete failure scenario:**
  - A route `A -> B (with HM hold at B) -> C` with `"end": "B"`: the backward loop without `break` picks `idx = 1` (`TF B`) instead of `idx = 2` (`HM B`), silently dropping the hold. On a round-trip route `A -> B -> A` with `"end": "A"`, it picks `idx = 0`, failing with `plan.too_short`.
  - `"end": {"position": ...}` placed 1 NM before `legs[0]` on the extended centerline: `nearest()` returns `station = -1852 m`, and `truncate_plan_at()` creates a leg flying backward from `legs[0]` to `-1852 m`.
- **Suggested fix:** Add `break;` at `src/scenario.cpp:779`. In `CompiledRoute::nearest()`, clamp `best.station` to `[s.s_start, s.s_end]` (and preserve signed cross-track when falling back to the clamped foot point). In `truncate_plan_at()`, reject points behind the start or ensure the truncated leg is at least 50 m long and skips merged `IF` legs when snapping.

---

## Medium — RTA Mach bisection drops zero-tolerance roots and uses mismatched descent stations across the bracket

- **Severity:** medium
- **Location:** [`src/optimizer.cpp:311-319`](../../src/optimizer.cpp#L311-L319), [`src/optimizer.cpp:815-839`](../../src/optimizer.cpp#L815-L839)
- **What is wrong:**
  1. `rta_residual()` returns `0.0` only when `c.t` lies within `[earliest - w.tolerance, latest + w.tolerance]`, omitting the simulator's numerical floor `tolerance_for("s") = 0.05 s` (`src/simulator.cpp:1293`). For a zero-tolerance `AT` RTA (`earliest == latest`, `tolerance == 0`), bisection checks `if (*r == 0.0)` and almost never hits exact floating-point zero in 14 iterations, discarding the converged Mach root even when `|*r| < 0.01 s` satisfies the simulator margin.
  2. Line 817 holds `fixed` (including `tod_station` and `decel_station`) from whichever endpoint (`a` or `b`) had smaller residual, while line 819 initializes `r_lo = *ra` from `a.traj` (which flew `a`'s stations, not `fixed`'s). If `b`'s descent stations shift the crossing time at `m_lo` to the opposite side of the window, the bracket sign invariant is violated.
- **Concrete failure scenario:** Straight route with `TimeWindow{1800.0, 1800.0, 0.0}` (`AT 1800 s`, zero explicit tolerance). `M0.74` arrives at `1840 s` (`ra = +40`), `M0.80` arrives at `1760 s` (`rb = -40`). After 14 bisections, `m` hits `1800.005 s` (`*r = +0.005 s`, which passes `rta` with `tol = 0.05 s`), but `*r == 0.0` is false on all 14 iterations, `hit` stays `std::nullopt`, and the RTA root search fails completely.
- **Suggested fix:** Include `const double tol = std::max(0.05, w.tolerance);` in `rta_residual()` (or treat `std::abs(*r) <= 0.05` as a hit and retain the smallest-`|*r|` iterate). When `fixed` comes from `b`, evaluate `with_mach(fixed, m_lo)` once (or confirm opposite signs under `fixed`) before bisecting.

---

## Medium — Restriction merging mishandles tolerances in RTA/altitude/speed intersections and drops leg flags

- **Severity:** medium
- **Location:** [`src/flight_plan.cpp:115-131`](../../src/flight_plan.cpp#L115-L131), [`src/flight_plan.cpp:161-180`](../../src/flight_plan.cpp#L161-L180)
- **What is wrong:**
  1. `merge_restrictions()` merges two RTAs by setting `earliest = max`, `latest = min`, `tolerance = min(t1, t2)` and checking `earliest > latest + 2 * tolerance`. When a tolerant `AT` window meets a zero-tolerance `AT OR AFTER` / `AT OR BEFORE` / `BETWEEN` window, `tolerance` collapses to `0`, either falsely rejecting valid overlaps as `plan.contradictory_restrictions` or erasing the `AT` tolerance.
  2. `intersect_into()` checks `merged.lower > merged.upper` without accounting for `tolerance`, rejecting overlapping tolerant `AT` altitude/speed windows (e.g., `5000 ± 100 ft` and `5050 ± 100 ft`).
  3. `merge_restrictions()` does not merge `from.clears_speed_limits`, `from.speed_persists`, or a tighter `from.corridor_half_width` (so an approach `IF` with RNP 0.3 NM joining a STAR leg with RNP 1.0 NM loses its tighter passage tolerance at the join fix).
- **Concrete failure scenario:** Coincident join of `AT 1000 s ± 30 s` (`[970, 1030]`) with `AT OR AFTER 1020 s` (`tol = 0`, `[1020, +∞)`): `earliest = 1020`, `latest = 1000`, `tolerance = min(30, 0) = 0`, so `1020 > 1000` falsely fails compilation with `plan.contradictory_restrictions` even though `[1020, 1030]` satisfies both. Joining `AT 1000 s ± 30 s` with `AT OR BEFORE 1010 s` (`tol = 0`) shrinks `[970, 1010]` down to the single point `1000.0 s` with `tolerance = 0`.
- **Suggested fix:** Intersect effective met intervals `[earliest - tol, latest + tol]` (or keep incompatible-tolerance windows separate, as `same_reference` already does for altitude/speed). Propagate `clears_speed_limits`, `speed_persists`, and `std::min(into.corridor_half_width, from.corridor_half_width)` in `merge_restrictions()`.

---

## Medium — `crossover_pressure` ignores IAS–CAS calibration and non-CAS speed bases

- **Severity:** medium
- **Location:** [`src/flight_plan.cpp:54-79`](../../src/flight_plan.cpp#L54-L79), [`include/strangetide/guidance.hpp:107-112`](../../include/strangetide/guidance.hpp#L107-L112), [`src/friendly.cpp:526`](../../src/friendly.cpp#L526)
- **What is wrong:** `SpeedWindow::lower_at(p)`, `upper_at(p)`, and `GuidanceState::SpeedCap::at(p)` pass `lower`/`upper`/`value` directly to `crossover_pressure(cas, mach)` whenever `basis != SpeedBasis::Mach`. Because `parse_speed_window("at or below 280 kt/M0.76")` sets `basis = SpeedBasis::IAS`, the IAS number is treated as CAS without position-error calibration, shifting the crossover altitude by ~500–800 ft on calibrated aircraft and introducing a jump discontinuity between the IAS and Mach bounds. Furthermore, `friendly.cpp:526` accepts non-IAS/CAS pairs like `"280 KTAS/M0.76"`, for which `crossover_pressure` is physically invalid, and `mach <= 0` divides by zero.
- **Concrete failure scenario:** Aircraft with `CAS = IAS + 4 kt` clean calibration crosses a fix near the `280 kt IAS / M0.76` crossover. `crossover_pressure(280 kt, 0.76)` switches to Mach at the `280 kt CAS` altitude (~30,800 ft) rather than the `284 kt CAS` altitude (~30,100 ft). Between FL301 and FL308, `280 kt IAS` is already `M0.77`, yet `upper_at(p)` still checks `280 kt IAS` instead of `M0.76`.
- **Suggested fix:** Restrict CAS/Mach pairs in `parse_speed_window` to `IAS` and `CAS` (rejecting `TAS`/`EAS`/`GS`), guard `mach > 0` in `crossover_pressure` (and use `airdata::impact_pressure_from_cas` / `expm1`/`log1p`), and convert `IAS` bounds through `ac.cas_from_ias(..., ctx.flap)` before computing `crossover_pressure` (or pass `cas_equiv` to `lower_at`/`upper_at`).

---

## Medium — Friendly parser defects: metre ranges drop units on the lower bound, bare speed ranges crash, and `parse_time` accepts non-numbers

- **Severity:** medium
- **Location:** [`src/friendly.cpp:341-348`](../../src/friendly.cpp#L341-L348), [`src/friendly.cpp:458-466`](../../src/friendly.cpp#L458-L466), [`src/friendly.cpp:551-554`](../../src/friendly.cpp#L551-L554)
- **What is wrong:**
  1. `parse_altitude_window()` (`lines 458-465`) handles `"5000-7000 ft"` by parsing `lo_text` and `hi_text` independently, then copying only `hi->datum` when `lo_text` is bare—**not** the length unit. Because `parse_altitude()` defaults bare numbers to feet, `"1000-2000 m"` silently parses as `1000 ft (304.8 m)` to `2000 m`.
  2. `parse_speed_window()` (`line 553`) calls `b_text.substr(b_text.find_first_not_of("0123456789. "))` without checking for `std::string::npos`. A bare range like `"200-250"` throws `std::out_of_range`.
  3. `parse_time()` (`lines 341-345`) uses `std::atoi`/`std::atof` without checking that the hour/minute/second fields are valid numbers, so invalid strings like `"xx:yyZ"` silently parse as `00:00:00Z`.
- **Concrete failure scenario:** A scenario leg specifies `"altitude": "1500-2000 m MSL"`. `parse_altitude_window` silently produces `[457.2 m MSL, 2000 m MSL]`—an error of 1,042.8 m (3,421 ft) that passes with zero diagnostics. Passing `"speed": "200-250"` crashes with an unhandled `std::out_of_range` exception instead of a diagnostic.
- **Suggested fix:** For bare `lo_text` in `parse_altitude_window`, propagate the trailing unit/datum text from `hi_text` (checking `pos != std::string::npos`), just as `parse_speed_window` does—and guard `pos != std::string::npos` in `parse_speed_window` line 553. Replace `atoi`/`atof` in `parse_time` with strict digit parsing.

---

## Medium — Altitude-hold datum switch during descent mixes the old datum's altitude into the new datum

- **Severity:** medium
- **Location:** [`src/simulator.cpp:1342-1350`](../../src/simulator.cpp#L1342-L1350), [`src/simulator.cpp:796-799`](../../src/simulator.cpp#L796-L799)
- **What is wrong:** At line 1344, `h` is computed in the *old* hold datum (`d_.g.hold_datum`, `d_.g.hold_setting`). Line 1348 then calls `set_hold(f)`, switching `d_.g.hold_datum`/`d_.g.hold_setting` to the *new* floor's datum, and line 1349 assigns `if (f.margin < 0) d_.g.hold_altitude = h;`—storing the old datum's altitude value into the new datum. (Separately, `capture_band()` at line 797 calls `datum_rate_factor(pt.ctx, datum)` without passing `altimeter_setting`, using `101325 Pa` for QNH datums.)
- **Concrete failure scenario:** Descending in `AltitudeHold` on `PressureAltitude` at `9,400 ft PA`, where QNH is `980 hPa` (`~8,500 ft QNH`). Crossing a fix exposes a new floor `f` at `9,000 ft QNH` (`f.margin = -500 ft < 0`). `set_hold(f)` switches `hold_datum` to `Qnh`, and line 1349 sets `hold_altitude = 9400 ft` (in QNH!), commanding a **900 ft climb** during descent instead of holding current altitude.
- **Suggested fix:** Compute `altitude_in_datum(ctx, f.datum, f.setting)` *after* `set_hold(f)` (matching `enter_descent_or_hold()` at line 814), and pass `setting` to `capture_band(pt, datum, setting)`.

---

## Medium — Test suite gaps and weak assertions hide real defects in the new features and Review-1 fixes

- **Severity:** medium
- **Location:** [`tests/test_partial.cpp:128-146`](../../tests/test_partial.cpp#L128-L146), [`tests/test_partial.cpp:230-247`](../../tests/test_partial.cpp#L230-L247), [`tests/test_holds.cpp:147-206`](../../tests/test_holds.cpp#L147-L206), [`tests/test_constraints.cpp:182-258`](../../tests/test_constraints.cpp#L182-L258), [`tests/test_simulator.cpp:142-172`](../../tests/test_simulator.cpp#L142-L172)
- **What is wrong:**
  1. `tests/test_partial.cpp:230-247` checks `auto_flap_detent` only with `make_initial_state()` and never runs `simulate()`, hiding the immediate `VFE` exceedance in `Cruise` mode (see High finding on `speed_target_cas`).
  2. `tests/test_partial.cpp:128-146` (start past TOD) checks only `reached_gate()`, `tod->t == 0.0`, and `gate.altitude->satisfied()`, never `t.feasible()` or gate speed/configuration.
  3. `tests/test_holds.cpp:147-206` never asserts `t.feasible()` or runs `replay()` on HA, timed, or by-fix holds; allows `<= 9100 ft` on the 9,000 ft HA hold; and has no tests for starting inside a hold, a hold at the route end, a climbing HA hold, or an RTA after an HA/timed hold.
  4. `tests/test_constraints.cpp:182-226` never tests an exceedance between `M0.70` and `M0.71` on `"at or below 300 kt/M0.70"` (hiding `mach_tolerance = 0.01`), and never tests a *persisting* CAS/Mach pair crossing the crossover altitude (hiding the mixed-unit `MarginRecord` bug).
  5. `tests/test_constraints.cpp:228-258` comments `"max(250, Vmin clean + 5)"` (as does `src/scenario.cpp:916`), while `src/guidance.cpp:98` implements `min_clean_cas + 10 kt` and `docs/plans/1127_additional_constraints.md:29` specifies `max(250 kt, Vmin clean)` with no offset.
  6. `tests/test_simulator.cpp:142-172` uses a 5 s gust on a 4 s step and does not test a mid-step newly activated margin (hiding the `extremum_search` `ms[0]`-only bug) or a pre-arrival actuator boundary violation.
  7. Eleven Review-1 fixes (RTA Mach bisection, disjoint TOD×decel islands, coincident crossing + capture, Mach config permission, spoiler buffet, initial trim under vertical wind shear, AIRAC per-leg RNP, alternate-runway approach disambiguation, mixed-basis persistent speed caps) still lack dedicated regression tests—and several still contain defects surfaced above.
- **Suggested fix:** Add targeted regression tests for every bug above (including `simulate()` + `replay()` on auto-flap starts, holds, and soft-constraint replay mismatches), tighten assertions to check `feasible()`/`all_met()`, and align the `Vmin clean` speed-limit offset across plan, code, and tests.

---

## Low — Fuel-flow table out-of-domain clamping is silently discarded

- **Severity:** low
- **Location:** [`src/dynamics.cpp:165-166`](../../src/dynamics.cpp#L165-L166), [`src/simulator.cpp:1415-1418`](../../src/simulator.cpp#L1415-L1418)
- **What is wrong:** `finish_stage()` passes a local `bool ood = false` to `ac.fuel_flow(..., &ood)` and never stores or propagates it. `Engine::record_continuous()` checks only `f.pt.ctx.out_of_domain` (which covers thrust and buffet tables from `prepare_stage()`), so fuel-flow extrapolation outside the thrust/Mach/altitude table domain never triggers `model.table_domain`.
- **Concrete failure scenario:** An aircraft with a thrust table reaching 120 kN per engine and a fuel-flow table truncated at 80 kN per engine climbs at 100 kN per engine; `fuel_flow()` clamps silently to 80 kN with zero `model.table_domain` warning.
- **Suggested fix:** Add `bool out_of_domain = false;` to `StageOutputs`, set it from `ac.fuel_flow(..., &o.out_of_domain)`, and check `f.pt.ctx.out_of_domain || f.so.out_of_domain` in `Engine::record_continuous()`.

---

# Performance Analysis (Ranked Optimizations)

Baseline measurements (`docs/implementation_status.md`, `review_request_2.md`, g++ 13.2 `-O2`, single thread):
- Bare dynamics RHS (`prepare_stage` + `finish_stage`): **0.84 µs**
- First-build rollout (332 NM, 1,197 steps, 4,936 RHS evals): **25.4 ms** (**~5.1 µs / RHS**, 6× bare RHS)
- First-build independent replay (DP45 + `extremum_search`): **74 ms**
- SGN-HAN optimization (754 NM, 32 crossings, 306 rollouts + replays): **53 s** (~170 ms / rollout)

Below are concrete optimizations ranked by expected wall-time speed-up on SGN-HAN (and full solves generally), all preserving identical results or staying strictly within replay tolerances.

| Rank | Optimization | Code location | Estimated speed-up (SGN-HAN) | Agreement |
|---|---|---|---|---|
| 1 | Parallelize independent rollouts & replays | `src/optimizer.cpp:457-471, 778-783, 854-859, 866-871` | **3× – 6×** (4–8 cores) | Bit-for-bit identical |
| 2 | Prefix checkpointing across shared climb/cruise | `src/optimizer.cpp:357-362, 438-544`, `src/simulator.cpp:310-324, 1587-1782` | **2.2× – 3.0×** | Bit-for-bit identical |
| 3 | Fast local projection & eliminate redundant Karney calls | `src/route.cpp:293-343`, `src/geodesy.cpp:82-100`, `src/simulator.cpp:445-446` | **2.0× – 3.0×** | `< 1e-4 s` / `< 0.01 kg` |
| 4 | Search-structure dedup (connected-component brackets) + schedule memoization + early abort | `src/optimizer.cpp:357-362, 450-518` | **1.6× – 2.2×** | Identical optima |
| 5 | Eliminate per-step allocations, string hashing, and `altitude_windows()` vectors | `src/simulator.cpp:435, 601-695, 721-886, 1019-1032, 1719-1747`, `src/flight_plan.cpp:85-97`, `src/weather.cpp:73` | **1.25× – 1.50×** | Bit-for-bit identical |
| 6 | FSAL / endpoint evaluation & derivative reuse in RK4 and DP45 | `src/simulator.cpp:463-543, 1685-1770` | **1.20× – 1.25×** (RK4), **1.30× – 1.35×** (DP45) | Bit-for-bit identical |
| 7 | Weather, air-data, and specialized `Table` lookup cleanup | `src/weather.cpp:34-65`, `src/dynamics.cpp:85-109`, `src/guidance.cpp:52-63, 169-196`, `src/table.cpp:15-60` | **1.15× – 1.30×** (1.5× after #3) | Bit-for-bit / `< 1e-12` |
| 8 | DP5(4) dense output for replay `extremum_search` | `src/simulator.cpp:499-543, 1477-1538`, `src/optimizer.cpp:931-942` | **3× – 4× faster replay** (~5–10% total SGN-HAN) | `< 1e-7` state diff |

Combined, items 2–7 deliver **~12× – 18×** single-threaded speed-up on SGN-HAN (53 s → **~3–4 s**), and adding item 1 on 4–8 cores brings SGN-HAN to **~0.8–1.5 s** with replay dropping from 74 ms to **~15–20 ms**.

### Detailed breakdown

#### 1. Parallel rollouts (3× – 6× on 4–8 cores)
- **Where:** `src/optimizer.cpp:457-471` (the `6 × 3 = 18` TOD×decel grid), `src/optimizer.cpp:778-783` (Phase A Mach grid), `src/optimizer.cpp:854-859` (Mach refinement pair), `src/optimizer.cpp:866-871` (Phase B sequences).
- **Why it works cleanly:** `Engine` owns all mutable rollout state (`d_`, `tr_`, `scratch_margins_`). `Problem`, `AircraftModel`, `CompiledRoute`, `ColumnWeather`, and GeographicLib's `const` `Geodesic` / `GeodesicLine` / `LocalCartesian` methods are read-only and thread-safe.
- **How to preserve determinism:** Dispatch each grid batch (e.g., the 18 cells of `solve_descent`, or the `mach_grid` / `allowed` sequences) across a fixed-size thread pool, store outputs in pre-sized per-index slots, and reduce (`feasible`, `note_closest`, `R_.candidates`) strictly in deterministic index order after the batch joins. Check `out_of_time()` between batches and pass `remaining()` as `max_wall_time` into each worker.

#### 2. Prefix checkpointing of shared climb/cruise prefixes (2.2× – 3.0×)
- **Where:** `src/simulator.cpp:310-324, 380-441, 1587-1782`; `src/optimizer.cpp:357-362, 438-544, 778-872`.
- **Why it is huge:** On SGN-HAN (754 NM), ~550–600 NM (~70–75% of flight time, ~55–65% of RK4 steps because `step_enroute = 4 s` vs `step_terminal = 2 s`) is identical climb + cruise prior to `tod_lo`. Every one of the ~50–100 rollouts at a fixed Mach (across `solve_descent` and Phase B sequences) re-integrates that exact prefix from `t = 0`.
- **How to keep results bit-for-bit identical:** Capture a `SimCheckpoint` struct containing `Point cur`, `Discrete d_`, `Trajectory` prefix vectors (`margins`, `crossings`, `events`, counters), `margin_index_`, `alert_text_`, `last_sample_t_`, `progress_t_`, `progress_s_`, `h_adaptive_`, and `speed_limit_raised_logged_` at a committed step strictly before `s_ckpt = std::min(tod_lo, decel_lo) - 1.0`. Verify that no climb ceiling sits between `tod_lo` and `tod_hi` (since `active_ceiling` filters by `cr[j].station < prof_.tod_station`; if one does, place `s_ckpt` before that ceiling's capture band or key the checkpoint on the active ceiling set). Resume `simulate_from(ckpt, ...)` on the exact same step grid—every single number matches uncached rollouts identically.

#### 3. Projection cost in `CompiledRoute::project` and `GeodesicPath::project` (2.0× – 3.0×)
- **Where:** `src/geodesy.cpp:82-100`, `src/route.cpp:293-343`, `src/simulator.cpp:445-446`.
- **Why full rollout is 6× bare RHS (5.1 µs vs 0.84 µs):** Every RK4 stage (4× per step plus `evaluate(nxt)` = **5× per step**) calls `route_.project()`, which calls `GeodesicPath::project()`:
  1. `GeodesicPath::project()` loops up to 8× calling both `GeodesicLine::Position()` and full Karney ellipsoidal `Geodesic::Inverse()` until `|ds| < 1e-4 m` (0.1 mm!). Because `d_.station_guess` stays at the start-of-step station (400–1,000 m behind `k2`, `k3`, `k4`, and `nxt`), it performs 2–3 `Position` + `Inverse` iterations per stage (~3–4 µs total—nearly the entire 4.3 µs overhead above bare RHS!).
  2. Immediately after `project()` converges, `src/route.cpp:309` calls `(void)s.path.position(along, &az);`—a completely redundant `GeodesicLine::Position()` call when `project()` already computed `azi` at `foot`!
- **Concrete fixes:**
  - *Immediate exact savings (no approximation):* Return `azi` directly from `GeodesicPath::project()` (removes `route.cpp:309`); extrapolate `station_guess` for RK stages using `cur.proj.station + (t - cur.t) * cur.ctx.air.ground_speed`; loosen convergence from `1e-4 m` to `1e-2 m` (1 cm = `4e-5 s`, saves 1 `Position` + `Inverse` iteration per stage).
  - *Bigger win (still `< 0.1 mm` error within one step):* Cache the local tangent frame `(foot_lat, foot_lon, azi, M, N, station)` at `cur.proj` for the current `Geodesic` segment. For intermediate RK stages (`k2, k3, k4`) within ~2 km of the cached foot point and well inside the segment interior, project directly in the local `(M, N)` tangent plane (zero `Geodesic::Inverse` or `GeodesicLine::Position` calls!), and refresh the exact geodesic projection only at accepted endpoints `nxt` or near segment joints/event localizations.

#### 4. Search-structure changes & schedule memoization (1.6× – 2.2×)
- **Where:** `src/optimizer.cpp:357-362, 450-518, 758-872`.
- **Concrete wins:**
  1. *Connected-component bracket deduplication (`optimizer.cpp:478-518`):* Currently `refine_brackets = 2` refines two separate TOD columns (`refined_columns.insert(i)`), which on unimodal routes like SGN-HAN belong to the *same* contiguous feasible basin and both converge to the exact same TOD/decel optimum—doubling refinement rollouts (~25–30 wasted rollouts per `solve_descent`, ~120–150 wasted rollouts on SGN-HAN!). Group feasible grid cells into 4-connected components (true disjoint feasibility islands) and refine one representative per component (up to `refine_brackets`).
  2. *Avoid re-running already-evaluated grid cells (`optimizer.cpp:494-505`) + schedule memoization (`optimizer.cpp:357-362`):* When `j == nD - 1` (as on SGN-HAN, where `decel_station` sits at the 3 NM bound), `bisect_latest` does not run, so every `run(q)` in the `while (k + 1 < nT)` walk is a 100% duplicate of grid cell `at(k + 1, j)`. Adding a small hash cache in `Search::run()` keyed on `(cruise_mach, climb_mach, descent_mach, tod_station, decel_station, config_sequence)` eliminates all exact duplicates across grid walks, golden section, local `solve_decel`, and boundary clamps automatically.
  3. *Early abort on hard-constraint violations during coarse search:* Once a feasible candidate exists (so `closest_` is not needed for failure diagnostics), add an optional `bool abort_on_hard_violation = false` to `SimSettings` so coarse search rollouts terminate immediately upon violating an unrecoverable hard margin (e.g., `envelope.vfe`, `route.corridor`, or a hard leg altitude/speed miss) instead of simulating the remainder of the flight.

#### 5. Eliminate per-step allocations, string hashing, and `altitude_windows()` vectors (1.25× – 1.50×)
- **Where:** `src/simulator.cpp:435, 601-695, 721-886, 1019-1032, 1488-1535, 1719-1747`; `src/flight_plan.cpp:85-97`; `src/weather.cpp:73`.
- **What is happening per step:**
  - `altitude_windows(leg)` allocates a `std::vector<const AltitudeWindow*>` on the heap every time it is called—inside loops over up to 32 crossings in `active_floor()`, `active_ceiling()`, and `drag_need()`, called at both step endpoints and on every `localize()` iteration (~100–150 heap allocations per descent step on SGN-HAN).
  - `continuous_margins()` pushes ~18 `MarginSample`s, each constructing 3 `std::string`s (many exceeding SSO, e.g., `"envelope.buffet_reserve"`, `"envelope.bank_available"`), followed by 18 `std::unordered_map<std::string, std::size_t>` lookups and 18 `tolerance_for(std::string)` string comparisons.
  - `Engine::run()` allocates 4 fresh `std::vector`s (`events`, `v0`, `crossed`, `fired`) every step; `is_active()` allocates another inside event handling; `ColumnWeather::sample()` allocates `std::vector<double> m(9)` when `linear_` is true.
- **Concrete fixes:**
  - Pre-flatten leg altitude and drag-deadline windows into contiguous member vectors once in `Engine`'s constructor (zero allocations during stepping).
  - Store the ~18 fixed continuous margins in a flat `std::array<MarginSlot, kFixedMarginCount>` indexed by enum (no strings, no `unordered_map` hashing during integration); emit them into `tr_.margins` once at the end of `Engine::run()`.
  - Make `events`, `v0`, `crossed`, `fired` reusable member/stack arrays (`std::array` of max size 16), and use `double m[9]` in `ColumnWeather::sample`.

#### 6. FSAL / endpoint evaluation and derivative reuse in RK4 and Dormand-Prince (1.20× – 1.25× RK4, 1.30× – 1.35× DP45)
- **Where:** `src/simulator.cpp:463-543, 1685-1770`.
- **What is wasted:**
  - In RK4, `accept(full(cur))` at the end of step `n` computes `prepare_stage`, `project`, `compute_guidance`, and `finish_stage` (producing `so.xdot`), then step `n + 1`'s `rk4()` immediately calls `rhs(cur.t, cur.x, k1)` and recomputes all four from scratch—**5 full evaluations per step instead of 4** (25% waste).
  - In Dormand-Prince 5(4), `dopri()` computes `k7 = rhs(t + h, out)` (the FSAL stage!), throws it away, then `evaluate(nxt)` recomputes `prepare_stage + project`, `full(cur)` recomputes `guidance + finish_stage`, `extremum_search` calls `full(a)` and `full(b)` *again*, and the next step's `dopri()` recomputes `k1`—**8+ full evaluations per step instead of 6** (before `extremum_search`).
- **Concrete fix:** Retain `cur_full` (containing `Point`, `GuidanceOutput`, and `StageOutputs::xdot`) across accepted steps whenever `d_` is unchanged, pass `&cur_full.so.xdot` as `k1` into `rk4()` and `dopri()`, and capture `dopri()`'s `k7` evaluation directly as `nxt_full` (invalidating only on discrete events or localized sub-steps).

#### 7. Weather, air-data, and specialized `Table` lookup cleanup (1.15× – 1.30× now; 1.4× – 1.7× once projection is optimized)
- **Where:** `src/weather.cpp:34-65`, `src/dynamics.cpp:85-109, 166`, `src/guidance.cpp:52-63, 169-196`, `src/aircraft.cpp:101-110`, `src/table.cpp:15-60`.
- **Redundant work per stage:**
  - `atmosphere::pressure_altitude(amb.p)` (`std::log` + `std::expm1`) is called in `ColumnWeather::sample` (`weather.cpp:38`) AND again in `prepare_stage` (`dynamics.cpp:91`); `isa_temperature(pressure_altitude)` is called in `weather.cpp:38` AND again in `aircraft.cpp:108` (`fuel_flow`). Carrying `pressure_altitude` (optional/cached) in `WeatherSample` and `t_isa` in `StageContext` eliminates both duplicates.
  - `atmosphere::baro_altitude(p, qnh)` (`log` + `expm1`) is called in `speed_target_cas` (`guidance.cpp:174`), twice more in `AltitudeHold` (`guidance.cpp:228, 230`), and again in `continuous_margins` (`simulator.cpp:671`). Compute it once per stage when QNH differs from `p0`, and pass `h` directly into `datum_rate_factor`.
  - `min_operating_cas` is evaluated up to 4× per step (`guidance.cpp:169, 180`, `simulator.cpp:651, 707`); cache it on `StageContext` (or compute once in `speed_target_cas` and `continuous_margins`).
  - `Table::eval()` (`table.cpp:15-60`) runs `std::upper_bound` + generic `1 << d` corner bit-loop and recomputes strides on every call. Precompute axis strides and detect uniform axes (both `hp` every 1,000 m and `mach` every 0.1 are uniform!) for O(1) index calculation, and specialize 1D/2D/3D interpolation kernels with direct bilinear/trilinear arithmetic.

#### 8. DP5(4) dense output for replay `extremum_search` (3× – 4× faster replay)
- **Where:** `src/simulator.cpp:499-543, 1477-1538`, `src/optimizer.cpp:931-942`.
- **Why replay takes 74 ms vs 25 ms:** For every accepted DP45 step `[a, b]`, `extremum_search()` calls `at(h/4)`, `at(h/2)`, `at(3h/4)`, and each `at(tau)` runs a fresh 6-stage `dopri(a.t, a.x, tau, nullptr)` plus `evaluate` + `full` (**21 extra RHS evaluations per accepted step**, plus 7 per parabolic minimum—over 75% of all replay work!).
- **Concrete fix:** Compute the standard Hairer-Nørsett-Wanner / Shampine 4th-order dense output polynomial directly from the step's already-evaluated stages `(k1, k3, k4, k5, k6, k7)` (zero extra RHS integrations; only 12 flops/state to obtain `x(a.t + tau)`, then 1 `evaluate` + `full` per quarter-point—3 evals instead of 21, and reuse cached `full(a)` and `full(b)` for the endpoints). In `optimizer.cpp:931-952`, when `S.rollout.record_samples` is already true, reuse `winner->traj` / `R.baseline` directly instead of running a duplicate `detailed_rollout`.
