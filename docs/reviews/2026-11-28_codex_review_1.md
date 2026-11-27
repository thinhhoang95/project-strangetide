# Review 1: Codex CLI (gpt-6.2-sol, reasoning xhigh)

Commit reviewed: 87c2cf7. Read-only static review. The prompt is in [review_request.md](review_request.md). Disposition of each finding: [2026-11-28_codex_review_1_disposition.md](2026-11-28_codex_review_1_disposition.md).

The highest-risk findings are false feasibility at a missed fix or gate, mandatory restrictions lost during AIRAC joins, violations missed by both rollout and replay, and an RTA proof that can overrule a verified trajectory. The RTA Mach search also has a control-flow defect that prevents its bisection from running.

This was a static review. I did not run the test suite. The licensed AIRAC cycle mentioned in the documentation was absent, so I checked the importer against the documented layout and the synthetic fixtures. The core dynamics equations use one realized load for lift, drag, pitch rate, and heading rate. The physics findings below concern initialization, buffet, and the weather derivative supplied to those equations.

## High — A projected station can count as a fix passage or gate arrival

[`src/simulator.cpp:929`](src/simulator.cpp:929)

Every crossing kind uses the same station threshold. `on_crossing` records its time and satisfies the gate without checking geographic distance to the fix. A trajectory can cross the gate’s normal plane 0.8 NM abeam on a leg with a 1 NM corridor and pass every gate check. The fly-over fixture checks the compiled centerline, so it cannot catch this in a rollout.

**Fix.** Give fix passages and gates an explicit passage tolerance and check it at the localized crossing. Give fly-by bisectors their own crossing surface and containment test. Record actual crossing coordinates and miss distance so replay can verify them.

## High — Replay can miss an entire violation or the final part of one

[`src/simulator.cpp:1155`](src/simulator.cpp:1155)

Events require an endpoint sign change. Replay samples the midpoint and at most one extremum predicted by a quadratic for margins present at all three points. A short gust between the queried points can exceed MMO and recover without a guard event or a negative margin. There is also a one-sided gap. Replay computes the pre-event endpoint margins but never commits them as such. For example, VLO can go outside tolerance in the second half of the last gear-transit interval, then disappear from the margin set when gear arrival fires.

**Fix.** Commit both sides of each discrete boundary. Subdivide intervals using guard and margin bounds where available, and report verification as inconclusive when the configured weather or model resolution cannot support a hard bound. Test a same-sign excursion and a violation immediately before an actuator arrival. The current gust fixture only requires replay-style sampling to find a deeper violation than endpoint sampling. See `tests/test_simulator.cpp:140`.

## High — Simultaneous events can fire after their preconditions have changed

[`src/simulator.cpp:1380`](src/simulator.cpp:1380)

The driver builds a batch, sorts it, and rechecks only crossing indices. If the aircraft reaches an altitude floor at the same time it crosses the fix that imposed it, the crossing advances to the next floor. The queued descent-capture event can then put the aircraft into hold for that new floor even if it is thousands of feet away. Scheduled arrivals also mutate actuator state before the batch while `cur.ctx` still describes the pre-arrival state.

**Fix.** Commit arrivals, refresh stage data, and re-evaluate each remaining guard and its eligibility after every discrete transition. Process newly enabled events at the same time to a stable state. Test a crossing coincident with altitude capture and a gate coincident with detent arrival.

## High — A flap command can wait forever for a spoiler arrival that was never scheduled

[`src/simulator.cpp:845`](src/simulator.cpp:845)

Start below VFE with spoilers stowed, no spoiler use allowed with flap 1, and sequence `SB+ → F1`. Both steps are processed at the same timestamp. The flap branch sees the positive spoiler target and commands retraction from actual position zero. That creates no motion, but the branch sets the wait flag anyway. Only an arrival can clear it. In the case where a physical retraction does occur, the arrival handler starts flap travel without rechecking VFE.

**Fix.** Wait only while retraction is physically in progress. When retraction is already complete or finishes later, let the sequencer re-evaluate the flap permission at the current state. Test both an extend command canceled before motion and an IAS increase during retraction.

## High — The RTA proof uses centerline station as a lower bound on distance flown

[`src/optimizer.cpp:43`](src/optimizer.cpp:43)

A certified groundspeed cap does not bound the rate of projected station. An aircraft inside a 5 NM turn can fly a 4.5 NM-radius arc within a 1 NM corridor. Over 90°, it travels about 0.79 NM less than the centerline and gains station faster than its groundspeed. A deadline between those two arrival times can be falsely labeled unreachable. The proof also scans crossings after an intermediate gate, and its result overrides an already verified baseline.

**Fix.** Use a conservative lower bound on distance to the actual crossing set, with the allowed corridor and gate horizon accounted for. Treat any conflict with a verified feasible rollout as a proof failure. Add a curved-route case with a genuinely certified groundspeed cap.

## High — The derived groundspeed cap is a sample maximum, not a bound

[`src/optimizer.cpp:24`](src/optimizer.cpp:24)

The function samples every 250 m at the initial position and time. It can miss a wind maximum between height samples, a downstream tailwind, or a wind that develops later. It also uses clean-detent IAS calibration and treats every non-IAS VMO as CAS. A narrow tailwind layer centered between samples can make a late-window RTA reachable while the proof rejects it.

**Fix.** Derive a cap only from a weather envelope and speed envelope certified over the relevant positions, times, altitudes, configurations, and tolerances. For a plain column, include wind-layer knots and bound TAS across the full altitude range. For arbitrary weather callbacks, require a certified external cap or omit the proof.

## High — The RTA Mach bisection cannot run

[`src/optimizer.cpp:403`](src/optimizer.cpp:403)

The branch runs only if no candidate is fully feasible, then retains candidates that satisfy everything except time. For every retained candidate, `rta_ok` must therefore be false. The bisection requires one endpoint to return true, so it skips every pair. A 1,000–1,010 s window with grid crossings at 1,020 s and 990 s is skipped even on a continuous, monotone leg.

**Fix.** Bracket a signed residual for a specific crossing and window edge. Validate that the bracket endpoints and trial points use the same schedule map and that their event sequences support interpolation. Check the complete set of windows on the final profile.

## High — The TOD and deceleration bisections can discard a feasible interior

[`src/optimizer.cpp:165`](src/optimizer.cpp:165)

The bisections operate on aggregate feasibility predicates. Earlier deceleration can violate a minimum speed at an upstream fix, while later deceleration can miss the terminal maximum speed. Both endpoints can fail while the middle passes. Likewise, an early TOD can arrive too low, and a late one too high. Holding deceleration fixed while moving TOD can also discard a feasible pair. The golden-section refinement inherits the same problem when mode changes produce multiple feasible intervals or cost minima.

**Fix.** Sample the joint TOD/deceleration domain and retain distinct feasible brackets. Use bisection on a particular signed margin only where a monotone region has been established. Include the route start as a legal TOD for short routes. Keep the result `search_exhausted` when the explored schedules yield no verified candidate.

## High — Replay can verify a different guidance law

[`src/simulator.cpp:1457`](src/simulator.cpp:1457)

Replay constructs default `SimSettings`, so it drops the rollout’s `GuidanceGains`. For example, a caller can increase `anticipation_time` and produce a brief bank or corridor exceedance in a turn that coarse sampling misses. Replay can fly the turn with default anticipation and pass the time and fuel agreement checks. The optimizer then returns the original-gain rollout as verified.

**Fix.** Carry the rollout’s guidance and other behavior-defining settings into replay. Change the numerical integration and verification settings explicitly. Compare the ordered crossing identities and command/arrival sequence where agreement is part of acceptance.

## High — Coincident procedure joins drop mandatory restrictions

[`src/airac.cpp:542`](src/airac.cpp:542)

A coincident IF supplies an altitude or speed window only if the previous leg has none. The checked-in fixture already has a counterexample. FOXXX has a STAR ceiling of 5,000 ft and an approach-transition “at 3,000 ft” restriction. The join keeps only the ceiling, allowing a crossing at 4,500 ft. The route compiler’s direct IF deduplication also drops all constraints on the coincident IF. See `src/route.cpp:190` and [`tests/data/airac_mini/proc/ZZTT.txt:13`](tests/data/airac_mini/proc/ZZTT.txt:13).

**Fix.** Preserve both restrictions and their sources at the crossing. Intersect compatible windows, retain separate checks when the bases differ, and diagnose contradictory windows.

## High — AIRAC airway expansion can invent a connection

[`src/airac.cpp:408`](src/airac.cpp:408)

The expansion assumes row adjacency is connectivity, permits reversal unconditionally, and ignores the declared block count. If an `S` record is malformed and skipped between `A→B` and `C→D`, a request from A to D can silently become `A→B→D`. The format notes also describe directional blocks with the same identifier, which unconditional reversal cannot enforce.

**Fix.** Validate block counts and adjacent endpoint identities and coordinates. Build from directed connections, permit reversal only when the source format establishes bidirectionality, and diagnose ambiguous paths or disconnected blocks.

## High — Unrecognized AIRAC restriction codes can become unrestricted legs

[`src/airac.cpp:125`](src/airac.cpp:125)

Restriction fields default to zero on failed numeric parsing, code fields are rounded, and unknown codes produce warnings while the route remains usable. A truncated TF record can therefore become an unrestricted TF. An unfamiliar in-block path terminator is also skipped, so later fixes can be connected across it. These are meaningful risks given the documented inference behind the layout.

**Fix.** Validate field counts and required values by record type, preserve source lines, and propagate unsupported restrictions or terminating records into an explicit import failure for the selected procedure. Validate code meanings against vendor data or independent chart fixtures before treating them as verified.

## High — Persisted speed limits lose constraints when the speed bases differ

[`src/simulator.cpp:1052`](src/simulator.cpp:1052)

Crossing a new restriction retains whichever cap converts to the lower CAS at that instant and permanently drops the other. An MMO-style cap can be tighter at altitude while an IAS cap becomes tighter as the aircraft descends. After the IAS cap has been discarded, a later IAS exceedance can pass replay. The single persistence margin ID also loses restriction identity and would mix numerical units if the retained basis changes.

**Fix.** Keep all active caps in their original basis with distinct source IDs and margins. Convert each at the current state for guidance, and check each directly in its published basis. For ground-speed guidance, use the current wind triangle. The existing conversion treats GS as TAS at `src/guidance.cpp:68`.

## High — An accepted IAS calibration can understate the indicated speed

[`src/aircraft.cpp:62`](src/aircraft.cpp:62)

The six-iteration inverse assumes a contraction and sufficient convergence. Validation requires only an increasing IAS→CAS map. A valid table with corrections of −9 kt at 195 IAS and zero at 205 IAS maps 200 IAS to 195.5 CAS. The inverse reports about 197.6 IAS, enough to pass a 199 IAS limit in both rollout and replay. The existing IAS fixtures use constant offsets, which invert in one iteration.

**Fix.** Invert the monotone piecewise-linear map directly, or bracket and solve it to a tolerance tighter than the placard margin. Test steep calibration slopes and interpolation between detents.

## Medium — Mach flap and gear permission use a buffer in the wrong unit

[`src/simulator.cpp:810`](src/simulator.cpp:810)

The flap permission check drops the knot buffer for Mach, while its event function subtracts that buffer in m/s directly from the Mach margin. A Mach flap gate therefore waits for the next accepted sample instead of localizing the permission crossing. A Mach gear placard is worse. Both checks subtract the default 4 kt buffer as roughly 2.06 Mach, making the gear step effectively impossible.

**Fix.** Use one basis-aware permission function for both guard localization and command execution. Convert an explicitly defined CAS buffer through the current air data, or define the buffer in the placard’s own basis.

## Medium — Already-active events can be missed at initialization

[`src/simulator.cpp:1286`](src/simulator.cpp:1286)

The loop requires a strictly negative left endpoint. A valid initial state with zero usable fuel starts on the fuel event and can integrate with mass below zero-fuel mass until another termination condition fires. A run starting at or past TOD can also start with `DragRequired` already positive and miss deployment until an unrelated event causes a recheck.

**Fix.** Run an admissibility pass at initialization and after every discrete mode change. Give one-shot events and rearming guards explicit equality and direction rules. Assert that usable fuel never becomes negative in the zero-fuel fixture.

## Medium — Adaptive integration can commit a rejected state at the wrong time

[`src/simulator.cpp:1339`](src/simulator.cpp:1339)

On rejection, the loop shrinks `h` and breaks if it falls below `1e-6`. `nxt.x` still belongs to the previous, larger rejected step, while `nxt.t` uses the smaller step. A stiff response or a discontinuous weather callback can trigger this during replay and produce an inconsistent state/time pair.

**Fix.** Fail explicitly when an error-controlled step cannot be accepted at the minimum step. Carry the accepted state and its step size together. Apply error control to shortened event integrations or use dense output from an accepted step.

## Medium — QNH altitude uses a constant offset from pressure altitude

[`src/atmosphere.cpp:85`](src/atmosphere.cpp:85)

The offset approximation gives the correct zero at the setting pressure. It differs from the ISA column referenced to that setting above zero. With a zero-deviation column referenced to 980 hPa, the pressure at 10,000 geopotential ft reads about 9,937 ft through the current function. That is large relative to the 1 ft constraint-check tolerance. The current test checks the inverse of the same approximation and allows a 30 ft error in the setting correction.

**Fix.** Implement and document the QNH pressure-to-altitude calibration consistent with the chosen reference column, update the inverse and datum-rate calculation together, and test independent pressure points at nonstandard settings. See `tests/test_airdata.cpp:54`.

## Medium — A mixed-datum AIRAC altitude window is assigned one datum

[`src/airac.cpp:332`](src/airac.cpp:332)

The importer chooses the window’s datum from its lower endpoint. Under the repository’s own transition-altitude rule, a 10,000 ft to FL120 window with an 11,000 ft transition altitude becomes entirely QNH. In low QNH the aircraft can meet the resulting ceiling while exceeding the pressure-altitude ceiling.

**Fix.** Represent each bound with its own datum and setting. If the feed lacks enough information to determine both, flag the window as ambiguous and require an explicit interpretation. The existing code-4 fixture places both bounds above the transition altitude.

## Medium — Spoiler lift loss is absent from the buffet check

[`src/dynamics.cpp:98`](src/dynamics.cpp:98)

The computed total load properly includes the signed spoiler lift increment for stall, and the drag polar uses the higher coefficient the wing must carry. The buffet margin still compares total load against the unmodified clean-wing table whenever flaps are up. For a clean onset coefficient of 0.80 and a spoiler decrement of 0.10, a total coefficient of 0.75 passes that check even though the modeled wing carries 0.85.

**Fix.** Compare wing coefficient with a buffet limit applicable to the current spoiler state. If the clean table is the only available data, explicitly define any permitted approximation and keep verification inside its supported domain.

## Medium — Initial trim uses a different load balance from the RHS

[`src/simulator.cpp:251`](src/simulator.cpp:251)

Initialization computes drag and lift feasibility using `cos(gamma)/cos(bank)`. This omits the wind and frame terms that `required_load_factor` uses. In vertical-plane wind shear, initial trim can pass even though the stage immediately needs more lift than is available. The default thrust also corresponds to the wrong induced drag.

**Fix.** Use `required_load_factor(ctx, 0.0)` for the initial steady-climb-angle check and calculate trim drag from that same load. Make the lift- and thrust-limited initial cases explicit in diagnostics.

## Medium — The analytic wind field returns a derivative inconsistent with its sampled wind

[`src/weather.cpp:64`](src/weather.cpp:64)

The field computes offsets using reference-latitude radii and raw longitude difference, then returns the reference-frame gradient as if its coordinates were local metres at the aircraft. At a different latitude or height, that misses the coordinate Jacobian. A reference at −179.9° and state at 180.1° also produces a roughly Earth-circumference east offset for the same meridian. The shear test evaluates at the reference point, where this discrepancy is hidden.

**Fix.** Declare a continuous longitude branch for the field and transform its derivatives using the same coordinate map used to sample wind. Verify the derivative by finite-differencing sampled wind along a known ground path away from the reference and across the dateline.

## Medium — Drag management drops the demand during the last kilometre

[`src/simulator.cpp:742`](src/simulator.cpp:742)

`drag_need` inspects only the next upper altitude bound. Inside 1,000 m it marks the demand invalid, which makes `DragReleased` immediately true. An aircraft still high and fast at that boundary can begin retracting the speedbrake while the governing restriction is still ahead. A benign closer ceiling can also hide a tighter downstream deadline.

**Fix.** Compare predicted energy loss against all relevant deadlines through the gate, using air data and altitude in the applicable datum. Base release on sufficient energy margin, a passed restriction, or a configuration interlock. Keep a small-denominator safeguard separate from the release decision.

## Medium — RF geometry can start off the preceding fix and ignore the specified radius

[`src/route.cpp:241`](src/route.cpp:241)

The compiled radius comes from the end fix. At a nominal 5 NM radius, the default radial tolerance accepts a start fix 150 m off that circle. The arc then starts 150 m away from the previous segment’s endpoint. The plan type also has no field for a source-specified radius, so the compiler has nothing to compare with its reconstruction. The RF fixture constructs both fixes from the same exact radius.

**Fix.** Carry a published radius when the source supplies one. Check radial and tangent agreement at both actual joins, reject degenerate sweeps, and reject discontinuities beyond a declared geometric tolerance. Apply the same endpoint checks to generated fly-by and fly-over transitions, where planar trims and ellipsoidal arcs can also disagree.

## Medium — Segment hinting can make station jump at a route joint

[`src/route.cpp:116`](src/route.cpp:116)

After advancing to a successor, `moved_forward` allows its negative local station to stand. At a tangent-mismatched RF join, a point inside the corridor can be past the incoming segment’s end plane and before the outgoing segment’s start plane. As the point crosses the first plane, reported station can jump backward. On the other side of the kink, both segments can be plausible and the hint can select different stations for the same point. The event localizer assumes a continuous scalar across the bracket.

**Fix.** Use explicit, ordered joint transition surfaces and maintain leg ownership in the event driver. Define deterministic projection behavior in overlapping regions, and avoid using distance projected onto an unbounded segment as a crossing guard.

## Medium — Per-leg RNP from the AIRAC record is discarded

[`src/airac.cpp:114`](src/airac.cpp:114)

The documented trailing RNP field is unused, and the builder substitutes the request’s fixed procedure corridor. A leg with a `0.1` record and a `0.3` NM approach corridor can therefore pass at 0.2 NM cross-track even if the import contract intended the record to set the corridor. The RF parser test already supplies this field but never asserts it. See `docs/airac_format.md:31` and `tests/test_airac.cpp:44`.

**Fix.** Preserve source RNP and define how it maps to the simulator’s declared containment tolerance. Diagnose an unsupported tighter requirement rather than silently applying the procedure default.

## Medium — An alternate runway’s approach can be selected by name

[`src/airac.cpp:593`](src/airac.cpp:593)

Approach-transition lookup matches name and transition, and final lookup matches name alone. Both retain the last match and ignore the parsed runway qualifier. If two applicable records share a name or transition, file order can select the wrong runway. A mismatched explicitly requested runway also goes undiagnosed.

**Fix.** Include the runway qualifier in lookup, reject ambiguous combinations, and verify that the selected transition and final share a valid join and runway.

## Medium — The optimizer can return a sequence outside its admissible set

[`src/optimizer.cpp:371`](src/optimizer.cpp:371)

`bounds.sequences` filters Phase B only. Phase A always uses the baseline sequence and the verified-baseline fallback ignores the allowlist. With `sequences = {1}` and a feasible sequence-0 baseline, the optimizer can return sequence 0 as the winning schedule.

**Fix.** Apply the admissible set to every candidate eligible for return, including the fallback. Keep an inadmissible baseline available as a diagnostic reference if needed. Seed Phase A from an allowed sequence.

## Medium — Replay agreement can pass with different crossing identities

[`src/simulator.cpp:1467`](src/simulator.cpp:1467)

Crossings with no match contribute no error. The later identity check compares counts only. A candidate with the same crossing count, fuel, and a different intermediate leg identity can receive `accepted = true` through the public replay API. Matching repeated records via the first matching identity also does not establish order.

**Fix.** Compare the ordered crossing identities and kinds one to one before measuring time errors. Require candidate feasibility when using replay as candidate verification.

## Medium — The reported improvement can reverse in replay

[`src/optimizer.cpp:459`](src/optimizer.cpp:459)

Candidates and the baseline are ranked using coarse objectives. A candidate that burns 2,999 kg versus a 3,000 kg coarse baseline can replay at 3,003 kg while the baseline replays at 2,998 kg. Both fuel discrepancies fit the default 5 kg floor, yet the worse verified trajectory wins and is reported as an improvement.

**Fix.** Compare replayed objectives when selecting and reporting verified improvements. Keep the coarse values as search estimates and treat improvements inside the numerical uncertainty as ties.

## Medium — The wall-time budget excludes expensive work

[`src/optimizer.cpp:417`](src/optimizer.cpp:417)

The optimizer runs baseline evaluation up front, checks deadlines at selected search loops, then can replay every ranked candidate and run a final detailed rollout without another deadline check. A solve can spend its budget on coarse search and then exceed it while rejecting several candidates. This also delays returning a verified baseline already in hand.

**Fix.** Carry a common deadline through evaluation and replay, check it at safe rollout boundaries, and retain the best verified result as soon as one is available. Count required verification and output generation in the stated budget.

## Medium — Some flagship tests provide weaker evidence than their names suggest

[`tests/test_optimizer.cpp:41`](tests/test_optimizer.cpp:41)

The gate-miss assertion changes both wind and automatic speedbrake. The same-profile wind-only case proves an RTA miss. The “fuel integral and energy over a whole flight” test checks fuel only, and its mass difference assertion repeats the production assignment. The RTA clock fixture checks `120000 / 200` directly and supplies an explicit cap, so it tests neither a 600 s simulated crossing nor the derived bound. The SGN–HAN test checks broad plausibility ranges using the prior, so a shared bias in thrust and drag can survive them. See `tests/test_simulator.cpp:43`, `tests/test_simulator.cpp:172`, and `tests/test_sgn_han.cpp:79`.

**Fix.** Pin one-variable perturbations and independently expected observables. Assert simulated clock time, event identities, signed margins, and physically derived values at numerical tolerances. Keep aircraft calibration against external observations distinct from the synthetic plausibility fixture.

## Low — The optimizer repeats identical prefixes and duplicate schedules

[`src/optimizer.cpp:160`](src/optimizer.cpp:160)

Every station trial restarts from initial state. On a long route, most trials at fixed Mach fly the same climb and cruise, and nested searches can evaluate the same exact parameter tuple more than once.

**Fix.** Memoize exact schedule evaluations within a solve. Checkpoint the continuous and discrete state, margins, events, projection hints, and integrator state at a committed step strictly before any changed decision can affect integration. Resume on the same step sequence and compare all result fields against uncached rollouts.

## Low — Hot-path evaluation repeats work with the same inputs

[`src/simulator.cpp:442`](src/simulator.cpp:442)

The first RK stage redoes weather, air data, projection, guidance, and forces for an endpoint the engine just evaluated. Replay recomputes endpoint margins and allocates event and margin vectors per step. The column and dynamics also invert the same ambient pressure independently. These costs recur even on straight cruise with samples disabled. See `src/weather.cpp:35`, `src/dynamics.cpp:91`, and `src/simulator.cpp:1143`.

**Fix.** Reuse an endpoint derivative while its discrete state and projection inputs match. Use reusable per-engine scratch and indexed margin storage. Carry column-derived pressure altitude through the stage and preserve the existing fallback for other weather providers. Keep interpolation arithmetic and event decisions identical when benchmarking the changes.