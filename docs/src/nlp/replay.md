# nlp/replay

Replay acceptance of NLP iterates (plan §3, "Make replay the acceptance decision"). CasADi-free.

- `replay_nlp(problem, profile, spec, solution, tolerances)`:
  - re-integrates the NLP's exact control interpolation from the original initial state at `spec.t0`: piecewise-constant (gamma, eta, sb) per interval and the phase sequence with its durations and configuration motion;
  - the integrator is independent: adaptive Dormand–Prince 5(4), relative tolerance 1e-9, steps of at most 2 s;
  - it runs through `native_stage` (multilinear tables, exact `WeatherModel` samples, frame terms, the coordinated turn), not the B-spline surrogates.
- Events come from the route, not the phase sequence: every `CompiledRoute::crossings()` entry between the start and the gate, localized by bisection, with the simulator's semantics:
  - restriction windows (the simulator's ids) at each crossing; none at an intermediate hold passage; no altitude window on CA/FA/VA legs (their termination); the RTA; `hold.exit_time` at the exit passage of a timed hold;
  - persisting speed limits, kept in their published basis (IAS compared in IAS, a CAS/Mach pair by the crossover), applied from the replayed crossing on; crossings behind the start apply theirs from the start;
  - the NLP's phase-end time is compared wherever a phase ends (crossing time error);
  - inside a step, margins are sampled per sub-interval between events, so a cap starts at its crossing; the last step before the gate is sampled too.
- Margins at accepted steps and quarter steps: VMO, MMO, VFE, VLE, VLO, minimum speed, lift, buffet, buffet reserve, load (banked load on arcs), bank and bank available, ceiling, speed limit, hold speed, persisting caps, speedbrake/flap, `turn.bank`. Gate configuration, reserve, landing mass, table-domain exits (at samples and crossings), fuel. A non-finite margin counts as violated.
- Trajectory: `t_start = spec.t0`; sample vertical mode maps `PhaseKind::Climb` to `VerticalMode::Climb`, `Cruise` to `Cruise`, `Hold` to `AltitudeHold`, and descent/configured phases to `Descent`; objective `fuel + c_t (t_end - t0) + penalty`; the soft-constraint penalty and UNABLE list as the simulator computes them.
- Acceptance requires all of: the gate is reached, no table extrapolation, every hard margin met, agreement on every soft constraint (matching native `ReplayTolerances`: every soft margin in the union of `solution.soft_slacks` and the replayed soft margins must agree on met vs missed and on shortfall within `slack_time` 1 s, `slack_altitude` 50 ft, `slack_speed` 2 kt / Mach×600 — an unmodeled soft miss still rejects the iterate), the crossing-time error at most 1 s, and the fuel error at most max(5 kg, 0.1 %). Every comparison fails on NaN.
- `compare_with_fallback(problem, spec, replayed, fallback)`: the same flight on both sides. A fallback starting at t0 (same mass) is compared directly; one flown from earlier and passing through the NLP's initial state is compared after `splice_trajectory` (the NLP trajectory behind its prefix, whole-flight objective and penalty); otherwise not comparable. Strict feasibility (`all_met()`, class 0) always ranks ahead of feasible-with-slack (class 1); within the same class, tie tolerance is max(5 kg, 0.1 % of fuel) + c_t × 1 s.
- `tolerances.smooth_model`: a diagnostic replay on the NLP's own surrogates. It separates transcription error from surrogate error and never counts as acceptance.
- `interval_errors` / `refine_mesh`: the local error per interval on the smooth model, from 32 RK4 steps from the node with its control, against the next node. Intervals above the tolerance (or not finite), and with the solution's durations intervals longer than the phase's `max_interval`, are split in two.

Limitations: margins are sampled (0.5 s resolution), with no extremum search between samples; the reduced model is not the 12-state simulator (no actuator, spool or gamma dynamics): the flyability of a schedule needs a native re-flight.
