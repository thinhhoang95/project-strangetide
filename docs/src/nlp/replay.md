# nlp/replay

Replay acceptance of NLP iterates (plan §3, "Make replay the acceptance decision"). CasADi-free.

- `replay_nlp(problem, profile, spec, solution, tolerances)`:
  - re-integrates the NLP's exact control interpolation from the original initial state: piecewise-constant (gamma, eta, sb) per interval and the phase sequence with its durations and configuration motion;
  - the integrator is independent: adaptive Dormand–Prince 5(4), relative tolerance 1e-9, steps of at most 2 s;
  - it runs through `native_stage` (multilinear tables, exact `WeatherModel` samples), not the B-spline surrogates.
- Checks:
  - node defects;
  - crossing time at every restricted fix and the gate, localized by bisection; each crossing uses its own leg (`PhaseSpec::end_leg`), because a fly-by bisector lies on the arc of the next leg;
  - every margin at accepted steps and quarter steps: VMO, MMO, VFE, VLE, VLO, minimum speed, lift, buffet, buffet reserve, load, ceiling, speed limit, hold speed, persisting caps, speedbrake/flap, `turn.bank`;
  - restriction windows at the crossings (the simulator's ids);
  - gate configuration, reserve, landing mass, table-domain exits, fuel.
  - Margins are recorded in `Trajectory` / `MarginRecord` format.
- Acceptance requires all of: the gate is reached, no table extrapolation, every hard margin is met, the crossing-time error is at most 1 s, and the fuel error is at most max(5 kg, 0.1 %).
- `tolerances.smooth_model`: a diagnostic replay on the NLP's own surrogates. It separates transcription error from surrogate error and never counts as acceptance.
- `interval_errors` / `refine_mesh`: the local error per interval on the smooth model, from 32 RK4 steps from the node with its control, against the next node. Intervals above the tolerance are split in two.
