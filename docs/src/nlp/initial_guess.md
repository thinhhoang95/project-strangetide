# nlp/initial_guess

Primal initial guess from a native trajectory. CasADi-free.

- `sample_at(trajectory, t)`: linear interpolation of the samples, clamped to the run.
- `guess_from_trajectory(problem, spec, native)`:
  - each phase spans its guessed time window;
  - states at the nodes and interval midpoints are taken by time;
  - controls at the interval midpoints: gamma, and the throttle from the native thrust between the native idle and max-climb thrust at that state (`prepare_stage`);
  - the speedbrake only where the phase allows it.
  - The result has no duals: a cold start.
