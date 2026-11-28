# tools/nlp

The milestone-5 sparse-NLP backend: toolchain checks and experiments (see [milestone5_setup.md](../milestone5_setup.md) and [src/nlp](../src/README.md)).

- `casadi_smoke.cpp`: builds a constrained Rosenbrock problem with CasADi `Opti` and solves it with Ipopt. It is built only with `-DSTRANGETIDE_WITH_CASADI=ON`, as ctest `nlp_casadi_ipopt_smoke`.
- `nlp_experiments.cpp` (`strangetide_nlp_experiments`, CasADi builds only) writes `results.json`, trajectories as CSV and a console log into `--out DIR`:
  - `solve [--refine N] [--hs] [--jit] [--rates]`: NLP vs native optimizer on the first-build arrival, with smooth-model replay, local-error and stage-rate diagnostics;
  - `compare`: multiple shooting (RK4 ×1/×2/×4) vs Hermite–Simpson, mesh sizes and refinement;
  - `warm-small`: cold vs warm after a ±5 kt wind change and an RTA shift, including a re-solve on the same solver instance (`set_window`);
  - `warm-structure`: cold vs warm after a hold insertion, a direct-to and a TOD moved before a fix;
  - `sgn-han [--scenario FILE] [--sub N] [--refine N] [--start SEC]`: cruise/climb/descent of any scenario (needs `STRANGETIDE_AIRAC_DIR` for AIRAC scenarios; `--start` overrides `SpecOptions::start_time`), with a drift attribution: the NLP's controls replayed on its own smooth model, on one with a uniform height grid, and on one without frame terms, crossing times against the NLP's and the native-stage replay's;
  - `seed-check [--scenario FILE | --all] [--start SEC]`: evaluates variable bounds and NLP constraints at the native seed without invoking Ipopt (`ArrivalNlp::evaluate`) and replays the seed through `replay_nlp`;
  - `start-sweep [--only CSV] [--kinds CSV] [--refine N] [--max-wall SEC] [--out DIR]`: sweeps up to 17 start kinds per scenario (`t0`, `default`, `climb_25/50/75`, `cruise_capture`, `mid_cruise`, `at_tod`, `mid_descent`, `at_restricted_fix`, `after_10k_capture`, `flap_transit`, `gear_transit`, `steady_config`, `in_hold`, `after_hold_exit`, `before_gate_60s`) on the native optimum's dense re-flight, skipping absent starts and writing `results.json` + `summary.md`. Exit 0 requires every non-skipped start to be `Verified` or fast (`< 1 s`) `Unsupported`;
  - `probe`: surrogate error along a route cut; `rewarm`: warm re-solve from a baseline-seeded solution (debugging).
  - At start it opts out of Windows EcoQoS execution-speed throttling (`SetProcessInformation(ProcessPowerThrottling)`, ControlMask = EXECUTION_SPEED, StateMask = 0). Without it, long runs slow down 3–4×. It prints whether the call succeeded.
  - Run it with the casadi directory first on `PATH`, from a scratch directory (JIT temporaries).
  - The first-build experiments keep the cruise Mach inside the native search bounds (`SpecOptions` leaves it unbounded by default); the smooth-model diagnostics use the run's own surrogate options; CSV names are derived from the run labels without spaces.
- `smoke_ipopt.py`: a minimum-time double integrator by direct multiple shooting (free phase duration, RK4 map). It also lists the available NLP plugins.
- `requirements.txt`: pinned Python environment (casadi 3.8.2, numpy 2.5.5).
