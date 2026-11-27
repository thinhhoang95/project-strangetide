# Code review request (paste into the reviewing agent)

You are reviewing **strangetide**, a C++20 library for 4D airliner trajectory
prediction and fixed-route schedule optimization, in this repository. Read
`AGENTS.md`, `docs/plans/1127_flight_trajectory_implementation_plan.md`,
`docs/implementation_status.md` and `docs/src/README.md` first, then the code in
`include/strangetide/`, `src/` and `tests/`.

Review for **correctness and threats to validity** (results that look right but
are not), not style. In particular:

1. **Physics and units.**
   - The force balance (`src/dynamics.cpp`): one realized load for C_L, drag and both rate equations; Earth-frame transport terms; wind material derivative.
   - The atmosphere and air data (`atmosphere.cpp`, `airdata.cpp`).
   - Unit handling and IAS/CAS/Mach basis preservation in every constraint check.
2. **Event handling (`src/simulator.cpp`).**
   - Missed or double-fired events; root localization.
   - Simultaneous-event ordering; actuator arrival scheduling.
   - Drag management and speed persistence logic; margin bookkeeping (anything that can make a violated constraint look satisfied).
3. **Route geometry (`src/route.cpp`).** Fly-by and fly-over construction, RF legs, projection and segment hinting, dateline handling.
4. **AIRAC import (`src/airac.cpp`).** Field layouts, restriction-code interpretation (inferred; see `docs/airac_format.md`), airway expansion, procedure joins.
5. **Optimizer (`src/optimizer.cpp`).**
   - Are the monotonicity assumptions behind its bisections valid?
   - Can it accept a candidate that replay should reject, or return an unverified result?
   - Is the RTA unreachability proof sound?
6. **Tests.** Do they test what they claim, with tolerances that could hide errors?
7. **Performance.** Concrete code optimizations that would speed up rollouts and the optimizer without changing results.

**Output.** Write your review to `docs/reviews/<YYYY-MM-DD>_<reviewer>_review.md`. Put one finding per heading, each with:
- severity: critical / high / medium / low
- file:line
- what is wrong
- a concrete failure scenario
- a suggested fix

Do not modify any other file.
