# Batch 2026-11-28 08:15 — leg-type fixes from code review 3

Branch `fix/legs-review3` (from integration tip 3cbbba1): review 3 §3.1–3.7 and
the leg-type test gaps of §5.3 (FC after a fly-over turn, PI geometry, CI/VI
past the CF fix, published turn directions, analytic DME/radial/intercept roots,
two-sided `leg.termination`, termination resolution at the planned fuel, RF fix
roles, VOR declination over co-located DMEs, consistent magnetic courses in
scenario JSON, hold/AF/turn joins, heading-leg measurement). Feature maps:
[route](../../docs/src/route.md), [scenario](../../docs/src/scenario.md),
[simulator](../../docs/src/simulator.md), [airac](../../docs/src/airac.md).

- **Build:** clang-cl Release (Windows). AIRAC cycle 2501 from `STRANGETIDE_AIRAC_DIR` (not committed).
- **Base for comparisons:** 3cbbba1 built from `git archive` in `build/base3_build` (same compiler and dependencies).
- **Tests:** 153 cases, 41,230 assertions, all pass (12 new cases in `tests/test_legs_review3.cpp`, tag `[review3]`).

| # | Experiment | What | Key result |
|---|---|---|---|
| 1 | [review3_tests](review3_tests/RESULTS.md) | the new `[review3]` cases against the base build | 11 of 12 cases (29 assertions) fail at 3cbbba1; all pass after the fixes |
| 2 | [sweep_sample](sweep_sample/RESULTS.md) | `strangetide sweep --sample 500 --seed 1`, base vs fixed | 8,581 → **8,604** of 8,849 cases compile (97.0 → 97.2 %); no case newly fails |
| 3 | [scenario_baselines](scenario_baselines/RESULTS.md) | every scenario in `data/scenarios`, flown with both builds | 10 identical, 1 identical to 1e-9 (floating point), 2 changed slightly (below) |
| 4 | [sid_vvts_xoba1p](sid_vvts_xoba1p/RESULTS.md) | rerun of the VVTS SID XOBA1P experiment (flown and optimized) | 664.2 → 664.0 s, 814.3 → 814.2 kg; VA heading no longer measured (too short); VI heading margin 3.74 → 4.42 deg |
| 5 | [legs_inline_friendly](legs_inline_friendly/RESULTS.md) | rerun of the inline friendly path-terminator experiment | 1068.3 → 1068.2 s, 952.9 → 952.8 kg; resolution in 2 rollouts instead of 3 |
