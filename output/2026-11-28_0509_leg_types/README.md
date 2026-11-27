# Batch 2026-11-28 05:09 — every ARINC 424 path terminator

Branch `feat/leg-types`: CF, DF, FA, FC, FD, FM, CA, CD, CI, CR, VA, VD, VI, VM,
VR, AF and PI through the AIRAC import, the typed plan (`PlanLeg::path`), the
route compiler, the simulator margins, the scenario loader and the reports;
SIDs from the departure end of the runway; magnetic variation from the station
declinations. Design and maps: [docs/src/route.md](../../docs/src/route.md),
[docs/airac_format.md](../../docs/airac_format.md).

- **Build:** clang-cl Release (Windows). AIRAC cycle 2501 from `STRANGETIDE_AIRAC_DIR` (not committed).
- **Tests:** 111 cases, 6,190 assertions, all pass (12 new cases in `tests/test_leg_types.cpp`).

| # | Experiment | What | Key result |
|---|---|---|---|
| 1 | [magnetic_variation](magnetic_variation/RESULTS.md) | leg field layouts and the variation policy, from geometry over the whole cycle | true = magnetic + declination; policy median residual 0.28 deg, 79 % within 1 deg (recommended VOR alone 0.16 deg, 89 %) |
| 2 | [sweep_all](sweep_all/RESULTS.md) | compile every procedure block of all 16,124 airports (`strangetide sweep`) | 290,284 cases, **97.2 %** compile (SID 98.0, STAR 99.1, approach 97.4, with missed approach 95.9 %); short legs at design speed are the main failure |
| 3 | [sid_vvts_xoba1p](sid_vvts_xoba1p/RESULTS.md) | VVTS SID XOBA1P (VA, DF, TF, VI, CF), flown and optimized | altitude termination resolved in 3 rollouts to 0.002 NM; verified feasible, replay error 0.9 s / 0.5 kg |
| 4 | [app_vvts_d07l_arc](app_vvts_d07l_arc/RESULTS.md) | VVTS VOR/DME 07L via D129N (CI, AF, CF) | DME arc with fillets flown within RNP 0.3; verified feasible, replay error 0.08 s |
| 5 | [legs_inline_friendly](legs_inline_friendly/RESULTS.md) | inline CA, CR, VI, CF, VD, DF, VM in friendly JSON | 4 terminations converged; heading margins 4.8-5.0 deg |
| 6 | [performance](performance/RESULTS.md) | rollout speed and existing results against the base commit | rollout p50 12.05 ms vs 12.1 ms (unchanged); every existing scenario baseline identical |
