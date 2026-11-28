# 737-800W performance model verification

Batch started 2026-11-28 at 03:45 ICT (UTC+07:00).

| Experiment | Result |
| --- | --- |
| [Reference-point comparisons](reference_results.md) | AFM drag coefficient error at held-out Mach .79 fell from 0.00155 to 0.00061 RMS. The five held-out FL350 cruise fuel points had 2.34% mean absolute error. |
| [SGN–HAN comparison](trajectory_results.md) | Both packages loaded through the standard scenario entry point. Both optimized candidates passed replay. |
| [Repository suite](test_results.md) | All 99 tests passed. |

Rebuild the model and reference comparisons from the repository root with Python, NumPy and SciPy.

```powershell
python -B output/2026-11-28_0345_b737_800_fidelity/build_model.py
```
