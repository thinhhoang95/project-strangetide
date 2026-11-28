# A321-231 verification

Batch started 2026-11-28 at 04:50 ICT (UTC+07:00).

| Experiment | Result |
| --- | --- |
| [Published references](reference_results.md) | All four ICAO static fuel points reproduced. Three held-out FL350 points differed from the published cruise regression by 0.71% on average. |
| [Climb replay](climb_results.md) | Loaded successfully and returned a replay-verified feasible climb and cruise. |
| [Descent replay](descent_results.md) | Loaded successfully and returned a replay-verified feasible descent to a gear-down CONF FULL gate. |

From the repository root, regenerate the JSON and results with Python, NumPy and SciPy.

```powershell
python -B output/2026-11-28_0450_a321_v2533_a5/build_model.py
```
