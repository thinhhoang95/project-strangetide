# A320-214 CFM56-5B4/P verification

Batch started 2026-11-28 at 04:07 ICT (UTC+07:00).

| Experiment | Result |
| --- | --- |
| [Reference comparisons](reference_results.md) | Four static ICAO points reproduced. The FL350 benchmark held out of the cruise fuel fit differs by −1.5%. |
| [Scenario runs](scenario_results.md) | Climb and CONF FULL approach cases passed replay. The SGN–HAN attempt stopped during route loading because its AIRAC data was unavailable. |
| [Targeted tests](test_results.md) | All five aircraft and descent tests passed. |

Regenerate the package and comparisons from the repository root with NumPy and SciPy installed.

```powershell
python -B output/2026-11-28_0407_a320_cfm56_5b4p/build_model.py
```
