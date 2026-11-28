# review3_tests: the new regression cases before and after the fixes

`tests/test_legs_review3.cpp` (12 cases, `[review3]`) built against the base
sources (3cbbba1, with the same test file and the extended `tests/data/airac_mini`)
and against `fix/legs-review3`:

```
build/base3_build/tests/strangetide_tests.exe "[review3]"
build/windows-release/tests/strangetide_tests.exe "[review3]"
```

| Case | Base (3cbbba1) | Fixed |
|---|---|---|
| 3.1 FC after a fly-over turn (90 deg and reversal) flown on its course from the fix | fail | pass |
| 3.2 PI from arrivals at 000/090/180/270: protected side, intercept before the fix | fail | pass |
| 3.4 published turn direction flown the long way on TF and aligned CF | fail | pass |
| 3.4 VI intercepting past the CF fix ends early, CF joins its course | fail | pass |
| 3.4 radial near the station and grazing DME circle (between 0.1 NM march samples) | fail | pass |
| 3.6 short CF/DF merged into the previous fix keeps the following hold | fail | pass |
| 3.6 AF after a hold reported as `plan.af_join`; left arc; CI onto an arc | fail | pass |
| 3.6 turn-straight-turn (Dubins) arrival closes on the fix | pass | pass |
| 3.5 RF MAPt role, VOR over a co-located DME, remote-VOR warning, every layout | fail | pass |
| 3.3 resolution at the planned fuel; two-sided `leg.termination` | fail | pass |
| 3.5 inline fixes by identifier, consistent magnetic hold/initial courses, AF/PI/FM inference | fail | pass |
| 3.7 a heading leg too short to measure reports `leg.heading_unmeasured` | fail | pass |

- Base: 11 of 12 cases fail, 29 of 194 assertions. Fixed: 12 of 12 pass, 263 assertions.
- The Dubins closure case passes at the base too: the closure error there is at the centimetre level (review 3.6.3 is only partly confirmed); it is kept as a guard, with the new course-continuity check.
