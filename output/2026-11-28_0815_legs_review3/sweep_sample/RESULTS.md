# sweep_sample: 500 sampled airports, base vs fixed

```
strangetide sweep --airac D:/project-strangetide/airac/airac --sample 500 --seed 1 --out <dir>
```

Same sample (seed 1) with the base build (3cbbba1) and `fix/legs-review3`.
Tables: [summary_base_3cbbba1.txt](summary_base_3cbbba1.txt), [summary_fix.txt](summary_fix.txt).
(`failures.csv` is reproducible with the command and not committed.)

- **Compiled cases: 8,581 → 8,604 of 8,849 (97.0 → 97.2 %)**; compile time 0.6 → 0.5 s (the analytic roots are not a measurable share of it).
- Case-level diff of the failures (airport, kind, case): **0 newly failing**, 23 fixed. Two groups changed only their error code: an arc after a constructed turn now reports `plan.af_join` instead of the misleading `plan.rf_tangent` (KTWF SNAKO3, LTAJ SIDs).

| Kind | Base | Fixed |
|---|---|---|
| SID | 96.1 % | 96.5 % |
| STAR | 99.8 % | 99.8 % |
| Approach | 97.6 % | 97.9 % |
| Approach with missed approach | 95.8 % | 96.1 % |

- By leg type (share of legs in compiled cases): PI 90.2 → 95.5 %, AF 92.7 → 94.5 %, VA 97.7 → 99.0 %, CF 95.0 → 95.6 %, CI 93.8 → 94.4 %, VI 86.9 → 87.7 %, HM 96.5 → 96.7 %.
- New warnings:
  - `plan.intercept_past_fix` 83: a CI/VI meeting the CF course at or past its fix now ends early, and the CF joins its course.
  - `airac.magnetic_variation` 352: the VOR nearest the airport is over 100 NM away (or there is none); e.g. NZWD takes 26 deg from a VOR 1,895 NM away.
  - `plan.heading_jump` 38: all at the exit of a hold at the plan's first fix (approach transitions starting with an HF, compiled on their own in the sweep). That exit has no transition onto the first leg (up to 91 deg). This was already the case at the base; the new check now reports it.
- Development note: ending the CI/VI only 0.2 NM after its start left no room for its start transition. That broke a few cases (an arc-exit fillet at DRRN, fly-over rejoins at NZWD). The early end now keeps the start transition's length (fly-by, fly-over rejoin or arc fillet), or flies to the intercept as before.
