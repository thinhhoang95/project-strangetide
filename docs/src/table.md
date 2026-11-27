# table

- `Table`: named, unit-tagged, 1-3 axes, multilinear (C0) evaluation. Out-of-domain lookups are clamped and flagged.
- `validate`: axis count, strictly increasing finite axes, value count matches the axes.
- Physical checks: `require_positive`, `require_nonnegative`, `require_monotone_increasing(axis)`.
