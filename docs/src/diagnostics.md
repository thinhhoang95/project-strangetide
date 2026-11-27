# diagnostics

- `Diagnostics`: an ordered list of `{severity, code, message, source_id}`. Helpers: `has_errors`, `first_error`, `contains(code)`.
- Codes are stable (`plan.unsupported_leg`, `units.unknown`, `initial.trim`, ...). Tests assert on them.
- Loaders, the compiler and the solvers report here instead of throwing. `StrangetideError` is for programming errors only.
