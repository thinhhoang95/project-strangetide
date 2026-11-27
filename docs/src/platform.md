# platform

- `request_full_cpu_performance()` opts the process out of Windows power throttling (EcoQoS, `ProcessPowerThrottling` execution speed). It returns whether that was applied, and is a no-op returning false elsewhere.
- Why: on Windows 11, a long computation in a process without a foreground window is throttled after a few seconds, moved to efficiency cores or lower clocks. On a hybrid CPU (here an i9-12900HK) the same SGN-HAN solve then went from 1.75 s to 3.9 s and 5.5 s on repeat, and a single rollout from 24 to 90 ms. The same thing distorted the optimizer's wall-time budgets.
- With the opt-out, repeated solves stay at 1.75 s, and the full test suite drops from about 40 s to 25 s.
- Called once at startup by the `strangetide` CLI and the test runner (`tests/test_platform.cpp`). Embedders (a service, a Python worker) should call it too.
