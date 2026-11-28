# Single-call overhead vs C++ CLI

Compares:
1. **C++ CLI cold subprocess** (`strangetide.exe fly <scenario>`, 10 runs): process startup + JSON parse + baseline rollout + stdout report.
2. **Python cold end-to-end** (`load_scenario` + `simulate`, 20 runs): JSON parse + route compile + baseline rollout in an already-running Python interpreter.
3. **Python warm `simulate`** (100 runs on pre-loaded `Problem`) vs C++ internal `Trajectory::wall_time` to isolate pure nanobind call overhead, plus extracting 7 `float64` NumPy arrays (`t`, `lat_deg`, `lon_deg`, `pressure_altitude`, `cas`, `mass`, `fuel`).

| Scenario | CLI cold p50 / p95 (ms) | Python E2E p50 / p95 (ms) | Python warm p50 (ms) | C++ inner `wall_time` p50 (ms) | Binding overhead (µs) | 7 NumPy arrays p50 (µs) | Samples |
|---|---:|---:|---:|---:|---:|---:|---:|
| `partial_descent.json` | 52.72 / 55.64 | 48.50 / 55.27 | 11.94 | 11.91 | 28.1 (0.24%) | 26.3 | 105 |
| `constraints_forms.json` | 43.30 / 47.04 | 35.61 / 38.94 | 18.43 | 18.41 | 13.2 (0.07%) | 22.6 | 139 |

## Findings

- **Binding call overhead is negligible (13–28 µs):** less than 0.25% of a single RK4 rollout (~12–18 ms).
- **NumPy array extraction is fast (~23–26 µs for 7 columns):** allocating and copying contiguous 1D `float64` arrays adds ~0.2% to a rollout, and is deferred until an array property is actually accessed.
- **No subprocess spawn penalty:** in-process Python `load_scenario + simulate` is 4.2–7.7 ms faster than invoking the C++ CLI per flight, and reusing a loaded `Problem` eliminates JSON/route/fuel-planning overhead (~20–36 ms), cutting per-rollout time to ~12–18 ms.
