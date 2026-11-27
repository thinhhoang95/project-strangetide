# Strangetide

C++20 library for 4D airliner trajectory prediction and fixed-route schedule
optimization. It implements milestones 1, 2 and the first version of 4 of
[docs/plans/1127_flight_trajectory_implementation_plan.md](docs/plans/1127_flight_trajectory_implementation_plan.md).
See [docs/implementation_status.md](docs/implementation_status.md) for what is
done, what is not, and the fixture-to-test map.

## Requirements

- CMake 3.20+ and Ninja
- A C++20 compiler (clang-cl / MSVC 2022, Apple Clang, GCC 11+)
- Network access at configure time. Pinned dependencies (GeographicLib 2.4,
  nlohmann/json 3.11.3, Catch2 3.7.1 for tests) are fetched with SHA-256 checks.
  See `cmake/Dependencies.cmake`.

## Build and test

```sh
cmake --preset windows-debug      # or macos-debug / *-release
cmake --build --preset windows-debug
ctest --preset windows-debug
```

On Windows run from a VS developer shell with the clang-cl component
(`. .\scripts\vsenv.ps1`). Any other toolchain works with a plain configure:

```sh
cmake -S . -B build/gcc -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build/gcc
```

## Run

```sh
strangetide demo --out output/<batch>/demo   # first build target: baseline, optimize, wind change, re-plan
strangetide fly data/scenarios/vvts_n500_baom1s.json --optimize --out output/<batch>/vvts
strangetide route --airac airac/airac --route "PANDI N500 BAOMY" --arrival VVTS --star BAOM1S --runway 07L --gate TSH
strangetide bench                      # single-prediction latency
strangetide aircraft-dump aircraft.json
```

Outputs are a CSV of UTC-referenced samples and a JSON result with crossings,
signed margins per constraint, events, versions and work counters. Experiment
batches go in timestamped folders under `output/`, each with a catalog
`README.md` (see `AGENTS.md`). The first batch is
[output/2026-11-28_0020_trajectory_first_runs](output/2026-11-28_0020_trajectory_first_runs/README.md).

## Python binding (optional)

Off by default (`STRANGETIDE_BUILD_PYTHON=OFF`). Install the pinned Python
dependencies into a local virtual environment and enable the option at configure
time:

```sh
python -m venv .venv
.venv/Scripts/python -m pip install -r python/requirements.txt   # Linux/macOS: .venv/bin/python
cmake --preset windows-release -DSTRANGETIDE_BUILD_PYTHON=ON
cmake --build --preset windows-release
ctest --preset windows-release -R python_pytest
```

The extension (`strangetide._core`) and package are staged in
`build/<preset>/python`:

```python
import strangetide as st

sc = st.load_scenario("data/scenarios/partial_descent.json")
traj = st.simulate(sc)                      # NumPy arrays: traj.t, traj.cas, traj.pressure_altitude, ...
opt = st.optimize(sc)                       # verified best schedule, replay report, objective components
batch = st.simulate_many([(sc.problem, sc.baseline)] * 16, threads=4, summary_only=True)
```

## Layout

- `include/strangetide/`: public headers (atmosphere, airdata, geodesy, aircraft, weather, dynamics, flight_plan, route, airac, guidance, simulator, optimizer, scenario, report)
- `src/`: library sources and the `strangetide` CLI (`main.cpp`)
- `python/`: optional nanobind extension (`src/bindings.cpp`), `strangetide` package (`__init__.py`, `plot.py`), and pytest suite (`tests/`)
- `tests/`: Catch2 tests (the plan's section 5 fixtures), plus `tests/data/airac_mini`, a synthetic AIRAC fixture
- `data/aircraft/`: the synthetic aircraft package (`strangetide.aircraft/1`)
- `data/scenarios/`: scenario files (`strangetide.scenario/1`)
- `docs/`: plan, implementation status, AIRAC format notes, and the per-module feature map in [docs/src](docs/src/README.md)
- `output/`: timestamped experiment batches
- `airac/airac`: the AIRAC cycle (not required by the build; the real-data test skips without it)
