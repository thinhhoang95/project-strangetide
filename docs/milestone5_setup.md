# Milestone 5 setup: CasADi + Ipopt

Preparation for plan milestone 5, "Sparse optimization and tuning" (the multiphase NLP in [plans/1127_flight_trajectory_implementation_plan.md](plans/1127_flight_trajectory_implementation_plan.md)). This sets up the toolchain only; no NLP formulation exists yet.

## What is installed (this machine)

| Item | Where | Version |
|---|---|---|
| Python venv (outside the repo) | `D:/opt/strangetide-nlp` | Python 3.13 |
| CasADi wheel: Python API, C++ headers, `libcasadi`, solver plugins, CMake package | `D:/opt/strangetide-nlp/Lib/site-packages/casadi` | 3.8.2 |
| Ipopt, with the MUMPS linear solver | inside the wheel (plugins `libcasadi_nlpsol_ipopt`, `libcasadi_linsol_mumps`) | Ipopt 3.14.19, MUMPS 5.8.2 |
| Other NLP plugins in the wheel | `fatrop`, `sqpmethod`, `blocksqp` (plan: Fatrop is worth a separate trial) | — |
| vcpkg checkout (investigated, not used) | `D:/opt/vcpkg` | — |

Recreate it elsewhere with:

```
python -m venv <dir>
<dir>/Scripts/python -m pip install -r tools/nlp/requirements.txt
```

## Build integration

- `-DSTRANGETIDE_WITH_CASADI=ON` (default **OFF**) loads [cmake/OptionalCasadi.cmake](../cmake/OptionalCasadi.cmake).
  - It finds the CasADi CMake package from `-Dcasadi_DIR`, or asks `STRANGETIDE_PYTHON` where the wheel is.
  - It defines `strangetide::casadi`.
  - It builds the smoke test `strangetide_nlp_smoke` ([tools/nlp/casadi_smoke.cpp](../tools/nlp/casadi_smoke.cpp)), registered as ctest `nlp_casadi_ipopt_smoke`; the test puts the plugin directory on `PATH`.
  - `strangetide_core` stays independent of it.
- Presets: `windows-mingw-nlp` (MinGW g++ Release) and `macos-nlp` (Apple Clang Release; untested here).
- Python prototyping: [tools/nlp/smoke_ipopt.py](../tools/nlp/smoke_ipopt.py) solves a minimum-time double integrator by direct multiple shooting, with a free phase duration and an RK4 map. That is the transcription pattern the plan specifies.

Verified on 2026-11-28:

```
# MinGW first on PATH (C:/Strawberry/c/bin)
cmake --preset windows-mingw-nlp
cmake --build build/windows-mingw-nlp --target strangetide_nlp_smoke
ctest --test-dir build/windows-mingw-nlp -R nlp_casadi      # passed
D:/opt/strangetide-nlp/Scripts/python tools/nlp/smoke_ipopt.py   # T = 2.000000 ok
```

## Windows ABI constraint (decision needed)

- The only CasADi C++ binaries for Windows are MinGW-w64 builds: the PyPI wheel, built with GCC 11.2. They link and run from the local MinGW g++ 13.2.
- They do **not** link from clang-cl or MSVC (the `windows-*` presets): it is a different C++ ABI, and lld-link reports unresolved symbols.
- CasADi publishes no MSVC C++ package; its release assets are Python wheels and MATLAB/Octave bundles only.
- vcpkg has `casadi` 3.8.2, but its port builds **without** the Ipopt plugin. Its `coin-or-ipopt` port needs MUMPS (Fortran) built under MSVC: a long and uncertain build.

Options for the clang-cl/MSVC builds:
1. **(Current default) Build the NLP backend with MinGW g++ only on Windows.** Keep it as a separate target or executable that exchanges data with the core through plain structs or JSON, so the main clang-cl build is unaffected. Lowest effort.
2. Build CasADi plus Ipopt plus MUMPS from source with clang-cl (or MSVC + a Fortran compiler for MUMPS). Hours of build work, and a C++ ABI shared with the core.
3. Use CasADi only to generate C code (`CodeGenerator`) for the stage, residual and derivative functions. Call Ipopt through its C interface (`IpStdCInterface.h`), which has a stable C ABI, from a prebuilt or vcpkg Ipopt. This avoids C++ ABI issues and fits the plan's "generate and compile ... callbacks when profiling justifies it".

## Licences to track (plan section on dependencies)

- CasADi: LGPL-3.0, dynamically linked here, with its solver plugins loaded at run time.
- Ipopt: EPL-2.0.
- MUMPS: CeCILL-C, with its own ordering-library terms.
- Other wheel plugins (Fatrop, HSL interfaces, …) have their own terms; check before shipping.
- The backend is optional and off by default, so the shipped core binary is unchanged.

## Next steps for milestone 5 (not started)

1. Python prototype of one fixed-sequence descent phase (TOD → gate). Use the smooth stage dynamics, multiple shooting with the existing RK4 map, and the rollout as the primal initial guess. Replay every NLP result through `strangetide::replay`, so an unverified iterate never replaces a verified trajectory.
2. Expose the stage RHS and constraint definitions to CasADi as smooth functions: spline the aircraft tables, and replace clamps with bounds and inequalities.
3. Compare against a Hermite–Simpson or Radau collocation of the same arrival (plan §5 row 87), at equal replay accuracy.
