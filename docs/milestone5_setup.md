# Milestone 5 setup: CasADi + Ipopt

Toolchain for plan milestone 5, "Sparse optimization and tuning" (the multiphase NLP in [plans/1127_flight_trajectory_implementation_plan.md](plans/1127_flight_trajectory_implementation_plan.md)). The NLP itself is in `src/nlp/` ([feature maps](src/README.md)): `strangetide_nlp_support` (CasADi-free, every toolchain) and `strangetide_nlp` (CasADi/Ipopt).

> **Status: experimental, unsupported, off by default.** After the [matrix fixes](reviews/2026-11-28_gemini_nlp_matrix_fixes.md) the NLP is replay-verified on all 13 scenarios ([output/2026-11-28_1414_nlp_matrix_fixes](../output/2026-11-28_1414_nlp_matrix_fixes/README.md); 4 before, [output/2026-11-28_1200_nlp_scenario_matrix](../output/2026-11-28_1200_nlp_scenario_matrix/README.md)), improving on native in 10 and keeping the native fallback in 3. It takes 0.5–300 s against 0.1–9 s native, the GFS SGN-HAN solve sits near Ipopt's 300 s wall limit, and the largest savings come from flying slower under fuel-only objectives. The code is kept for later work, but no supported target builds or calls it. Enable it with `-DSTRANGETIDE_EXPERIMENTAL_NLP=ON` (the CasADi-free support library and its tests, any toolchain) plus `-DSTRANGETIDE_WITH_CASADI=ON` for the solver; the `windows-mingw-nlp` and `macos-nlp` presets set both. Python: add `-DSTRANGETIDE_BUILD_PYTHON=ON` to get the opt-in `strangetide.nlp` module ([docs/src/python.md](src/python.md)). The long start-point solve tests (climb, hold and mid-transit starts; Catch2 tag `[.slow]`, the Python mid-climb test) are skipped by default; `-DSTRANGETIDE_NLP_SLOW_TESTS=ON` adds the ctest `nlp_casadi_slow_tests` and enables them in pytest. The `start-sweep` experiment covers the same starts on every scenario.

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

- `-DSTRANGETIDE_EXPERIMENTAL_NLP=ON` (default **OFF**) builds `strangetide_nlp_support` and adds `test_nlp_support.cpp` to `strangetide_tests`.
- `-DSTRANGETIDE_WITH_CASADI=ON` (default **OFF**; requires `STRANGETIDE_EXPERIMENTAL_NLP`) loads [cmake/OptionalCasadi.cmake](../cmake/OptionalCasadi.cmake).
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

With the NLP backend (also builds `strangetide_nlp`, `strangetide_nlp_tests`, `strangetide_nlp_experiments`):

```
cmake --preset windows-mingw-nlp -DSTRANGETIDE_AIRAC_DIR=D:/project-strangetide/airac/airac
cmake --build build/windows-mingw-nlp
# ctest: MinGW first (the main suite's test discovery runs strangetide_tests.exe);
# the nlp_ entries prepend the casadi directory themselves
$env:PATH = 'C:\Strawberry\c\bin;' + $env:PATH
ctest --test-dir build/windows-mingw-nlp -R nlp_           # smoke + nlp_casadi_tests
# an NLP executable run directly: the casadi directory FIRST on PATH (its own MSVCRT libstdc++)
$env:PATH = 'D:\opt\strangetide-nlp\Lib\site-packages\casadi;C:\Strawberry\c\bin;' + $env:PATH
```

## Runtime mismatch found while building the NLP (resolved)

- The wheel's DLLs, including its own `libstdc++-6.dll`, are linked against **MSVCRT**. Strawberry g++ 13.2 targets the **UCRT**.
  - The two libstdc++ builds export different symbols, because `mbstate_t` differs: `std::filesystem`'s codecvt facets and the GCC 13 `basic_string::_M_replace_cold` are missing from the wheel's copy, and the wheel's `fpos<int>` iostream symbols are missing from Strawberry's. Either order on `PATH` fails to load something (0xC0000139); the smoke test passed only because it imports 17 symbols, all present in the wheel's copy.
  - The two C runtimes also keep separate heaps: a cross-CRT `free` gives 0xC0000374.
- Fix, in `cmake/OptionalCasadi.cmake` and [src/nlp/msvcrt_heap.cpp](src/nlp/msvcrt_heap.md):
  - consumers of `strangetide_nlp` link libstdc++/libgcc statically;
  - they route `operator new`/`delete` to `msvcrt.dll`, the heap the wheel's libstdc++ uses, so C++ objects can cross the CasADi API. This is done only for a UCRT toolchain (detected from `_UCRT`, cache option `STRANGETIDE_NLP_MSVCRT_BRIDGE`) and never in a shared library (`BUILD_SHARED_LIBS=ON` is a configuration error);
  - the casadi directory comes first on `PATH` at run time.
- What the bridge does not make compatible (review 3, finding 5.2): stream and locale objects (`std::ostream`, `std::istream`, `std::locale`, `FILE*`) must never cross the CasADi API (no `std::cout << mx`, no `Function::disp(std::cout)`); containers and strings cross only because both libstdc++ builds share their layout (no `_GLIBCXX_DEBUG`, the same `_GLIBCXX_USE_CXX11_ABI`). Option 3 below removes the C++ boundary altogether.
- CasADi's JIT (shell importer) works with the same gcc, using gcc-style flags (`-c`, `-o `, `-shared`).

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

## Milestone 5 status

Implemented in `src/nlp/` (see [src/README.md](src/README.md)):
- the fixed-sequence multiphase NLP on a reduced along-path model, with smooth surrogates;
- multiple shooting with an RK4 map, and Hermite–Simpson collocation;
- local mesh refinement;
- replay acceptance;
- warm starts (same structure, and spliced across structure changes).

Experiments: [output/2026-11-28_0609_nlp_casadi](../output/2026-11-28_0609_nlp_casadi/README.md), rerun after the review-3 fixes in [output/2026-11-28_1007_nlp_review3](../output/2026-11-28_1007_nlp_review3/README.md) (disposition: [reviews/2026-11-28_review_3_nlp_disposition.md](reviews/2026-11-28_review_3_nlp_disposition.md)). Open items:
- SGN-HAN is now replay-verified (0.22 s at the gate): the 4.7 s drift was the cruise temperature surrogate next to the tropopause and the missing frame terms (Codex consult). The schedule is still an open-loop reduced-model one: a native re-flight (consult roadmap items 2–3) is the next acceptance step;
- solve time: the MX virtual machine spends most of each Ipopt iteration (about 0.2 s on the first build) in the Hessian of the Lagrangian. JIT of the stage kernels helps, but compiling takes minutes; caching compiled kernels with the surrogate coefficients as parameters is the next step;
- Fatrop and alternative linear solvers (not tried);
- the 12-state cross-check of an NLP schedule.
