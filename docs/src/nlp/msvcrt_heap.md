# nlp/msvcrt_heap

MinGW-only C++ runtime bridge, compiled into every executable that links `strangetide_nlp` (CMake INTERFACE source).

- Problem: the CasADi wheel's DLLs (libcasadi, its plugins, its own `libstdc++-6.dll`) are built against MSVCRT, and the local g++ 13 targets the UCRT.
  - The two libstdc++ builds are not interchangeable: `mbstate_t` differs, so the codecvt and iostream symbols differ (0xC0000139 at load time).
  - The two C runtimes keep separate heaps: a cross-CRT `free` gives 0xC0000374.
- Fix:
  - consumers link libstdc++/libgcc statically (`-static-libstdc++ -static-libgcc`);
  - global `operator new`/`delete` (all forms, aligned too) allocate on the MSVCRT heap through `malloc`/`free`/`_aligned_malloc` looked up in `msvcrt.dll`, so C++ objects crossing the CasADi API (vectors, strings, Dict) can be freed on either side;
  - an exception is freed by the throwing runtime's own cleanup (Itanium ABI).
- At run time the casadi directory must come first on `PATH`; the ctest entries prepend it.
