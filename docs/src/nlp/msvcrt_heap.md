# nlp/msvcrt_heap

MinGW-only C++ runtime bridge, compiled into every executable that links `strangetide_nlp` (CMake INTERFACE source) when the toolchain targets the UCRT (`STRANGETIDE_MINGW_UCRT`, detected from `_UCRT`; cache option `STRANGETIDE_NLP_MSVCRT_BRIDGE`).

- Problem: the CasADi wheel's DLLs (libcasadi, its plugins, its own `libstdc++-6.dll`) are built against MSVCRT, and the local g++ 13 targets the UCRT.
  - The two libstdc++ builds are not interchangeable: `mbstate_t` differs, so the codecvt and iostream symbols differ (0xC0000139 at load time).
  - The two C runtimes keep separate heaps: a cross-CRT `free` gives 0xC0000374.
- Fix:
  - consumers link libstdc++/libgcc statically (`-static-libstdc++ -static-libgcc`, every MinGW toolchain);
  - global `operator new`/`delete`, all C++17 forms (sized, nothrow, aligned, aligned nothrow), allocate on the MSVCRT heap through `malloc`/`free`/`_aligned_malloc`/`_aligned_free` of `msvcrt.dll`, so C++ objects crossing the CasADi API (vectors, strings, Dict) can be freed on either side;
  - `msvcrt.dll` is found with `GetModuleHandleA` (already loaded in the process; `LoadLibraryA` only as a fallback); the entry points live in constant-initialized atomics (no function-local static, no guard on the allocation path); a missing DLL or entry point aborts with a message;
  - the allocation loop calls the installed `new_handler` before throwing `std::bad_alloc`; nothrow forms return null;
  - an exception is freed by the throwing runtime's own cleanup (Itanium ABI).
- Never in a shared library: configuring `BUILD_SHARED_LIBS=ON` with the bridge is a CMake error (replacing `operator new` inside a DLL splits the heap with its host).
- What it does not make compatible: stream and locale objects (`std::ostream`, `std::istream`, `std::locale`, `FILE*`) must never cross the CasADi API (no `std::cout << mx`, no `Function::disp(std::cout)`); containers cross only because both libstdc++ builds share their layout (no `_GLIBCXX_DEBUG`). The long-term fix is a CRT-matched build or CasADi code generation behind Ipopt's C interface (docs/milestone5_setup.md, option 3).
- At run time the casadi directory must come first on `PATH`; the ctest entries prepend it.
