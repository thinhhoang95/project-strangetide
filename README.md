# Strangetide

C++20 project built with CMake.

## Requirements

- CMake 3.20+
- A C++20 compiler (GCC 11+, Clang 14+, or MSVC 2022)
- Ninja

## Build and run

```sh
cmake --preset debug
cmake --build --preset debug
./build/debug/strangetide
```

## Test

```sh
ctest --preset debug
```

Use the `release` preset for an optimized build.

## Layout

- `include/strangetide/` – public headers
- `src/` – library sources and `main.cpp`
- `tests/` – test executables registered with CTest
