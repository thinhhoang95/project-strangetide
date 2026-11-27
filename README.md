# Strangetide

C++20 project built with CMake.

## Requirements

- CMake 3.20+ and Ninja
- **Windows:** Visual Studio 2022 (or Build Tools) with the *C++ Clang Compiler for Windows* component (`clang-cl`)
- **macOS:** Xcode Command Line Tools (Apple Clang), plus `brew install cmake ninja`

## Build, run and test

Windows (PowerShell, from the repo root):

```powershell
. .\scripts\vsenv.ps1          # load the VS environment for clang-cl
cmake --preset windows-debug
cmake --build --preset windows-debug
.\build\windows-debug\strangetide.exe
ctest --preset windows-debug
```

macOS:

```sh
cmake --preset macos-debug
cmake --build --preset macos-debug
./build/macos-debug/strangetide
ctest --preset macos-debug
```

Use the `windows-release` / `macos-release` presets for optimized builds.
VS Code's CMake Tools extension loads the VS environment by itself, so the
`vsenv.ps1` step is only needed in a plain terminal.

CI (`.github/workflows/ci.yml`) builds and tests every preset on Windows and macOS.

## Layout

- `include/strangetide/` – public headers
- `src/` – library sources and `main.cpp`
- `tests/` – test executables registered with CTest
