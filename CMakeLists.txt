cmake_minimum_required(VERSION 3.20)

project(strangetide
    VERSION 0.1.0
    DESCRIPTION "Strangetide 4D airliner trajectory library"
    LANGUAGES C CXX)

if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)  # FetchContent: use extraction time for archive timestamps
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# Shared warning settings
add_library(strangetide_warnings INTERFACE)
if(CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
    # MSVC cl.exe and clang-cl (MSVC-style command line)
    target_compile_options(strangetide_warnings INTERFACE /W4 /utf-8)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        # clang-cl: match the extra warnings used on macOS
        target_compile_options(strangetide_warnings INTERFACE -Wshadow -Wconversion)
    else()
        target_compile_options(strangetide_warnings INTERFACE /permissive-)
    endif()
else()
    # GCC / Clang / Apple Clang
    target_compile_options(strangetide_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
endif()

include(cmake/Dependencies.cmake)

# Core library: atmosphere, air data, aircraft model, route compiler, AIRAC
# import, event-driven rollout and the fixed-route optimizer. It deliberately
# has no optimization-stack dependency so simulator consumers can build alone.
add_library(strangetide_core
    src/diagnostics.cpp
    src/atmosphere.cpp
    src/airdata.cpp
    src/geodesy.cpp
    src/table.cpp
    src/quantity.cpp
    src/aircraft.cpp
    src/aircraft_io.cpp
    src/weather.cpp
    src/grib2.cpp
    src/gridded_weather.cpp
    src/dynamics.cpp
    src/flight_plan.cpp
    src/route.cpp
    src/airac.cpp
    src/vnav.cpp
    src/guidance.cpp
    src/simulator.cpp
    src/optimizer.cpp
    src/scenario.cpp
    src/friendly.cpp
    src/report.cpp
    src/platform.cpp
)
target_include_directories(strangetide_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(strangetide_core
    PUBLIC nlohmann_json::nlohmann_json
    PRIVATE strangetide::geographiclib strangetide::aec strangetide_warnings)
target_compile_definitions(strangetide_core PUBLIC _USE_MATH_DEFINES)

# Command-line driver
add_executable(strangetide src/main.cpp src/leg_sweep.cpp)
target_link_libraries(strangetide PRIVATE strangetide_core strangetide_warnings)

# EXPERIMENTAL, unsupported: the sparse multiphase NLP (milestone 5). It is
# replay-verified on all 13 scenarios (output/2026-11-28_1414_nlp_matrix_fixes)
# but takes 0.5-300 s against 0.1-9 s native, with the GFS solve near Ipopt's
# 300 s wall limit, so it is off by default and no supported target depends on it. ON builds the CasADi-free support
# library (smooth table surrogates, the reduced along-path model, the phase
# sequence, warm-start splicing, replay acceptance) and its tests, in every
# toolchain; the solver itself also needs STRANGETIDE_WITH_CASADI.
option(STRANGETIDE_EXPERIMENTAL_NLP "Build the experimental, unsupported sparse NLP (see docs/milestone5_setup.md)" OFF)
if(STRANGETIDE_EXPERIMENTAL_NLP)
    message(STATUS "STRANGETIDE_EXPERIMENTAL_NLP: building the experimental sparse NLP (unsupported)")
    add_library(strangetide_nlp_support
        src/nlp/smooth_table.cpp
        src/nlp/arrival_model.cpp
        src/nlp/phases.cpp
        src/nlp/initial_guess.cpp
        src/nlp/warm_start.cpp
        src/nlp/replay.cpp
    )
    target_link_libraries(strangetide_nlp_support PUBLIC strangetide_core PRIVATE strangetide_warnings)
endif()

# Tests
option(STRANGETIDE_BUILD_TESTS "Build tests" ON)
if(STRANGETIDE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Optional CasADi/Ipopt backend of the experimental NLP; off by default and
# requires STRANGETIDE_EXPERIMENTAL_NLP
include(cmake/OptionalCasadi.cmake)

# Optional nanobind Python binding; off by default
include(cmake/OptionalPython.cmake)
