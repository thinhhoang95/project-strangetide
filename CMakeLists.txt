cmake_minimum_required(VERSION 3.20)

project(strangetide
    VERSION 0.1.0
    DESCRIPTION "Strangetide"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# Shared warning settings
add_library(strangetide_warnings INTERFACE)
if(MSVC)
    target_compile_options(strangetide_warnings INTERFACE /W4 /permissive-)
else()
    target_compile_options(strangetide_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
endif()

# Core library: put most code here so tests can link it
add_library(strangetide_core
    src/greeter.cpp
)
target_include_directories(strangetide_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(strangetide_core PRIVATE strangetide_warnings)

# Executable
add_executable(strangetide src/main.cpp)
target_link_libraries(strangetide PRIVATE strangetide_core strangetide_warnings)

# Tests
option(STRANGETIDE_BUILD_TESTS "Build tests" ON)
if(STRANGETIDE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
