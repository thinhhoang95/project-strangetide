# Optional sparse-NLP backend (plan milestone 5): CasADi with Ipopt/MUMPS.
#
# Off by default: the core library and the rollout optimizer never depend on it.
# When on, `strangetide::casadi` is available to optimization targets, and a
# smoke test checks that the Ipopt plugin loads and solves at run time.
#
# CasADi is found as a CMake package (casadi-config.cmake). Pass -Dcasadi_DIR,
# or let this module ask Python where the `casadi` wheel lives
# (STRANGETIDE_PYTHON, default: `python`). The PyPI wheel ships the C++ headers,
# libcasadi, the Ipopt/MUMPS plugins and the CMake package.
#
# ABI: on Windows the wheel's C++ libraries are built with MinGW-w64 GCC. They
# link only from a MinGW GCC build (see docs/milestone5_setup.md); clang-cl and
# MSVC use the Microsoft C++ ABI and cannot use them.

option(STRANGETIDE_WITH_CASADI "Build the CasADi/Ipopt backend of the experimental sparse NLP (needs STRANGETIDE_EXPERIMENTAL_NLP)" OFF)

if(NOT STRANGETIDE_WITH_CASADI)
    return()
endif()

if(NOT STRANGETIDE_EXPERIMENTAL_NLP)
    message(FATAL_ERROR
        "STRANGETIDE_WITH_CASADI builds the experimental, unsupported sparse NLP: configure with "
        "-DSTRANGETIDE_EXPERIMENTAL_NLP=ON as well (preset windows-mingw-nlp or macos-nlp).")
endif()

if(WIN32 AND CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
    message(FATAL_ERROR
        "STRANGETIDE_WITH_CASADI: the available CasADi C++ binaries for Windows are MinGW-built and "
        "cannot link with clang-cl/MSVC. Configure with MinGW g++ (preset windows-mingw-nlp), or provide "
        "an MSVC build of CasADi with its Ipopt plugin via -Dcasadi_DIR.")
endif()

if(NOT casadi_DIR)
    set(STRANGETIDE_PYTHON "python" CACHE STRING "Python interpreter with the casadi wheel installed")
    execute_process(
        COMMAND "${STRANGETIDE_PYTHON}" -c "import casadi, os; print(os.path.dirname(casadi.__file__))"
        OUTPUT_VARIABLE _strangetide_casadi_root
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE _strangetide_casadi_rc
        ERROR_QUIET)
    if(_strangetide_casadi_rc EQUAL 0 AND EXISTS "${_strangetide_casadi_root}/cmake/casadi-config.cmake")
        set(casadi_DIR "${_strangetide_casadi_root}/cmake" CACHE PATH "CasADi CMake package directory" FORCE)
    endif()
endif()

find_package(casadi CONFIG REQUIRED)
get_target_property(_strangetide_casadi_dll casadi::casadi IMPORTED_LOCATION_RELEASE)
get_filename_component(STRANGETIDE_CASADI_RUNTIME_DIR "${_strangetide_casadi_dll}" DIRECTORY)
message(STATUS "CasADi ${casadi_VERSION} from ${casadi_DIR}; runtime plugins in ${STRANGETIDE_CASADI_RUNTIME_DIR}")

add_library(strangetide_casadi INTERFACE)
target_link_libraries(strangetide_casadi INTERFACE casadi::casadi)
add_library(strangetide::casadi ALIAS strangetide_casadi)

# Smoke test: build a tiny Opti problem and solve it with Ipopt (plugin loaded at run time).
add_executable(strangetide_nlp_smoke tools/nlp/casadi_smoke.cpp)
target_link_libraries(strangetide_nlp_smoke PRIVATE strangetide::casadi)
if(STRANGETIDE_BUILD_TESTS)
    enable_testing()
    add_test(NAME nlp_casadi_ipopt_smoke COMMAND strangetide_nlp_smoke)
    if(WIN32)
        # libcasadi and its solver plugins are found through PATH at run time.
        set_tests_properties(nlp_casadi_ipopt_smoke PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${STRANGETIDE_CASADI_RUNTIME_DIR}")
    endif()
endif()

# The sparse multiphase NLP (milestone 5) on CasADi/Ipopt.
add_library(strangetide_nlp src/nlp/arrival_nlp.cpp)
target_link_libraries(strangetide_nlp PUBLIC strangetide_nlp_support strangetide::casadi PRIVATE strangetide_warnings)
if(WIN32 AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # The wheel's DLLs use MSVCRT and their own libstdc++. Consumers link
    # libstdc++/libgcc statically (never importing the wheel's libstdc++ symbols
    # from another GCC build); at run time the casadi directory must come first
    # on PATH. A UCRT-targeting g++ (Strawberry 13) also needs every C++
    # allocation on the MSVCRT heap, the one CasADi's libstdc++ frees on
    # (src/nlp/msvcrt_heap.cpp); an MSVCRT toolchain already shares it.
    include(CheckCXXSourceCompiles)
    check_cxx_source_compiles("
        #include <cstdio>
        #if !defined(_UCRT)
        #error not UCRT
        #endif
        int main() { return 0; }" STRANGETIDE_MINGW_UCRT)
    set(STRANGETIDE_NLP_MSVCRT_BRIDGE "${STRANGETIDE_MINGW_UCRT}" CACHE BOOL
        "Route C++ allocations of CasADi consumers to the MSVCRT heap (UCRT MinGW toolchains)")
    target_link_options(strangetide_nlp INTERFACE -static-libstdc++ -static-libgcc)
    if(STRANGETIDE_NLP_MSVCRT_BRIDGE)
        if(BUILD_SHARED_LIBS)
            # Replacing operator new/delete inside a DLL splits the heap between
            # it and its host (a std::vector returned to the host is freed on
            # the wrong heap: 0xC0000374).
            message(FATAL_ERROR
                "STRANGETIDE_WITH_CASADI with a UCRT MinGW toolchain needs the MSVCRT heap bridge, which only "
                "works in executables: configure with BUILD_SHARED_LIBS=OFF (or use an MSVCRT toolchain).")
        endif()
        target_sources(strangetide_nlp INTERFACE ${PROJECT_SOURCE_DIR}/src/nlp/msvcrt_heap.cpp)
        message(STATUS "CasADi: UCRT toolchain, MSVCRT heap bridge enabled for NLP executables")
    endif()
endif()

# Experiment driver (output/<batch>/...).
add_executable(strangetide_nlp_experiments tools/nlp/nlp_experiments.cpp)
target_link_libraries(strangetide_nlp_experiments PRIVATE strangetide_nlp strangetide_warnings)

if(STRANGETIDE_BUILD_TESTS)
    add_executable(strangetide_nlp_tests tests/nlp/test_nlp_casadi.cpp)
    target_link_libraries(strangetide_nlp_tests PRIVATE strangetide_nlp strangetide_warnings Catch2::Catch2WithMain)
    target_include_directories(strangetide_nlp_tests PRIVATE ${PROJECT_SOURCE_DIR}/tests)
    target_compile_definitions(strangetide_nlp_tests PRIVATE STRANGETIDE_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
    # Long Ipopt solves (climb, mid-flight start and transit solves) carry the
    # hidden Catch2 tag [.slow]: skipped by nlp_casadi_tests, run by
    # nlp_casadi_slow_tests when STRANGETIDE_NLP_SLOW_TESTS is ON (and by the
    # start-sweep experiment, which covers the same starts on every scenario).
    option(STRANGETIDE_NLP_SLOW_TESTS "Also run the slow NLP solve tests ([slow]: climb and mid-flight starts)" OFF)
    add_test(NAME nlp_casadi_tests COMMAND strangetide_nlp_tests)
    set(_st_nlp_tests nlp_casadi_tests)
    if(STRANGETIDE_NLP_SLOW_TESTS)
        add_test(NAME nlp_casadi_slow_tests COMMAND strangetide_nlp_tests "[slow]")
        list(APPEND _st_nlp_tests nlp_casadi_slow_tests)
    endif()
    if(WIN32)
        set_tests_properties(${_st_nlp_tests} PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${STRANGETIDE_CASADI_RUNTIME_DIR}")
    endif()
endif()
