# Optional nanobind Python binding (`strangetide._core` + `strangetide` package).
#
# Off by default: the core library and CLI build unchanged when OFF.
# When ON, finds the requested Python interpreter (preferring a local .venv if
# Python_EXECUTABLE is not explicitly supplied) and locates the pinned nanobind
# release (3.1.0) via `python -m nanobind --cmake_dir`.

option(STRANGETIDE_BUILD_PYTHON "Build the optional nanobind Python binding" OFF)

if(NOT STRANGETIDE_BUILD_PYTHON)
    return()
endif()

set(STRANGETIDE_NANOBIND_VERSION "3.1.0" CACHE STRING "Pinned nanobind version")

# If the caller did not specify Python_EXECUTABLE and a project-local .venv
# exists, prefer it so the pinned dependencies in .venv are picked up.
if(NOT Python_EXECUTABLE)
    if(WIN32 AND EXISTS "${PROJECT_SOURCE_DIR}/.venv/Scripts/python.exe")
        set(Python_EXECUTABLE "${PROJECT_SOURCE_DIR}/.venv/Scripts/python.exe" CACHE FILEPATH "Python interpreter")
    elseif(EXISTS "${PROJECT_SOURCE_DIR}/.venv/bin/python")
        set(Python_EXECUTABLE "${PROJECT_SOURCE_DIR}/.venv/bin/python" CACHE FILEPATH "Python interpreter")
    endif()
endif()

find_package(Python 3.10 COMPONENTS Interpreter Development.Module REQUIRED)

if(NOT nanobind_DIR)
    execute_process(
        COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
        OUTPUT_VARIABLE _st_nb_cmake_dir
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE _st_nb_rc
        ERROR_QUIET)
    if(_st_nb_rc EQUAL 0 AND EXISTS "${_st_nb_cmake_dir}/nanobind-config.cmake")
        set(nanobind_DIR "${_st_nb_cmake_dir}" CACHE PATH "nanobind CMake package directory" FORCE)
    endif()
endif()

if(nanobind_DIR)
    find_package(nanobind ${STRANGETIDE_NANOBIND_VERSION} EXACT CONFIG REQUIRED)
    message(STATUS "nanobind ${nanobind_VERSION} from ${nanobind_DIR}")
else()
    # Fallback: fetch the pinned PyPI sdist (which includes the robin_map submodule).
    include(FetchContent)
    FetchContent_Declare(nanobind
        URL "https://files.pythonhosted.org/packages/source/n/nanobind/nanobind-${STRANGETIDE_NANOBIND_VERSION}.tar.gz"
        URL_HASH SHA256=563b81974f4c85b86416c4d5b68f418403109030f529d18b80f685a2fc64e443)
    FetchContent_MakeAvailable(nanobind)
    message(STATUS "nanobind ${STRANGETIDE_NANOBIND_VERSION} fetched via FetchContent")
endif()

add_subdirectory(python)
