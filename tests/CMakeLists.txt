FetchContent_Declare(Catch2
    URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.7.1.tar.gz
    URL_HASH SHA256=c991b247a1a0d7bb9c39aa35faf0fe9e19764213f28ffba3109388e62ee0269c)
FetchContent_MakeAvailable(Catch2)
list(APPEND CMAKE_MODULE_PATH ${catch2_SOURCE_DIR}/extras)
include(Catch)

# The licensed AIRAC cycle used by the real-data tests (they skip without it).
set(STRANGETIDE_AIRAC_DIR "${PROJECT_SOURCE_DIR}/airac/airac" CACHE PATH "AIRAC cycle directory for the real-data tests")

add_executable(strangetide_tests
    test_airdata.cpp
    test_dynamics.cpp
    test_actuators.cpp
    test_aircraft.cpp
    test_route.cpp
    test_airac.cpp
    test_simulator.cpp
    test_optimizer.cpp
    test_sgn_han.cpp
    test_friendly.cpp
    test_partial.cpp
    test_holds.cpp
    test_constraints.cpp
    test_performance.cpp
    test_review2.cpp
    test_grib2.cpp
    test_gridded_weather.cpp
    test_vnav.cpp
    test_warm_start.cpp
    test_platform.cpp
    test_leg_types.cpp
    test_legs_review3.cpp
)
target_link_libraries(strangetide_tests PRIVATE
    strangetide_core strangetide_warnings Catch2::Catch2WithMain)
target_compile_definitions(strangetide_tests PRIVATE
    STRANGETIDE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data"
    STRANGETIDE_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
    STRANGETIDE_AIRAC_DIR="${STRANGETIDE_AIRAC_DIR}")

catch_discover_tests(strangetide_tests DISCOVERY_MODE PRE_TEST)
