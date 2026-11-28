# Build the strangetide._core nanobind extension and stage the pure-Python
# package beside it in ${CMAKE_CURRENT_BINARY_DIR}/strangetide so
# PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR} imports cleanly without writing
# build artifacts into the source tree.

set(_st_py_pkg_dir "${CMAKE_CURRENT_BINARY_DIR}/strangetide")

nanobind_add_module(_core
    NB_STATIC
    src/bindings.cpp
)
target_link_libraries(_core PRIVATE strangetide_core)
set_target_properties(_core PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${_st_py_pkg_dir}"
    RUNTIME_OUTPUT_DIRECTORY "${_st_py_pkg_dir}"
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib"
)
# Handle multi-config generators cleanly as well
foreach(_cfg Debug Release RelWithDebInfo MinSizeRel)
    string(TOUPPER "${_cfg}" _cfg_upper)
    set_target_properties(_core PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY_${_cfg_upper} "${_st_py_pkg_dir}"
        RUNTIME_OUTPUT_DIRECTORY_${_cfg_upper} "${_st_py_pkg_dir}"
    )
endforeach()

set(_st_py_sources
    "${CMAKE_CURRENT_SOURCE_DIR}/strangetide/__init__.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/strangetide/plot.py"
)

set(_st_py_staged)
foreach(_src IN LISTS _st_py_sources)
    get_filename_component(_name "${_src}" NAME)
    set(_dst "${_st_py_pkg_dir}/${_name}")
    add_custom_command(
        OUTPUT "${_dst}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${_st_py_pkg_dir}"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${_src}" "${_dst}"
        DEPENDS "${_src}"
        COMMENT "Staging Python module ${_name}"
    )
    list(APPEND _st_py_staged "${_dst}")
endforeach()

add_custom_target(strangetide_python_pkg ALL DEPENDS _core ${_st_py_staged})

if(STRANGETIDE_BUILD_TESTS)
    enable_testing()
    set(_st_pytest_env
        "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}"
        "STRANGETIDE_CLI=$<TARGET_FILE:strangetide>"
        "STRANGETIDE_SOURCE_DIR=${PROJECT_SOURCE_DIR}"
    )
    if(DEFINED STRANGETIDE_AIRAC_DIR AND NOT "${STRANGETIDE_AIRAC_DIR}" STREQUAL "")
        list(APPEND _st_pytest_env "STRANGETIDE_AIRAC_DIR=${STRANGETIDE_AIRAC_DIR}")
    endif()
    add_test(
        NAME python_pytest
        COMMAND "${Python_EXECUTABLE}" -m pytest "${CMAKE_CURRENT_SOURCE_DIR}/tests" -v
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    )
    set_tests_properties(python_pytest PROPERTIES
        ENVIRONMENT "${_st_pytest_env}"
    )
endif()
