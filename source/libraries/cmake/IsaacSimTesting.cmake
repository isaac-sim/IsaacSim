# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

include_guard(GLOBAL)

set(_ISAACSIM_DOCTEST_MAIN_SOURCE "${ISAACSIM_LIBRARIES_DIR}/testing/cpp/DoctestMain.cpp")

# Test processes that run concurrently (CTest-level overlap, pytest-xdist workers) are validated on Linux x86_64 only.
# Other platforms serialize backend-heavy suites, for example with a RESOURCE_LOCK. This reads CMAKE_SYSTEM_NAME rather
# than LINUX so that tests/Testing.cmake can select the platform of its fixtures.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
    set(ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED TRUE)
else()
    set(ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED FALSE)
endif()

# A module runs its pytest suite across pytest-xdist worker processes by passing isaacsim_add_python_tests(WORKERS <n>).
# A positive value here replaces that count for the modules that opted in; 0 runs every module serially. The value is
# kept in CMakeCache.txt, so reset it with -DISAACSIM_PYTEST_WORKERS= to restore each module's own count.
set(ISAACSIM_PYTEST_WORKERS "" CACHE STRING
    "Override pytest-xdist worker count for opted-in module Python tests (0 disables)")
# CMake regular expressions have no {n,m} repetition, so spell the three-digit limit out.
if(NOT ISAACSIM_PYTEST_WORKERS MATCHES "^[0-9]?[0-9]?[0-9]?$")
    message(FATAL_ERROR "ISAACSIM_PYTEST_WORKERS must be empty or an integer from 0 to 999")
endif()

function(_isaacsim_validate_test_sources module_name language_directory extension)
    foreach(source IN LISTS ARGN)
        _isaacsim_validate_relative_path("${module_name} ${language_directory} test source" "${source}")
        cmake_path(NORMAL_PATH source OUTPUT_VARIABLE normalized_source)
        if(NOT normalized_source MATCHES "^tests/${language_directory}/.+\\.${extension}$")
            message(FATAL_ERROR
                "${module_name} ${language_directory} test sources must be .${extension} files under "
                "tests/${language_directory}: ${source}"
            )
        endif()
        cmake_path(GET normalized_source FILENAME source_filename)
        string(TOLOWER "${source_filename}" source_filename_lower)
        if(source_filename_lower STREQUAL "main.cpp")
            message(FATAL_ERROR
                "${module_name} ${language_directory} test sources must not provide Main.cpp; "
                "the native test helper supplies the shared doctest entry point"
            )
        endif()
        if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${normalized_source}")
            message(FATAL_ERROR "${module_name} test source does not exist: ${source}")
        endif()
    endforeach()
endfunction()

# Extra arguments are additional test dependencies whose runtime closure must be staged as well.
function(isaacsim_stage_windows_test_runtime test_target module_target)
    if(NOT WIN32)
        return()
    endif()

    set_property(TARGET ${test_target} PROPERTY ISAACSIM_WINDOWS_RUNTIME_STAGED TRUE)

    # Tests for one module share a runtime directory, so serialize their post-build copies.
    get_property(runtime_staging_predecessor TARGET ${module_target}
        PROPERTY ISAACSIM_WINDOWS_TEST_RUNTIME_STAGING_TARGET)
    if(runtime_staging_predecessor)
        add_dependencies(${test_target} ${runtime_staging_predecessor})
    endif()
    set_property(TARGET ${module_target} PROPERTY
        ISAACSIM_WINDOWS_TEST_RUNTIME_STAGING_TARGET ${test_target})

    # Resolved at generate time, so this sees linked DLLs that are not available while the
    # dependency targets are first declared.
    add_custom_command(TARGET ${test_target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_RUNTIME_DLLS:${test_target}>"
            "$<TARGET_FILE_DIR:${test_target}>"
        COMMAND_EXPAND_LISTS
    )

    # TARGET_RUNTIME_DLLS stops at a module's private link boundary and cannot represent data
    # directories. Walk the explicit module runtime graph so tests receive both kinds of payload
    # from every transitive dependency copied beside the executable.
    _isaacsim_collect_runtime_targets(${module_target} test_runtime_modules)
    # Test-only dependencies (e.g. a backend implementation) are not in the module's runtime graph.
    foreach(extra_dependency IN LISTS ARGN)
        _isaacsim_collect_runtime_targets(${extra_dependency} extra_runtime_modules)
        list(APPEND test_runtime_modules ${extra_runtime_modules})
    endforeach()
    list(REMOVE_DUPLICATES test_runtime_modules)
    get_target_property(test_output_directory ${test_target} RUNTIME_OUTPUT_DIRECTORY)
    set(staged_external_runtime_targets)
    set(staged_runtime_directories)
    set(test_runtime_search_directories)
    foreach(runtime_module IN LISTS test_runtime_modules)
        get_target_property(test_runtime_targets
            ${runtime_module} ISAACSIM_TEST_RUNTIME_TARGETS)
        if(test_runtime_targets)
            foreach(runtime_target IN LISTS test_runtime_targets)
                if(runtime_target IN_LIST staged_external_runtime_targets)
                    continue()
                endif()
                list(APPEND staged_external_runtime_targets ${runtime_target})
                add_custom_command(TARGET ${test_target} POST_BUILD
                    COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        "$<TARGET_FILE:${runtime_target}>"
                        "$<TARGET_FILE_DIR:${test_target}>/$<TARGET_FILE_NAME:${runtime_target}>"
                    VERBATIM
                )
            endforeach()
        endif()

        get_target_property(runtime_directories ${runtime_module} ISAACSIM_TEST_RUNTIME_DIRECTORIES)
        if(runtime_directories)
            while(runtime_directories)
                list(POP_FRONT runtime_directories runtime_source runtime_destination)
                string(MD5 runtime_directory_key "${runtime_source}|${runtime_destination}")
                if(runtime_directory_key IN_LIST staged_runtime_directories)
                    continue()
                endif()
                list(APPEND staged_runtime_directories ${runtime_directory_key})
                add_custom_command(TARGET ${test_target} POST_BUILD
                    COMMAND ${CMAKE_COMMAND}
                        "-DSOURCE=${runtime_source}"
                        "-DDESTINATION=$<TARGET_FILE_DIR:${test_target}>/${runtime_destination}"
                        -P "${_ISAACSIM_CMAKE_HELPER_DIR}/CopyRuntimeDirectory.cmake"
                    VERBATIM
                )

                # Runtime directories may contain DLLs that are loaded privately by a plugin,
                # rather than linked by the module. Preserve their directory layout, and make
                # each DLL's staged directory visible to the Windows loader when CTest runs.
                file(GLOB_RECURSE runtime_directory_dlls LIST_DIRECTORIES FALSE
                    "${runtime_source}/*.dll"
                )
                foreach(runtime_directory_dll IN LISTS runtime_directory_dlls)
                    get_filename_component(runtime_dll_source_directory
                        "${runtime_directory_dll}" DIRECTORY)
                    file(RELATIVE_PATH runtime_dll_relative_directory
                        "${runtime_source}" "${runtime_dll_source_directory}")
                    set(runtime_dll_staged_directory
                        "${test_output_directory}/${runtime_destination}")
                    if(NOT runtime_dll_relative_directory STREQUAL ".")
                        string(APPEND runtime_dll_staged_directory
                            "/${runtime_dll_relative_directory}")
                    endif()
                    list(APPEND test_runtime_search_directories
                        "${runtime_dll_staged_directory}")
                endforeach()
            endwhile()
        endif()
    endforeach()
    list(REMOVE_DUPLICATES test_runtime_search_directories)
    set_property(TARGET ${test_target} PROPERTY
        ISAACSIM_WINDOWS_TEST_RUNTIME_PATHS "${test_runtime_search_directories}")
endfunction()

function(isaacsim_configure_windows_test_environment test_target module_output_dir)
    if(NOT WIN32)
        return()
    endif()

    set_property(TARGET ${test_target} PROPERTY ISAACSIM_WINDOWS_ENVIRONMENT_CONFIGURED TRUE)

    set(test_path_modifications "PATH=path_list_prepend:${module_output_dir}/lib")
    get_target_property(test_runtime_search_directories
        ${test_target} ISAACSIM_WINDOWS_TEST_RUNTIME_PATHS)
    if(test_runtime_search_directories)
        foreach(runtime_directory IN LISTS test_runtime_search_directories)
            list(APPEND test_path_modifications
                "PATH=path_list_prepend:${runtime_directory}")
        endforeach()
    endif()
    set_property(TEST ${test_target} APPEND PROPERTY
        ENVIRONMENT_MODIFICATION ${test_path_modifications}
    )
endfunction()

# Resolve a test RESOURCE_DIR, absolute or module-relative, and require its TEST_RESOURCES.md inventory.
function(_isaacsim_resolve_test_resource_dir module_name resource_dir output)
    if(NOT IS_ABSOLUTE "${resource_dir}")
        set(resource_dir "${CMAKE_CURRENT_SOURCE_DIR}/${resource_dir}")
    endif()
    if(NOT EXISTS "${resource_dir}/TEST_RESOURCES.md")
        message(FATAL_ERROR "${module_name} test resource directory must contain TEST_RESOURCES.md: ${resource_dir}")
    endif()
    set(${output} "${resource_dir}" PARENT_SCOPE)
endfunction()

# Shared body of isaacsim_add_c_tests and isaacsim_add_cpp_tests. <language> is c or cpp: it names the tests/<language>
# source directory and the test label. The C tests check the C ABI, so their executable is named tests-c-<module>.
function(_isaacsim_add_native_tests function_name language)
    set(options)
    if(language STREQUAL "cpp")
        set(options REQUIRES_NO_BINDINGS)
    endif()
    set(one_value_args MODULE RESOURCE_DIR)
    set(multi_value_args SOURCES DEPENDENCIES LABELS)
    cmake_parse_arguments(ARG "${options}" "${one_value_args}" "${multi_value_args}" ${ARGN})
    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "${function_name} received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}")
    endif()
    if(NOT ARG_MODULE OR NOT ARG_SOURCES)
        message(FATAL_ERROR "${function_name} requires MODULE and SOURCES")
    endif()
    _isaacsim_validate_test_sources("${ARG_MODULE}" ${language} cpp ${ARG_SOURCES})
    if(NOT BUILD_TESTING OR (ARG_REQUIRES_NO_BINDINGS AND ISAACSIM_ENABLE_PYTHON_BINDINGS))
        return()
    endif()
    if(ARG_RESOURCE_DIR)
        _isaacsim_resolve_test_resource_dir("${ARG_MODULE}" "${ARG_RESOURCE_DIR}" resource_working_directory)
    endif()

    isaacsim_get_module_names("${ARG_MODULE}" module_target module_alias module_path module_output_dir)
    if(language STREQUAL "c")
        set(test_target "tests-c-${module_target}")
    else()
        set(test_target "tests-${module_target}")
    endif()
    add_executable(${test_target} "${_ISAACSIM_DOCTEST_MAIN_SOURCE}" ${ARG_SOURCES})
    isaacsim_apply_build_options(${test_target})
    target_compile_features(${test_target} PRIVATE cxx_std_17)
    target_link_libraries(${test_target} PRIVATE ${module_target} doctest::doctest ${ARG_DEPENDENCIES})
    target_include_directories(${test_target} PRIVATE "${ISAACSIM_LIBRARIES_DIR}/testing/cpp")
    set_target_properties(${test_target} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${module_output_dir}/tests"
        BUILD_RPATH "${module_output_dir}/lib"
    )
    isaacsim_stage_windows_test_runtime(${test_target} ${module_target} ${ARG_DEPENDENCIES})
    add_test(NAME ${test_target} COMMAND ${test_target})
    set_tests_properties(${test_target} PROPERTIES LABELS "unit;${language};${ARG_MODULE};${ARG_LABELS}")
    if(ARG_RESOURCE_DIR)
        set_tests_properties(${test_target} PROPERTIES WORKING_DIRECTORY "${resource_working_directory}")
    endif()
    isaacsim_configure_windows_test_environment(${test_target} "${module_output_dir}")
endfunction()

function(isaacsim_add_c_tests)
    _isaacsim_add_native_tests(isaacsim_add_c_tests c ${ARGN})
endfunction()

function(isaacsim_add_cpp_tests)
    _isaacsim_add_native_tests(isaacsim_add_cpp_tests cpp ${ARGN})
endfunction()

function(isaacsim_add_python_tests)
    set(options REQUIRES_BINDINGS)
    # WORKERS: pytest-xdist worker processes for this module's suite; ignored off Linux x86_64 (see
    # ISAACSIM_PYTEST_WORKERS).
    set(one_value_args MODULE RESOURCE_DIR TIMEOUT WORKERS)
    # TEST_SUPPORT: sibling module names whose staged tests/ dir holds shared test
    # support this module's tests import. Stage their test files and add their
    # directories to the pytest PYTHONPATH. A suite with a REQUIRES_BINDINGS support module also needs
    # REQUIRES_BINDINGS, because the support suite does not exist without bindings.
    # TEST_DEPENDENCIES: CMake targets needed to run only this suite, such as the Python
    # staging targets of other modules it imports.
    # ISOLATED_FILES: test_<name>.py files of tests/python that run in their own process as
    # tests-python-<module>-<name>, for example to keep a native backend's lifetime out of the suite; the suite skips
    # them.
    set(multi_value_args LABELS TEST_SUPPORT TEST_DEPENDENCIES ISOLATED_FILES)
    cmake_parse_arguments(ARG "${options}" "${one_value_args}" "${multi_value_args}" ${ARGN})
    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "isaacsim_add_python_tests received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}")
    endif()
    if(NOT ARG_MODULE)
        message(FATAL_ERROR "isaacsim_add_python_tests requires MODULE")
    endif()
    if(ARG_TIMEOUT AND (NOT ARG_TIMEOUT MATCHES "^[1-9][0-9]*$"))
        message(FATAL_ERROR "isaacsim_add_python_tests TIMEOUT must be a positive integer")
    endif()
    if(DEFINED ARG_WORKERS AND (NOT ARG_WORKERS MATCHES "^[1-9][0-9]?[0-9]?$"))
        message(FATAL_ERROR "isaacsim_add_python_tests WORKERS must be a positive integer below 1000")
    endif()
    set(seen_isolated_files)
    foreach(isolated_file IN LISTS ARG_ISOLATED_FILES)
        if(isolated_file IN_LIST seen_isolated_files)
            message(FATAL_ERROR "isaacsim_add_python_tests ISOLATED_FILES lists ${isolated_file} more than once")
        endif()
        list(APPEND seen_isolated_files "${isolated_file}")
        if(NOT isolated_file MATCHES "^test_[a-z0-9_]+\\.py$")
            message(FATAL_ERROR
                "isaacsim_add_python_tests ISOLATED_FILES entry ${isolated_file} is not a test_<name>.py file name")
        endif()
        if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/python/${isolated_file}")
            message(FATAL_ERROR "isaacsim_add_python_tests ISOLATED_FILES entry ${isolated_file} is not in tests/python")
        endif()
    endforeach()
    if(NOT BUILD_TESTING OR NOT ISAACSIM_ENABLE_PYTHON)
        return()
    endif()
    if(ARG_REQUIRES_BINDINGS AND NOT ISAACSIM_ENABLE_PYTHON_BINDINGS)
        return()
    endif()

    isaacsim_get_module_names("${ARG_MODULE}" module_target module_alias module_path module_output_dir)
    isaacsim_get_python_stage_target("${ARG_MODULE}" python_package_stage_target _python_package_stage_stamp)
    set(source_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/tests/python")
    if(NOT EXISTS "${source_test_dir}")
        message(FATAL_ERROR "${ARG_MODULE} Python test directory does not exist: ${source_test_dir}")
    endif()
    set(resource_root "${CMAKE_CURRENT_SOURCE_DIR}")
    if(ARG_RESOURCE_DIR)
        _isaacsim_resolve_test_resource_dir("${ARG_MODULE}" "${ARG_RESOURCE_DIR}" resource_root)
    endif()
    isaacsim_get_python_stage_dir(python_stage_dir)
    set(staged_test_dir "${CMAKE_BINARY_DIR}/python-tests/${module_path}")
    set(shared_testing_dir "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../testing/python")
    file(GLOB_RECURSE python_test_sources CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE "${source_test_dir}/*")
    file(GLOB_RECURSE shared_testing_sources CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE "${shared_testing_dir}/*.py")
    set(test_stage_stamp "${module_output_dir}/python-tests-stage.stamp")
    # A deleted test leaves DEPENDS without touching any input, so a copied stage would keep it. The glob reconfigures
    # on deletion, and this manifest changes only when the file list does, which restages the tests.
    # The list is the same in every configuration, so the manifest path has no $<CONFIG>, which file(CONFIGURE) rejects.
    set(test_source_manifest "${CMAKE_CURRENT_BINARY_DIR}/${module_target}-python-tests-sources.txt")
    string(REPLACE ";" "\n" test_source_manifest_content "${python_test_sources};${shared_testing_sources}")
    file(CONFIGURE OUTPUT "${test_source_manifest}" CONTENT "${test_source_manifest_content}\n")
    add_custom_command(
        OUTPUT "${test_stage_stamp}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${module_output_dir}"
        COMMAND ${CMAKE_COMMAND}
            "-DSOURCE=${source_test_dir}"
            "-DDESTINATION=${staged_test_dir}/tests"
            -P "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${shared_testing_sources}
            "${staged_test_dir}"
        COMMAND ${CMAKE_COMMAND} -E touch "${test_stage_stamp}"
        DEPENDS
            ${python_test_sources}
            ${shared_testing_sources}
            "${test_source_manifest}"
            "${_ISAACSIM_CMAKE_HELPER_DIR}/StageEditableDirectory.cmake"
        VERBATIM
    )
    # A suite may need another suite's fixtures without using its integration dependencies.
    set(test_support_target "stage-${module_target}-python-test-support")
    add_custom_target("${test_support_target}" DEPENDS "${test_stage_stamp}")
    set(test_stage_target "stage-${module_target}-python-tests")
    add_custom_target("${test_stage_target}" ALL)
    add_dependencies("${test_stage_target}" "${test_support_target}" "${python_package_stage_target}")
    # Pure Python suites can also require a build with bindings to use bindings from other modules. Callers add their
    # bindings with isaacsim_add_nanobind before this call, so the target exists here when the module has bindings.
    if(ARG_REQUIRES_BINDINGS AND TARGET "stage-${module_target}-python")
        add_dependencies("${test_stage_target}" "stage-${module_target}-python")
    endif()
    if(ARG_TEST_DEPENDENCIES)
        add_dependencies("${test_stage_target}" ${ARG_TEST_DEPENDENCIES})
    endif()
    # Shared test-support dirs (TEST_SUPPORT modules' staged tests) go after this
    # module's own tests but before the deps, so a module's own package wins on name
    # collisions (e.g. each has its own `common`).
    set(support_test_paths "")
    foreach(support_module IN LISTS ARG_TEST_SUPPORT)
        isaacsim_get_module_names("${support_module}" support_target _support_alias support_module_path _support_dir)
        add_dependencies("${test_stage_target}" "stage-${support_target}-python-test-support")
        string(APPEND support_test_paths "${CMAKE_BINARY_DIR}/python-tests/${support_module_path}/tests;")
    endforeach()
    string(CONCAT python_test_paths
        "${python_stage_dir};${support_test_paths}"
        "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR};${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR};"
        "${ISAACSIM_PYTHON_TEST_DEPS_DIR}"
    )
    set(python_test_environment_modifications)
    foreach(python_test_path IN LISTS python_test_paths)
        list(APPEND python_test_environment_modifications
            "PYTHONPATH=path_list_append:${python_test_path}"
        )
    endforeach()
    set(test_name "tests-python-${module_target}")
    set(python_coverage_environment "")
    if(ISAACSIM_PYTHON_COVERAGE_DIR)
        if(NOT EXISTS "${ISAACSIM_PYTHON_COVERAGE_DIR}/coverage/__init__.py"
           OR NOT EXISTS "${ISAACSIM_PYTHON_COVERAGE_DIR}/coverage.rc")
            message(FATAL_ERROR "Python coverage tools are missing; use tools/github/ci/library_coverage.py")
        endif()
        # The startup hook also runs in Python subprocesses. PYTHONPATH alone does not process .pth files.
        list(APPEND python_test_environment_modifications
            "PYTHONPATH=path_list_append:${ISAACSIM_PYTHON_COVERAGE_DIR}"
            "PYTHONPATH=path_list_append:${ISAACSIM_LIBRARIES_DIR}/testing/coverage"
        )
        set(python_coverage_environment
            ";COVERAGE_PROCESS_START=${ISAACSIM_PYTHON_COVERAGE_DIR}/coverage.rc"
        )
    endif()
    set(pytest_workers_arguments)
    set(pytest_workers "${ARG_WORKERS}")
    if(NOT ISAACSIM_PYTEST_WORKERS STREQUAL "" AND (ISAACSIM_PYTEST_WORKERS EQUAL 0 OR pytest_workers))
        set(pytest_workers "${ISAACSIM_PYTEST_WORKERS}")
    endif()
    if(ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED AND pytest_workers GREATER 1)
        # "loadgroup" hands each idle worker the next test, so uneven tests do not leave workers waiting, and keeps
        # tests marked with the same xdist_group on one worker.
        set(pytest_workers_arguments -n ${pytest_workers} --dist loadgroup)
    endif()
    set(isolated_ignores)
    foreach(isolated_file IN LISTS ARG_ISOLATED_FILES)
        list(APPEND isolated_ignores "--ignore=${staged_test_dir}/tests/${isolated_file}")
    endforeach()
    add_test(NAME ${test_name}
        COMMAND ${Python_EXECUTABLE} -m pytest
            "${staged_test_dir}"
            "--rootdir=${staged_test_dir}"
            "--confcutdir=${staged_test_dir}"
            "--junitxml=${CMAKE_BINARY_DIR}/source-libraries-python-${module_target}.xml"
            "--junit-prefix=${ARG_MODULE}"
            -p no:cacheprovider
            ${pytest_workers_arguments}
            ${isolated_ignores}
            -v
    )
    if(pytest_workers_arguments)
        # CTest counts this suite as one test unless told otherwise; reserve a slot for each worker process.
        set_property(TEST ${test_name} PROPERTY PROCESSORS "${pytest_workers}")
    endif()
    set(isolated_tests)
    foreach(isolated_file IN LISTS ARG_ISOLATED_FILES)
        string(REGEX REPLACE "^test_(.*)\\.py$" "\\1" isolated_name "${isolated_file}")
        set(isolated_test "${test_name}-${isolated_name}")
        add_test(NAME ${isolated_test}
            COMMAND ${Python_EXECUTABLE} -m pytest
                "${staged_test_dir}/tests/${isolated_file}"
                "--rootdir=${staged_test_dir}"
                "--confcutdir=${staged_test_dir}"
                "--junitxml=${CMAKE_BINARY_DIR}/source-libraries-python-${module_target}-${isolated_name}.xml"
                "--junit-prefix=${ARG_MODULE}"
                -p no:cacheprovider
                -v
        )
        set_property(TEST ${isolated_test} PROPERTY LABELS "unit;python;${ARG_MODULE};${isolated_name};${ARG_LABELS}")
        if(NOT ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED)
            set_property(TEST ${isolated_test} PROPERTY RUN_SERIAL TRUE)
        endif()
        list(APPEND isolated_tests ${isolated_test})
    endforeach()
    # --confcutdir prevents ancestor collection from racing CMake's build-root scratch directory cleanup.
    set_tests_properties(${test_name} ${isolated_tests} PROPERTIES
        WORKING_DIRECTORY "${staged_test_dir}"
        ENVIRONMENT
            "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH=;ISAACSIM_TEST_RESOURCE_ROOT=${resource_root}\
;ISAACSIM_TEST_MODULE_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}${python_coverage_environment}"
        ENVIRONMENT_MODIFICATION
            "${python_test_environment_modifications}"
    )
    set_property(TEST ${test_name} PROPERTY LABELS "unit;python;${ARG_MODULE};${ARG_LABELS}")
    if(ARG_TIMEOUT)
        set_property(TEST ${test_name} ${isolated_tests} PROPERTY TIMEOUT "${ARG_TIMEOUT}")
    endif()
endfunction()

# Register test <NAME>, which checks that BINARY (a path or generator expression) exports exactly the SYMBOL_PREFIX
# functions listed in SYMBOLS_FILE, one per line.
function(isaacsim_add_exported_symbol_test)
    set(one_value_args NAME BINARY SYMBOLS_FILE SYMBOL_PREFIX)
    cmake_parse_arguments(ARG "" "${one_value_args}" "LABELS" ${ARGN})
    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "isaacsim_add_exported_symbol_test received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}")
    endif()
    foreach(required_arg NAME BINARY SYMBOLS_FILE SYMBOL_PREFIX)
        if(NOT ARG_${required_arg})
            message(FATAL_ERROR "isaacsim_add_exported_symbol_test requires ${required_arg}")
        endif()
    endforeach()
    add_test(NAME ${ARG_NAME}
        COMMAND ${CMAKE_COMMAND}
            "-DBINARY=${ARG_BINARY}"
            "-DSYMBOLS_FILE=${ARG_SYMBOLS_FILE}"
            "-DSYMBOL_PREFIX=${ARG_SYMBOL_PREFIX}"
            -P "${_ISAACSIM_CMAKE_HELPER_DIR}/CheckExportedSymbols.cmake"
    )
    set(labels abi ${ARG_LABELS})
    set_tests_properties(${ARG_NAME} PROPERTIES LABELS "${labels}")
endfunction()

function(_isaacsim_get_group_dependency_closure group_name output)
    get_property(group_dependencies GLOBAL PROPERTY "ISAACSIM_GROUP_${group_name}_DEPENDENCIES")
    set(closure)
    foreach(dependency IN LISTS group_dependencies)
        _isaacsim_get_group_dependency_closure("${dependency}" dependency_closure)
        list(APPEND closure ${dependency_closure})
    endforeach()
    list(APPEND closure "${group_name}")
    list(REMOVE_DUPLICATES closure)
    set(${output} "${closure}" PARENT_SCOPE)
endfunction()

function(_isaacsim_get_install_contract_python_imports package_group output)
    get_property(python_imports GLOBAL PROPERTY "ISAACSIM_GROUP_${package_group}_PYTHON_IMPORTS")
    list(REMOVE_DUPLICATES python_imports)
    set(contract_python_imports)
    foreach(python_import IN LISTS python_imports)
        get_property(requires_bindings GLOBAL PROPERTY
            "ISAACSIM_PYTHON_IMPORT_${python_import}_REQUIRES_BINDINGS"
        )
        if(requires_bindings AND NOT ISAACSIM_ENABLE_PYTHON_BINDINGS)
            continue()
        endif()
        list(APPEND contract_python_imports "${python_import}")
    endforeach()
    set(${output} "${contract_python_imports}" PARENT_SCOPE)
endfunction()

function(_isaacsim_generate_install_contract output_dir package_group)
    get_property(module_targets GLOBAL PROPERTY ISAACSIM_MODULE_TARGETS)
    file(MAKE_DIRECTORY "${output_dir}")
    get_property(package_targets GLOBAL PROPERTY "ISAACSIM_GROUP_${package_group}_TARGETS")
    set(INSTALL_CONTRACT_FIND_PACKAGES "")
    if(package_targets)
        set(INSTALL_CONTRACT_FIND_PACKAGES "find_package(${package_group} CONFIG REQUIRED)\n")
    endif()
    set(INSTALL_CONTRACT_TARGET_DECLARATIONS "")
    foreach(module_target IN LISTS module_targets)
        get_target_property(module_group ${module_target} ISAACSIM_GROUP_NAME)
        if(NOT module_group STREQUAL package_group)
            continue()
        endif()
        get_target_property(module_alias ${module_target} ISAACSIM_MODULE_ALIAS)
        get_target_property(c_headers ${module_target} ISAACSIM_PUBLIC_C_HEADERS)
        get_target_property(cpp_headers ${module_target} ISAACSIM_PUBLIC_CPP_HEADERS)
        if(c_headers)
            set(c_sources)
            set(header_index 0)
            foreach(header IN LISTS c_headers)
                math(EXPR header_index "${header_index} + 1")
                set(header_source "header-${module_target}-c-${header_index}.c")
                file(WRITE "${output_dir}/${header_source}" "#include <${header}>\n")
                list(APPEND c_sources "${header_source}")
            endforeach()
            set(consumer_target "isaacsim-consumer-c-${module_target}")
            string(APPEND INSTALL_CONTRACT_TARGET_DECLARATIONS
                "add_executable(${consumer_target} main.c ${c_sources})\n"
                "set_target_properties(${consumer_target} PROPERTIES\n"
                "    C_STANDARD 11\n"
                "    C_STANDARD_REQUIRED ON\n"
                "    C_EXTENSIONS OFF\n"
                ")\n"
                "target_link_libraries(${consumer_target} PRIVATE ${module_alias})\n"
                "if(ISAACSIM_INSTALL_CONTRACT_LOAD_LIBRARIES AND LINUX)\n"
                "    target_link_options(${consumer_target} PRIVATE \"LINKER:--no-as-needed\")\n"
                "endif()\n\n"
            )
        endif()
        if(cpp_headers)
            set(cpp_sources)
            set(header_index 0)
            foreach(header IN LISTS cpp_headers)
                if(header MATCHES "\\.tpp$" OR header MATCHES "(^|/)details/" OR header MATCHES "(^|/)nanobind/")
                    continue()
                endif()
                math(EXPR header_index "${header_index} + 1")
                set(header_source "header-${module_target}-cpp-${header_index}.cpp")
                file(WRITE "${output_dir}/${header_source}" "#include <${header}>\n")
                list(APPEND cpp_sources "${header_source}")
            endforeach()
            set(consumer_target "isaacsim-consumer-cpp-${module_target}")
            string(APPEND INSTALL_CONTRACT_TARGET_DECLARATIONS
                "add_executable(${consumer_target} main.cpp ${cpp_sources})\n"
                "target_compile_features(${consumer_target} PRIVATE cxx_std_17)\n"
                "set_target_properties(${consumer_target} PROPERTIES CXX_EXTENSIONS OFF)\n"
                "target_link_libraries(${consumer_target} PRIVATE ${module_alias})\n"
                "if(ISAACSIM_INSTALL_CONTRACT_LOAD_LIBRARIES AND LINUX)\n"
                "    target_link_options(${consumer_target} PRIVATE \"LINKER:--no-as-needed\")\n"
                "endif()\n\n"
            )
            get_target_property(consumer_definitions ${module_target} ISAACSIM_INSTALL_CONTRACT_CPP_DEFINITIONS)
            if(consumer_definitions)
                string(APPEND INSTALL_CONTRACT_TARGET_DECLARATIONS
                    "target_compile_definitions(${consumer_target} PRIVATE ${consumer_definitions})\n\n"
                )
            endif()
        endif()
        get_target_property(symbols_file ${module_target} ISAACSIM_PUBLIC_C_SYMBOLS_FILE)
        if(symbols_file)
            get_target_property(module_name ${module_target} ISAACSIM_MODULE_NAME)
            get_target_property(symbol_prefix ${module_target} ISAACSIM_PUBLIC_C_SYMBOL_PREFIX)
            get_target_property(module_source_dir ${module_target} SOURCE_DIR)
            isaacsim_add_exported_symbol_test(NAME "tests-abi-${module_target}"
                BINARY "$<TARGET_FILE:${module_target}>"
                SYMBOLS_FILE "${module_source_dir}/${symbols_file}"
                SYMBOL_PREFIX "${symbol_prefix}"
                LABELS "${module_name}"
            )
        endif()
    endforeach()

    configure_file(
        "${ISAACSIM_LIBRARIES_DIR}/testing/install_contract/CMakeLists.txt.in"
        "${output_dir}/CMakeLists.txt"
        @ONLY
    )
    configure_file("${ISAACSIM_LIBRARIES_DIR}/testing/install_contract/main.c.in" "${output_dir}/main.c" @ONLY)
    configure_file("${ISAACSIM_LIBRARIES_DIR}/testing/install_contract/main.cpp.in" "${output_dir}/main.cpp" @ONLY)

    _isaacsim_get_install_contract_python_imports("${package_group}" python_imports)
    set(INSTALL_CONTRACT_PYTHON_MODULES "")
    foreach(python_import IN LISTS python_imports)
        string(APPEND INSTALL_CONTRACT_PYTHON_MODULES "    \"${python_import}\",\n")
    endforeach()
    configure_file(
        "${ISAACSIM_LIBRARIES_DIR}/testing/install_contract/test_python.py.in"
        "${output_dir}/test_python.py"
        @ONLY
    )
endfunction()

# Per-program limit in source/libraries/testing/snippets/test_doc_snippets.py; each snippet CTest allows this much per
# program plus startup, so the runner, which also stops the processes a program started, always times out first.
set(_ISAACSIM_DOC_SNIPPET_TIMEOUT_SECONDS 600)

# Return the CTest resource locks that "# doc-snippet: locks=<name>,..." lines in the given programs request. The
# physics backend lock applies only where concurrent test processes are not validated.
function(_isaacsim_doc_snippet_locks output concurrent_processes_supported)
    set(locks)
    foreach(snippet IN LISTS ARGN)
        file(STRINGS "${snippet}" lock_lines REGEX "^# doc-snippet: locks=")
        foreach(lock_line IN LISTS lock_lines)
            string(REGEX REPLACE "^# doc-snippet: locks=(.*)$" "\\1" lock_names "${lock_line}")
            # The runner rejects other forms; strip a CRLF checkout's carriage return.
            string(STRIP "${lock_names}" lock_names)
            string(REPLACE "," ";" lock_names "${lock_names}")
            list(APPEND locks ${lock_names})
        endforeach()
    endforeach()
    _isaacsim_filter_snippet_locks(filtered "${concurrent_processes_supported}" ${locks})
    set(${output} "${filtered}" PARENT_SCOPE)
endfunction()

function(_isaacsim_filter_snippet_locks output concurrent_processes_supported)
    set(locks ${ARGN})
    list(REMOVE_DUPLICATES locks)
    if(concurrent_processes_supported)
        list(REMOVE_ITEM locks physics_backend)
    endif()
    set(${output} "${locks}" PARENT_SCOPE)
endfunction()

# Return the CTest timeout for a docs directory with the given number of snippet programs.
function(_isaacsim_doc_snippet_timeout output program_count)
    math(EXPR timeout "${program_count} * ${_ISAACSIM_DOC_SNIPPET_TIMEOUT_SECONDS} + 120")
    set(${output} "${timeout}" PARENT_SCOPE)
endfunction()

# Return the ENVIRONMENT_MODIFICATION entries that give a shared test the import paths of the Python unit tests: the
# staged packages, the native runtime, and the Python runtime and test dependencies.
function(_isaacsim_python_test_path output)
    isaacsim_get_python_stage_dir(python_stage_dir)
    set(environment_modifications)
    foreach(python_test_path IN ITEMS
            "${python_stage_dir}" "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}" "${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}"
            "${ISAACSIM_PYTHON_TEST_DEPS_DIR}")
        list(APPEND environment_modifications "PYTHONPATH=path_list_append:${python_test_path}")
    endforeach()
    set(${output} "${environment_modifications}" PARENT_SCOPE)
endfunction()

# Register tests-snippets-<test_name> when docs_dir has docs/snippets/*.py programs.
function(_isaacsim_add_doc_snippet_test docs_dir test_name environment_modifications)
    if(NOT docs_dir)
        return()
    endif()
    file(GLOB snippets CONFIGURE_DEPENDS LIST_DIRECTORIES FALSE "${docs_dir}/snippets/*.py")
    if(NOT snippets)
        return()
    endif()
    # Reconfigure when a snippet changes, because its lock lines are read here.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${snippets})
    list(LENGTH snippets program_count)
    _isaacsim_doc_snippet_locks(locks "${ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED}" ${snippets})
    _isaacsim_register_snippet_test("${test_name}" "${environment_modifications}"
        "ISAACSIM_DOC_SNIPPETS_DIR=${docs_dir}/snippets" "${program_count}" "${locks}"
    )
endfunction()

# Collect only the declared example groups and their input paths. Never run a guide during configuration.
function(_isaacsim_add_inline_snippet_test environment_modifications)
    # A standalone library source tree has no repository documentation tools.
    if(NOT IS_DIRECTORY "${ISAACSIM_REPO_ROOT}/tools/isaacsim_libraries/docs")
        return()
    endif()
    execute_process(
        COMMAND "${Python_EXECUTABLE}" -B -m tools.isaacsim_libraries.docs.inline_snippets
        WORKING_DIRECTORY "${ISAACSIM_REPO_ROOT}"
        OUTPUT_VARIABLE metadata
        COMMAND_ERROR_IS_FATAL ANY
    )
    _isaacsim_register_inline_snippet_test("${environment_modifications}" "${metadata}")
endfunction()

function(_isaacsim_register_inline_snippet_test environment_modifications metadata)
    string(JSON program_count GET "${metadata}" count)
    string(JSON inputs GET "${metadata}" inputs)
    string(JSON requested GET "${metadata}" locks)
    list(TRANSFORM inputs PREPEND "${ISAACSIM_REPO_ROOT}/")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        ${inputs}
        "${ISAACSIM_REPO_ROOT}/tools/isaacsim_libraries/docs/inline_snippets.py"
        "${ISAACSIM_REPO_ROOT}/tools/isaacsim_libraries/docs/page_code.py"
    )
    _isaacsim_filter_snippet_locks(locks "${ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED}" ${requested})
    _isaacsim_register_snippet_test(inline "${environment_modifications}"
        "ISAACSIM_DOC_SNIPPETS_INLINE=1" "${program_count}" "${locks}"
    )
    # The CI artifact relocation step rewrites paths beginning with the checkout root and a slash.
    set_property(TEST tests-snippets-inline PROPERTY WORKING_DIRECTORY "${ISAACSIM_REPO_ROOT}/source")
    set_property(TEST tests-snippets-inline APPEND PROPERTY ENVIRONMENT_MODIFICATION "ISAACSIM_DOC_SNIPPETS_DIR=unset:")
endfunction()

function(_isaacsim_register_snippet_test test_name environment_modifications selection program_count locks)
    set(ctest_name "tests-snippets-${test_name}")
    add_test(NAME ${ctest_name}
        COMMAND ${Python_EXECUTABLE} -m pytest "${ISAACSIM_LIBRARIES_DIR}/testing/snippets/test_doc_snippets.py"
            "--rootdir=${ISAACSIM_LIBRARIES_DIR}/testing/snippets"
            "--junitxml=${CMAKE_BINARY_DIR}/source-libraries-snippets-${test_name}.xml"
            "--junit-prefix=snippets.${test_name}"
            -p no:cacheprovider
            -v
    )
    _isaacsim_doc_snippet_timeout(timeout ${program_count})
    set_tests_properties(${ctest_name} PROPERTIES
        ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH=;${selection}"
        ENVIRONMENT_MODIFICATION "${environment_modifications}"
        LABELS "snippets;python"
        TIMEOUT ${timeout}
    )
    # Locks shared with the unit suites that use the same backend.
    if(locks)
        set_property(TEST ${ctest_name} PROPERTY RESOURCE_LOCK ${locks})
    endif()
endfunction()

# Register tests-snippets-<name> for each module or distribution docs directory with docs/snippets/*.py. Each test runs
# every snippet program in its own interpreter, with the same import paths as the Python unit tests. <name> is the
# module target, or the distribution name for distribution-level docs.
function(_isaacsim_add_doc_snippet_tests)
    # Snippets import the native bindings, as most Python unit suites do (REQUIRES_BINDINGS).
    if(NOT BUILD_TESTING OR NOT ISAACSIM_ENABLE_PYTHON_BINDINGS)
        return()
    endif()
    _isaacsim_python_test_path(environment_modifications)
    _isaacsim_add_inline_snippet_test("${environment_modifications}")
    get_property(group_names GLOBAL PROPERTY ISAACSIM_GROUP_NAMES)
    list(REMOVE_DUPLICATES group_names)
    foreach(group_name IN LISTS group_names)
        get_property(group_docs_dir GLOBAL PROPERTY "ISAACSIM_GROUP_${group_name}_DOCS_DIR")
        _isaacsim_add_doc_snippet_test("${group_docs_dir}" "${group_name}" "${environment_modifications}")
        get_property(module_names GLOBAL PROPERTY "ISAACSIM_GROUP_${group_name}_MODULES")
        list(REMOVE_DUPLICATES module_names)
        foreach(module_name IN LISTS module_names)
            string(MAKE_C_IDENTIFIER "${module_name}" module_key)
            get_property(module_docs_dir GLOBAL PROPERTY "ISAACSIM_MODULE_${module_key}_DOCS_DIR")
            isaacsim_get_module_names("${module_name}" module_target _alias _path _output_dir)
            _isaacsim_add_doc_snippet_test("${module_docs_dir}" "${module_target}" "${environment_modifications}")
        endforeach()
    endforeach()
endfunction()

# Register tests-context-contracts, which runs one scenario through every context type and phase, local and joined over
# gRPC, and holds each to the same IData and prim contract (testing/contracts). The arguments name the Python modules
# whose contexts it compares; a build that lacks any one of them skips it. Call after isaacsim_finalize_modules().
function(_isaacsim_add_context_contract_test)
    if(NOT BUILD_TESTING OR NOT ISAACSIM_ENABLE_PYTHON_BINDINGS)
        return()
    endif()
    foreach(module_name IN LISTS ARGN)
        isaacsim_get_module_names("${module_name}" module_target _alias _path _output_dir)
        if(NOT TARGET "stage-${module_target}-python-package")
            return()
        endif()
    endforeach()
    set(contracts_dir "${ISAACSIM_LIBRARIES_DIR}/testing/contracts")
    _isaacsim_python_test_path(environment_modifications)
    add_test(NAME tests-context-contracts
        COMMAND ${Python_EXECUTABLE} -m pytest "${contracts_dir}"
            "--rootdir=${contracts_dir}"
            "--junitxml=${CMAKE_BINARY_DIR}/source-libraries-context-contracts.xml"
            "--junit-prefix=contracts"
            -p no:cacheprovider
            -q
    )
    set_tests_properties(tests-context-contracts PROPERTIES
        ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH="
        ENVIRONMENT_MODIFICATION "${environment_modifications}"
        LABELS "contracts;python"
        TIMEOUT 120
    )
endfunction()
