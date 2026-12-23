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

cmake_minimum_required(VERSION 3.26...4.3)

set(ISAACSIM_LIBRARIES_DIR "${CMAKE_CURRENT_LIST_DIR}/../..")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimModuleCore.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimTesting.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")

if(TEST_CASE)
    if(TEST_CASE STREQUAL c)
        _isaacsim_validate_test_sources("isaacsim.test.module" c cpp "tests/c/Main.cpp")
    elseif(TEST_CASE STREQUAL cpp)
        _isaacsim_validate_test_sources("isaacsim.test.module" cpp cpp "tests/cpp/main.cpp")
    elseif(TEST_CASE STREQUAL undotted_module)
        isaacsim_get_module_names("isaacsimtestmodule" target alias path output_dir)
    else()
        message(FATAL_ERROR "Unknown test case: ${TEST_CASE}")
    endif()
    message(FATAL_ERROR "Negative test unexpectedly succeeded: ${TEST_CASE}")
endif()

isaacsim_test_expect_case_failure(c "must not provide Main.cpp")
isaacsim_test_expect_case_failure(cpp "must not provide Main.cpp")
isaacsim_test_expect_case_failure(undotted_module "Invalid lowercase dotted module name")

# The alias drops one leading isaacsim component, matched with a literal dot.
foreach(case IN ITEMS "isaacsimx.foo|isaacsim::isaacsimx-foo" "isaacsim.isaacsim.foo|isaacsim::isaacsim-foo")
    string(REPLACE "|" ";" case "${case}")
    list(GET case 0 module_name)
    list(GET case 1 expected_alias)
    isaacsim_get_module_names("${module_name}" target alias path output_dir)
    if(NOT alias STREQUAL expected_alias)
        message(FATAL_ERROR "${module_name} has alias ${alias}, not ${expected_alias}")
    endif()
endforeach()

# Dots in path and name patterns are literal, so short path components are ordinary names.
_isaacsim_validate_relative_path("Header" "isaacsim/io/Export.h")
_isaacsim_count_path_components("x/lib/./python" component_count)
if(NOT component_count EQUAL 3)
    message(FATAL_ERROR "Expected 3 install path components, got ${component_count}")
endif()

# Keep transient projects below a stable directory while parallel pytest scans the build root.
set(fixture_root "${CMAKE_CURRENT_BINARY_DIR}/cmake-testing-fixtures")
set(runtime_project_source "${fixture_root}/imported-runtime-source")
set(runtime_project_build "${fixture_root}/imported-runtime-build")
file(REMOVE_RECURSE "${runtime_project_source}" "${runtime_project_build}")
file(MAKE_DIRECTORY "${runtime_project_source}")
set(module_core "${CMAKE_CURRENT_LIST_DIR}/../IsaacSimModuleCore.cmake")
file(CONFIGURE
    OUTPUT "${runtime_project_source}/CMakeLists.txt"
    CONTENT [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(imported_runtime NONE)
include("@module_core@")
add_library(imported_root SHARED IMPORTED GLOBAL)
add_library(imported_dependency SHARED IMPORTED GLOBAL)
add_library(imported_leaf SHARED IMPORTED GLOBAL)
add_library(imported_interface INTERFACE IMPORTED GLOBAL)
add_library(non_imported INTERFACE)
set_target_properties(imported_root PROPERTIES
    INTERFACE_LINK_LIBRARIES
        "$<LINK_ONLY:imported_dependency>;$<TARGET_NAME_IF_EXISTS:imported_interface>;non_imported"
)
set_target_properties(imported_dependency PROPERTIES
    INTERFACE_LINK_LIBRARIES imported_leaf
)
set_target_properties(imported_interface PROPERTIES
    INTERFACE_LINK_LIBRARIES imported_leaf
)
isaacsim_collect_imported_runtime_targets(imported_runtime_targets imported_root)
if(NOT imported_runtime_targets STREQUAL "imported_root;imported_dependency;imported_leaf")
    message(FATAL_ERROR "Unexpected imported runtime target closure: ${imported_runtime_targets}")
endif()
]=]
    @ONLY
)
execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${runtime_project_source}" -B "${runtime_project_build}"
    COMMAND_ERROR_IS_FATAL ANY
)
file(REMOVE_RECURSE "${runtime_project_source}" "${runtime_project_build}")

# pytest-xdist workers: configure a fixture module and read back the generated pytest command, or, with
# EXPECT_FAILURE, require configuration to fail with that diagnostic.
function(configure_python_tests_fixture label)
    set(one_value_args WORKERS OVERRIDE SYSTEM_NAME SYSTEM_PROCESSOR EXPECT_FAILURE COMMAND PROCESSORS TESTFILE TIMEOUT
        STAGING)
    # ISOLATED is passed as ISOLATED_FILES; the fixture creates each of them that exists in EXISTING. COVERAGE
    # configures with stand-in Python coverage tools.
    cmake_parse_arguments(ARG "COVERAGE" "${one_value_args}" "ISOLATED;EXISTING" ${ARGN})
    set(fixture_source "${fixture_root}/python-tests-${label}-source")
    set(fixture_build "${fixture_root}/python-tests-${label}-build")
    file(REMOVE_RECURSE "${fixture_source}" "${fixture_build}")
    file(MAKE_DIRECTORY "${fixture_source}/tests/python")
    file(WRITE "${fixture_source}/tests/python/test_demo.py" "def test_demo():\n    pass\n")
    foreach(existing IN LISTS ARG_EXISTING)
        file(WRITE "${fixture_source}/tests/python/${existing}" "def test_isolated():\n    pass\n")
    endforeach()
    if(NOT ARG_SYSTEM_NAME)
        set(ARG_SYSTEM_NAME Linux)
    endif()
    if(NOT ARG_SYSTEM_PROCESSOR)
        set(ARG_SYSTEM_PROCESSOR x86_64)
    endif()
    if(DEFINED ARG_WORKERS)
        set(workers_argument "WORKERS ${ARG_WORKERS}")
    else()
        set(workers_argument "")
    endif()
    if(ARG_ISOLATED)
        string(APPEND workers_argument " ISOLATED_FILES ${ARG_ISOLATED}")
    endif()
    if(DEFINED ARG_TIMEOUT)
        string(APPEND workers_argument " TIMEOUT ${ARG_TIMEOUT}")
    endif()
    if(ARG_STAGING)
        string(APPEND workers_argument
            " REQUIRES_BINDINGS TEST_SUPPORT isaacsim.common.support TEST_DEPENDENCIES late-test-runtime")
    endif()
    file(WRITE "${fixture_source}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.26...4.3)
project(python_tests_fixture NONE)
enable_testing()
set(BUILD_TESTING ON)
set(ISAACSIM_ENABLE_PYTHON ON)
set(ISAACSIM_ENABLE_PYTHON_BINDINGS ON)
set(ISAACSIM_LIBRARIES_DIR \"${ISAACSIM_LIBRARIES_DIR}\")
set(ISAACSIM_MODULE_OUTPUT_ROOT \"\${CMAKE_BINARY_DIR}/modules\")
set(ISAACSIM_PYTHON_STAGE_DIR \"\${CMAKE_BINARY_DIR}/python\")
set(CMAKE_SYSTEM_NAME ${ARG_SYSTEM_NAME})
set(CMAKE_SYSTEM_PROCESSOR ${ARG_SYSTEM_PROCESSOR})
set(Python_EXECUTABLE \"${CMAKE_COMMAND}\")
include(\"${ISAACSIM_LIBRARIES_DIR}/cmake/IsaacSimModuleCore.cmake\")
add_custom_target(stage-isaacsim-common-demo-python-package)
set_target_properties(stage-isaacsim-common-demo-python-package PROPERTIES ISAACSIM_PYTHON_STAGE_STAMP dummy)
include(\"${ISAACSIM_LIBRARIES_DIR}/cmake/IsaacSimTesting.cmake\")
if(\"${ARG_STAGING}\" STREQUAL binding)
    add_custom_target(stage-isaacsim-common-demo-python)
endif()
isaacsim_add_python_tests(MODULE isaacsim.common.demo ${workers_argument})
if(NOT \"${ARG_STAGING}\" STREQUAL \"\")
    add_custom_target(stage-isaacsim-common-support-python-test-support)
    add_custom_target(late-test-runtime)
    get_property(stage_dependencies TARGET stage-isaacsim-common-demo-python-tests
        PROPERTY MANUALLY_ADDED_DEPENDENCIES)
    set(expected_dependencies stage-isaacsim-common-demo-python-package stage-isaacsim-common-demo-python-test-support
        stage-isaacsim-common-support-python-test-support late-test-runtime)
    if(\"${ARG_STAGING}\" STREQUAL binding)
        list(APPEND expected_dependencies stage-isaacsim-common-demo-python)
    endif()
    list(SORT expected_dependencies)
    list(SORT stage_dependencies)
    if(NOT stage_dependencies STREQUAL expected_dependencies)
        message(FATAL_ERROR \"Unexpected suite staging dependencies: \${stage_dependencies}\")
    endif()
    get_property(fixture_dependencies TARGET stage-isaacsim-common-demo-python-test-support
        PROPERTY MANUALLY_ADDED_DEPENDENCIES)
    if(fixture_dependencies)
        message(FATAL_ERROR \"Fixture staging depends on runtime targets: \${fixture_dependencies}\")
    endif()
endif()
")
    set(configure_arguments -S "${fixture_source}" -B "${fixture_build}")
    if(DEFINED ARG_OVERRIDE)
        list(APPEND configure_arguments "-DISAACSIM_PYTEST_WORKERS=${ARG_OVERRIDE}")
    endif()
    if(ARG_COVERAGE)
        set(coverage_tools "${fixture_root}/python-tests-${label}-coverage")
        file(WRITE "${coverage_tools}/coverage/__init__.py" "")
        file(WRITE "${coverage_tools}/coverage.rc" "")
        list(APPEND configure_arguments "-DISAACSIM_PYTHON_COVERAGE_DIR=${coverage_tools}")
    endif()
    if(DEFINED ARG_EXPECT_FAILURE)
        isaacsim_test_expect_failure("${label}" "${ARG_EXPECT_FAILURE}"
            COMMAND "${CMAKE_COMMAND}" ${configure_arguments})
    else()
        execute_process(COMMAND "${CMAKE_COMMAND}" ${configure_arguments} COMMAND_ERROR_IS_FATAL ANY)
        file(READ "${fixture_build}/CTestTestfile.cmake" testfile)
        string(REGEX MATCH "add_test\\([^\n]*" command "${testfile}")
        if(ARG_COMMAND)
            set(${ARG_COMMAND} "${command}" PARENT_SCOPE)
        endif()
        if(ARG_TESTFILE)
            set(${ARG_TESTFILE} "${testfile}" PARENT_SCOPE)
        endif()
        if(NOT command MATCHES "--confcutdir=")
            message(FATAL_ERROR "${label}: pytest must not collect above its staged test directory:\n${command}")
        endif()
        if(ARG_PROCESSORS AND testfile MATCHES "PROCESSORS \"([0-9]+)\"")
            set(${ARG_PROCESSORS} "${CMAKE_MATCH_1}" PARENT_SCOPE)
        elseif(ARG_PROCESSORS)
            set(${ARG_PROCESSORS} "" PARENT_SCOPE)
        endif()
    endif()
    file(REMOVE_RECURSE "${fixture_source}" "${fixture_build}" "${fixture_root}/python-tests-${label}-coverage")
endfunction()

function(expect_workers label expected_workers)
    configure_python_tests_fixture(${label} ${ARGN} COMMAND command PROCESSORS processors)
    if(expected_workers STREQUAL "serial")
        if(command MATCHES "\"-n\"" OR command MATCHES "--dist" OR NOT processors STREQUAL "")
            message(FATAL_ERROR "${label}: expected a serial pytest run, got:\n${command} (PROCESSORS=${processors})")
        endif()
    else()
        if(NOT command MATCHES "\"-n\" \"${expected_workers}\" \"--dist\" \"loadgroup\"")
            message(FATAL_ERROR "${label}: expected -n ${expected_workers} --dist loadgroup, got:\n${command}")
        endif()
        if(NOT processors STREQUAL expected_workers)
            message(FATAL_ERROR "${label}: expected PROCESSORS ${expected_workers}, got '${processors}'")
        endif()
    endif()
endfunction()

function(expect_workers_rejected label message_pattern)
    configure_python_tests_fixture(${label} ${ARGN} EXPECT_FAILURE "${message_pattern}")
endfunction()

expect_workers(workers-module-default 4 WORKERS 4)
expect_workers(workers-not-opted-in serial)
expect_workers(workers-one-is-serial serial WORKERS 1)
expect_workers(workers-override-replaces 2 WORKERS 4 OVERRIDE 2)
expect_workers(workers-override-zero-disables serial WORKERS 4 OVERRIDE 0)
expect_workers(workers-empty-override-keeps-default 4 WORKERS 4 OVERRIDE "")
expect_workers(workers-override-skips-modules-that-did-not-opt-in serial OVERRIDE 3)
expect_workers(workers-ignored-on-windows serial WORKERS 4 SYSTEM_NAME Windows SYSTEM_PROCESSOR AMD64)
expect_workers(workers-ignored-on-aarch64 serial WORKERS 4 SYSTEM_PROCESSOR aarch64)
expect_workers_rejected(workers-zero "WORKERS must be a positive integer" WORKERS 0)
expect_workers_rejected(workers-text "WORKERS must be a positive integer" WORKERS abc)
expect_workers_rejected(workers-too-large "WORKERS must be a positive integer" WORKERS 1000)
set(override_message "ISAACSIM_PYTEST_WORKERS must be empty or an integer")
expect_workers_rejected(workers-override-negative "${override_message}" WORKERS 4 OVERRIDE -1)
expect_workers_rejected(workers-override-text "${override_message}" WORKERS 4 OVERRIDE abc)

configure_python_tests_fixture(staging-with-binding STAGING binding TESTFILE testfile)
if(NOT testfile MATCHES "PYTHONPATH=path_list_append:[^;\"]*/python-tests/isaacsim/common/support/tests")
    message(FATAL_ERROR "TEST_SUPPORT did not add the fixture directory to the test environment")
endif()
configure_python_tests_fixture(staging-pure-python STAGING pure-python)

# A suite's fixtures stage without staging its package, and deleting a test restages them so a copied stage cannot
# keep the deleted file.
set(restage_source "${fixture_root}/python-tests-restage-source")
set(restage_build "${fixture_root}/python-tests-restage-build")
file(REMOVE_RECURSE "${restage_source}" "${restage_build}")
file(WRITE "${restage_source}/tests/python/test_kept.py" "def test_kept():\n    pass\n")
file(WRITE "${restage_source}/tests/python/test_deleted.py" "def test_deleted():\n    pass\n")
file(WRITE "${restage_source}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.26...4.3)
project(python_tests_restage NONE)
enable_testing()
set(BUILD_TESTING ON)
set(ISAACSIM_ENABLE_PYTHON ON)
set(ISAACSIM_LIBRARIES_DIR \"${ISAACSIM_LIBRARIES_DIR}\")
set(ISAACSIM_MODULE_OUTPUT_ROOT \"\${CMAKE_BINARY_DIR}/modules\")
set(ISAACSIM_PYTHON_STAGE_DIR \"\${CMAKE_BINARY_DIR}/python\")
set(Python_EXECUTABLE \"${CMAKE_COMMAND}\")
include(\"${ISAACSIM_LIBRARIES_DIR}/cmake/IsaacSimModuleCore.cmake\")
set(_ISAACSIM_CMAKE_HELPER_DIR \"${ISAACSIM_LIBRARIES_DIR}/cmake\")
add_custom_target(stage-isaacsim-common-demo-python-package
    COMMAND \"\${CMAKE_COMMAND}\" -E touch \"\${CMAKE_BINARY_DIR}/package-staged\")
set_target_properties(stage-isaacsim-common-demo-python-package PROPERTIES
    ISAACSIM_PYTHON_STAGE_STAMP \"\${CMAKE_BINARY_DIR}/package.stamp\")
include(\"${ISAACSIM_LIBRARIES_DIR}/cmake/IsaacSimTesting.cmake\")
isaacsim_add_python_tests(MODULE isaacsim.common.demo)
")
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${restage_source}" -B "${restage_build}" -G Ninja
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
function(build_restage_fixture timestamp_variable)
    execute_process(COMMAND "${CMAKE_COMMAND}" --build "${restage_build}"
        --target stage-isaacsim-common-demo-python-test-support COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
    file(GLOB_RECURSE stamp "${restage_build}/modules/*/python-tests-stage.stamp")
    if(NOT stamp)
        message(FATAL_ERROR "The fixture tests were not staged")
    endif()
    file(TIMESTAMP "${stamp}" timestamp "%s%f" UTC)
    set(${timestamp_variable} "${timestamp}" PARENT_SCOPE)
endfunction()
build_restage_fixture(first_stage)
if(EXISTS "${restage_build}/package-staged")
    message(FATAL_ERROR "Staging the suite's fixtures also staged its package")
endif()
file(REMOVE "${restage_source}/tests/python/test_deleted.py")
build_restage_fixture(second_stage)
if(first_stage STREQUAL second_stage)
    message(FATAL_ERROR "Deleting a test did not restage the suite's tests")
endif()
# Multi-config generators put $<CONFIG> in module output paths, which the configure-time manifest must not use.
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${restage_source}" -B "${restage_build}-multi-config"
    -G "Ninja Multi-Config" COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
file(REMOVE_RECURSE "${restage_source}" "${restage_build}" "${restage_build}-multi-config")

# ISOLATED_FILES: each file runs as its own test, with the suite's staging, environment, coverage and timeout, and the
# suite skips it. Isolated tests run one pytest process without WORKERS, and run serially where concurrent test
# processes are not validated.
function(expect_isolated label run_serial)
    configure_python_tests_fixture(${label} ISOLATED test_backend.py test_other_backend.py
        EXISTING test_backend.py test_other_backend.py TIMEOUT 77 WORKERS 4 COVERAGE ${ARGN} TESTFILE testfile)
    string(REGEX MATCH "add_test\\(\\[=\\[tests-python-isaacsim-common-demo\\]=\\][^\n]*" suite "${testfile}")
    if(NOT run_serial AND NOT suite MATCHES "\"-n\" \"4\"")
        message(FATAL_ERROR "${label}: the suite must run its workers:\n${suite}")
    endif()
    foreach(name IN ITEMS backend other_backend)
        if(NOT suite MATCHES "--ignore=[^\"]*/python-tests/isaacsim/common/demo/tests/test_${name}\\.py")
            message(FATAL_ERROR "${label}: the suite must skip test_${name}.py:\n${suite}")
        endif()
        set(isolated_test "tests-python-isaacsim-common-demo-${name}")
        string(REGEX MATCH "add_test\\(\\[=\\[${isolated_test}\\]=\\][^\n]*" command "${testfile}")
        if(NOT command MATCHES "/tests/test_${name}\\.py\" " OR NOT command MATCHES "--confcutdir=")
            message(FATAL_ERROR "${label}: ${isolated_test} must run only test_${name}.py:\n${command}")
        endif()
        if(command MATCHES "\"-n\"" OR command MATCHES "--dist")
            message(FATAL_ERROR "${label}: ${isolated_test} must not start pytest workers:\n${command}")
        endif()
        string(REGEX MATCH "set_tests_properties\\(\\[=\\[${isolated_test}\\]=\\][^\n]*" properties "${testfile}")
        if(NOT properties MATCHES "TIMEOUT \"77\"" OR NOT properties MATCHES "WORKING_DIRECTORY"
           OR NOT properties MATCHES "LABELS \"unit;python;isaacsim.common.demo;${name}")
            message(FATAL_ERROR "${label}: ${isolated_test} lacks the suite's properties:\n${properties}")
        endif()
        if(NOT properties MATCHES "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH=;ISAACSIM_TEST_RESOURCE_ROOT=[^;]*;ISAACSIM_TEST_MODULE_SOURCE_DIR=[^;]+;COVERAGE_PROCESS_START=[^\"]*/coverage\\.rc\""
           OR NOT properties MATCHES "PYTHONPATH=path_list_append:[^;\"]*/python-tests-${label}-coverage[;\"]")
            message(FATAL_ERROR "${label}: ${isolated_test} lacks the suite's environment or coverage:\n${properties}")
        endif()
        if(properties MATCHES "PROCESSORS")
            message(FATAL_ERROR "${label}: ${isolated_test} must not reserve the suite's worker slots:\n${properties}")
        endif()
        if(run_serial AND NOT properties MATCHES "RUN_SERIAL \"TRUE\"")
            message(FATAL_ERROR "${label}: ${isolated_test} must run serially:\n${properties}")
        elseif(NOT run_serial AND properties MATCHES "RUN_SERIAL")
            message(FATAL_ERROR "${label}: ${isolated_test} must keep concurrent scheduling:\n${properties}")
        endif()
    endforeach()
endfunction()

expect_isolated(isolated-linux FALSE)
expect_isolated(isolated-aarch64 TRUE SYSTEM_PROCESSOR aarch64)
expect_isolated(isolated-windows TRUE SYSTEM_NAME Windows SYSTEM_PROCESSOR AMD64)
configure_python_tests_fixture(isolated-not-a-test-file ISOLATED backend.py EXISTING backend.py
    EXPECT_FAILURE "ISOLATED_FILES entry backend.py is not a test_<name>.py file name")
configure_python_tests_fixture(isolated-missing ISOLATED test_missing.py
    EXPECT_FAILURE "ISOLATED_FILES entry test_missing.py is not in tests/python")
configure_python_tests_fixture(isolated-duplicate ISOLATED test_backend.py test_backend.py EXISTING test_backend.py
    EXPECT_FAILURE "ISOLATED_FILES lists test_backend.py more than once")

# Documentation snippet programs request CTest resource locks with exact "# doc-snippet: locks=" lines.
set(snippet_root "${fixture_root}/doc-snippets")
file(REMOVE_RECURSE "${snippet_root}")
file(MAKE_DIRECTORY "${snippet_root}")
file(WRITE "${snippet_root}/render.py"
    "\"\"\"Render.\"\"\"\n# doc-snippet: requires=cuda\n# doc-snippet: locks=ovrtx_renderer\n")
file(WRITE "${snippet_root}/physics.py" "# doc-snippet: locks=physics_backend,ovrtx_renderer\r\nprint(1)\r\n")
file(WRITE "${snippet_root}/indented.py"
    "    # doc-snippet: locks=ignored_lock\nx = '# doc-snippet: locks=also_ignored'\n")
file(WRITE "${snippet_root}/plain.py" "print(1)\n")
set(snippet_programs
    "${snippet_root}/render.py" "${snippet_root}/physics.py" "${snippet_root}/indented.py" "${snippet_root}/plain.py"
)
_isaacsim_doc_snippet_locks(serialized_locks FALSE ${snippet_programs})
if(NOT serialized_locks STREQUAL "ovrtx_renderer;physics_backend")
    message(FATAL_ERROR "Snippet locks without validated concurrency: '${serialized_locks}'")
endif()
_isaacsim_doc_snippet_locks(concurrent_locks TRUE ${snippet_programs})
if(NOT concurrent_locks STREQUAL "ovrtx_renderer")
    message(FATAL_ERROR "Snippet locks with validated concurrency: '${concurrent_locks}'")
endif()
_isaacsim_doc_snippet_locks(no_locks TRUE "${snippet_root}/plain.py")
if(no_locks)
    message(FATAL_ERROR "A program without lock lines requested locks: '${no_locks}'")
endif()
_isaacsim_doc_snippet_timeout(snippet_timeout 3)
math(EXPR expected_snippet_timeout "3 * ${_ISAACSIM_DOC_SNIPPET_TIMEOUT_SECONDS} + 120")
if(NOT snippet_timeout EQUAL expected_snippet_timeout)
    message(FATAL_ERROR "Snippet CTest timeout ${snippet_timeout} is not ${expected_snippet_timeout}")
endif()
file(STRINGS "${ISAACSIM_LIBRARIES_DIR}/testing/snippets/test_doc_snippets.py" runner_timeout
    REGEX "^TIMEOUT_SECONDS = ")
if(NOT runner_timeout STREQUAL "TIMEOUT_SECONDS = ${_ISAACSIM_DOC_SNIPPET_TIMEOUT_SECONDS}")
    message(FATAL_ERROR "The snippet runner limit '${runner_timeout}' differs from the CMake per-program limit")
endif()
# A group of displayed steps counts as one program. Include both the page and its nested inputs.
file(CONFIGURE
    OUTPUT "${snippet_root}/CMakeLists.txt"
    CONTENT [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(inline_snippets NONE)
enable_testing()
set(ISAACSIM_LIBRARIES_DIR "@ISAACSIM_LIBRARIES_DIR@")
set(ISAACSIM_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(Python_EXECUTABLE "${CMAKE_COMMAND}")
include("${ISAACSIM_LIBRARIES_DIR}/cmake/IsaacSimTesting.cmake")
set(ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED FALSE)
# An independent library source tree has no repository documentation tools.
_isaacsim_add_inline_snippet_test("")
if(TEST tests-snippets-inline)
    message(FATAL_ERROR "Registered inline pages without the documentation tools")
endif()
set(metadata [[{"count":2,"locks":"physics_backend;ovrtx_renderer","inputs":"guide.rst;included.py"}]])
_isaacsim_register_inline_snippet_test("" "${metadata}")
get_property(workdir TEST tests-snippets-inline PROPERTY WORKING_DIRECTORY)
if(NOT workdir STREQUAL "${ISAACSIM_REPO_ROOT}/source")
    message(FATAL_ERROR "CTest needs a relocatable subdirectory, got ${workdir}")
endif()
get_property(locks TEST tests-snippets-inline PROPERTY RESOURCE_LOCK)
get_property(timeout TEST tests-snippets-inline PROPERTY TIMEOUT)
get_property(inputs DIRECTORY PROPERTY CMAKE_CONFIGURE_DEPENDS)
_isaacsim_doc_snippet_timeout(expected 2)
if(NOT locks STREQUAL "physics_backend;ovrtx_renderer" OR NOT timeout EQUAL expected
        OR NOT "${ISAACSIM_REPO_ROOT}/guide.rst" IN_LIST inputs OR NOT "${ISAACSIM_REPO_ROOT}/included.py" IN_LIST inputs)
    message(FATAL_ERROR "Unexpected inline test properties: ${locks}, ${timeout}, ${inputs}")
endif()
]=]
    @ONLY
)
execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${snippet_root}" -B "${snippet_root}/build"
    COMMAND_ERROR_IS_FATAL ANY
)
file(REMOVE_RECURSE "${snippet_root}")

# OpenGL's native, journal-wrapper and Python suites all create GL contexts. (The Vulkan instance placement test runs
# the native executable against Vulkan's provider, so OpenGL's policy does not cover it.)
# Exercise the module's scheduling policy without requiring a Windows compiler or GPU.
function(expect_opengl_test_scheduling label windows python)
    set(fixture_source "${fixture_root}/opengl-${label}-source")
    set(fixture_build "${fixture_root}/opengl-${label}-build")
    file(REMOVE_RECURSE "${fixture_source}" "${fixture_build}")
    file(MAKE_DIRECTORY "${fixture_source}")
    set(opengl_test_scheduling "${ISAACSIM_LIBRARIES_DIR}/isaacsim/rendering/lite/gl/tests/TestScheduling.cmake")
    file(CONFIGURE
        OUTPUT "${fixture_source}/CMakeLists.txt"
        CONTENT [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(opengl_test_scheduling NONE)
enable_testing()
set(WIN32 @windows@)
set(rendering_tests
    tests-isaacsim-rendering-lite-gl
    tests-isaacsim-rendering-lite-gl-camera-journal
    tests-isaacsim-rendering-lite-gl-sparse-journal
)
if(@python@)
    list(APPEND rendering_tests tests-python-isaacsim-rendering-lite-gl)
endif()
foreach(test_name IN LISTS rendering_tests)
    add_test(NAME ${test_name} COMMAND "${CMAKE_COMMAND}" -E true)
endforeach()
add_test(NAME tests-abi-isaacsim-rendering-lite-gl-provider COMMAND "${CMAKE_COMMAND}" -E true)
include("@opengl_test_scheduling@")
foreach(test_name IN LISTS rendering_tests)
    get_property(run_serial TEST ${test_name} PROPERTY RUN_SERIAL)
    if(@windows@ AND NOT run_serial)
        message(FATAL_ERROR "${test_name} must run exclusively on Windows")
    elseif(NOT @windows@ AND run_serial)
        message(FATAL_ERROR "${test_name} must retain concurrent scheduling outside Windows")
    endif()
endforeach()
get_property(abi_run_serial TEST tests-abi-isaacsim-rendering-lite-gl-provider PROPERTY RUN_SERIAL)
if(abi_run_serial)
    message(FATAL_ERROR "The ABI-only test must not require exclusive graphics access")
endif()
]=]
        @ONLY
    )
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -S "${fixture_source}" -B "${fixture_build}"
        COMMAND_ERROR_IS_FATAL ANY
    )
    file(REMOVE_RECURSE "${fixture_source}" "${fixture_build}")
endfunction()

expect_opengl_test_scheduling(windows-bindings TRUE TRUE)
expect_opengl_test_scheduling(windows-native-only TRUE FALSE)
expect_opengl_test_scheduling(linux-bindings FALSE TRUE)
expect_opengl_test_scheduling(linux-native-only FALSE FALSE)

file(REMOVE_RECURSE "${fixture_root}")
