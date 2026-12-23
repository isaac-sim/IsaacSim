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

# Argument validation of the module helpers; the bundled-header, bundled-schema, and Python stage-target contracts; and
# the native test helpers' RESOURCE_DIR timing and exported-symbol test labels.

cmake_minimum_required(VERSION 3.26...4.3)

set(ISAACSIM_LIBRARIES_DIR "${CMAKE_CURRENT_LIST_DIR}/../..")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimModuleCore.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimTesting.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimNanobind.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimOpenUsd.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")

if(TEST_CASE)
    if(TEST_CASE STREQUAL "openusd_arguments")
        isaacsim_import_openusd(OFF)
    elseif(TEST_CASE STREQUAL "nanobind_sources")
        isaacsim_add_nanobind(MODULE isaacsim.test.module SOURCE bindings/python/Bindings.cpp)
    elseif(TEST_CASE STREQUAL "c_tests_bindings_option")
        isaacsim_add_c_tests(MODULE isaacsim.test.module REQUIRES_NO_BINDINGS SOURCES tests/c/Test.cpp)
    elseif(TEST_CASE STREQUAL "runtime_directory_python_shared")
        isaacsim_add_runtime_directory(MODULE isaacsim.test.module SOURCE data DESTINATION data WINDOWS_PYTHON_SHARED)
    elseif(TEST_CASE STREQUAL "bundled_headers_unknown")
        isaacsim_add_bundled_headers(MODULE isaacsim.test.module DIRECTORY fmt REQUIRED_HEADER format.h
            LICENSE fmt-LICENSE.txt SYSTEM)
    elseif(TEST_CASE STREQUAL "bundled_headers_license")
        isaacsim_add_bundled_headers(MODULE isaacsim.test.module DIRECTORY fmt REQUIRED_HEADER format.h)
    elseif(TEST_CASE STREQUAL "exported_symbols_unknown")
        isaacsim_add_exported_symbol_test(NAME tests-abi-demo BINARY demo.so SYMBOLS_FILE demo.txt
            SYMBOL_PREFIX demo_ PREFIX demo_)
    elseif(TEST_CASE STREQUAL "exported_symbols_prefix")
        isaacsim_add_exported_symbol_test(NAME tests-abi-demo BINARY demo.so SYMBOLS_FILE demo.txt)
    elseif(TEST_CASE STREQUAL "bundled_headers_nested")
        isaacsim_add_bundled_headers(MODULE isaacsim.test.module DIRECTORY fmt/core REQUIRED_HEADER format.h
            LICENSE fmt-LICENSE.txt)
    elseif(TEST_CASE STREQUAL "bundled_headers_dot")
        isaacsim_add_bundled_headers(MODULE isaacsim.test.module DIRECTORY . REQUIRED_HEADER format.h
            LICENSE fmt-LICENSE.txt)
    elseif(TEST_CASE STREQUAL "bundled_headers_dotdot")
        isaacsim_add_bundled_headers(MODULE isaacsim.test.module DIRECTORY .. REQUIRED_HEADER format.h
            LICENSE fmt-LICENSE.txt)
    elseif(TEST_CASE STREQUAL "schema_directories_unknown")
        isaacsim_add_bundled_schema_directories(isaacsim.test.module OVSTAGE)
    elseif(TEST_CASE STREQUAL "python_stage_unregistered")
        isaacsim_get_python_stage_target(isaacsim.test.module stage_target stage_stamp)
    else()
        message(FATAL_ERROR "Unknown test case: ${TEST_CASE}")
    endif()
    message(FATAL_ERROR "Negative test unexpectedly succeeded: ${TEST_CASE}")
endif()

isaacsim_test_expect_case_failure(openusd_arguments "isaacsim_import_openusd takes no arguments: OFF")
isaacsim_test_expect_case_failure(nanobind_sources "isaacsim_add_nanobind received unknown arguments: SOURCE")
isaacsim_test_expect_case_failure(c_tests_bindings_option
    "isaacsim_add_c_tests received unknown arguments: REQUIRES_NO_BINDINGS")
isaacsim_test_expect_case_failure(runtime_directory_python_shared
    "isaacsim_add_runtime_directory received unknown arguments: WINDOWS_PYTHON_SHARED")
isaacsim_test_expect_case_failure(bundled_headers_unknown
    "isaacsim_add_bundled_headers received unknown arguments: SYSTEM")
isaacsim_test_expect_case_failure(bundled_headers_license "isaacsim_add_bundled_headers requires LICENSE")
isaacsim_test_expect_case_failure(exported_symbols_unknown
    "isaacsim_add_exported_symbol_test received unknown arguments: PREFIX;demo_")
isaacsim_test_expect_case_failure(exported_symbols_prefix "isaacsim_add_exported_symbol_test requires SYMBOL_PREFIX")
isaacsim_test_expect_case_failure(bundled_headers_nested
    "isaacsim_add_bundled_headers DIRECTORY must be one directory name: fmt/core")
isaacsim_test_expect_case_failure(bundled_headers_dot
    "isaacsim_add_bundled_headers DIRECTORY must be one directory name: \\.")
isaacsim_test_expect_case_failure(bundled_headers_dotdot
    "isaacsim_add_bundled_headers DIRECTORY must be one directory name: \\.\\.")
isaacsim_test_expect_case_failure(schema_directories_unknown
    "isaacsim_add_bundled_schema_directories received unknown arguments: OVSTAGE")
isaacsim_test_expect_case_failure(python_stage_unregistered
    "isaacsim_get_python_stage_target: isaacsim.test.module is not a registered Python module")

# The bundled schemas register the same runtime directories for every module, and OVSTAGE_SCHEMAS adds OVStage's own.
function(isaacsim_add_runtime_directory)
    cmake_parse_arguments(ARG "WINDOWS_BESIDE_MODULE" "MODULE;SOURCE;DESTINATION" "DEPENDS" ${ARGN})
    string(JOIN "," depends ${ARG_DEPENDS})
    set_property(GLOBAL APPEND PROPERTY DEMO_RUNTIME_DIRECTORIES
        "${ARG_MODULE}|${ARG_SOURCE}|${ARG_DESTINATION}|${ARG_WINDOWS_BESIDE_MODULE}|${depends}")
endfunction()
set(ISAACSIM_NATIVE_RUNTIME_DEPS_DIR deps)
set(ISAACSIM_OVRTX_SCHEMA_DIR ovrtx)
set(ISAACSIM_OVSTAGE_SCHEMA_DIR ovstage)
foreach(schema IN ITEMS PHYSICS_SENSOR SENSOR_PUBLICATION)
    set(ISAACSIM_${schema}_SCHEMA_DIR "${schema}")
    set(ISAACSIM_${schema}_SCHEMA_TARGET "${schema}-target")
endforeach()
isaacsim_add_bundled_schema_directories(isaacsim.test.plain)
isaacsim_add_bundled_schema_directories(isaacsim.test.ovstage OVSTAGE_SCHEMAS)
get_property(runtime_directories GLOBAL PROPERTY DEMO_RUNTIME_DIRECTORIES)
set(expected_runtime_directories)
foreach(module IN ITEMS plain ovstage)
    list(APPEND expected_runtime_directories
        "isaacsim.test.${module}|deps/physx_usd_schemas|third-party-schemas/physx_usd_schemas|TRUE|"
        "isaacsim.test.${module}|deps/newton_usd_schemas|third-party-schemas/newton_usd_schemas|TRUE|"
        "isaacsim.test.${module}|ovrtx|third-party-schemas/ovrtx_schemas|TRUE|"
    )
    foreach(schema IN ITEMS PHYSICS_SENSOR SENSOR_PUBLICATION)
        string(TOLOWER "${schema}_schema" schema_name)
        list(APPEND expected_runtime_directories "isaacsim.test.${module}|${schema}|third-party-schemas/${schema_name}|\
TRUE|${schema}-target,${schema}/generatedSchema.usda,${schema}/plugInfo.json")
    endforeach()
endforeach()
list(APPEND expected_runtime_directories "isaacsim.test.ovstage|ovstage|ovstage-schemas|TRUE|")
if(NOT "${runtime_directories}" STREQUAL "${expected_runtime_directories}")
    string(REPLACE ";" "\n" runtime_directories "${runtime_directories}")
    string(REPLACE ";" "\n" expected_runtime_directories "${expected_runtime_directories}")
    message(FATAL_ERROR
        "Unexpected bundled schema directories:\n${runtime_directories}\nExpected:\n${expected_runtime_directories}")
endif()

# Keep transient projects below a stable directory while parallel pytest scans the build root.
set(fixture_root "${CMAKE_CURRENT_BINARY_DIR}/cmake-module-helper-fixtures")
file(REMOVE_RECURSE "${fixture_root}")

# Instrumentation finds the pinned collector SDK when included, so it runs in a fixture project with a stand-in SDK.
set(instrumentation_source "${fixture_root}/instrumentation-source")
file(WRITE "${fixture_root}/deps/ovperf_collector/sdk/lib/cmake/ovperf_collector/ovperf_collectorConfig.cmake" "")
file(WRITE "${instrumentation_source}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.26...4.3)
project(instrumentation_fixture NONE)
set(ISAACSIM_NATIVE_RUNTIME_DEPS_DIR \"${fixture_root}/deps\")
include(\"${CMAKE_CURRENT_LIST_DIR}/../IsaacSimInstrumentation.cmake\")
isaacsim_add_instrumentation(MODULE isaacsim.test.module RUNTIME_OWNER isaacsim_test OWNER isaacsim_test)
")
isaacsim_test_expect_failure(instrumentation_unknown
    "isaacsim_add_instrumentation received unknown arguments: OWNER;isaacsim_test"
    COMMAND "${CMAKE_COMMAND}" -S "${instrumentation_source}" -B "${fixture_root}/instrumentation-build"
)

# isaacsim_add_shared_runtime_import names the resolved library file and derives the loader's SONAME from it. On
# Windows it pairs the import library with the first named DLL in the native dependency root's bin directory; the
# fixture selects that branch on any host by setting WIN32.
set(runtime_import_source "${fixture_root}/runtime-import-source")
file(WRITE "${runtime_import_source}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.26...4.3)
project(runtime_import_fixture NONE)
include(GNUInstallDirs)
set(ISAACSIM_LIBRARIES_DIR \"${ISAACSIM_LIBRARIES_DIR}\")
include(\"${CMAKE_CURRENT_LIST_DIR}/../IsaacSimModuleCore.cmake\")
if(TEST_CASE STREQUAL \"missing_library\")
    isaacsim_add_shared_runtime_import(demo-runtime WINDOWS_NAMES demo.dll)
elseif(TEST_CASE STREQUAL \"unknown_argument\")
    isaacsim_add_shared_runtime_import(demo-runtime LIBRARY \"${fixture_root}/lib/libdemo.so\" SONAME libdemo.so.16)
elseif(TEST_CASE MATCHES \"^windows\")
    set(WIN32 TRUE)
    set(ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT \"${fixture_root}/windows\")
    if(TEST_CASE STREQUAL \"windows_missing_names\")
        isaacsim_add_shared_runtime_import(demo-runtime LIBRARY \"${fixture_root}/windows/lib/demo.lib\")
    elseif(TEST_CASE STREQUAL \"windows_missing_dll\")
        isaacsim_add_shared_runtime_import(demo-runtime LIBRARY \"${fixture_root}/windows/lib/demo.lib\"
            WINDOWS_NAMES missing.dll)
    endif()
    # A caller's normal or cache variable named like the search result, under the name the helper once used or
    # under the helper's own name, must not replace the search.
    set(runtime_dll \"${fixture_root}/windows/bin/stale.dll\" CACHE FILEPATH \"\")
    set(runtime_dll \"${fixture_root}/windows/bin/stale.dll\")
    set(_isaacsim_runtime_dll_demo-runtime \"${fixture_root}/windows/bin/stale.dll\")
    isaacsim_add_shared_runtime_import(demo-runtime LIBRARY \"${fixture_root}/windows/lib/demo.lib\"
        WINDOWS_NAMES missing.dll demo.dll)
    get_target_property(location demo-runtime IMPORTED_LOCATION)
    get_target_property(implib demo-runtime IMPORTED_IMPLIB)
    if(NOT location STREQUAL \"${fixture_root}/windows/bin/demo.dll\"
       OR NOT implib STREQUAL \"${fixture_root}/windows/lib/demo.lib\")
        message(FATAL_ERROR \"Unexpected Windows shared runtime import: \${location} \${implib}\")
    endif()
    return()
endif()
isaacsim_add_shared_runtime_import(demo-runtime LIBRARY \"${fixture_root}/lib/libdemo.so\" WINDOWS_NAMES demo.dll)
get_target_property(location demo-runtime IMPORTED_LOCATION)
get_target_property(soname demo-runtime IMPORTED_SONAME)
if(NOT location STREQUAL \"${fixture_root}/lib/libdemo.so.16.43.0\" OR NOT soname STREQUAL \"libdemo.so.16\")
    message(FATAL_ERROR \"Unexpected shared runtime import: \${location} \${soname}\")
endif()
")
function(configure_runtime_import_fixture label)
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -S "${runtime_import_source}" -B "${fixture_root}/runtime-import-${label}-build"
            ${ARGN}
        RESULT_VARIABLE runtime_import_result
        OUTPUT_VARIABLE runtime_import_output
        ERROR_VARIABLE runtime_import_output
    )
    if(NOT runtime_import_result EQUAL 0)
        message(FATAL_ERROR "isaacsim_add_shared_runtime_import ${label} fixture failed:\n${runtime_import_output}")
    endif()
endfunction()
if(NOT CMAKE_HOST_WIN32)
    file(WRITE "${fixture_root}/lib/libdemo.so.16.43.0" "")
    file(CREATE_LINK libdemo.so.16.43.0 "${fixture_root}/lib/libdemo.so" SYMBOLIC)
    configure_runtime_import_fixture(linux)
endif()
file(WRITE "${fixture_root}/windows/bin/stale.dll" "")
file(WRITE "${fixture_root}/windows/bin/demo.dll" "")
file(WRITE "${fixture_root}/windows/lib/demo.lib" "")
configure_runtime_import_fixture(windows -DTEST_CASE=windows)
isaacsim_test_expect_failure(runtime_import_windows_missing_names
    "isaacsim_add_shared_runtime_import\\(demo-runtime\\) requires WINDOWS_NAMES on Windows"
    COMMAND "${CMAKE_COMMAND}" -S "${runtime_import_source}" -B "${fixture_root}/runtime-import-windows-names-build"
        -DTEST_CASE=windows_missing_names
)
isaacsim_test_expect_failure(runtime_import_windows_missing_dll
    "Could not find _isaacsim_runtime_dll_demo-runtime using the following (files|names): missing\\.dll"
    COMMAND "${CMAKE_COMMAND}" -S "${runtime_import_source}" -B "${fixture_root}/runtime-import-windows-dll-build"
        -DTEST_CASE=windows_missing_dll
)
isaacsim_test_expect_failure(runtime_import_missing_library
    "isaacsim_add_shared_runtime_import\\(demo-runtime\\) requires LIBRARY"
    COMMAND "${CMAKE_COMMAND}" -S "${runtime_import_source}" -B "${fixture_root}/runtime-import-missing-build"
        -DTEST_CASE=missing_library
)
isaacsim_test_expect_failure(runtime_import_unknown_argument
    "isaacsim_add_shared_runtime_import received unknown arguments: SONAME;libdemo.so.16"
    COMMAND "${CMAKE_COMMAND}" -S "${runtime_import_source}" -B "${fixture_root}/runtime-import-unknown-build"
        -DTEST_CASE=unknown_argument
)

# isaacsim_add_bundled_headers exposes and installs only the named directory of the shared include tree as a system
# include directory, refreshes its copy on every configure, and records its notice with the module's distribution. A
# header-only module receives the directory as an interface include directory.
set(headers_source "${fixture_root}/headers-source")
set(headers_build "${fixture_root}/headers-build")
file(WRITE "${fixture_root}/include/other/other.h" "")
file(WRITE "${fixture_root}/include/unused/unused.h" "")
file(WRITE "${headers_build}/bundled-include/isaacsim-test-module/fmt/stale.h" "")
file(WRITE "${headers_build}/bundled-include/isaacsim-test-module/dropped/stale.h" "")
file(WRITE "${headers_source}/demo.c" "#include <fmt/format.h>\nint demo(void) { return FMT_TEST_VERSION; }\n")
file(WRITE "${fixture_root}/include/fmt/format.h" "#define FMT_TEST_VERSION 1\n")
file(WRITE "${headers_source}/tests/cpp/Test.cpp" "")
file(WRITE "${headers_source}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.26...4.3)
project(headers_fixture C)
include(GNUInstallDirs)
enable_testing()
set(ISAACSIM_LIBRARIES_DIR \"${ISAACSIM_LIBRARIES_DIR}\")
set(ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR \"${fixture_root}/include\")
include(\"${CMAKE_CURRENT_LIST_DIR}/../IsaacSimModuleCore.cmake\")
include(\"${CMAKE_CURRENT_LIST_DIR}/../IsaacSimTesting.cmake\")
function(isaacsim_add_notice)
    string(JOIN \",\" notice \${ARGN})
    set_property(GLOBAL APPEND PROPERTY DEMO_NOTICES \"\${notice}\")
endfunction()
add_library(isaacsim-test-module SHARED demo.c)
add_library(isaacsim-test-headers INTERFACE)
set_target_properties(isaacsim-test-module isaacsim-test-headers PROPERTIES ISAACSIM_GROUP_NAME isaacsim_test)
add_custom_target(stage-isaacsim-test-unstamped-python-package)
if(TEST_CASE STREQUAL \"missing_header\")
    isaacsim_add_bundled_headers(MODULE isaacsim.test.module DIRECTORY fmt REQUIRED_HEADER core.h LICENSE fmt.txt)
elseif(TEST_CASE STREQUAL \"unregistered_module\")
    isaacsim_add_bundled_headers(MODULE isaacsim.test.missing DIRECTORY fmt REQUIRED_HEADER format.h LICENSE fmt.txt)
elseif(TEST_CASE STREQUAL \"unstamped_python_package\")
    isaacsim_get_python_stage_target(isaacsim.test.unstamped stage_target stage_stamp)
endif()
# A native test validates its RESOURCE_DIR only when it is registered.
isaacsim_add_cpp_tests(MODULE isaacsim.test.module SOURCES tests/cpp/Test.cpp RESOURCE_DIR missing-resources)
# Without LABELS, an exported-symbol test carries only the abi label.
isaacsim_add_exported_symbol_test(NAME tests-abi-demo BINARY demo.so SYMBOLS_FILE demo.txt SYMBOL_PREFIX demo_)
get_test_property(tests-abi-demo LABELS abi_labels)
if(NOT abi_labels STREQUAL \"abi\")
    message(FATAL_ERROR \"Unexpected exported-symbol test labels: \${abi_labels}\")
endif()
isaacsim_add_bundled_headers(MODULE isaacsim.test.module
    DIRECTORY fmt
    REQUIRED_HEADER format.h
    LICENSE fmt-LICENSE.rst
    LICENSE_NAME fmt-LICENSE.txt
)
# A second directory for the same module keeps the first one.
isaacsim_add_bundled_headers(MODULE isaacsim.test.module
    DIRECTORY other
    REQUIRED_HEADER other.h
    LICENSE other-LICENSE.txt
)
isaacsim_add_bundled_headers(MODULE isaacsim.test.headers
    DIRECTORY other
    REQUIRED_HEADER other.h
    LICENSE other-LICENSE.txt
)
foreach(target IN ITEMS isaacsim-test-module isaacsim-test-headers)
    set(bundled_dir \"\${CMAKE_CURRENT_BINARY_DIR}/bundled-include/\${target}\")
    foreach(property IN ITEMS INTERFACE_INCLUDE_DIRECTORIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES)
        get_target_property(include_dirs \${target} \${property})
        if(NOT include_dirs STREQUAL \"$<BUILD_INTERFACE:\${bundled_dir}>\")
            message(FATAL_ERROR \"Unexpected \${target} \${property}: \${include_dirs}\")
        endif()
    endforeach()
endforeach()
set(bundled_root \"\${CMAKE_CURRENT_BINARY_DIR}/bundled-include\")
file(GLOB_RECURSE bundled_files RELATIVE \"\${bundled_root}\" \"\${bundled_root}/*\")
list(SORT bundled_files)
if(NOT bundled_files STREQUAL \"isaacsim-test-headers/other/other.h;isaacsim-test-module/fmt/format.h;\
isaacsim-test-module/other/other.h\")
    message(FATAL_ERROR \"Each module must hold a fresh copy of its own directory only: \${bundled_files}\")
endif()
get_property(notices GLOBAL PROPERTY DEMO_NOTICES)
set(expected_notices
    \"GROUP,isaacsim_test,DEVELOPMENT,FILE,fmt-LICENSE.rst,NAME,fmt-LICENSE.txt\"
    \"GROUP,isaacsim_test,DEVELOPMENT,FILE,other-LICENSE.txt\"
    \"GROUP,isaacsim_test,DEVELOPMENT,FILE,other-LICENSE.txt\"
)
if(NOT notices STREQUAL expected_notices)
    message(FATAL_ERROR \"Unexpected notice registrations: \${notices}\")
endif()
")
foreach(case_message IN ITEMS
        "missing_header;requires the pinned header .*/include/fmt/core.h"
        "unregistered_module;isaacsim_add_bundled_headers requires a registered module: isaacsim.test.missing"
        "unstamped_python_package;stage-isaacsim-test-unstamped-python-package does not record its")
    list(GET case_message 0 case)
    list(GET case_message 1 expected)
    isaacsim_test_expect_failure("Module helper case ${case}" "${expected}"
        COMMAND "${CMAKE_COMMAND}" -S "${headers_source}" -B "${fixture_root}/headers-${case}" "-DTEST_CASE=${case}")
endforeach()
isaacsim_test_expect_failure("Module helper case resource_dir" "must contain TEST_RESOURCES.md: .*/missing-resources"
    COMMAND "${CMAKE_COMMAND}" -S "${headers_source}" -B "${fixture_root}/headers-resource-dir" -DBUILD_TESTING=ON)
execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${headers_source}" -B "${headers_build}" -DBUILD_TESTING=OFF
    COMMAND_ERROR_IS_FATAL ANY
)
# Changing a pinned header's contents reconfigures and refreshes the module's copy before the next build.
execute_process(COMMAND "${CMAKE_COMMAND}" --build "${headers_build}" COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
file(WRITE "${fixture_root}/include/fmt/format.h" "#define FMT_TEST_VERSION 2\n")
execute_process(COMMAND "${CMAKE_COMMAND}" --build "${headers_build}" COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
file(READ "${headers_build}/bundled-include/isaacsim-test-module/fmt/format.h" refreshed_header)
if(NOT refreshed_header MATCHES "FMT_TEST_VERSION 2")
    message(FATAL_ERROR "The bundled header copy was not refreshed after the pinned header changed")
endif()
file(READ "${headers_build}/cmake_install.cmake" install_script)
if(NOT install_script MATCHES "include/fmt\"" OR NOT install_script MATCHES "include/other\""
   OR install_script MATCHES "include/unused")
    message(FATAL_ERROR "The bundled headers must install the fmt and other directories only:\n${install_script}")
endif()
file(REMOVE_RECURSE "${fixture_root}")
