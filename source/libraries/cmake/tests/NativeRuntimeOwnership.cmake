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

include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")

set(test_root "${CMAKE_CURRENT_BINARY_DIR}/native-runtime-ownership-test")
file(REMOVE_RECURSE "${test_root}")
file(MAKE_DIRECTORY "${test_root}/source/plugins")
file(WRITE "${test_root}/source/runtime.so" "shared runtime\n")
file(WRITE "${test_root}/source/libversioned.so.1.2" "versioned runtime\n")
file(WRITE "${test_root}/source/plugins/plugin.txt" "shared plugin\n")
file(MAKE_DIRECTORY "${test_root}/source/schemas")
file(WRITE "${test_root}/source/schemas/plugInfo.json" "{}\n")
file(WRITE "${test_root}/source/schemas/generatedSchema.usda" "#usda 1.0\n")
file(WRITE "${test_root}/source/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(NativeRuntimeOwnership NONE)
include("${HELPER_DIR}/IsaacSimModuleCore.cmake")
include("${HELPER_DIR}/IsaacSimPackage.cmake")
set(_ISAACSIM_CMAKE_HELPER_DIR "${HELPER_DIR}")
set(ISAACSIM_MODULE_OUTPUT_ROOT "${CMAKE_BINARY_DIR}/modules")
set(CMAKE_INSTALL_LIBDIR lib)
set(CMAKE_INSTALL_BINDIR bin)
set_property(GLOBAL PROPERTY ISAACSIM_GROUP_consumer_DEPENDENCIES "owner")
set_property(GLOBAL PROPERTY ISAACSIM_GROUP_bundler_DEPENDENCIES "owner")
if(UNDECLARED_OWNER)
    set_property(GLOBAL PROPERTY ISAACSIM_GROUP_consumer_DEPENDENCIES "")
endif()
add_library(shared-runtime SHARED IMPORTED GLOBAL)
set_target_properties(shared-runtime PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/runtime.so"
    IMPORTED_SONAME runtime.so)
foreach(group IN ITEMS owner consumer)
    add_library(isaacsim-test-${group} INTERFACE)
    set_property(TARGET isaacsim-test-${group} PROPERTY ISAACSIM_GROUP_NAME "${group}")
    set(owner_arguments)
    if(group STREQUAL consumer)
        set(owner_arguments NATIVE_OWNER owner)
    endif()
    isaacsim_install_runtime_dependencies(MODULE isaacsim.test.${group}
        TARGETS shared-runtime NATIVE_ONLY ${owner_arguments})
    isaacsim_add_runtime_directory(MODULE isaacsim.test.${group}
        SOURCE plugins DESTINATION plugins WINDOWS_BESIDE_MODULE
        NATIVE_ONLY ${owner_arguments})
endforeach()
# A runtime whose file name is not its SONAME installs under both names.
add_library(versioned-runtime SHARED IMPORTED GLOBAL)
set_target_properties(versioned-runtime PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/libversioned.so.1.2"
    IMPORTED_SONAME libversioned.so.1)
isaacsim_install_runtime_dependencies(MODULE isaacsim.test.owner TARGETS versioned-runtime NATIVE_ONLY)
# A bundler defers its native copy to the owner but keeps its own Python copy.
add_library(bundled-runtime SHARED IMPORTED GLOBAL)
set_target_properties(bundled-runtime PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/runtime.so"
    IMPORTED_SONAME runtime.so)
add_library(isaacsim-test-bundler INTERFACE)
set_property(TARGET isaacsim-test-bundler PROPERTY ISAACSIM_GROUP_NAME bundler)
isaacsim_install_runtime_dependencies(MODULE isaacsim.test.bundler
    TARGETS bundled-runtime NATIVE_OWNER owner)
isaacsim_add_runtime_directory(MODULE isaacsim.test.bundler
    SOURCE plugins DESTINATION plugins NATIVE_OWNER owner)
get_target_property(bundler_python_targets isaacsim-test-bundler ISAACSIM_EXTERNAL_RUNTIME_TARGETS)
get_target_property(bundler_excluded bundled-runtime ISAACSIM_PYTHON_RUNTIME_EXCLUDED)
if(NOT bundler_python_targets STREQUAL bundled-runtime OR bundler_excluded)
    message(FATAL_ERROR "A native owner removed the bundler's Python runtime")
endif()
get_target_property(test_targets isaacsim-test-consumer ISAACSIM_TEST_RUNTIME_TARGETS)
get_target_property(test_directories isaacsim-test-consumer ISAACSIM_TEST_RUNTIME_DIRECTORIES)
if(NOT test_targets STREQUAL shared-runtime OR NOT test_directories)
    message(FATAL_ERROR "Sharing the native runtime removed consumer test staging")
endif()
# The owner has runtime data but no binding. Its consumer must not own that data.
set(ISAACSIM_PYTHON_INSTALL_DIR python)
isaacsim_add_runtime_directory(MODULE isaacsim.test.owner
    SOURCE schemas DESTINATION third-party-schemas/example)
foreach(group IN ITEMS owner consumer bundler)
    _isaacsim_install_python_runtime_directories(isaacsim-test-${group} "${group}-python")
endforeach()
]=])

execute_process(COMMAND "${CMAKE_COMMAND}" -S "${test_root}/source" -B "${test_root}/build"
    "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.."
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
foreach(group IN ITEMS owner consumer bundler)
    execute_process(COMMAND "${CMAKE_COMMAND}" --install "${test_root}/build"
        --prefix "${test_root}/installed/${group}" --component "${group}-runtime"
        COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
endforeach()
foreach(group IN ITEMS owner consumer bundler)
    execute_process(COMMAND "${CMAKE_COMMAND}" --install "${test_root}/build"
        --prefix "${test_root}/python-installed/${group}" --component "${group}-python"
        COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
endforeach()
set(schema_root "${test_root}/python-installed/owner/python/isaacsim/lib/third-party-schemas/example")
if(NOT EXISTS "${schema_root}/plugInfo.json" OR NOT EXISTS "${schema_root}/generatedSchema.usda")
    message(FATAL_ERROR "The wheel owner omitted schema resources from a module without bindings")
endif()
if(EXISTS "${test_root}/python-installed/owner/python/isaacsim/lib/plugins")
    message(FATAL_ERROR "The wheel owner included NATIVE_ONLY resources")
endif()
file(GLOB_RECURSE consumer_python_files "${test_root}/python-installed/consumer/*")
if(consumer_python_files)
    message(FATAL_ERROR "The consumer wheel duplicated dependency-owned resources: ${consumer_python_files}")
endif()
if(WIN32)
    set(runtime_root bin)
else()
    set(runtime_root lib)
endif()
if(NOT EXISTS "${test_root}/installed/owner/${runtime_root}/runtime.so"
   OR NOT EXISTS "${test_root}/installed/owner/${runtime_root}/plugins/plugin.txt")
    message(FATAL_ERROR "Owner omitted its runtime payload")
endif()
if(NOT WIN32)
    foreach(versioned_name IN ITEMS libversioned.so.1.2 libversioned.so.1)
        if(NOT EXISTS "${test_root}/installed/owner/lib/${versioned_name}")
            message(FATAL_ERROR "Owner omitted ${versioned_name}")
        endif()
    endforeach()
    # A runtime already named by its SONAME installs once.
    file(STRINGS "${test_root}/build/install_manifest_owner-runtime.txt" owner_manifest)
    list(FILTER owner_manifest INCLUDE REGEX "/runtime\\.so$")
    list(LENGTH owner_manifest owner_runtime_installs)
    if(NOT owner_runtime_installs EQUAL 1)
        message(FATAL_ERROR "Owner installed runtime.so ${owner_runtime_installs} times: ${owner_manifest}")
    endif()
endif()
file(GLOB_RECURSE consumer_files "${test_root}/installed/consumer/*" "${test_root}/installed/bundler/*")
if(consumer_files)
    message(FATAL_ERROR "Consumer duplicated dependency-owned runtime files: ${consumer_files}")
endif()
if(NOT EXISTS "${test_root}/python-installed/bundler/python/isaacsim/lib/plugins/plugin.txt")
    message(FATAL_ERROR "The bundler wheel omitted its own runtime directory")
endif()
isaacsim_test_expect_failure("Undeclared runtime owner" "native runtime owner owner"
    COMMAND "${CMAKE_COMMAND}" -S "${test_root}/source" -B "${test_root}/invalid"
        "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." -DUNDECLARED_OWNER=ON)
file(REMOVE_RECURSE "${test_root}")
