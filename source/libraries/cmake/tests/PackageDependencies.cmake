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

include("${CMAKE_CURRENT_LIST_DIR}/../IsaacSimPackage.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")

function(set_up_groups)
    set_property(GLOBAL PROPERTY ISAACSIM_GROUP_NAMES "dependency;consumer")
    set_property(GLOBAL PROPERTY ISAACSIM_GROUP_dependency_VERSION "6.1.0")
    set_property(GLOBAL PROPERTY ISAACSIM_GROUP_consumer_VERSION "6.1.0")
    set_property(GLOBAL PROPERTY ISAACSIM_GROUP_consumer_DEPENDENCIES "")
endfunction()

if(TEST_CASE)
    set_up_groups()
    if(TEST_CASE STREQUAL "self")
        isaacsim_add_group_dependency(GROUP consumer DEPENDS_ON consumer)
    elseif(TEST_CASE STREQUAL "unknown_dependency")
        isaacsim_add_group_dependency(GROUP consumer DEPENDS_ON missing)
    elseif(TEST_CASE STREQUAL "unknown_owner")
        isaacsim_add_group_dependency(GROUP missing DEPENDS_ON dependency)
    elseif(TEST_CASE STREQUAL "explicit_version")
        isaacsim_add_group_dependency(GROUP consumer DEPENDS_ON dependency EXACT_VERSION 6.1.0)
    elseif(TEST_CASE STREQUAL "mismatched_versions")
        set_property(GLOBAL PROPERTY ISAACSIM_GROUP_dependency_VERSION "6.0.0")
        isaacsim_add_group_dependency(GROUP consumer DEPENDS_ON dependency)
    elseif(TEST_CASE STREQUAL "duplicate")
        isaacsim_add_group_dependency(GROUP consumer DEPENDS_ON dependency)
        isaacsim_add_group_dependency(GROUP consumer DEPENDS_ON dependency)
    else()
        message(FATAL_ERROR "Unknown test case: ${TEST_CASE}")
    endif()
    message(FATAL_ERROR "Negative test unexpectedly succeeded: ${TEST_CASE}")
endif()

set_up_groups()
isaacsim_add_group_dependency(GROUP consumer DEPENDS_ON dependency)
get_property(dependencies GLOBAL PROPERTY ISAACSIM_GROUP_consumer_DEPENDENCIES)
get_property(version GLOBAL PROPERTY ISAACSIM_GROUP_consumer_DEPENDENCY_dependency_VERSION)
get_property(specifier GLOBAL PROPERTY ISAACSIM_GROUP_consumer_DEPENDENCY_dependency_SPECIFIER)
if(NOT dependencies STREQUAL "dependency" OR NOT version STREQUAL "6.1.0" OR NOT specifier STREQUAL "==6.1.0")
    message(FATAL_ERROR "Exact dependency registration produced ${dependencies} ${version} ${specifier}")
endif()

isaacsim_test_expect_case_failure(self "cannot depend on itself")
isaacsim_test_expect_case_failure(unknown_dependency "must be registered")
isaacsim_test_expect_case_failure(unknown_owner "owner group is not registered")
isaacsim_test_expect_case_failure(explicit_version "unknown arguments")
isaacsim_test_expect_case_failure(mismatched_versions "must use the same")
isaacsim_test_expect_case_failure(duplicate "more than once")

# A nested backend owns its existing module root without becoming part of the parent distribution.
set(test_root "${CMAKE_CURRENT_BINARY_DIR}/nested-distribution-test")
file(REMOVE_RECURSE "${test_root}")
set(backend_root "${test_root}/source/isaacsim/rendering/backend")
file(MAKE_DIRECTORY "${backend_root}/docs")
file(WRITE "${backend_root}/pyproject.toml" "[project]\nname = 'isaacsim-rendering-backend'\n")
file(WRITE "${backend_root}/docs/index.rst" "Backend\n=======\n")
file(WRITE "${backend_root}/CHANGELOG.md" "# Changes\n")
file(WRITE "${test_root}/source/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(NestedDistribution NONE)
include("${HELPER_DIR}/IsaacSimModuleCore.cmake")
include("${HELPER_DIR}/IsaacSimPackage.cmake")
set(ISAACSIM_LIBRARIES_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
set(ISAACSIM_LIBRARIES_VERSION "7.0.0")
set(ISAACSIM_LIBRARIES_RELEASE_VERSION "7.0.0")
if(INVALID_CASE STREQUAL "too_deep")
    add_subdirectory(isaacsim/rendering/lite/gl/deep)
elseif(INVALID_CASE STREQUAL "inside_distribution")
    add_subdirectory(isaacsim/rendering/backend/deep)
elseif(INVALID_CASE STREQUAL "outside_namespace")
    add_subdirectory(other/rendering/backend)
elseif(FOUR_LEVEL OR INVALID_CASE MATCHES "^four_level_")
    add_subdirectory(isaacsim/rendering)
else()
    add_subdirectory(isaacsim/rendering/backend)
endif()
]=])
# Nested distribution roots must stay below isaacsim/ and at most four directories deep.
file(WRITE "${test_root}/source/isaacsim/rendering/lite/gl/deep/CMakeLists.txt"
    "isaacsim_add_group(NAME isaacsim_rendering_lite_gl_deep MODULES isaacsim.rendering.lite.gl.deep)\n")
# A four-directory root needs a plain parent directory, not another distribution root.
file(WRITE "${backend_root}/deep/CMakeLists.txt"
    "isaacsim_add_group(NAME isaacsim_rendering_backend_deep MODULES isaacsim.rendering.backend.deep)\n")
file(WRITE "${test_root}/source/other/rendering/backend/CMakeLists.txt"
    "isaacsim_add_group(NAME other_rendering_backend MODULE_PREFIX other.rendering.backend MODULES other.rendering.backend)\n")
file(WRITE "${backend_root}/CMakeLists.txt" [=[
set(group isaacsim_rendering_backend)
set(modules isaacsim.rendering.backend)
if(INVALID_CASE STREQUAL "group_name")
    set(group isaacsim_rendering)
endif()
if(WITH_CHILD)
    list(APPEND modules isaacsim.rendering.backend.child)
endif()
isaacsim_add_group(NAME "${group}" MODULES ${modules})
if(INVALID_CASE STREQUAL "module_name")
    _isaacsim_validate_module_source_path("isaacsim.rendering.other" "${group}")
endif()
_isaacsim_validate_module_source_path("isaacsim.rendering.backend" "${group}")
_isaacsim_register_group_module("isaacsim.rendering.backend" "${group}")
if(WITH_CHILD)
    add_subdirectory(child)
endif()
get_property(registered GLOBAL PROPERTY "ISAACSIM_GROUP_${group}_MODULES")
get_property(prefix GLOBAL PROPERTY "ISAACSIM_GROUP_${group}_MODULE_PREFIX")
if(NOT registered STREQUAL modules OR NOT prefix STREQUAL "isaacsim.rendering.backend")
    message(FATAL_ERROR "Nested backend has incorrect module ownership: ${registered} ${prefix}")
endif()
]=])
file(WRITE "${backend_root}/child/CHANGELOG.md" "# Changes\n")
set(rendering_root "${test_root}/source/isaacsim/rendering")
set(lite_gl_root "${rendering_root}/lite/gl")
foreach(root IN ITEMS "${rendering_root}" "${lite_gl_root}")
    file(MAKE_DIRECTORY "${root}/docs")
    file(WRITE "${root}/docs/index.rst" "Rendering\n=========\n")
    file(WRITE "${root}/CHANGELOG.md" "# Changes\n")
endforeach()
file(WRITE "${rendering_root}/pyproject.toml" "[project]\nname = 'isaacsim-rendering'\n")
file(WRITE "${lite_gl_root}/pyproject.toml" "[project]\nname = 'isaacsim-rendering-lite-gl'\n")
file(WRITE "${rendering_root}/CMakeLists.txt" [=[
isaacsim_add_group(NAME isaacsim_rendering MODULES isaacsim.rendering)
_isaacsim_validate_module_source_path("isaacsim.rendering" isaacsim_rendering)
_isaacsim_register_group_module("isaacsim.rendering" isaacsim_rendering)
add_subdirectory(lite/gl)
if(NOT ISAACSIM_CURRENT_GROUP_NAME STREQUAL "isaacsim_rendering")
    message(FATAL_ERROR "Nested distribution replaced the parent group: ${ISAACSIM_CURRENT_GROUP_NAME}")
endif()
get_property(parent_modules GLOBAL PROPERTY ISAACSIM_GROUP_isaacsim_rendering_MODULES)
get_property(registered GLOBAL PROPERTY ISAACSIM_GROUP_isaacsim_rendering_lite_gl_MODULES)
get_property(prefix GLOBAL PROPERTY ISAACSIM_GROUP_isaacsim_rendering_lite_gl_MODULE_PREFIX)
if(NOT parent_modules STREQUAL "isaacsim.rendering" OR NOT registered STREQUAL "isaacsim.rendering.lite.gl"
    OR NOT prefix STREQUAL "isaacsim.rendering.lite.gl")
    message(FATAL_ERROR "Four-directory distribution has incorrect ownership: ${parent_modules} ${registered} ${prefix}")
endif()
]=])
file(WRITE "${lite_gl_root}/CMakeLists.txt" [=[
set(group isaacsim_rendering_lite_gl)
if(INVALID_CASE STREQUAL "four_level_group_name")
    set(group isaacsim_rendering_gl)
endif()
isaacsim_add_group(NAME "${group}" MODULES isaacsim.rendering.lite.gl)
if(INVALID_CASE STREQUAL "four_level_module_name")
    _isaacsim_validate_module_source_path("isaacsim.rendering.gl" "${group}")
endif()
_isaacsim_validate_module_source_path("isaacsim.rendering.lite.gl" "${group}")
_isaacsim_register_group_module("isaacsim.rendering.lite.gl" "${group}")
]=])
file(WRITE "${backend_root}/child/CMakeLists.txt" [=[
_isaacsim_validate_module_source_path("isaacsim.rendering.backend.child" "${ISAACSIM_CURRENT_GROUP_NAME}")
_isaacsim_register_group_module("isaacsim.rendering.backend.child" "${ISAACSIM_CURRENT_GROUP_NAME}")
]=])
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${test_root}/source" -B "${test_root}/build"
    "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.."
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
# A distribution can register a parent facade alongside independently owned child modules.
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${test_root}/source" -B "${test_root}/with-child"
    "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." -DWITH_CHILD=ON
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
# A four-directory root sits in a plain namespace directory below a two-directory distribution.
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${test_root}/source" -B "${test_root}/four-level"
    "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." -DFOUR_LEVEL=ON
    COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
foreach(test_case IN ITEMS
    group_name module_name four_level_group_name four_level_module_name too_deep inside_distribution outside_namespace
)
    if(test_case MATCHES "group_name$")
        set(expected_message "does not match its source path")
    elseif(test_case MATCHES "module_name$")
        set(expected_message "does not match its distribution root")
    elseif(test_case STREQUAL "inside_distribution")
        set(expected_message "Distribution [a-z_]+ cannot be a distribution root because its parent [a-z_/]+ contains pyproject.toml")
    else()
        set(expected_message "Nested distribution [a-z_]+ must be below isaacsim")
    endif()
    isaacsim_test_expect_failure("Invalid nested distribution ${test_case}" "${expected_message}"
        COMMAND "${CMAKE_COMMAND}" -S "${test_root}/source" -B "${test_root}/invalid-${test_case}"
            "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." "-DINVALID_CASE=${test_case}"
    )
endforeach()
file(REMOVE_RECURSE "${test_root}")
