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

# Check that the documentation catalog's link closure and the imported runtime closure follow every link item a target
# can link in some configuration, with policy CMP0186 at its default and, where CMake has it, OLD, and that link items
# whose libraries cannot be listed stop the configuration.

cmake_minimum_required(VERSION 3.26...4.3)

# Keep the transient project below a stable directory while parallel pytest scans the build root.
set(project_source "${CMAKE_CURRENT_BINARY_DIR}/cmake-link-closure-fixture/source")
set(project_build "${CMAKE_CURRENT_BINARY_DIR}/cmake-link-closure-fixture/build")
file(REMOVE_RECURSE "${project_source}" "${project_build}")
file(MAKE_DIRECTORY "${project_source}")
set(module_core "${CMAKE_CURRENT_LIST_DIR}/../IsaacSimModuleCore.cmake")
set(documentation_catalog "${CMAKE_CURRENT_LIST_DIR}/../IsaacSimDocumentationCatalog.cmake")
file(CONFIGURE
    OUTPUT "${project_source}/CMakeLists.txt"
    CONTENT [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(link_closure NONE)
# Policies apply to the functions that the modules define, as they are when the modules are included.
if(DEFINED LINK_CLOSURE_CMP0186 AND POLICY CMP0186)
    cmake_policy(SET CMP0186 ${LINK_CLOSURE_CMP0186})
endif()
include("@module_core@")
include("@documentation_catalog@")

function(expect_equal name actual expected)
    if(NOT actual STREQUAL expected)
        message(FATAL_ERROR "${name}:\n  expected: ${expected}\n  actual:   ${actual}")
    endif()
endfunction()

if(DEFINED LINK_CLOSURE_REJECTED_ITEM)
    _isaacsim_expand_link_items(expanded "${LINK_CLOSURE_REJECTED_ITEM}")
    message(FATAL_ERROR "Expanded the rejected link item to: ${expanded}")
endif()

# Expressions: wrappers, conditions, IF, nested, concatenated and ';'-split expressions, link features with nested
# arguments, and dropped interfaces.
_isaacsim_expand_link_items(expanded
    plain
    "$<BUILD_INTERFACE:built>"
    "$<BUILD_LOCAL_INTERFACE:$<LINK_ONLY:local>>"
    "$<TARGET_NAME_IF_EXISTS:maybe>"
    "$<$<CONFIG:Release>:release>"
    "$<1:always>"
    "$<$<AND:$<CONFIG:Debug>,$<PLATFORM_ID:Linux>>:debug_one;debug_two>"
    "$<IF:$<CONFIG:Debug>,if_true,if_false>"
    "$<IF:$<AND:$<CONFIG:Debug>,$<BOOL:1>>,,if_only_false>"
    "$<IF:$<CONFIG:Debug>,if_list_one;if_list_two,$<LINK_ONLY:if_nested>>"
    "$<$<CONFIG:Debug>:concatenated_debug>$<$<CONFIG:Release>:concatenated_one;concatenated_two>"
    "$<LINK_LIBRARY:WHOLE_ARCHIVE,whole_one,whole_two>"
    "$<LINK_LIBRARY:WHOLE_ARCHIVE,$<IF:$<BOOL:1>,feature_if_true,feature_if_false>,feature_last>"
    "$<LINK_GROUP:RESCAN,group_one,group_two>"
    "$<INSTALL_INTERFACE:installed>"
    "$<COMPILE_ONLY:headers>"
    "$<$<CONFIG:Debug>:>"
    -lsystem_library
)
set(expected
    plain built local maybe release always debug_one debug_two
    if_true if_false if_only_false if_list_one if_list_two if_nested
    concatenated_debug concatenated_one concatenated_two
    whole_one whole_two feature_if_true feature_if_false feature_last group_one group_two
    -lsystem_library
)
expect_equal("Expanded link items" "${expanded}" "${expected}")

add_library(imported_root SHARED IMPORTED GLOBAL)
add_library(imported_conditional SHARED IMPORTED GLOBAL)
add_library(imported_split SHARED IMPORTED GLOBAL)
add_library(imported_leaf SHARED IMPORTED GLOBAL)
add_library(imported_if_true SHARED IMPORTED GLOBAL)
add_library(imported_if_false SHARED IMPORTED GLOBAL)
add_library(imported_group SHARED IMPORTED GLOBAL)
set_target_properties(imported_root PROPERTIES
    INTERFACE_LINK_LIBRARIES
        "$<$<CONFIG:Release>:imported_conditional>;$<$<PLATFORM_ID:Linux>:imported_split;-lm>;-lsystem_library"
)
set_property(TARGET imported_conditional PROPERTY INTERFACE_LINK_LIBRARIES
    "$<LINK_ONLY:imported_leaf>"
    "$<IF:$<CONFIG:Debug>,imported_if_true,imported_if_false>"
    "$<LINK_GROUP:RESCAN,imported_group>"
)
isaacsim_collect_imported_runtime_targets(runtime_targets imported_root)
set(expected
    imported_root imported_conditional imported_split imported_leaf imported_if_true imported_if_false imported_group
)
expect_equal("Imported runtime closure" "${runtime_targets}" "${expected}")

add_library(module INTERFACE)
add_library(isaacsim::module ALIAS module)
add_library(wrapper INTERFACE)
target_link_libraries(module INTERFACE
    "$<$<CONFIG:Release>:wrapper>"
    "$<BUILD_INTERFACE:-Wl,--as-needed>"
    "${CMAKE_CURRENT_SOURCE_DIR}/host/libpath.so"
    -lsystem_library
)
target_link_libraries(wrapper INTERFACE imported_root)
_isaacsim_linked_targets(linked isaacsim::module)
set(expected
    -lm -lsystem_library imported_conditional imported_group imported_if_false imported_if_true imported_leaf
    imported_root imported_split isaacsim::module libpath.so module wrapper
)
expect_equal("Linked targets" "${linked}" "${expected}")
]=]
    @ONLY
)
function(configure_fixture result_output error_output)
    file(REMOVE_RECURSE "${project_build}")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -S "${project_source}" -B "${project_build}" ${ARGN}
        RESULT_VARIABLE project_result
        OUTPUT_VARIABLE project_output
        ERROR_VARIABLE project_error
    )
    set(${result_output} "${project_result}" PARENT_SCOPE)
    set(${error_output} "${project_output}\n${project_error}" PARENT_SCOPE)
endfunction()

set(policy_settings default)
if(POLICY CMP0186)
    list(APPEND policy_settings OLD)
endif()
foreach(policy_setting IN LISTS policy_settings)
    set(policy_arguments)
    if(NOT policy_setting STREQUAL "default")
        set(policy_arguments "-DLINK_CLOSURE_CMP0186=${policy_setting}")
    endif()
    configure_fixture(project_result project_log ${policy_arguments})
    if(NOT project_result EQUAL 0)
        message(FATAL_ERROR "The link closure checks failed with CMP0186 ${policy_setting}:\n${project_log}")
    endif()
endforeach()

# Items whose libraries cannot be listed: an expression joined to other text, an unsupported expression, and an
# expression that is not closed.
foreach(rejected_item IN ITEMS
    "lib$<$<CONFIG:Debug>:d>.so"
    "$<$<CONFIG:Debug>:debug>_suffix"
    "$<TARGET_FILE:built>"
    "$<BUILD_INTERFACE:unclosed"
)
    configure_fixture(project_result project_log "-DLINK_CLOSURE_REJECTED_ITEM=${rejected_item}")
    string(REPLACE "\n" " " project_log_line "${project_log}")
    if(project_result EQUAL 0 OR NOT project_log_line MATCHES "Cannot list what link item")
        message(FATAL_ERROR "Expanding ${rejected_item} did not stop the configuration:\n${project_log}")
    endif()
endforeach()
file(REMOVE_RECURSE "${project_source}" "${project_build}")
