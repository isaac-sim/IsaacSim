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

option(OVPC_ENABLE_INSTRUMENTATION "Compile ovperf regions into native libraries" ON)

set(ovperf_collector_DIR
    "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovperf_collector/sdk/lib/cmake/ovperf_collector"
    CACHE PATH "Directory containing the pinned ovperf collector SDK" FORCE
)
find_package(ovperf_collector CONFIG REQUIRED GLOBAL
    PATHS "${ovperf_collector_DIR}"
    NO_DEFAULT_PATH
)

# isaacsim.common.profiling supplies the region macros, the collector headers and the runtime bridge.
set(ISAACSIM_INSTRUMENTATION_TARGET isaacsim-common-profiling)

# The owner installs one native runtime; Python wheels use the collector wheel's runtime.
function(isaacsim_add_instrumentation)
    cmake_parse_arguments(ARG "" "MODULE;RUNTIME_OWNER" "" ${ARGN})
    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "isaacsim_add_instrumentation received unknown arguments: ${ARG_UNPARSED_ARGUMENTS}")
    endif()
    if(NOT ARG_MODULE OR NOT ARG_RUNTIME_OWNER)
        message(FATAL_ERROR "isaacsim_add_instrumentation requires MODULE and RUNTIME_OWNER")
    endif()
    isaacsim_get_module_names("${ARG_MODULE}" module_target module_alias module_path module_output_dir)
    if(NOT TARGET "${module_target}")
        message(FATAL_ERROR "isaacsim_add_instrumentation requires a registered module: ${ARG_MODULE}")
    endif()
    # The bridge module owns the headers already; linking it to itself would form a cycle.
    if(NOT module_target STREQUAL ISAACSIM_INSTRUMENTATION_TARGET)
        target_link_libraries(${module_target} PRIVATE ${ISAACSIM_INSTRUMENTATION_TARGET})
        set_property(TARGET ${module_target} APPEND PROPERTY
            ISAACSIM_RUNTIME_DEPENDENCIES ${ISAACSIM_INSTRUMENTATION_TARGET}
        )
    endif()
    if(NOT OVPC_ENABLE_INSTRUMENTATION)
        return()
    endif()

    get_target_property(group_name ${module_target} ISAACSIM_GROUP_NAME)
    if(group_name STREQUAL ARG_RUNTIME_OWNER)
        get_property(runtime_installed GLOBAL PROPERTY "ISAACSIM_${group_name}_OVPERF_RUNTIME_INSTALLED")
        if(NOT runtime_installed)
            isaacsim_install_runtime_dependencies(
                MODULE ${ARG_MODULE} TARGETS ovperf_collector::ovpc_core NATIVE_ONLY
            )
            set_property(GLOBAL PROPERTY "ISAACSIM_${group_name}_OVPERF_RUNTIME_INSTALLED" TRUE)
        else()
            set_property(TARGET ${module_target} APPEND PROPERTY
                ISAACSIM_TEST_RUNTIME_TARGETS ovperf_collector::ovpc_core
            )
        endif()
    else()
        isaacsim_install_runtime_dependencies(
            MODULE ${ARG_MODULE} TARGETS ovperf_collector::ovpc_core
            NATIVE_ONLY NATIVE_OWNER ${ARG_RUNTIME_OWNER}
        )
    endif()
endfunction()
