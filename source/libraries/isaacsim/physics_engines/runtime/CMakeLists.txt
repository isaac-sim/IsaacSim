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

# The OVStage C API that the stage queries use is header-only (inline wrappers over the instance vtables), so the
# library takes only its headers and borrows the runtime that the caller's stage was created with. isaacsim.usd.ovstage
# imports ovstage::ovstage.

isaacsim_add_module(
    NAME isaacsim.physics_engines.runtime
    EXPORT_HEADER isaacsim/physics_engines/runtime/Export.h
    EXPORT_MACRO ISAACSIM_PHYSICS_ENGINES_RUNTIME_API
    PUBLIC_CPP_HEADERS
        isaacsim/physics_engines/runtime/PathResolution.hpp
        isaacsim/physics_engines/runtime/SchemaQuery.hpp
    SOURCES
        src/PathResolution.cpp
        src/SchemaQuery.cpp
        src/StageQuery.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
    PRIVATE_DEPENDENCIES
        isaacsim::common-ovstage
        isaacsim::common-string
)
target_include_directories(isaacsim-physics_engines-runtime SYSTEM PRIVATE
    $<TARGET_PROPERTY:ovstage::ovstage,INTERFACE_INCLUDE_DIRECTORIES>)

isaacsim_add_instrumentation(MODULE isaacsim.physics_engines.runtime RUNTIME_OWNER isaacsim_common)

isaacsim_add_nanobind(
    MODULE isaacsim.physics_engines.runtime
    SOURCES
        bindings/python/Bindings.cpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.physics_engines.runtime
    SOURCES
        tests/cpp/TestPathResolution.cpp
        tests/cpp/TestSchemaQuery.cpp
    DEPENDENCIES
        ovstage::ovstage
)

# The module borrows its caller's OVStage runtime, but the test creates its own stage. On Windows the ovstage loader
# opens ovstage.dll beside itself (the test directory, where the loader DLL is staged), and ovstage_create_instance then
# loads its plugins from that same tree, so stage the implementation and its runtime directories next to the test.
if(WIN32 AND TARGET tests-isaacsim-physics_engines-runtime)
    block()
        set(test_target tests-isaacsim-physics_engines-runtime)
        get_target_property(ovstage_loader ovstage::ovstage IMPORTED_LOCATION)
        if(NOT ovstage_loader)
            message(FATAL_ERROR "ovstage::ovstage does not declare its runtime library location")
        endif()
        get_filename_component(ovstage_runtime_dir "${ovstage_loader}" DIRECTORY)
        if(NOT EXISTS "${ovstage_runtime_dir}/ovstage.dll")
            message(FATAL_ERROR
                "The selected ovstage package is missing its implementation library: "
                "${ovstage_runtime_dir}/ovstage.dll")
        endif()
        if(NOT IS_DIRECTORY "${ovstage_runtime_dir}/plugins")
            message(FATAL_ERROR
                "The selected ovstage package is missing its plugin directory: ${ovstage_runtime_dir}/plugins")
        endif()
        set(ovstage_subdirectories plugins)
        if(IS_DIRECTORY "${ovstage_runtime_dir}/ovstage_usd_schemas")
            list(APPEND ovstage_subdirectories ovstage_usd_schemas)
        endif()

        set(test_dir "$<TARGET_FILE_DIR:${test_target}>")
        add_custom_command(TARGET ${test_target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${ovstage_runtime_dir}/ovstage.dll" "${test_dir}"
            VERBATIM
        )
        set(ovstage_dll_directories)
        foreach(subdirectory IN LISTS ovstage_subdirectories)
            # The shared helper replaces the destination, so files dropped by a newer ovstage package do not linger.
            add_custom_command(TARGET ${test_target} POST_BUILD
                COMMAND ${CMAKE_COMMAND}
                    "-DSOURCE=${ovstage_runtime_dir}/${subdirectory}"
                    "-DDESTINATION=${test_dir}/${subdirectory}"
                    -P "${_ISAACSIM_CMAKE_HELPER_DIR}/CopyRuntimeDirectory.cmake"
                VERBATIM
            )
            file(GLOB_RECURSE ovstage_dlls LIST_DIRECTORIES FALSE "${ovstage_runtime_dir}/${subdirectory}/*.dll")
            foreach(ovstage_dll IN LISTS ovstage_dlls)
                get_filename_component(ovstage_dll_directory "${ovstage_dll}" DIRECTORY)
                list(APPEND ovstage_dll_directories "${ovstage_dll_directory}")
            endforeach()
        endforeach()

        # Plugins load private DLLs from their own directories, which the Windows loader searches only through PATH.
        list(REMOVE_DUPLICATES ovstage_dll_directories)
        set(test_path_modifications)
        foreach(ovstage_dll_directory IN LISTS ovstage_dll_directories)
            file(RELATIVE_PATH staged_dll_directory "${ovstage_runtime_dir}" "${ovstage_dll_directory}")
            list(APPEND test_path_modifications "PATH=path_list_prepend:${test_dir}/${staged_dll_directory}")
        endforeach()
        if(test_path_modifications)
            set_property(TEST ${test_target} APPEND PROPERTY ENVIRONMENT_MODIFICATION ${test_path_modifications})
        endif()
    endblock()
endif()

isaacsim_add_python_tests(
    MODULE isaacsim.physics_engines.runtime
    REQUIRES_BINDINGS
)
