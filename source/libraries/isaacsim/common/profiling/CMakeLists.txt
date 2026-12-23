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

isaacsim_add_module(
    NAME isaacsim.common.profiling
    EXPORT_HEADER isaacsim/common/profiling/Export.h
    EXPORT_MACRO ISAACSIM_COMMON_PROFILING_API
    PUBLIC_CPP_HEADERS
        isaacsim/common/profiling/Profiling.hpp
    SOURCES
        src/Profiling.cpp
    PRIVATE_DEPENDENCIES
        isaacsim::common-system
)

# The public header uses the collector's C declarations; the library loads the collector itself at runtime.
get_target_property(collector_include_directories ovperf_collector::ovpc_core INTERFACE_INCLUDE_DIRECTORIES)
foreach(directory IN LISTS collector_include_directories)
    target_include_directories(isaacsim-common-profiling SYSTEM PUBLIC "$<BUILD_INTERFACE:${directory}>")
endforeach()
# In-tree modules follow the build option. SDK consumers choose for themselves; the collector header defaults it to 1.
target_compile_definitions(isaacsim-common-profiling PUBLIC
    "$<BUILD_INTERFACE:OVPC_ENABLE_INSTRUMENTATION=$<BOOL:${OVPC_ENABLE_INSTRUMENTATION}>>"
)
# The SDK is self-contained: consumers receive the pinned collector C headers the public header includes. Only that
# include chain ships; it declares the collector's C API, but SDK code reaches the collector only through this library.
get_target_property(isaacsim_profiling_group isaacsim-common-profiling ISAACSIM_GROUP_NAME)
isaacsim_get_group_component("${isaacsim_profiling_group}" development isaacsim_profiling_development_component)
foreach(header IN ITEMS ovperf_regions.h ovperf_categories.h ovperf_collector.h)
    find_file(collector_header_${header} "ovperf_collector/${header}"
        PATHS ${collector_include_directories} NO_DEFAULT_PATH NO_CACHE REQUIRED
    )
    install(FILES "${collector_header_${header}}"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/ovperf_collector"
        COMPONENT "${isaacsim_profiling_development_component}"
    )
endforeach()
# Inline region code shares ovpc_region_t with the library, so consumers must compile against the same collector
# major/minor version; Profiling.hpp asserts it against this pin.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${collector_header_ovperf_collector.h}")
file(STRINGS "${collector_header_ovperf_collector.h}" collector_version_lines
    REGEX "^#define OVPC_VERSION_(MAJOR|MINOR) [0-9]+$"
)
foreach(component IN ITEMS MAJOR MINOR)
    if(NOT collector_version_lines MATCHES "OVPC_VERSION_${component} ([0-9]+)")
        message(FATAL_ERROR "Unable to read OVPC_VERSION_${component} from ${collector_header_ovperf_collector.h}")
    endif()
    set(collector_version_${component} "${CMAKE_MATCH_1}")
endforeach()
set(collector_version_header "${CMAKE_CURRENT_BINARY_DIR}/generated/isaacsim/common/profiling/CollectorVersion.h")
file(CONFIGURE OUTPUT "${collector_version_header}" CONTENT [=[
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

// The ovperf-collector header version isaacsim.common.profiling was built against.
#define ISAACSIM_COMMON_PROFILING_COLLECTOR_VERSION_MAJOR @collector_version_MAJOR@
#define ISAACSIM_COMMON_PROFILING_COLLECTOR_VERSION_MINOR @collector_version_MINOR@
]=] @ONLY)
install(FILES "${collector_version_header}"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/isaacsim/common/profiling"
    COMPONENT "${isaacsim_profiling_development_component}"
)
# The installed SDK consumer checks that the exported target leaves the mode to it, then compiles regions out.
set_property(TARGET isaacsim-common-profiling PROPERTY
    ISAACSIM_INSTALL_CONTRACT_CPP_DEFINITIONS ISAACSIM_INSTALL_CONTRACT_PROFILING_REGIONS
)

isaacsim_add_instrumentation(MODULE isaacsim.common.profiling RUNTIME_OWNER isaacsim_common)

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.profiling
    SOURCES
        tests/cpp/Profiling.cpp
        tests/cpp/ProfilingDisabled.cpp
    DEPENDENCIES
        isaacsim::common-system
)

isaacsim_add_python_module(
    NAME isaacsim.common.profiling
    PRESERVE_PACKAGE_LAYOUT
)

isaacsim_add_python_tests(
    MODULE isaacsim.common.profiling
)

if(BUILD_TESTING)
    # Copy probes into layouts independent of the developer test runtime directory.
    set(profiling_absent_directory "${CMAKE_CURRENT_BINARY_DIR}/profiling-absent/$<CONFIG>")
    set(profiling_probe_directories "${profiling_absent_directory}")
    add_custom_command(TARGET tests-isaacsim-common-profiling POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "${profiling_absent_directory}"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:tests-isaacsim-common-profiling>"
            "$<TARGET_FILE:isaacsim-common-profiling>"
            "$<TARGET_FILE:isaacsim-common-system>"
            "${profiling_absent_directory}"
        VERBATIM
    )
    if(OVPC_ENABLE_INSTRUMENTATION)
        # The compatible fixture plus incompatible variants that the bridge must reject.
        foreach(variant IN ITEMS collector version-skew missing-symbol)
            if(variant STREQUAL "collector")
                set(fixture_target tests-isaacsim-common-profiling-collector)
            else()
                set(fixture_target tests-isaacsim-common-profiling-collector-${variant})
            endif()
            add_library(${fixture_target} SHARED tests/cpp/ProfilingCollector.cpp)
            isaacsim_apply_build_options(${fixture_target})
            target_include_directories(${fixture_target} SYSTEM PRIVATE ${collector_include_directories})
            target_compile_definitions(${fixture_target} PRIVATE OVPC_BUILDING)
            if(variant STREQUAL "version-skew")
                target_compile_definitions(${fixture_target} PRIVATE ISAACSIM_TEST_COLLECTOR_VERSION_SKEW)
            elseif(variant STREQUAL "missing-symbol")
                target_compile_definitions(${fixture_target} PRIVATE ISAACSIM_TEST_COLLECTOR_MISSING_SYMBOL)
            endif()
            # Every variant shares the collector's file names, so each also needs its own Windows import library
            # directory.
            set_target_properties(${fixture_target} PROPERTIES
                OUTPUT_NAME ovperf_collector
                SOVERSION 0
                ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/profiling-fixture-${variant}"
                LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/profiling-fixture-${variant}"
                RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/profiling-fixture-${variant}"
            )
            add_dependencies(tests-isaacsim-common-profiling ${fixture_target})
        endforeach()

        set(profiling_wheel_root "${CMAKE_CURRENT_BINARY_DIR}/profiling-wheel/$<CONFIG>")
        if(WIN32)
            # Windows wheels copy the bridge into each binding package, which can sit at different depths.
            set(profiling_wheel_directory "${profiling_wheel_root}/isaacsim/common/math/bindings")
            set(profiling_wheel_shallow_directory "${profiling_wheel_root}/isaacsim/simulation/bindings")
            set(profiling_wheel_probe_directories "${profiling_wheel_directory}" "${profiling_wheel_shallow_directory}")
        else()
            set(profiling_wheel_directory "${profiling_wheel_root}/isaacsim/lib")
            set(profiling_wheel_probe_directories "${profiling_wheel_directory}")
        endif()
        foreach(probe_directory IN LISTS profiling_wheel_probe_directories)
            add_custom_command(TARGET tests-isaacsim-common-profiling POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E make_directory "${probe_directory}"
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "$<TARGET_FILE:tests-isaacsim-common-profiling>"
                    "$<TARGET_FILE:isaacsim-common-profiling>"
                    "$<TARGET_FILE:isaacsim-common-system>"
                    "${probe_directory}"
                VERBATIM
            )
        endforeach()
        list(APPEND profiling_probe_directories ${profiling_wheel_probe_directories})
        add_custom_command(TARGET tests-isaacsim-common-profiling POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory "${profiling_wheel_root}/ovperf_collector"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:tests-isaacsim-common-profiling-collector>"
                "${profiling_wheel_root}/ovperf_collector"
            VERBATIM
        )
    endif()
    if(LINUX)
        # DT_RPATH takes precedence over LD_LIBRARY_PATH, so copied probes must discard the build paths.
        set(profiling_remove_rpath "${CMAKE_CURRENT_BINARY_DIR}/remove-profiling-rpath-$<CONFIG>.cmake")
        set(profiling_remove_rpath_content "")
        foreach(probe_directory IN LISTS profiling_probe_directories)
            string(APPEND profiling_remove_rpath_content
                "file(RPATH_REMOVE FILE \"${probe_directory}/$<TARGET_FILE_NAME:tests-isaacsim-common-profiling>\")\n"
            )
        endforeach()
        file(GENERATE OUTPUT "${profiling_remove_rpath}" CONTENT "${profiling_remove_rpath_content}")
        add_custom_command(TARGET tests-isaacsim-common-profiling POST_BUILD
            COMMAND ${CMAKE_COMMAND} -P "${profiling_remove_rpath}"
            VERBATIM
        )
    endif()
    # Misused profiling macros must fail to compile in both instrumentation modes.
    add_test(NAME tests-isaacsim-common-profiling-macro-contract
        COMMAND ${CMAKE_COMMAND}
            "-DCOMPILER=${CMAKE_CXX_COMPILER}"
            "-DCOMPILER_FRONTEND=${CMAKE_CXX_COMPILER_FRONTEND_VARIANT}"
            "-DCOMPILER_ID=${CMAKE_CXX_COMPILER_ID}"
            "-DINCLUDE_DIRECTORIES=$<JOIN:$<TARGET_PROPERTY:isaacsim-common-profiling,INTERFACE_INCLUDE_DIRECTORIES>,|>"
            "-DWORK_DIRECTORY=${CMAKE_CURRENT_BINARY_DIR}/profiling-macro-contract"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/cmake/ProfilingMacroContract.cmake"
    )
    set_tests_properties(tests-isaacsim-common-profiling-macro-contract PROPERTIES
        LABELS "unit;isaacsim.common.profiling"
    )
    # Each run below filters one doctest case. A renamed case would match nothing and pass, so every run
    # must fail when it executes no case.
    add_test(NAME tests-isaacsim-common-profiling-absent
        COMMAND "${profiling_absent_directory}/$<TARGET_FILE_NAME:tests-isaacsim-common-profiling>"
            "--test-case=Optional profiling supports an absent or preloaded collector"
    )
    set_tests_properties(tests-isaacsim-common-profiling-absent PROPERTIES
        ENVIRONMENT "ISAACSIM_TEST_EXPECT_COLLECTOR_ABSENT=1"
        ENVIRONMENT_MODIFICATION "LD_LIBRARY_PATH=path_list_prepend:${profiling_absent_directory}"
        FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
        LABELS "unit;isaacsim.common.profiling"
    )
    if(OVPC_ENABLE_INSTRUMENTATION)
        add_test(NAME tests-isaacsim-common-profiling-wheel
            COMMAND "${profiling_wheel_directory}/$<TARGET_FILE_NAME:tests-isaacsim-common-profiling>"
                "--test-case=Optional profiling supports an absent or preloaded collector"
        )
        set_tests_properties(tests-isaacsim-common-profiling-wheel PROPERTIES
            ENVIRONMENT "ISAACSIM_TEST_EXPECT_COLLECTOR=1"
            ENVIRONMENT_MODIFICATION "LD_LIBRARY_PATH=path_list_prepend:${profiling_wheel_directory}"
            FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
            LABELS "unit;isaacsim.common.profiling"
        )
        add_test(NAME tests-isaacsim-common-profiling-enabled
            COMMAND tests-isaacsim-common-profiling
                "--test-case=Optional profiling supports an absent or preloaded collector"
        )
        set_tests_properties(tests-isaacsim-common-profiling-enabled PROPERTIES
            ENVIRONMENT "ISAACSIM_TEST_COLLECTOR=$<TARGET_FILE:tests-isaacsim-common-profiling-collector>"
            FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
            LABELS "unit;isaacsim.common.profiling"
        )
        foreach(variant IN ITEMS version-skew missing-symbol)
            add_test(NAME tests-isaacsim-common-profiling-${variant}
                COMMAND tests-isaacsim-common-profiling
                    "--test-case=Optional profiling supports an absent or preloaded collector"
            )
            set_tests_properties(tests-isaacsim-common-profiling-${variant} PROPERTIES
                ENVIRONMENT
                    "ISAACSIM_TEST_COLLECTOR=$<TARGET_FILE:tests-isaacsim-common-profiling-collector-${variant}>;\
ISAACSIM_TEST_EXPECT_COLLECTOR_REJECTED=1"
                FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
                LABELS "unit;isaacsim.common.profiling"
            )
        endforeach()
        if(WIN32)
            add_test(NAME tests-isaacsim-common-profiling-wheel-shallow
                COMMAND "${profiling_wheel_shallow_directory}/$<TARGET_FILE_NAME:tests-isaacsim-common-profiling>"
                    "--test-case=Optional profiling supports an absent or preloaded collector"
            )
            set_tests_properties(tests-isaacsim-common-profiling-wheel-shallow PROPERTIES
                ENVIRONMENT "ISAACSIM_TEST_EXPECT_COLLECTOR=1"
                FAIL_REGULAR_EXPRESSION "test cases: +0 \\|"
                LABELS "unit;isaacsim.common.profiling"
            )
        endif()
    endif()
endif()
