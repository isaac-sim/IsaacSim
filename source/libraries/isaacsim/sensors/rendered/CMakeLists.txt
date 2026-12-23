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

# Skipped when ovsensors is not complete, or when the rendering group has not imported the OVRTX SDK, whose C ABI
# headers declare the ovsensors OVRTX provider's factory.
include(IsaacSimOvsensors)
isaacsim_find_ovsensors(isaacsim_sensors_rendered)
if(NOT TARGET ovrtx::ovrtx)
    message(STATUS "Skipping isaacsim_sensors_rendered; the OVRTX SDK is not available")
    return()
endif()
# A failed provider creation names the OVRTX version that the provider requires, which a complete ovsensors package
# declares.
if(NOT DEFINED OVSENSORS_OVRTX_VERSION_MAJOR OR NOT DEFINED OVSENSORS_OVRTX_VERSION_MINOR)
    message(FATAL_ERROR "The ovsensors package in ${ovsensors_DIR} does not declare the OVRTX version its provider "
        "requires (OVSENSORS_OVRTX_VERSION_MAJOR and OVSENSORS_OVRTX_VERSION_MINOR in ovsensors_version.cmake)")
endif()

isaacsim_add_group(
    NAME isaacsim_sensors_rendered
    MODULES
        isaacsim.sensors.rendered
)

foreach(_sensors_dependency IN ITEMS
    isaacsim_common
    isaacsim_usd
    isaacsim_sensors_interfaces
)
    isaacsim_add_group_dependency(
        GROUP isaacsim_sensors_rendered
        DEPENDS_ON ${_sensors_dependency}
    )
endforeach()

# makeRenderProvider (RenderProvider.hpp) creates the provider that renders sensors through a library that implements
# the OVRTX C ABI (OVRTX, OpenGL, Vulkan): the ovsensors OVRTX provider, which this module links. A sensor participant
# runs it as an isaacsim.sensors.interfaces SensorProvider.
get_filename_component(_ovsensors_package_dir "${ovsensors_DIR}/../../.." ABSOLUTE)
find_library(_ovsensors_provider_ovrtx_library NAMES ovsensors_provider_ovrtx
    PATHS "${_ovsensors_package_dir}/bin" "${_ovsensors_package_dir}/lib" NO_DEFAULT_PATH REQUIRED)

isaacsim_add_module(
    NAME isaacsim.sensors.rendered
    EXPORT_HEADER isaacsim/sensors/rendered/Export.h
    EXPORT_MACRO ISAACSIM_SENSORS_RENDERED_API
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/rendered/RenderProvider.hpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::sensors-interfaces
    PACKAGE_DEPENDENCIES
        ovsensors
    PRIVATE_DEPENDENCIES
        isaacsim::common-logging
        isaacsim::common-system
    SOURCES
        src/RenderProvider.cpp
)

set(_sensors_rendered_target isaacsim-sensors-rendered)
target_link_libraries(${_sensors_rendered_target}
    PUBLIC ovsensors::ovsensors_headers
    PRIVATE "${_ovsensors_provider_ovrtx_library}"
)
# The provider's header declares its factory over the OVRTX C ABI types, from the ovrtx package the rendering group
# imports.
target_include_directories(${_sensors_rendered_target} PRIVATE
    "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>")
# The OVRTX major and minor version that the provider requires of a library, as the ovsensors package declares it, so a
# failed creation can tell a library that implements another version.
target_compile_definitions(${_sensors_rendered_target} PRIVATE
    ISAACSIM_SENSORS_RENDERED_OVRTX_MAJOR=${OVSENSORS_OVRTX_VERSION_MAJOR}
    ISAACSIM_SENSORS_RENDERED_OVRTX_MINOR=${OVSENSORS_OVRTX_VERSION_MINOR})
# Append, so the module's own $ORIGIN entry stays.
set_property(TARGET ${_sensors_rendered_target} APPEND PROPERTY BUILD_RPATH "${_ovsensors_package_dir}/bin")
# The installed module needs the ovsensors runtime, which the ovsensors package provides outside the install prefix, so
# the install contract's consumers run with its bin/ directory on the library path.
set_property(TARGET ${_sensors_rendered_target} PROPERTY
    ISAACSIM_INSTALL_CONTRACT_RUNTIME_DIRECTORIES "${_ovsensors_package_dir}/bin")

isaacsim_add_nanobind(
    MODULE isaacsim.sensors.rendered
    SOURCES bindings/python/Bindings.cpp
    DEPENDENCIES
        isaacsim::common-system
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.sensors.interfaces
)

# Cold renderer pipelines and shader compilation can take minutes on CI.
isaacsim_add_python_tests(
    MODULE isaacsim.sensors.rendered
    REQUIRES_BINDINGS
    TIMEOUT 1200
)
if(TEST tests-python-isaacsim-sensors-rendered)
    # The suite renders with the same GPU resources as the OVRTX suites.
    set_tests_properties(tests-python-isaacsim-sensors-rendered PROPERTIES RESOURCE_LOCK ovrtx_renderer)
    if(WIN32)
        # The suite renders with OpenGL, Vulkan and OVRTX and needs exclusive graphics access on Windows, as the
        # OpenGL, viewer and viewport adapter suites do: suites that ran concurrently hung while it rendered. Windows CI
        # runs it in about 9 minutes with empty shader caches and 3 with its own.
        set_tests_properties(tests-python-isaacsim-sensors-rendered PROPERTIES TIMEOUT 2400 RUN_SERIAL TRUE)
        # Some Windows CI machines spend minutes in the first step of every OVRTX simulation. Each test slower than a
        # minute prints the longest pauses in the OVRTX log, to show where that time goes.
        set_property(TEST tests-python-isaacsim-sensors-rendered APPEND PROPERTY ENVIRONMENT
            "ISAACSIM_SENSORS_REPORT_SLOW_TESTS_S=60")
    endif()
    # Each test reports its duration, and one still running after 300 s dumps every thread's stack past pytest's output
    # capture, so a slow or hung test shows where its time goes.
    set_property(TEST tests-python-isaacsim-sensors-rendered APPEND PROPERTY ENVIRONMENT_MODIFICATION
        "PYTEST_ADDOPTS=string_append: -o faulthandler_timeout=300 -o console_output_style=times")
    # Unbuffered output keeps the last test's lines when CTest's timeout kills the suite.
    set_property(TEST tests-python-isaacsim-sensors-rendered APPEND PROPERTY ENVIRONMENT "PYTHONUNBUFFERED=1")

    # Stand-in renderer libraries that export the OVRTX C ABI and render nothing, so tests can make ovsensors refuse a
    # library. Each entry is a name, how far the stand-in's OVRTX major and minor versions are from the provider's,
    # whether it exports ovrtx_get_version and ovrtx_wait_op, whether ovrtx_get_version leaves the calling thread's last
    # error in place, as OVRTX 0.7 does, and whether it marks its load in a file. Each test that keeps a stand-in loaded
    # has one of its own. The suite finds each in ISAACSIM_TEST_STAND_IN_<NAME>, such as
    # ISAACSIM_TEST_STAND_IN_OTHER_MINOR.
    foreach(_stand_in IN ITEMS
        "other-minor:0:1:1:1:0:0"
        "other-major:1:0:1:1:0:0"
        "no-version:0:0:0:1:0:0"
        "no-wait-op:0:0:1:0:0:0"
        "fails-to-start:0:0:1:1:0:0"
        "keeps-errors-no-wait-op:0:0:1:0:1:0"
        "keeps-errors-fails-to-start:0:0:1:1:1:0"
        "nul-path:0:0:1:1:0:1"
    )
        string(REPLACE ":" ";" _stand_in "${_stand_in}")
        list(GET _stand_in 0 _stand_in_name)
        list(GET _stand_in 1 _stand_in_major_offset)
        list(GET _stand_in 2 _stand_in_minor_offset)
        list(GET _stand_in 3 _stand_in_exports_version)
        list(GET _stand_in 4 _stand_in_exports_wait_op)
        list(GET _stand_in 5 _stand_in_keeps_errors)
        list(GET _stand_in 6 _stand_in_marks_load)
        math(EXPR _stand_in_major "${OVSENSORS_OVRTX_VERSION_MAJOR} + ${_stand_in_major_offset}")
        math(EXPR _stand_in_minor "${OVSENSORS_OVRTX_VERSION_MINOR} + ${_stand_in_minor_offset}")
        set(_stand_in_target tests-isaacsim-sensors-rendered-${_stand_in_name})
        add_library(${_stand_in_target} SHARED tests/cpp/StandInRenderer.cpp)
        isaacsim_apply_build_options(${_stand_in_target})
        target_include_directories(${_stand_in_target} PRIVATE
            "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>")
        target_compile_definitions(${_stand_in_target} PRIVATE
            ISAACSIM_TEST_STAND_IN_MAJOR=${_stand_in_major}
            ISAACSIM_TEST_STAND_IN_MINOR=${_stand_in_minor}
            ISAACSIM_TEST_STAND_IN_EXPORTS_VERSION=${_stand_in_exports_version}
            ISAACSIM_TEST_STAND_IN_EXPORTS_WAIT_OP=${_stand_in_exports_wait_op}
            ISAACSIM_TEST_STAND_IN_KEEPS_ERRORS=${_stand_in_keeps_errors}
            ISAACSIM_TEST_STAND_IN_MARKS_LOAD=${_stand_in_marks_load})
        set_target_properties(${_stand_in_target} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/stand-in-renderers"
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/stand-in-renderers"
            WINDOWS_EXPORT_ALL_SYMBOLS ON)
        add_dependencies(stage-isaacsim-sensors-rendered-python-tests ${_stand_in_target})
        string(TOUPPER "${_stand_in_name}" _stand_in_variable)
        string(REPLACE "-" "_" _stand_in_variable "${_stand_in_variable}")
        set_property(TEST tests-python-isaacsim-sensors-rendered APPEND PROPERTY ENVIRONMENT
            "ISAACSIM_TEST_STAND_IN_${_stand_in_variable}=$<TARGET_FILE:${_stand_in_target}>")
    endforeach()
endif()
