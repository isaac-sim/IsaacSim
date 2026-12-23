# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

if(NOT DEFINED ISAACSIM_CMAKE_MINIMUM_VERSION OR NOT DEFINED ISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION)
    message(FATAL_ERROR "Configure this example through the examples runner")
endif()
cmake_minimum_required(VERSION ${ISAACSIM_CMAKE_MINIMUM_VERSION}...${ISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION})
project(IsaacSimRenderCubeCppPython LANGUAGES CXX)

if(NOT DEFINED ISAACSIM_CXX_STANDARD OR NOT DEFINED ISAACSIM_PYTHON_VERSION)
    message(FATAL_ERROR "Toolchain requirements were not provided by the examples runner")
endif()

find_package(Python "${ISAACSIM_PYTHON_VERSION}" EXACT REQUIRED COMPONENTS Interpreter Development.Module)
find_package(isaacsim_common CONFIG REQUIRED)
find_package(isaacsim_client CONFIG REQUIRED)
find_package(isaacsim_context CONFIG REQUIRED)
find_package(isaacsim_simulation CONFIG REQUIRED)
find_package(isaacsim_physics CONFIG REQUIRED)
find_package(isaacsim_physics_engines_physx CONFIG REQUIRED)
find_package(isaacsim_rendering_full_rtx CONFIG REQUIRED)
# The sensors packages depend on ovsensors, which ships its CMake package inside its Python
# distribution, so it resolves against the environment that installed it rather than against an
# Isaac Sim prefix. The examples runner puts its Python runtime dependencies on CMAKE_PREFIX_PATH for
# that reason.
find_package(isaacsim_sensors_outputs CONFIG REQUIRED)
find_package(isaacsim_sensors_participant CONFIG REQUIRED)
find_package(isaacsim_sensors_rendered CONFIG REQUIRED)

Python_add_library(_render_cube_cpp MODULE WITH_SOABI Bindings.cpp)
target_compile_features(_render_cube_cpp PRIVATE "cxx_std_${ISAACSIM_CXX_STANDARD}")
set_target_properties(_render_cube_cpp PROPERTIES
    CXX_EXTENSIONS OFF
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python"
)
foreach(configuration DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    set_target_properties(_render_cube_cpp PROPERTIES
        "LIBRARY_OUTPUT_DIRECTORY_${configuration}" "${CMAKE_BINARY_DIR}/python"
        "RUNTIME_OUTPUT_DIRECTORY_${configuration}" "${CMAKE_BINARY_DIR}/python"
    )
endforeach()
target_link_libraries(_render_cube_cpp PRIVATE
    isaacsim::common-array
    isaacsim::client-prims
    isaacsim::client-stage
    isaacsim::context-local
    isaacsim::simulation
    isaacsim::physics-manager
    isaacsim::rendering-full-rtx
    isaacsim::sensors-outputs
    isaacsim::sensors-participant
    isaacsim::sensors-rendered
)

if(WIN32)
    # Windows resolves an extension's dependencies while importing it, and reuses a library already
    # loaded under the same name. Copying the SDK beside the extension would therefore shadow the
    # libraries the Python distributions load and splice two runtimes into one process, so the SDK
    # is read where it was installed instead. That also keeps the libraries reaching their payloads
    # through a hop relative to themselves, such as the schema trees and the ../plugins ovphysx
    # hardcodes, beside the payloads they expect.
    #
    # main.py registers these directories before the import that resolves them, because nothing at
    # runtime reveals which SDK the example was linked against. ovsensors is absent here: it ships as
    # a Python distribution whose runtime main.py loads by importing isaacsim.sensors.rendered.
    #
    # They are recorded relative to this generated module, which main.py resolves them against. A
    # build tree that moves after being built carries the SDK installed beside it, so an absolute
    # path would name the directory the example was built in rather than the one it runs from.
    string(JOIN "\n" _render_cube_runtime_content
        "RUNTIME_DIRECTORIES = ["
        "    r\"$<PATH:RELATIVE_PATH,$<TARGET_FILE_DIR:isaacsim::physics_engines-physx>,${CMAKE_BINARY_DIR}/python>\","
        "]"
        ""
    )
    file(GENERATE
        OUTPUT "${CMAKE_BINARY_DIR}/python/_render_cube_runtime.py"
        CONTENT "${_render_cube_runtime_content}"
    )
endif()
