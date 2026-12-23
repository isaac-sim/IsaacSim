# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

if(NOT DEFINED ISAACSIM_CMAKE_MINIMUM_VERSION OR NOT DEFINED ISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION)
    message(FATAL_ERROR "Configure this example through the examples runner")
endif()
cmake_minimum_required(VERSION ${ISAACSIM_CMAKE_MINIMUM_VERSION}...${ISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION})
project(IsaacSimSimulationMultiprocess LANGUAGES CXX)

if(NOT DEFINED ISAACSIM_CXX_STANDARD)
    message(FATAL_ERROR "ISAACSIM_CXX_STANDARD was not provided by the examples runner")
endif()

find_package(isaacsim_common CONFIG REQUIRED)
find_package(isaacsim_context CONFIG REQUIRED)
find_package(isaacsim_simulation CONFIG REQUIRED)
find_package(isaacsim_context_remote CONFIG REQUIRED)
find_package(isaacsim_server_simulation CONFIG REQUIRED)
find_package(isaacsim_transport_grpc CONFIG REQUIRED)
find_package(isaacsim_usd CONFIG REQUIRED)
find_package(Threads REQUIRED)

add_executable(simulation_multiprocess Main.cpp)
target_compile_features(simulation_multiprocess PRIVATE "cxx_std_${ISAACSIM_CXX_STANDARD}")
set_target_properties(simulation_multiprocess PROPERTIES
    CXX_EXTENSIONS OFF
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
foreach(configuration DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    set_target_properties(simulation_multiprocess PROPERTIES
        "RUNTIME_OUTPUT_DIRECTORY_${configuration}" "${CMAKE_BINARY_DIR}/bin"
    )
endforeach()
target_link_libraries(simulation_multiprocess PRIVATE
    isaacsim::common-interfaces
    isaacsim::context-local
    isaacsim::simulation
    isaacsim::context-remote
    isaacsim::server-simulation
    isaacsim::transport-grpc
    Threads::Threads
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # A native executable has no Python entry point to preload OpenUSD. Use the
    # runtime shipped in the native SDK, including its Python library when present.
    get_filename_component(isaacsim_usd_library_dir "${isaacsim_usd_DIR}/../.." ABSOLUTE)
    file(GLOB isaacsim_usd_runtime_libraries LIST_DIRECTORIES FALSE
        "${isaacsim_usd_library_dir}/libusd_*.so"
        "${isaacsim_usd_library_dir}/libpython*.so"
        "${isaacsim_usd_library_dir}/libtbb.so*"
        "${isaacsim_usd_library_dir}/libMaterialX*.so*"
    )
    if(NOT isaacsim_usd_runtime_libraries)
        message(FATAL_ERROR "The native USD SDK is missing its OpenUSD runtime libraries")
    endif()
    target_link_libraries(simulation_multiprocess PRIVATE
        "-Wl,--no-as-needed"
        ${isaacsim_usd_runtime_libraries}
        "-Wl,--as-needed"
    )
endif()
