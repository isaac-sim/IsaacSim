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

isaacsim_add_group(
    NAME isaacsim_server_simulation
    MODULES isaacsim.server.simulation
)
foreach(dependency IN ITEMS common protocol_ovsim)
    isaacsim_add_group_dependency(GROUP isaacsim_server_simulation DEPENDS_ON isaacsim_${dependency})
endforeach()

isaacsim_add_module(
    NAME isaacsim.server.simulation
    EXPORT_HEADER isaacsim/server/simulation/Export.h
    EXPORT_MACRO ISAACSIM_SERVER_SIMULATION_API
    PUBLIC_CPP_HEADERS
        isaacsim/server/simulation/SimulationServer.hpp
    SOURCES
        src/ControlRoute.cpp
        src/ParticipantRouter.cpp
        src/SimulationServer.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::protocol-ovsim
)
isaacsim_add_instrumentation(MODULE isaacsim.server.simulation RUNTIME_OWNER isaacsim_common)

# The private routes expose the generated messages of isaacsim.protocol.ovsim, so only modules built in this tree, which
# link that library themselves, use them; the installed SDK declares the server without them.
target_include_directories(isaacsim-server-simulation PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/private")

# Windows bindings carry their own copy of the Protocol OVSim DLLs.
if(WIN32 AND ISAACSIM_ENABLE_PYTHON_BINDINGS)
    isaacsim_add_ovsim_runtime_notices(isaacsim_server_simulation PYTHON)
endif()

# The in-process listener exposes the generated messages of isaacsim.protocol.ovsim, so it is compiled into the one
# target of each build that uses it, the bindings or the C++ tests, rather than into the library's SDK ABI.
isaacsim_add_nanobind(
    MODULE isaacsim.server.simulation
    SOURCES
        bindings/python/Bindings.cpp
        src/InProcessListener.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.protocol.ovsim
)
if(TARGET isaacsim-server-simulation-python)
    target_include_directories(isaacsim-server-simulation-python PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/private")
    target_link_libraries(isaacsim-server-simulation-python PRIVATE ${ISAACSIM_INSTRUMENTATION_TARGET})
endif()

# The tests listen with isaacsim.transport.grpc, which the staged packages provide; the wheel does not depend on it.
isaacsim_add_python_tests(
    MODULE isaacsim.server.simulation
    REQUIRES_BINDINGS
)

# The tests listen with a GrpcListener of isaacsim.transport.grpc, and serve a simulation through a LocalContext of
# isaacsim.context.local; both are test-only dependencies. A LocalContext loads OpenUSD, which a build with Python
# bindings resolves only in a Python process, so the tests build without the bindings, as the remote client's do.
# isaacsim.server.simulation is configured before isaacsim.context, so the Windows test staging cannot walk
# isaacsim.context.local's runtime graph yet; isaacsim.usd.openusd is named here so its OpenUSD plugin registry (usd/)
# is staged beside the tests, which the LocalContext's row type check reads.
isaacsim_add_cpp_tests(
    MODULE isaacsim.server.simulation
    REQUIRES_NO_BINDINGS
    SOURCES
        tests/cpp/ControlRoute.cpp
        tests/cpp/HostContext.cpp
        tests/cpp/InProcessListener.cpp
        tests/cpp/SimulationServer.cpp
    DEPENDENCIES
        isaacsim::context-local
        isaacsim::protocol-ovsim
        isaacsim::simulation
        isaacsim::transport-grpc
        isaacsim::usd-openusd
        isaacsim::usd-ovstage
        Threads::Threads
)
if(TARGET tests-isaacsim-server-simulation)
    # The control route's tests drive the private route directly, and the in-process listener is compiled in.
    target_include_directories(tests-isaacsim-server-simulation PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/private")
    target_sources(tests-isaacsim-server-simulation PRIVATE src/InProcessListener.cpp)
    target_link_libraries(tests-isaacsim-server-simulation PRIVATE ${ISAACSIM_INSTRUMENTATION_TARGET})
endif()
