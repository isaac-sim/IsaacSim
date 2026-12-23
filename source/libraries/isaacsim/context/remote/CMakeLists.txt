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
    NAME isaacsim_context_remote
    MODULES isaacsim.context.remote
)
foreach(dependency IN ITEMS common usd simulation context protocol_ovsim)
    isaacsim_add_group_dependency(GROUP isaacsim_context_remote DEPENDS_ON isaacsim_${dependency})
endforeach()

isaacsim_add_module(
    NAME isaacsim.context.remote
    EXPORT_HEADER isaacsim/context/remote/Export.h
    EXPORT_MACRO ISAACSIM_CONTEXT_REMOTE_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::common-ovstage
        isaacsim::context-usd
        isaacsim::protocol-ovsim
        isaacsim::simulation
    PRIVATE_DEPENDENCIES
        isaacsim::context-local
        isaacsim::usd-ovstage
        Threads::Threads
    PUBLIC_CPP_HEADERS
        isaacsim/context/remote/RemoteContext.hpp
        isaacsim/context/remote/RemoteExecutionEndpoint.hpp
        isaacsim/context/remote/RemoteSimulationControl.hpp
        isaacsim/context/remote/RemoteSimulationData.hpp
    SOURCES
        src/CallPolicy.cpp
        src/ClientConfig.cpp
        src/JoinedSimulation.cpp
        src/RemoteContext.cpp
        src/RemoteExecutionEndpoint.cpp
        src/RemoteSimulationControl.cpp
        src/RemoteSimulationData.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.context.remote RUNTIME_OWNER isaacsim_common)

# The OpenUSD stage needs the native USD runtime, which the Python bindings configuration does not load. The tests host
# a SimulationServer of isaacsim.server.simulation in the client's process and connect to it with isaacsim.transport.grpc,
# both test-only dependencies.
isaacsim_add_cpp_tests(
    MODULE isaacsim.context.remote
    REQUIRES_NO_BINDINGS
    RESOURCE_DIR resources/tests/isaacsim.context.remote
    SOURCES
        tests/cpp/CallPolicy.cpp
        tests/cpp/ClientConfig.cpp
        tests/cpp/ContextHostGoldens.cpp
        tests/cpp/HostContextServer.cpp
        tests/cpp/JoinedSimulation.cpp
        tests/cpp/JoinedViewParticipant.cpp
        tests/cpp/RemoteContext.cpp
        tests/cpp/RemoteParticipant.cpp
        tests/cpp/WorldStateService.cpp
    DEPENDENCIES
        isaacsim::common-ovstage
        isaacsim::context-local
        isaacsim::physics-manager
        isaacsim::physics-registration
        isaacsim::protocol-ovsim
        isaacsim::server-simulation
        isaacsim::simulation
        isaacsim::transport-grpc
        isaacsim::usd-ovstage
        Threads::Threads
)
# Windows bindings carry their own copy of the Protocol OVSim DLLs.
if(WIN32 AND ISAACSIM_ENABLE_PYTHON_BINDINGS)
    isaacsim_add_ovsim_runtime_notices(isaacsim_context_remote PYTHON)
endif()

isaacsim_add_nanobind(
    MODULE isaacsim.context.remote
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.context.local
        isaacsim.context.usd
        isaacsim.protocol.ovsim
        isaacsim.simulation
)

# The tests import isaacsim.server.simulation and isaacsim.transport.grpc, which the staged packages provide; the wheel
# depends on neither.
isaacsim_add_python_tests(
    MODULE isaacsim.context.remote
    REQUIRES_BINDINGS
)
