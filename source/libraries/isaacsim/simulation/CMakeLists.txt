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

isaacsim_add_group(NAME isaacsim_simulation MODULES isaacsim.simulation)
foreach(dependency IN ITEMS common usd)
    isaacsim_add_group_dependency(GROUP isaacsim_simulation DEPENDS_ON isaacsim_${dependency})
endforeach()

isaacsim_add_module(
    NAME isaacsim.simulation
    EXPORT_HEADER isaacsim/simulation/Export.h
    EXPORT_MACRO ISAACSIM_SIMULATION_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
    PRIVATE_DEPENDENCIES
        isaacsim::common-logging
        isaacsim::common-ovstage
        isaacsim::common-profiling
        isaacsim::usd-ovstage
        Threads::Threads
    PUBLIC_CPP_HEADERS
        isaacsim/simulation/Simulation.hpp
        isaacsim/simulation/SimulationView.hpp
    SOURCES
        src/LocalRunAccess.hpp
        src/PendingTeardowns.hpp
        src/SimulationViewImpl.hpp
        src/StageStore.hpp
        src/Simulation.cpp
        src/SimulationView.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.simulation RUNTIME_OWNER isaacsim_common)

# The local scheduler is an implementation detail: the installed SDK declares only Simulation and SimulationView.
target_include_directories(isaacsim-simulation PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/private")

isaacsim_add_cpp_tests(
    MODULE isaacsim.simulation
    RESOURCE_DIR resources/tests/isaacsim.simulation
    DEPENDENCIES
        isaacsim::common-ovstage
        isaacsim::common-profiling
        isaacsim::usd-ovstage
        ovstage::ovstage
        Threads::Threads
    SOURCES
        tests/cpp/ActivationDeadline.cpp
        tests/cpp/ActivationWaits.cpp
        tests/cpp/Execution.cpp
        tests/cpp/ExecutionControl.cpp
        tests/cpp/LocalExecution.cpp
        tests/cpp/LocalExecutionDynamic.cpp
        tests/cpp/LocalExecutionEndpoint.cpp
        tests/cpp/LocalExecutionErrors.cpp
        tests/cpp/LocalExecutionOutputFacts.cpp
        tests/cpp/LocalExecutionPausing.cpp
        tests/cpp/LocalExecutionReactive.cpp
        tests/cpp/LocalExecutionSuspension.cpp
        tests/cpp/OrdinalMapping.cpp
        tests/cpp/Participant.cpp
        tests/cpp/PublicationGate.cpp
        tests/cpp/ReactiveActivations.cpp
        tests/cpp/RunAccess.cpp
        tests/cpp/RunState.cpp
        tests/cpp/Simulation.cpp
        tests/cpp/WorldStore.cpp
        tests/cpp/WriteAdmission.cpp
    LABELS
        contract
        threading
)

isaacsim_add_nanobind(
    MODULE isaacsim.simulation
    SOURCES bindings/python/Bindings.cpp
    # The module installs the blocking-wait hook of isaacsim.usd.ovstage.
    DEPENDENCIES
        isaacsim::usd-ovstage
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.simulation
    REQUIRES_BINDINGS
    LABELS
        contract
)

if(TARGET tests-isaacsim-simulation)
    # The scheduler's unit tests drive the private details directly.
    target_include_directories(tests-isaacsim-simulation PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/private")
endif()

# Native test hosts do not run the Python OpenUSD preload used by the binding build.
if(TARGET tests-isaacsim-simulation AND TARGET isaacsim::usd-openusd-standalone)
    target_link_libraries(tests-isaacsim-simulation PRIVATE isaacsim::usd-openusd-standalone)
endif()
