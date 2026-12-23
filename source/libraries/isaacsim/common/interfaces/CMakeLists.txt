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

isaacsim_add_header_module(
    NAME isaacsim.common.interfaces
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-exceptions
    PUBLIC_CPP_HEADERS
        isaacsim/common/interfaces/AttributeTable.hpp
        isaacsim/common/interfaces/Cadence.hpp
        isaacsim/common/interfaces/Period.hpp
        isaacsim/common/interfaces/IContext.hpp
        isaacsim/common/interfaces/IData.hpp
        isaacsim/common/interfaces/IParticipant.hpp
        isaacsim/common/interfaces/IPrim.hpp
        isaacsim/common/interfaces/IRendererSelection.hpp
        isaacsim/common/interfaces/ISimulation.hpp
        isaacsim/common/interfaces/ISimulationControl.hpp
        isaacsim/common/interfaces/ISimulationView.hpp
        isaacsim/common/interfaces/IStage.hpp
        isaacsim/common/interfaces/IWaitHandle.hpp
        isaacsim/common/interfaces/Query.hpp
        isaacsim/common/interfaces/StatusError.hpp
        isaacsim/common/interfaces/Types.hpp
        isaacsim/common/interfaces/nanobind/Checked.hpp
        isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp
        isaacsim/common/interfaces/nanobind/ValuesConversion.hpp
        isaacsim/common/interfaces/details/Absence.hpp
        isaacsim/common/interfaces/details/AnchoredCadence.hpp
        isaacsim/common/interfaces/details/IParticipantWorker.hpp
        isaacsim/common/interfaces/details/IRunBoundData.hpp
        isaacsim/common/interfaces/details/RateConversion.hpp
        isaacsim/common/interfaces/details/IExecution.hpp
        isaacsim/common/interfaces/details/ProgressionSchema.hpp
        isaacsim/common/interfaces/details/MaskedUpdate.hpp
        isaacsim/common/interfaces/details/PhysicsFields.hpp
        isaacsim/common/interfaces/details/QueryAccess.hpp
        isaacsim/common/interfaces/details/ResultStorage.hpp
        isaacsim/common/interfaces/details/SimulationRunning.hpp
        isaacsim/common/interfaces/details/TypeNaming.hpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.interfaces
    SOURCES
        tests/cpp/Absence.cpp
        tests/cpp/AnchoredCadence.cpp
        tests/cpp/Cadence.cpp
        tests/cpp/Period.cpp
        tests/cpp/ProgressionSchema.cpp
        tests/cpp/Query.cpp
        tests/cpp/Contracts.cpp
        tests/cpp/IContext.cpp
        tests/cpp/IData.cpp
        tests/cpp/IPrim.cpp
        tests/cpp/IRunBoundData.cpp
        tests/cpp/IStage.cpp
        tests/cpp/MaskedUpdate.cpp
        tests/cpp/PhysicsFields.cpp
        tests/cpp/SimulationRunning.cpp
        tests/cpp/ISimulation.cpp
        tests/cpp/ISimulationView.cpp
        tests/cpp/StatusError.cpp
        tests/cpp/TypeNaming.cpp
        tests/cpp/Types.cpp
        tests/cpp/Result.cpp
        tests/cpp/Values.cpp
)

isaacsim_add_nanobind(
    MODULE isaacsim.common.interfaces
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
)

isaacsim_add_python_tests(
    MODULE isaacsim.common.interfaces
    REQUIRES_BINDINGS
)
