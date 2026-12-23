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
    NAME isaacsim.context.local
    EXPORT_HEADER isaacsim/context/local/Export.h
    EXPORT_MACRO ISAACSIM_CONTEXT_LOCAL_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::context-usd
    PRIVATE_DEPENDENCIES
        isaacsim::common-logging
        isaacsim::common-ovstage
        isaacsim::context-physics
        isaacsim::physics-manager
        isaacsim::usd-openusd
        isaacsim::usd-ovstage
    PUBLIC_CPP_HEADERS
        isaacsim/context/local/LocalContext.hpp
        isaacsim/context/local/details/PublishSet.hpp
        isaacsim/context/local/details/SchemaFallbacks.hpp
    SOURCES
        src/PhysicsPublisher.hpp
        src/PhysicsPublisher.cpp
        src/PublishedColumns.hpp
        src/PhysicsCommandApplier.cpp
        src/RunCommandFiling.hpp
        src/PublishSet.cpp
        src/SchemaFallbacks.cpp
        src/LocalContext.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.context.local RUNTIME_OWNER isaacsim_common)

# The OpenUSD stage needs the native USD runtime, which the Python bindings configuration does not load. The tests run
# a Simulation of isaacsim.simulation over the context's stage, a test-only dependency.
isaacsim_add_cpp_tests(
    MODULE isaacsim.context.local
    REQUIRES_NO_BINDINGS
    SOURCES
        tests/cpp/PublishSet.cpp
        tests/cpp/PublishedColumns.cpp
        tests/cpp/SchemaFallbacks.cpp
        tests/cpp/LocalContext.cpp
        tests/cpp/RunCommandsModel.cpp
    DEPENDENCIES
        isaacsim::common-ovstage
        isaacsim::physics-manager
        isaacsim::physics-registration
        isaacsim::simulation
        isaacsim::usd-openusd
        isaacsim::usd-ovstage
        ovstage::ovstage
)

isaacsim_add_nanobind(
    MODULE isaacsim.context.local
    SOURCES bindings/python/Bindings.cpp
    DEPENDENCIES isaacsim::usd-ovstage
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.context.physics
        isaacsim.context.usd
)

isaacsim_add_python_tests(
    MODULE isaacsim.context.local
    REQUIRES_BINDINGS
)
