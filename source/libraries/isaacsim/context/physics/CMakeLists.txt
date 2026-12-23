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
    NAME isaacsim.context.physics
    EXPORT_HEADER isaacsim/context/physics/Export.h
    EXPORT_MACRO ISAACSIM_CONTEXT_PHYSICS_API
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
    PRIVATE_DEPENDENCIES
        isaacsim::common-array
        isaacsim::physics-manager
        isaacsim::physics-registration
        isaacsim::usd-ovstage
    PUBLIC_CPP_HEADERS
        isaacsim/context/physics/PhysicsContext.hpp
    SOURCES
        src/PhysicsContext.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.context.physics RUNTIME_OWNER isaacsim_common)

isaacsim_add_cpp_tests(
    MODULE isaacsim.context.physics
    SOURCES
        tests/cpp/PhysicsContext.cpp
    DEPENDENCIES
        isaacsim::physics-manager
        isaacsim::physics-registration
        isaacsim::usd-ovstage
)

isaacsim_add_nanobind(
    MODULE isaacsim.context.physics
    SOURCES bindings/python/Bindings.cpp
    # The module installs the blocking-wait hook of isaacsim.usd.ovstage.
    DEPENDENCIES
        isaacsim::usd-ovstage
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.context.physics
    REQUIRES_BINDINGS
)
