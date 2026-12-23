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

# DmaBufOutput.h uses the OVRTX C ABI types (ovrtx::ovrtx, imported by the rendering group).

isaacsim_add_module(
    NAME isaacsim.rendering.registration
    EXPORT_HEADER isaacsim/rendering/registration/Export.h
    EXPORT_MACRO ISAACSIM_RENDERING_REGISTRATION_API
    PUBLIC_C_HEADERS
        isaacsim/rendering/registration/DmaBufOutput.h
    PUBLIC_CPP_HEADERS
        isaacsim/rendering/registration/ProviderConfig.hpp
    SOURCES
        src/ProviderConfig.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::common-system
    PACKAGE_DEPENDENCIES ovrtx
)
# Headers only: the module neither links nor loads an OVRTX library.
target_include_directories(isaacsim-rendering-registration SYSTEM PUBLIC
    "$<TARGET_PROPERTY:ovrtx::ovrtx,INTERFACE_INCLUDE_DIRECTORIES>")

isaacsim_add_nanobind(
    MODULE isaacsim.rendering.registration
    SOURCES bindings/python/Bindings.cpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.rendering.registration
    SOURCES tests/cpp/TestProviderConfig.cpp
)

isaacsim_add_python_tests(
    MODULE isaacsim.rendering.registration
    REQUIRES_BINDINGS
)
