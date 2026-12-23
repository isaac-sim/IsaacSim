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
    NAME isaacsim.viewports.authoring
    EXPORT_HEADER isaacsim/viewports/authoring/Export.h
    EXPORT_MACRO ISAACSIM_VIEWPORTS_AUTHORING_API
    PUBLIC_CPP_HEADERS isaacsim/viewports/authoring/Manipulation.hpp isaacsim/viewports/authoring/Inspection.hpp
    SOURCES src/Manipulation.cpp src/Inspection.cpp
    PUBLIC_DEPENDENCIES isaacsim::viewports-manager
)

isaacsim_add_instrumentation(MODULE isaacsim.viewports.authoring RUNTIME_OWNER isaacsim_common)
isaacsim_add_nanobind(MODULE isaacsim.viewports.authoring SOURCES bindings/python/Bindings.cpp
    DEPENDENCIES isaacsim::common-array isaacsim::common-interfaces
    STUB_PRELOADS isaacsim.common.interfaces isaacsim.viewports.manager)
isaacsim_add_python_tests(MODULE isaacsim.viewports.authoring REQUIRES_BINDINGS)

isaacsim_add_cpp_tests(MODULE isaacsim.viewports.authoring SOURCES tests/cpp/TestAuthoring.cpp)
