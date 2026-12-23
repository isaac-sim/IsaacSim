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
    NAME isaacsim.viewports.manager
    EXPORT_HEADER isaacsim/viewports/manager/Export.h
    EXPORT_MACRO ISAACSIM_VIEWPORTS_MANAGER_API
    PUBLIC_CPP_HEADERS
        isaacsim/viewports/manager/nanobind/MetadataCaster.hpp
        isaacsim/viewports/manager/nanobind/FrameCaster.hpp
        isaacsim/viewports/manager/nanobind/ConnectionCaster.hpp
        isaacsim/viewports/manager/Frame.hpp
        isaacsim/viewports/manager/ViewportManager.hpp
    SOURCES
        src/Frame.cpp
        src/ViewportManager.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-frames
    PRIVATE_DEPENDENCIES
        Threads::Threads
)

isaacsim_add_instrumentation(MODULE isaacsim.viewports.manager RUNTIME_OWNER isaacsim_common)
isaacsim_add_nanobind(MODULE isaacsim.viewports.manager SOURCES bindings/python/Bindings.cpp)
isaacsim_add_python_tests(MODULE isaacsim.viewports.manager REQUIRES_BINDINGS)
isaacsim_add_cpp_tests(
    MODULE isaacsim.viewports.manager
    SOURCES tests/cpp/TestManager.cpp
    DEPENDENCIES Threads::Threads
)
