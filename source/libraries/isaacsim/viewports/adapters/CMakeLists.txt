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
    NAME isaacsim.viewports.adapters
    EXPORT_HEADER isaacsim/viewports/adapters/Export.h
    EXPORT_MACRO ISAACSIM_VIEWPORTS_ADAPTERS_API
    PUBLIC_CPP_HEADERS
        isaacsim/viewports/adapters/RendererOutput.hpp
        isaacsim/viewports/adapters/GizmoOverlay.hpp
        isaacsim/viewports/adapters/EmbeddedVisualizer.hpp
    SOURCES src/RendererOutput.cpp src/GizmoOverlay.cpp src/EmbeddedVisualizer.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-array isaacsim::common-interfaces isaacsim::viewports-manager isaacsim::viewports-visualizers
    PRIVATE_DEPENDENCIES isaacsim::common-frames
)

isaacsim_add_instrumentation(MODULE isaacsim.viewports.adapters RUNTIME_OWNER isaacsim_common)
# The native tests drive ContextOutput through a fake data context that publishes encoded frames.
isaacsim_add_cpp_tests(MODULE isaacsim.viewports.adapters SOURCES tests/cpp/TestAdapters.cpp
    DEPENDENCIES isaacsim::common-frames)
isaacsim_add_nanobind(MODULE isaacsim.viewports.adapters SOURCES bindings/python/Bindings.cpp
    DEPENDENCIES isaacsim::common-frames
    STUB_PRELOADS isaacsim.viewports.manager isaacsim.viewports.visualizers)
# These tests also cover the isaacsim.viewports facade, whose exports resolve to this module and the manager. Each
# renderer's integration tests run in their own process, so native renderer lifetimes never share one.
isaacsim_add_python_tests(MODULE isaacsim.viewports.adapters REQUIRES_BINDINGS TIMEOUT 600
    ISOLATED_FILES test_lite_gl.py test_full_rtx.py test_lite_vk.py)
if(TEST tests-python-isaacsim-viewports-adapters-full_rtx)
    set_tests_properties(
        tests-python-isaacsim-viewports-adapters-full_rtx tests-python-isaacsim-viewports-adapters-lite_vk
        PROPERTIES RESOURCE_LOCK ovrtx_renderer)
endif()
