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
    NAME isaacsim_rendering_full_rtx
    MODULES isaacsim.rendering.full.rtx
)
foreach(dependency IN ITEMS common usd rendering)
    isaacsim_add_group_dependency(GROUP isaacsim_rendering_full_rtx DEPENDS_ON isaacsim_${dependency})
endforeach()

# The RTX renderer library comes from the ovrtx distribution, which isaacsim.rendering.manager
# already located to compile against its headers. This module only names the library; the
# participant loads it at runtime, so the module neither bundles nor links against it.
isaacsim_add_module(
    NAME isaacsim.rendering.full.rtx
    EXPORT_HEADER isaacsim/rendering/full/rtx/Export.h
    EXPORT_MACRO ISAACSIM_RENDERING_FULL_RTX_API
    PUBLIC_CPP_HEADERS
        isaacsim/rendering/full/rtx/RtxConfig.hpp
    SOURCES
        src/RtxConfig.cpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-system
        isaacsim::rendering-registration
)

isaacsim_add_nanobind(
    MODULE isaacsim.rendering.full.rtx
    SOURCES bindings/python/Bindings.cpp
    # Importing the package registers its schemas through the manager, so stub generation needs its bindings.
    STUB_PRELOADS
        isaacsim.rendering.registration
        isaacsim.rendering.manager
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.rendering.full.rtx
    SOURCES tests/cpp/TestRtxConfig.cpp
    DEPENDENCIES isaacsim::rendering-manager
)
if(TARGET tests-isaacsim-rendering-full-rtx)
    # Native hosts need the OpenUSD runtime that Python bindings preload on import.
    if(TARGET isaacsim::usd-openusd-standalone)
        target_link_libraries(tests-isaacsim-rendering-full-rtx PRIVATE isaacsim::usd-openusd-standalone)
    endif()
    set_tests_properties(tests-isaacsim-rendering-full-rtx PROPERTIES
        ENVIRONMENT "ISAACSIM_FULL_RTX_LIBRARY=$<TARGET_FILE:ovrtx::ovrtx>"
        RESOURCE_LOCK ovrtx_renderer
    )
endif()

isaacsim_add_python_tests(
    MODULE isaacsim.rendering.full.rtx
    REQUIRES_BINDINGS
)

# The Python tests render with the RTX renderer, as the manager's C++ tests do. Serialize them even
# when CTest runs other libraries in parallel, so cold shader compilation does not contend with itself.
if(TEST tests-python-isaacsim-rendering-full-rtx)
    set_tests_properties(tests-python-isaacsim-rendering-full-rtx PROPERTIES RESOURCE_LOCK ovrtx_renderer)
    # Preserve the last lifecycle phase and Python stacks if native teardown stalls before CTest's timeout.
    set_property(TEST tests-python-isaacsim-rendering-full-rtx APPEND PROPERTY ENVIRONMENT
        "PYTHONUNBUFFERED=1"
        "PYTEST_ADDOPTS=-o faulthandler_timeout=60"
    )
endif()
