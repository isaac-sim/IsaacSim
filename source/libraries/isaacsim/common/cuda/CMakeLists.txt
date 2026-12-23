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

# CUDA is a build-only dependency: the public headers expose no CUDA type, and the driver is
# loaded at runtime. Modules that resolve extra entry points with CudaRuntime::getFunction()
# include <cuda.h> through this imported target, which they must link privately so the headers
# never reach their own consumers or the installed SDK.
add_library(isaacsim-cuda-headers INTERFACE IMPORTED GLOBAL)
set_target_properties(isaacsim-cuda-headers PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${CUDAToolkit_INCLUDE_DIRS}"
    INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${CUDAToolkit_INCLUDE_DIRS}"
)

isaacsim_add_module(
    NAME isaacsim.common.cuda
    EXPORT_HEADER isaacsim/common/cuda/Export.h
    EXPORT_MACRO ISAACSIM_COMMON_CUDA_API
    PRIVATE_DEPENDENCIES
        isaacsim::common-exceptions
        isaacsim::common-system
        isaacsim-cuda-headers
    PUBLIC_CPP_HEADERS
        isaacsim/common/cuda/CudaRuntime.hpp
        isaacsim/common/cuda/ToolkitLibrary.hpp
    SOURCES
        src/CudaRuntime.cpp
        src/ToolkitLibrary.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.common.cuda RUNTIME_OWNER isaacsim_common)

if(LINUX)
    target_link_options(isaacsim-common-cuda PRIVATE "-Wl,--exclude-libs,ALL")
endif()

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.cuda
    SOURCES
        tests/cpp/CudaRuntime.cpp
        tests/cpp/ToolkitLibrary.cpp
    DEPENDENCIES
        isaacsim::common-exceptions
        isaacsim-cuda-headers
)

isaacsim_add_nanobind(
    MODULE isaacsim.common.cuda
    SOURCES bindings/python/Bindings.cpp
)

isaacsim_add_python_tests(
    MODULE isaacsim.common.cuda
    REQUIRES_BINDINGS
)
