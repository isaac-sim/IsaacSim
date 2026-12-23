// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include "isaacsim/common/cuda/Export.h"

#include <filesystem>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace cuda
{

/**
 * @brief CUDA Toolkit libraries that components load at runtime.
 * @details Unlike the driver, the NVIDIA display driver does not install these libraries; they come
 *          from a CUDA Toolkit installation or an NVIDIA Python wheel, so their location varies.
 */
enum class ToolkitLibrary
{
    /** @brief The CUDA runtime, `libcudart` or `cudart64_*.dll`. Override with `ISAACSIM_CUDART_LIBRARY`. */
    eRuntime,
    /** @brief The nvJPEG codec, `libnvjpeg` or `nvjpeg64_*.dll`. Override with `ISAACSIM_NVJPEG_LIBRARY`. */
    eNvJpeg,
};

/**
 * @brief Return the names and paths to try when loading a CUDA Toolkit library, nearest first.
 * @details The list starts with the library's environment override, when it is set and not empty,
 *          then @p discovered, then the current platform's file names for CUDA 13 and CUDA 12. On
 *          Linux, the unversioned development name (for example `libcudart.so`) follows; Windows has
 *          no unversioned name. Pass the list to `isaacsim::common::system::SharedLibrary::openFirst()`.
 * @param[in] library Library to locate.
 * @param[in] discovered Paths the caller found itself, such as libraries inside an NVIDIA Python wheel.
 * @return Candidates in the order to try them.
 * @throws std::invalid_argument If @p library is not a ToolkitLibrary enumerator.
 */
ISAACSIM_COMMON_CUDA_API std::vector<std::filesystem::path> getToolkitLibraryCandidates(
    ToolkitLibrary library, const std::vector<std::filesystem::path>& discovered = {});

} // namespace cuda
} // namespace common
} // namespace isaacsim
