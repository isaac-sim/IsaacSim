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

#include "isaacsim/common/cuda/ToolkitLibrary.hpp"

#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace cuda
{

std::vector<std::filesystem::path> getToolkitLibraryCandidates(ToolkitLibrary library,
                                                               const std::vector<std::filesystem::path>& discovered)
{
#if defined(_WIN32)
    const wchar_t* environment = nullptr;
#else
    const char* environment = nullptr;
#endif
    std::vector<std::filesystem::path> fileNames;
    switch (library)
    {
    case ToolkitLibrary::eRuntime:
#if defined(_WIN32)
        environment = L"ISAACSIM_CUDART_LIBRARY";
#else
        environment = "ISAACSIM_CUDART_LIBRARY";
#endif
#if defined(_WIN32)
        fileNames = { "cudart64_13.dll", "cudart64_12.dll" };
#else
        fileNames = { "libcudart.so.13", "libcudart.so.12", "libcudart.so" };
#endif
        break;
    case ToolkitLibrary::eNvJpeg:
#if defined(_WIN32)
        environment = L"ISAACSIM_NVJPEG_LIBRARY";
#else
        environment = "ISAACSIM_NVJPEG_LIBRARY";
#endif
#if defined(_WIN32)
        fileNames = { "nvjpeg64_13.dll", "nvjpeg64_12.dll" };
#else
        fileNames = { "libnvjpeg.so.13", "libnvjpeg.so.12", "libnvjpeg.so" };
#endif
        break;
    default:
        throw std::invalid_argument("getToolkitLibraryCandidates(): unknown CUDA Toolkit library");
    }

    std::vector<std::filesystem::path> candidates;
    candidates.reserve(1 + discovered.size() + fileNames.size());
    // Read the override in the platform's native encoding: UTF-16 on Windows, where the narrow
    // environment uses the ANSI code page rather than UTF-8.
#if defined(_WIN32)
    const wchar_t* override = _wgetenv(environment);
#else
    const char* override = std::getenv(environment);
#endif
    if (override && *override)
    {
        candidates.emplace_back(override);
    }
    candidates.insert(candidates.end(), discovered.begin(), discovered.end());
    candidates.insert(candidates.end(), fileNames.begin(), fileNames.end());
    return candidates;
}

} // namespace cuda
} // namespace common
} // namespace isaacsim
