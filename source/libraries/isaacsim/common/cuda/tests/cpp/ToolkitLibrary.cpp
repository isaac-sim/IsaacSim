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

#include <doctest/doctest.h>
#include <isaacsim/common/cuda/ToolkitLibrary.hpp>

#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <stdlib.h>
#include <string>
#include <vector>

using namespace isaacsim::common::cuda;

namespace
{

/** @brief Set an environment variable for the lifetime of the scope, then restore its previous value. */
class ScopedEnvironment
{
public:
    ScopedEnvironment(const char* name, const char* value) : m_name(name)
    {
        const char* previous = std::getenv(name);
        m_previous = previous ? previous : "";
        _set(value);
    }
    ~ScopedEnvironment()
    {
        _set(m_previous.c_str());
    }

private:
    void _set(const char* value)
    {
#if defined(_WIN32)
        _putenv_s(m_name.c_str(), value);
#else
        if (*value)
        {
            setenv(m_name.c_str(), value, 1);
        }
        else
        {
            unsetenv(m_name.c_str());
        }
#endif
    }

    std::string m_name;
    std::string m_previous;
};

} // namespace

TEST_SUITE("ToolkitLibrary")
{
    TEST_CASE("invalid library enumerators are rejected")
    {
        CHECK_THROWS_AS(getToolkitLibraryCandidates(static_cast<ToolkitLibrary>(-1)), std::invalid_argument);
    }

    TEST_CASE("candidates list the platform file names, newest CUDA first")
    {
        const ScopedEnvironment runtimeOverride("ISAACSIM_CUDART_LIBRARY", "");
        const ScopedEnvironment nvJpegOverride("ISAACSIM_NVJPEG_LIBRARY", "");
#if defined(_WIN32)
        CHECK_EQ(getToolkitLibraryCandidates(ToolkitLibrary::eRuntime),
                 std::vector<std::filesystem::path>{ "cudart64_13.dll", "cudart64_12.dll" });
        CHECK_EQ(getToolkitLibraryCandidates(ToolkitLibrary::eNvJpeg),
                 std::vector<std::filesystem::path>{ "nvjpeg64_13.dll", "nvjpeg64_12.dll" });
#else
        CHECK_EQ(getToolkitLibraryCandidates(ToolkitLibrary::eRuntime),
                 std::vector<std::filesystem::path>{ "libcudart.so.13", "libcudart.so.12", "libcudart.so" });
        CHECK_EQ(getToolkitLibraryCandidates(ToolkitLibrary::eNvJpeg),
                 std::vector<std::filesystem::path>{ "libnvjpeg.so.13", "libnvjpeg.so.12", "libnvjpeg.so" });
#endif
    }

    TEST_CASE("the environment override comes first, then the discovered paths")
    {
        const ScopedEnvironment nvJpegOverride("ISAACSIM_NVJPEG_LIBRARY", "/opt/custom/nvjpeg-library");
        const std::filesystem::path wheel = "/site-packages/nvidia/cu13/lib/nvjpeg-library";
        const auto candidates = getToolkitLibraryCandidates(ToolkitLibrary::eNvJpeg, { wheel });
        REQUIRE(candidates.size() > 2);
        CHECK_EQ(candidates[0], std::filesystem::path("/opt/custom/nvjpeg-library"));
        CHECK_EQ(candidates[1], wheel);

        // The override applies to its own library only.
        const auto runtime = getToolkitLibraryCandidates(ToolkitLibrary::eRuntime);
        CHECK_NE(runtime.front(), std::filesystem::path("/opt/custom/nvjpeg-library"));
    }
}
