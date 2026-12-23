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

#include "GlSettings.h"

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/lite/gl/GlConfig.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <cstring>
#include <filesystem>
#include <string>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace gl = isaacsim::rendering::lite::gl;
namespace registration = isaacsim::rendering::registration;

/** @brief Settings a fake library received. */
struct Received
{
    int calls = 0;
    int enabled = -1;
    float radius = 0, bias = 0, intensity = 0, strength = 0;
    int grid = -1;
    bool failGrid = false;
};

Received g_received;

ovrtx_result_t setAmbientOcclusion(ovrtx_renderer_t*, int enabled, float radius, float bias, float intensity, float strength)
{
    ++g_received.calls;
    g_received.enabled = enabled;
    g_received.radius = radius;
    g_received.bias = bias;
    g_received.intensity = intensity;
    g_received.strength = strength;
    return { OVRTX_API_SUCCESS };
}

ovrtx_result_t getAmbientOcclusion(ovrtx_renderer_t*, int*, float*, float*, float*, float*)
{
    return { OVRTX_API_SUCCESS };
}

ovrtx_result_t setGridOverlay(ovrtx_renderer_t*, int enabled)
{
    ++g_received.calls;
    g_received.grid = enabled;
    return { g_received.failGrid ? OVRTX_API_ERROR : OVRTX_API_SUCCESS };
}

const isaacsim_lite_gl_settings_v1 g_kSettings{ 1, setAmbientOcclusion, getAmbientOcclusion, setGridOverlay };

/** @brief A library that has the OpenGL settings extension, or none. */
class Library final : public registration::ProviderExtensions
{
public:
    explicit Library(bool hasSettings) : m_hasSettings(hasSettings)
    {
    }

    const void* queryExtension(const char* name) const override
    {
        return m_hasSettings && std::strcmp(name, ISAACSIM_RENDERING_LITE_GL_SETTINGS_V1) == 0 ? &g_kSettings : nullptr;
    }

    void* getRenderer() const override
    {
        return nullptr;
    }

    std::string getLastError() const override
    {
        return "rejected";
    }

private:
    bool m_hasSettings;
};

} // namespace

TEST_SUITE("GlConfig")
{
    TEST_CASE("names the renderer library beside the module by absolute path")
    {
        const gl::GlConfig config;
        const std::filesystem::path library(config.getLibrary());
        CHECK(library.is_absolute());
        // Beside the module this process loaded; tests on Windows load copies staged beside the test executable.
        CHECK(library.filename() ==
              isaacsim::common::system::getSharedLibraryFileName("isaacsim-rendering-lite-gl-provider"));
        CHECK(std::filesystem::is_regular_file(library));
        CHECK_FALSE(config.supportsSelectionOutline());
    }

    TEST_CASE("applies every setting through the library's settings extension")
    {
        g_received = {};
        gl::GlConfig config;
        config.ambientOcclusion = false;
        config.ambientOcclusionRadius = 60.0f;
        config.ambientOcclusionBias = 0.5f;
        config.ambientOcclusionIntensity = 2.0f;
        config.ambientOcclusionStrength = 0.25f;
        config.gridOverlay = true;
        REQUIRE(config.apply(Library(true)));
        CHECK(g_received.enabled == 0);
        CHECK(g_received.radius == 60.0f);
        CHECK(g_received.bias == 0.5f);
        CHECK(g_received.intensity == 2.0f);
        CHECK(g_received.strength == 0.25f);
        CHECK(g_received.grid == 1);

        const auto copied = config.copy();
        CHECK(dynamic_cast<const gl::GlConfig&>(*copied).ambientOcclusionRadius == 60.0f);
    }

    TEST_CASE("rejects settings out of range before changing any, and reports a library that fails")
    {
        g_received = {};
        for (const auto& change : { +[](gl::GlConfig& config) { config.ambientOcclusionRadius = 0.0f; },
                                    +[](gl::GlConfig& config) { config.ambientOcclusionBias = 1.5f; },
                                    +[](gl::GlConfig& config) { config.ambientOcclusionIntensity = -1.0f; },
                                    +[](gl::GlConfig& config) { config.ambientOcclusionStrength = 2.0f; } })
        {
            gl::GlConfig config;
            change(config);
            CHECK(config.apply(Library(true)).getError().code == interfaces::StatusCode::eInvalidArgument);
        }
        CHECK(g_received.calls == 0);
        CHECK(gl::GlConfig().apply(Library(false)).getError().code == interfaces::StatusCode::eNotSupported);
        g_received.failGrid = true;
        const auto failed = gl::GlConfig().apply(Library(true));
        CHECK(failed.getError().code == interfaces::StatusCode::eInternalError);
        CHECK(failed.getError().message == "rejected");
    }
}
