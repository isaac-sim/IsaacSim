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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/lite/vk/VkConfig.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <ovr/extensions.h>

#include <array>
#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace vk = isaacsim::rendering::lite::vk;
namespace registration = isaacsim::rendering::registration;

/** @brief A provider, passed as the renderer, that records the settings it is given; calls can be made to fail. */
struct FakeProvider
{
    std::vector<ovr_render_settings_v1> shadingCalls;
    ovr_render_settings_v1 shading{ OVR_SHADING_LIT, 1, 1, 1 };
    int occlusionEnabled = -1;
    std::array<float, 4> occlusion{};
    bool failGet = false;
    bool failShading = false;
    bool failOcclusion = false;
    bool failRestore = false;
    bool hasShading = true;
    bool hasOcclusion = true;
};

FakeProvider& providerOf(ovrtx_renderer_t* renderer)
{
    return *reinterpret_cast<FakeProvider*>(renderer);
}

ovrtx_result_t result(bool failed)
{
    return { failed ? OVRTX_API_ERROR : OVRTX_API_SUCCESS };
}

ovrtx_result_t setShading(ovrtx_renderer_t* renderer, const ovr_render_settings_v1* settings)
{
    auto& provider = providerOf(renderer);
    // The first set applies the new settings; a second one restores the previous settings.
    const bool failed = provider.shadingCalls.empty() ? provider.failShading : provider.failRestore;
    provider.shadingCalls.push_back(*settings);
    if (!failed)
    {
        provider.shading = *settings;
    }
    return result(failed);
}

ovrtx_result_t getShading(ovrtx_renderer_t* renderer, ovr_render_settings_v1* settings)
{
    *settings = providerOf(renderer).shading;
    return result(providerOf(renderer).failGet);
}

ovrtx_result_t setOcclusion(ovrtx_renderer_t* renderer, int enabled, float radius, float bias, float intensity, float strength)
{
    auto& provider = providerOf(renderer);
    if (!provider.failOcclusion)
    {
        provider.occlusionEnabled = enabled;
        provider.occlusion = { radius, bias, intensity, strength };
    }
    return result(provider.failOcclusion);
}

ovrtx_result_t getOcclusion(ovrtx_renderer_t*, int*, float*, float*, float*, float*)
{
    return result(false);
}

const ovr_render_settings_extension_v1 g_kShadingTable{ 1, &setShading, &getShading };
const ovr_ao_settings_v1 g_kOcclusionTable{ 1, &setOcclusion, &getOcclusion };

class FakeExtensions final : public registration::ProviderExtensions
{
public:
    explicit FakeExtensions(FakeProvider& provider) : m_provider(provider)
    {
    }

    const void* queryExtension(const char* name) const override
    {
        if (std::strcmp(name, OVR_EXTENSION_RENDER_SETTINGS_V1) == 0 && m_provider.hasShading)
        {
            return &g_kShadingTable;
        }
        if (std::strcmp(name, OVR_EXTENSION_AO_SETTINGS_V1) == 0 && m_provider.hasOcclusion)
        {
            return &g_kOcclusionTable;
        }
        return nullptr;
    }

    void* getRenderer() const override
    {
        return &m_provider;
    }

    std::string getLastError() const override
    {
        return "provider error";
    }

private:
    FakeProvider& m_provider;
};

/** @brief Settings whose values all differ, so swapped fields show. */
vk::VkConfig diffuse()
{
    return vk::VkConfig("/providers/libovrtx-dynamic.so", { vk::ShadingMode::eDiffuse, false, true, true },
                        { false, 0.5f, 0.03f, 2.0f, 0.7f });
}

} // namespace

TEST_SUITE("VkConfig")
{
    TEST_CASE("disables ambient occlusion by default and enables it on request")
    {
        FakeProvider provider;
        const vk::VkConfig defaults;
        CHECK_FALSE(defaults.getAmbientOcclusion().enabled);
        REQUIRE(defaults.apply(FakeExtensions{ provider }));
        CHECK(provider.occlusionEnabled == 0);
        const vk::VkConfig enabled({}, { true });
        REQUIRE(enabled.apply(FakeExtensions{ provider }));
        CHECK(provider.occlusionEnabled == 1);
    }

    TEST_CASE("applies every setting to the provider")
    {
        FakeProvider provider;
        REQUIRE(diffuse().apply(FakeExtensions{ provider }));
        CHECK(provider.shading.shading_mode == OVR_SHADING_DIFFUSE);
        CHECK(provider.shading.global_illumination == 0);
        CHECK(provider.shading.shadows == 1);
        CHECK(provider.shading.reflections == 1);
        CHECK(provider.occlusionEnabled == 0);
        CHECK(provider.occlusion == std::array<float, 4>{ 0.5f, 0.03f, 2.0f, 0.7f });
        const vk::VkConfig lit("/providers/libovrtx-dynamic.so", { vk::ShadingMode::eLit, true, false, false });
        REQUIRE(lit.apply(FakeExtensions{ provider }));
        CHECK(provider.shading.shading_mode == OVR_SHADING_LIT);
        CHECK(provider.shading.global_illumination == 1);
        CHECK(provider.shading.shadows == 0);
        CHECK(provider.shading.reflections == 0);
        CHECK(provider.occlusionEnabled == 0);
    }

    TEST_CASE("a failed ambient occlusion setting restores the previous shading")
    {
        FakeProvider provider;
        provider.failOcclusion = true;
        const auto applied = diffuse().apply(FakeExtensions{ provider });
        REQUIRE_FALSE(applied);
        CHECK(applied.getError().message == "Vulkan ambient occlusion settings failed: provider error");
        REQUIRE(provider.shadingCalls.size() == 2);
        CHECK(provider.shadingCalls[0].shading_mode == OVR_SHADING_DIFFUSE);
        CHECK(provider.shading.shading_mode == OVR_SHADING_LIT);
        CHECK(provider.shading.global_illumination == 1);

        FakeProvider unrestorable;
        unrestorable.failOcclusion = true;
        unrestorable.failRestore = true;
        const auto unrestored = diffuse().apply(FakeExtensions{ unrestorable });
        REQUIRE_FALSE(unrestored);
        CHECK(unrestored.getError().message ==
              "Vulkan ambient occlusion settings failed: provider error; "
              "restoring the previous shading also failed");
    }

    TEST_CASE("a failed shading setting changes nothing else")
    {
        FakeProvider provider;
        provider.failShading = true;
        const auto applied = diffuse().apply(FakeExtensions{ provider });
        REQUIRE_FALSE(applied);
        CHECK(applied.getError().message == "Vulkan shading settings failed: provider error");
        // Nothing changed, so nothing is restored.
        CHECK(provider.shadingCalls.size() == 1);
        CHECK(provider.shading.shading_mode == OVR_SHADING_LIT);
        CHECK(provider.occlusionEnabled == -1);
    }

    TEST_CASE("missing extensions and a failed query change nothing")
    {
        for (const bool shading : { false, true })
        {
            FakeProvider provider;
            provider.hasShading = shading;
            provider.hasOcclusion = !shading;
            const auto missing = diffuse().apply(FakeExtensions{ provider });
            REQUIRE_FALSE(missing);
            CHECK(missing.getError().code == interfaces::StatusCode::eNotSupported);
            CHECK(provider.shadingCalls.empty());
            CHECK(provider.occlusionEnabled == -1);
        }

        FakeProvider provider;
        provider.failGet = true;
        const auto query = diffuse().apply(FakeExtensions{ provider });
        REQUIRE_FALSE(query);
        CHECK(query.getError().message == "Vulkan shading settings query failed: provider error");
        CHECK(provider.shadingCalls.empty());
        CHECK(provider.occlusionEnabled == -1);
    }

    TEST_CASE("names the provider in the lite_vk_provider directory beside the module unless given a library")
    {
        const vk::VkConfig config({ vk::ShadingMode::eUnlit }, { false });
        const std::filesystem::path library = config.getLibrary();
        CHECK(library.is_absolute());
        CHECK(library.filename() ==
              isaacsim::common::system::getSharedLibraryFileName("isaacsim-rendering-lite-vk-provider"));
        CHECK(library.parent_path().filename() == "lite_vk_provider");
        // The build puts the provider in the lite_vk_provider directory beside the module, and beside the test's copy
        // of it.
        CHECK(std::filesystem::is_regular_file(library));
        CHECK(config.getShading().mode == vk::ShadingMode::eUnlit);
        CHECK_FALSE(config.getAmbientOcclusion().enabled);
        CHECK_THROWS_AS(vk::VkConfig({ static_cast<vk::ShadingMode>(42) }), std::invalid_argument);
    }

    TEST_CASE("rejects values the provider would clamp or ignore, and copies every setting")
    {
        CHECK_THROWS_AS(vk::VkConfig(""), std::invalid_argument);
        CHECK_THROWS_AS(vk::VkConfig("/lib.so", {}, { true, -1.0f }), std::invalid_argument);
        CHECK_THROWS_AS(vk::VkConfig("/lib.so", {}, { true, 0.6f, 0.02f, 9.0f }), std::invalid_argument);
        CHECK_THROWS_AS(vk::VkConfig("/lib.so", { static_cast<vk::ShadingMode>(42) }), std::invalid_argument);
        const auto config = diffuse();
        const auto copy = config.copy();
        const auto* typed = dynamic_cast<const vk::VkConfig*>(copy.get());
        REQUIRE(typed);
        CHECK(typed->getLibrary() == config.getLibrary());
        CHECK(typed->getShading() == config.getShading());
        CHECK(typed->getAmbientOcclusion() == config.getAmbientOcclusion());
    }
}
