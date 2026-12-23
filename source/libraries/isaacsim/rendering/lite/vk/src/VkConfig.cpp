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

// This translation unit is the only one that includes the provider's extension header.

#include "isaacsim/rendering/lite/vk/VkConfig.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <ovr/extensions.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace vk
{

namespace interfaces = common::interfaces;

namespace
{

/** @brief The provider library installed in the lite_vk_provider directory beside this module. */
std::string bundledProvider()
{
    const std::string fileName = common::system::getSharedLibraryFileName("isaacsim-rendering-lite-vk-provider");
    const auto modulePath = common::system::getModulePath(reinterpret_cast<const void*>(&bundledProvider));
    if (modulePath.empty())
    {
        // Leave the loader to search for it.
        return fileName;
    }
    std::error_code error;
    const auto absolute = std::filesystem::absolute(modulePath, error);
    return ((error ? modulePath : absolute).parent_path() / "lite_vk_provider" / fileName).string();
}

/** @brief Reject a value the provider would clamp, or read as "keep the current value". */
void requireRange(const char* name, float value, float lower, float upper)
{
    if (!std::isfinite(value) || value < lower || value > upper)
    {
        char message[128];
        std::snprintf(message, sizeof(message), "Vulkan ambient occlusion %s must be in [%g, %g]", name,
                      static_cast<double>(lower), static_cast<double>(upper));
        throw std::invalid_argument(message);
    }
}

uint32_t shadingMode(ShadingMode mode)
{
    switch (mode)
    {
    case ShadingMode::eLit:
        return OVR_SHADING_LIT;
    case ShadingMode::eUnlit:
        return OVR_SHADING_UNLIT;
    case ShadingMode::eDiffuse:
        return OVR_SHADING_DIFFUSE;
    case ShadingMode::eFlatDiffuse:
        return OVR_SHADING_FLAT_DIFFUSE;
    }
    throw std::invalid_argument("Unknown Vulkan shading mode");
}

interfaces::Unexpected failure(const registration::ProviderExtensions& extensions, const std::string& operation)
{
    std::string message = "Vulkan " + operation + " failed";
    if (auto error = extensions.getLastError(); !error.empty())
    {
        message += ": " + error;
    }
    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, std::move(message), {} });
}

} // namespace

VkConfig::VkConfig(ShadingSettings shading, AmbientOcclusionSettings ambientOcclusion)
    : VkConfig(bundledProvider(), shading, ambientOcclusion)
{
}

VkConfig::VkConfig(std::string library, ShadingSettings shading, AmbientOcclusionSettings ambientOcclusion)
    : registration::ProviderConfig(std::move(library)), m_shading(shading), m_ambientOcclusion(ambientOcclusion)
{
    if (getLibrary().empty())
    {
        throw std::invalid_argument("VkConfig needs the path of the Vulkan provider library");
    }
    static_cast<void>(shadingMode(m_shading.mode));
    requireRange("radius", m_ambientOcclusion.radius, 1e-4f, 1e4f);
    requireRange("bias", m_ambientOcclusion.bias, 0.0f, 1.0f);
    requireRange("intensity", m_ambientOcclusion.intensity, 0.0f, 8.0f);
    requireRange("strength", m_ambientOcclusion.strength, 0.0f, 1.0f);
}

const ShadingSettings& VkConfig::getShading() const noexcept
{
    return m_shading;
}

const AmbientOcclusionSettings& VkConfig::getAmbientOcclusion() const noexcept
{
    return m_ambientOcclusion;
}

std::shared_ptr<const registration::ProviderConfig> VkConfig::clone() const
{
    return std::make_shared<VkConfig>(*this);
}

interfaces::Result<void> VkConfig::apply(const registration::ProviderExtensions& extensions) const
{
    const auto* settings =
        static_cast<const ovr_render_settings_extension_v1*>(extensions.queryExtension(OVR_EXTENSION_RENDER_SETTINGS_V1));
    const auto* occlusion =
        static_cast<const ovr_ao_settings_v1*>(extensions.queryExtension(OVR_EXTENSION_AO_SETTINGS_V1));
    if (!settings || !occlusion)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                "The renderer library " + getLibrary() + " lacks the Vulkan settings extensions",
                                {} });
    }
    auto* renderer = static_cast<ovrtx_renderer_t*>(extensions.getRenderer());
    // Restored if ambient occlusion fails, so a failure keeps every current setting.
    ovr_render_settings_v1 previous{};
    if (settings->get(renderer, &previous).status != OVRTX_API_SUCCESS)
    {
        return failure(extensions, "shading settings query");
    }
    // The provider replaces all of these at once; switches overridden by Unlit or Diffuse keep their values.
    const ovr_render_settings_v1 shading{ shadingMode(m_shading.mode), m_shading.globalIllumination ? 1u : 0u,
                                          m_shading.shadows ? 1u : 0u, m_shading.reflections ? 1u : 0u };
    if (settings->set(renderer, &shading).status != OVRTX_API_SUCCESS)
    {
        return failure(extensions, "shading settings");
    }
    const auto& ao = m_ambientOcclusion;
    if (occlusion->set(renderer, ao.enabled ? 1 : 0, ao.radius, ao.bias, ao.intensity, ao.strength).status !=
        OVRTX_API_SUCCESS)
    {
        auto failed = failure(extensions, "ambient occlusion settings");
        if (settings->set(renderer, &previous).status != OVRTX_API_SUCCESS)
        {
            failed.getStatus().message += "; restoring the previous shading also failed";
        }
        return failed;
    }
    return {};
}

} // namespace vk
} // namespace lite
} // namespace rendering
} // namespace isaacsim
