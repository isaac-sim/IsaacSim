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

#include "isaacsim/rendering/lite/vk/Export.h"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <memory>
#include <string>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace vk
{

/**
 * @brief The renderer ID of the Vulkan renderer: "lite.vk".
 * @details The sensor participant provider token, `isaac:sensor:provider`, of products this renderer renders.
 */
inline constexpr char g_kRendererId[] = "lite.vk";

/**
 * @brief How Vulkan shades surfaces.
 */
enum class ShadingMode
{
    /** @brief Materials, lights, shadows, reflections and global illumination. */
    eLit,
    /** @brief Base color only, without lighting. */
    eUnlit,
    /** @brief Base color with direct Lambert lighting and an approximate dome tint; the fastest lit mode. */
    eDiffuse,
    /** @brief Diffuse shading with each triangle's geometric normal. */
    eFlatDiffuse,
};

/**
 * @brief Shading of a Vulkan renderer; the defaults are the provider's.
 * @details Unlit and the diffuse modes override the effect switches without changing them, so switching back to Lit
 * restores them.
 */
struct ShadingSettings
{
    /** @brief How surfaces are shaded. */
    ShadingMode mode = ShadingMode::eLit;
    /** @brief Indirect diffuse and ambient light. */
    bool globalIllumination = true;
    /** @brief Direct and environment light visibility. */
    bool shadows = true;
    /** @brief Environment specular and clearcoat reflections. */
    bool reflections = true;

    /** @brief Compares every setting. */
    bool operator==(const ShadingSettings& other) const noexcept
    {
        return mode == other.mode && globalIllumination == other.globalIllumination && shadows == other.shadows &&
               reflections == other.reflections;
    }

    /** @brief Compares every setting. */
    bool operator!=(const ShadingSettings& other) const noexcept
    {
        return !(*this == other);
    }
};

/**
 * @brief Screen-space ambient occlusion of a Vulkan renderer, disabled by default.
 */
struct AmbientOcclusionSettings
{
    /** @brief Whether ambient occlusion darkens creases and contacts; set explicitly, so OVR_SSAO has no effect. */
    bool enabled = false;
    /** @brief Sampling radius in world units, in [1e-4, 1e4]. */
    float radius = 0.6f;
    /** @brief Depth bias that suppresses self-occlusion, in [0, 1]. */
    float bias = 0.02f;
    /** @brief Occlusion intensity, in [0, 8]. */
    float intensity = 1.0f;
    /** @brief Blend of the occlusion into lighting, in [0, 1]. */
    float strength = 1.0f;

    /** @brief Compares every setting. */
    bool operator==(const AmbientOcclusionSettings& other) const noexcept
    {
        return enabled == other.enabled && radius == other.radius && bias == other.bias &&
               intensity == other.intensity && strength == other.strength;
    }

    /** @brief Compares every setting. */
    bool operator!=(const AmbientOcclusionSettings& other) const noexcept
    {
        return !(*this == other);
    }
};

/**
 * @brief The Vulkan provider library and its settings, for RendererConfig::providerConfig.
 * @details Every setting applies when the renderer is created, and again when Renderer::setProviderConfig() replaces
 * the configuration; each takes effect at the next frame. Settings are immutable.
 */
class ISAACSIM_RENDERING_LITE_VK_API VkConfig final : public registration::ProviderConfig
{
public:
    /**
     * @brief Names the provider installed in the lite_vk_provider directory beside this module, and its settings.
     * @param[in] shading Shading settings.
     * @param[in] ambientOcclusion Ambient occlusion settings.
     * @throws std::invalid_argument If the shading mode is unknown, or an ambient occlusion value is not finite or out
     * of its range.
     */
    explicit VkConfig(ShadingSettings shading = {}, AmbientOcclusionSettings ambientOcclusion = {});

    /**
     * @brief Names a provider and its settings.
     * @param[in] library Absolute path of the Vulkan provider library.
     * @param[in] shading Shading settings.
     * @param[in] ambientOcclusion Ambient occlusion settings.
     * @throws std::invalid_argument If the library path is empty, the shading mode is unknown, or an ambient occlusion
     * value is not finite or out of its range.
     */
    explicit VkConfig(std::string library, ShadingSettings shading = {}, AmbientOcclusionSettings ambientOcclusion = {});

    /** @brief Returns the shading settings. */
    const ShadingSettings& getShading() const noexcept;

    /** @brief Returns the ambient occlusion settings. */
    const AmbientOcclusionSettings& getAmbientOcclusion() const noexcept;

    /**
     * @brief Sets every setting on the renderer.
     * @param[in] extensions The renderer's library and renderer.
     * @return Success; StatusCode::eNotSupported if the library lacks a Vulkan settings extension; or the
     * library's failure. A failure keeps the current settings.
     */
    common::interfaces::Result<void> apply(const registration::ProviderExtensions& extensions) const override;

    /** @brief Copies the library path and every setting. */
    std::shared_ptr<const registration::ProviderConfig> clone() const override;

private:
    ShadingSettings m_shading;
    AmbientOcclusionSettings m_ambientOcclusion;
};

} // namespace vk
} // namespace lite
} // namespace rendering
} // namespace isaacsim
