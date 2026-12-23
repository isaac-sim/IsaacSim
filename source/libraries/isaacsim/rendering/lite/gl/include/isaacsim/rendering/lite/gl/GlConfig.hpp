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

#include "isaacsim/rendering/lite/gl/Export.h"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <memory>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{

/**
 * @brief The renderer ID of the OpenGL renderer: "lite.gl".
 * @details The sensor participant provider token, `isaac:sensor:provider`, of products this renderer renders.
 */
inline constexpr char g_kRendererId[] = "lite.gl";

/**
 * @brief The OpenGL renderer library and its settings, for RendererConfig::providerConfig.
 * @details OpenGL is an OpenGL rasterizer that implements the OVRTX C ABI and needs no CUDA. Its library is installed
 * beside this module, and the configuration names it by absolute path. Every renderer applies all of these settings
 * when it is created and when the settings are replaced. OpenGL draws no selection outlines.
 */
class ISAACSIM_RENDERING_LITE_GL_API GlConfig final : public registration::ProviderConfig
{
public:
    /** @brief Names the OpenGL renderer library installed beside this module, with the default settings. */
    GlConfig();

    /** @brief Darken creases with screen-space ambient occlusion of ambient light. */
    bool ambientOcclusion = true;

    /** @brief Distance in stage units within which geometry occludes; positive. Suit it to the scene's scale. */
    float ambientOcclusionRadius = 0.6f;

    /** @brief Cosine threshold, in [0, 1], below which grazing occluders are ignored. */
    float ambientOcclusionBias = 0.02f;

    /** @brief Scale of the occlusion, in [0, 8]. */
    float ambientOcclusionIntensity = 1.0f;

    /** @brief Blend of the effect into the frame, in [0, 1]. */
    float ambientOcclusionStrength = 1.0f;

    /** @brief Draw the ground grid and axes. */
    bool gridOverlay = false;

    /**
     * @brief Applies the settings through the library's renderer settings extension.
     * @param[in] extensions The renderer's library and renderer.
     * @return Success; eInvalidArgument for a value outside its range, before any setting changes; or eNotSupported or
     *         eInternalError when the library lacks the extension or rejects a setting.
     */
    common::interfaces::Result<void> apply(const registration::ProviderExtensions& extensions) const override;

    /** @brief Returns false: OpenGL draws no selection outlines. */
    bool supportsSelectionOutline() const override;

    /** @brief Copies the configuration and its settings. */
    std::shared_ptr<const registration::ProviderConfig> clone() const override;
};

} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
