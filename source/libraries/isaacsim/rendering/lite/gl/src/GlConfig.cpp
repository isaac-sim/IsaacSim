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

#include "isaacsim/rendering/lite/gl/GlConfig.hpp"

#include "GlSettings.h"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>
#include <utility>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{

namespace
{

namespace interfaces = common::interfaces;

/** @brief The renderer library installed beside this module. */
std::string library()
{
    const std::string fileName = common::system::getSharedLibraryFileName("isaacsim-rendering-lite-gl-provider");
    const auto modulePath = common::system::getModulePath(reinterpret_cast<const void*>(&library));
    if (modulePath.empty())
    {
        return fileName;
    }
    std::error_code error;
    const auto absolute = std::filesystem::absolute(modulePath, error);
    return ((error ? modulePath : absolute).parent_path() / fileName).string();
}

interfaces::Unexpected failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

bool inRange(float value, float low, float high)
{
    return std::isfinite(value) && value >= low && value <= high;
}

} // namespace

GlConfig::GlConfig() : registration::ProviderConfig(library())
{
}

common::interfaces::Result<void> GlConfig::apply(const registration::ProviderExtensions& extensions) const
{
    // Checked first, so a rejected replacement changes nothing.
    if (!std::isfinite(ambientOcclusionRadius) || ambientOcclusionRadius <= 0.0f ||
        !inRange(ambientOcclusionBias, 0.0f, 1.0f) || !inRange(ambientOcclusionIntensity, 0.0f, 8.0f) ||
        !inRange(ambientOcclusionStrength, 0.0f, 1.0f))
    {
        return failure(interfaces::StatusCode::eInvalidArgument,
                       "OpenGL ambient occlusion needs a positive radius, a bias and strength in [0, 1], and an intensity "
                       "in [0, 8]");
    }
    const auto* settings = static_cast<const isaacsim_lite_gl_settings_v1*>(
        extensions.queryExtension(ISAACSIM_RENDERING_LITE_GL_SETTINGS_V1));
    if (!settings || settings->version < 1)
    {
        return failure(interfaces::StatusCode::eNotSupported, "The renderer library has no OpenGL settings");
    }
    auto* renderer = static_cast<ovrtx_renderer_t*>(extensions.getRenderer());
    if (settings->set_ambient_occlusion(renderer, ambientOcclusion ? 1 : 0, ambientOcclusionRadius,
                                        ambientOcclusionBias, ambientOcclusionIntensity, ambientOcclusionStrength)
                .status != OVRTX_API_SUCCESS ||
        settings->set_grid_overlay(renderer, gridOverlay ? 1 : 0).status != OVRTX_API_SUCCESS)
    {
        return failure(interfaces::StatusCode::eInternalError, extensions.getLastError());
    }
    return {};
}

bool GlConfig::supportsSelectionOutline() const
{
    return false;
}

std::shared_ptr<const registration::ProviderConfig> GlConfig::clone() const
{
    return std::make_shared<GlConfig>(*this);
}

} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
