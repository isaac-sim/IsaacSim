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

#include "isaacsim/rendering/full/rtx/Export.h"

#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <memory>

namespace isaacsim
{
namespace rendering
{
namespace full
{
namespace rtx
{

/**
 * @brief The renderer ID of the RTX renderer: "full.rtx".
 * @details The sensor participant provider token, `isaac:sensor:provider`, of products this renderer renders.
 */
inline constexpr char g_kRendererId[] = "full.rtx";

/**
 * @brief The RTX renderer library of the ovrtx distribution, for RendererConfig::providerConfig.
 * @details The library has no settings of its own. openLibrary() uses, in order: the copy of the ovrtx distribution's
 * libovrtx-dynamic library that the process already loaded, such as the one importing the Python module loads; the
 * library the ISAACSIM_FULL_RTX_LIBRARY environment variable names when that is set and not empty; and libovrtx-dynamic
 * on the library search path. The configuration reads the variable when it is constructed. getLibrary() reports the
 * variable's value, or the file name when it is unset, even when an already loaded copy is used. The library exports
 * its symbols globally, as its plugins require.
 */
class ISAACSIM_RENDERING_FULL_RTX_API RtxConfig final : public registration::ProviderConfig
{
public:
    /** @brief Names the RTX renderer library. */
    RtxConfig();

    /**
     * @brief Opens the RTX renderer library with global symbols.
     * @return The library already loaded under the distribution's file name, or else the named one, or an object whose
     * SharedLibrary::getError() says why opening failed.
     */
    common::system::SharedLibrary openLibrary() const override;

    /** @brief Copies the configuration. */
    std::shared_ptr<const registration::ProviderConfig> clone() const override;
};

} // namespace rtx
} // namespace full
} // namespace rendering
} // namespace isaacsim
