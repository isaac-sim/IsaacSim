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

#include "isaacsim/rendering/manager/Export.h"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{

/**
 * @brief RenderProduct attribute holding a pick request: id, then left, top, right, bottom, as float64.
 */
constexpr std::string_view g_kPickRequestAttribute = "isaacsim:viewport:pickRequest";

/**
 * @brief RenderProduct attribute holding the answer to the latest answered pick request, as one string: the request
 * id, then the prim paths hit, nearest first, each on its own line.
 */
constexpr std::string_view g_kPickResultAttribute = "isaacsim:viewport:pickResult";

/**
 * @brief A request to find the prims visible in a region of a RenderProduct.
 */
struct PickRequest
{
    /**
     * @brief Caller-chosen identifier, echoed with the answer; a positive integer below 2^53.
     */
    uint64_t id = 1;

    /**
     * @brief Left edge, normalized to [0, 1] from the left of the product.
     */
    double left = 0.0;

    /**
     * @brief Top edge, normalized to [0, 1] from the top of the product.
     */
    double top = 0.0;

    /**
     * @brief Right edge, just past the last included column, normalized to [0, 1].
     */
    double right = 1.0;

    /**
     * @brief Bottom edge, just past the last included row, normalized to [0, 1].
     */
    double bottom = 1.0;
};

/**
 * @brief The answer to a pick request.
 */
struct PickResult
{
    /**
     * @brief Identifier of the answered request.
     */
    uint64_t id = 0;

    /**
     * @brief Paths of the prims hit, nearest first; empty if nothing was hit.
     */
    std::vector<std::string> paths{};
};

/**
 * @brief Writes a pick request that the Renderer rendering the product answers at its next frame.
 *
 * @param[in,out] data Data access of the simulation, such as a simulation view.
 * @param[in] renderProductPath Path of the RenderProduct prim.
 * @param[in] request Region and identifier.
 *
 * @return Success; StatusCode::eInvalidArgument for an invalid region or identifier; or the write's failure.
 */
ISAACSIM_RENDERING_MANAGER_API common::interfaces::Result<void> requestPick(common::interfaces::IData& data,
                                                                            const std::string& renderProductPath,
                                                                            const PickRequest& request);

/**
 * @brief Reads the answer to the latest answered pick request of a RenderProduct.
 *
 * @param[in] data Data access of the simulation.
 * @param[in] renderProductPath Path of the RenderProduct prim.
 * @param[in] time Time to read at, or the access's default.
 *
 * @return The answer, or the read's failure, such as StatusCode::eInvalidArgument before the first answer.
 */
ISAACSIM_RENDERING_MANAGER_API common::interfaces::Result<PickResult> readPick(
    const common::interfaces::IData& data,
    const std::string& renderProductPath,
    std::optional<common::interfaces::Timestamp> time = std::nullopt);

} // namespace manager
} // namespace rendering
} // namespace isaacsim
