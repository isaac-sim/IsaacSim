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

#include <isaacsim/common/array/Array.hpp>

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace meshes
{
namespace details
{

namespace array = isaacsim::common::array;

/**
 * @brief Selects the item to apply to the i-th selected prim, broadcasting a single-item list to all of them.
 * @throws std::invalid_argument if @p items holds neither one item nor @p batchSize items.
 */
inline const array::Array& resolveItem(const std::vector<array::Array>& items,
                                       std::size_t index,
                                       std::size_t batchSize,
                                       const char* name)
{
    if (items.size() == 1)
    {
        return items.front();
    }
    if (items.size() != batchSize)
    {
        throw std::invalid_argument("Expected a list of arrays with length 1 or " + std::to_string(batchSize) +
                                    " for '" + name + "', got a list with length " + std::to_string(items.size()));
    }
    return items[index];
}

/**
 * @brief Returns the axis-aligned bounds of XYZ-interleaved @p points as the flat (min, max) pair that the USD
 *        @c extent attribute expects.
 * @details With one entry per point, @p halfWidths pads each point by its own entry on every axis. Any other
 *          non-empty list (a single width, or widths that do not pair up with the points while they are being
 *          resized) pads every point by its largest entry, which keeps the extent conservative. An empty list pads
 *          no point, and an empty point list yields an all-zero extent.
 */
inline std::vector<float> computeExtent(const std::vector<float>& points, const std::vector<float>& halfWidths = {})
{
    std::vector<float> extent(6, 0.0f);
    const std::size_t pointCount = points.size() / 3;
    const bool perPoint = halfWidths.size() == pointCount;
    const float sharedPadding =
        halfWidths.empty() || perPoint ? 0.0f : *std::max_element(halfWidths.begin(), halfWidths.end());
    for (std::size_t point = 0; point < pointCount; ++point)
    {
        const float padding = perPoint ? halfWidths[point] : sharedPadding;
        for (std::size_t component = 0; component < 3; ++component)
        {
            const float value = points[3 * point + component];
            if (point == 0)
            {
                extent[component] = value - padding;
                extent[component + 3] = value + padding;
            }
            else
            {
                extent[component] = std::min(extent[component], value - padding);
                extent[component + 3] = std::max(extent[component + 3], value + padding);
            }
        }
    }
    return extent;
}

} // namespace details
} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
