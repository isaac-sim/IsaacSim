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

#include "../details/GeometryWrites.hpp"
#include "MeshUtils.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/meshes/PointBased.hpp>
#include <isaacsim/client/prims/meshes/Points.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <cstddef>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace meshes
{

namespace
{

array::Array computePaddedExtents(const std::vector<array::Array>& points,
                                  const std::vector<array::Array>& widths,
                                  std::size_t count)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Points.computeExtents");
    std::vector<float> extents;
    extents.reserve(6 * count);
    for (std::size_t index = 0; index < count; ++index)
    {
        const auto& pointValues = details::resolveItem(points, index, count, "points");
        const auto& widthValues = details::resolveItem(widths, index, count, "widths");
        auto halfWidths = widthValues.flatten().get<std::vector<float>>();
        std::transform(
            halfWidths.begin(), halfWidths.end(), halfWidths.begin(), [](float width) { return 0.5f * width; });
        const auto extent = details::computeExtent(pointValues.flatten().get<std::vector<float>>(), halfWidths);
        extents.insert(extents.end(), extent.begin(), extent.end());
    }
    return array::Array(extents).reshape({ count, 2, 3 });
}

} // namespace

Points::Points(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : PointBased(std::move(context), paths, "Points")
{
}

Points Points::define(const std::shared_ptr<interfaces::IContext>& context,
                      const interfaces::Paths& paths,
                      const std::optional<ColorType>& colors)
{
    Points points(context, _definePrims(context, paths, "Points"));
    points.resetXformOpProperties();
    if (colors.has_value())
    {
        points.setDisplayColors(*colors);
    }
    return points;
}

array::Array Points::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Points");
}

void Points::setWidths(const std::vector<array::Array>& widths, const std::optional<array::Array>& indices) const
{
    std::vector<interfaces::AttributeWrite> writes;
    _appendRaggedAttributeWrites(writes, "widths", widths, "widths", 1, indices);
    if (writes.empty())
    {
        return;
    }
    const auto points = this->_getRaggedAttributeValues("points", indices, /*allowMissing=*/true);
    const auto extents = computePaddedExtents(points, widths, points.size());
    writes.push_back({ _resolveIndexedQuery(indices), "extent", interfaces::Values(extents) });
    prims::details::writeGeometry(*m_dataInterface, writes,
                                  [&]
                                  {
                                      this->_setRaggedAttributeValues("widths", widths, "widths", 1, indices);
                                      this->setAttributeValues("extent", extents, indices);
                                  });
}

std::vector<array::Array> Points::getWidths(const std::optional<array::Array>& indices) const
{
    return this->_getRaggedAttributeValues("widths", indices);
}

void Points::setIds(const std::vector<array::Array>& ids, const std::optional<array::Array>& indices) const
{
    this->_setRaggedAttributeValues("ids", ids, "ids", 1, indices);
}

std::vector<array::Array> Points::getIds(const std::optional<array::Array>& indices) const
{
    return this->_getRaggedAttributeValues("ids", indices);
}

void Points::updateExtents(const std::optional<array::Array>& indices) const
{
    const auto attributes = this->_getRaggedAttributes({ "points", "widths" }, indices);
    const std::vector<array::Array>& points = attributes[0];
    if (points.empty())
    {
        return;
    }
    this->setAttributeValues("extent", computePaddedExtents(points, attributes[1], points.size()), indices);
}

array::Array Points::_computeExtents(const std::vector<array::Array>& points,
                                     const std::optional<array::Array>& indices) const
{
    const auto widths = this->_getRaggedAttributeValues("widths", indices, /*allowMissing=*/true);
    return computePaddedExtents(points, widths, widths.size());
}

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
