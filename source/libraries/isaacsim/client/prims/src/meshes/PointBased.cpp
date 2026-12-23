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
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/meshes/PointBased.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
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

// Shape of a single prim's ragged attribute value: (1, -1) for scalars, (1, -1, components) otherwise.
array::Shape raggedRowShape(int64_t componentCount)
{
    return componentCount > 1 ? array::Shape({ 1, -1, componentCount }) : array::Shape({ 1, -1 });
}

} // namespace

// Point-based attributes are ragged (each prim holds a different number of points, faces, tetrahedra, ...), so they
// are read/written one prim at a time by wrapping a single path with a Prim rather than batching over all of them.
// Values keep the leading batch dimension expected by the attribute accessors: reads have shape (1, ...) and are
// unwrapped with 'at(0)', writes are reshaped to (1, -1) or (1, -1, components).

PointBased::PointBased(std::shared_ptr<interfaces::IContext> context,
                       const interfaces::Paths& paths,
                       const std::string& typeName)
    : Xform(std::move(context), paths, typeName)
{
}

array::Array PointBased::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("PointBased");
}

void PointBased::_setRaggedAttributeValues(const std::string& attributeName,
                                           const std::vector<array::Array>& values,
                                           const char* argumentName,
                                           int64_t componentCount,
                                           const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PointBased._setRaggedAttributeValues");

    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    // Check the number of arrays before writing any, so that a mismatch leaves every prim untouched.
    if (count != 0)
    {
        details::resolveItem(values, 0, count, argumentName);
    }
    const array::Shape shape = raggedRowShape(componentCount);
    this->_forEachSelectedPrim(
        indices,
        [&](const Prim& prim, size_t row) {
            prim.setAttributeValues(attributeName, details::resolveItem(values, row, count, argumentName).reshape(shape));
        });
}

void PointBased::_appendRaggedAttributeWrites(std::vector<interfaces::AttributeWrite>& writes,
                                              const std::string& attributeName,
                                              const std::vector<array::Array>& values,
                                              const char* argumentName,
                                              int64_t componentCount,
                                              const std::optional<array::Array>& indices) const
{
    const std::vector<std::string> paths = _resolveIndexedPaths(indices);
    const array::Shape shape = raggedRowShape(componentCount);
    writes.reserve(writes.size() + paths.size());
    for (size_t row = 0; row < paths.size(); ++row)
    {
        writes.push_back(
            { interfaces::Query(paths[row]), attributeName,
              interfaces::Values(details::resolveItem(values, row, paths.size(), argumentName).reshape(shape)) });
    }
}

std::vector<std::vector<array::Array>> PointBased::_getRaggedAttributes(const std::vector<std::string>& attributeNames,
                                                                        const std::optional<array::Array>& indices,
                                                                        bool allowMissing) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PointBased._getRaggedAttributes");

    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    std::vector<std::vector<array::Array>> result(attributeNames.size());
    for (auto& values : result)
    {
        values.reserve(count);
    }
    this->_forEachSelectedPrim(
        indices,
        [&](const Prim& prim, size_t /*row*/)
        {
            for (size_t column = 0; column < attributeNames.size(); ++column)
            {
                try
                {
                    result[column].push_back(
                        std::get<array::Array>(prim.getAttributeValues(attributeNames[column])).at(0));
                }
                catch (const interfaces::StatusError& error)
                {
                    if (!allowMissing ||
                        interfaces::details::getAbsence(error.getStatus()) != interfaces::details::Absence::eAttribute)
                    {
                        throw;
                    }
                    result[column].emplace_back(std::vector<float>{});
                }
            }
        });
    return result;
}

std::vector<array::Array> PointBased::_getRaggedAttributeValues(const std::string& attributeName,
                                                                const std::optional<array::Array>& indices,
                                                                bool allowMissing) const
{
    return std::move(this->_getRaggedAttributes({ attributeName }, indices, allowMissing).front());
}

std::vector<size_t> PointBased::_getRaggedAttributeSizes(const std::string& attributeName) const
{
    std::vector<size_t> result;
    result.reserve(m_paths.size());
    for (const array::Array& values : this->_getRaggedAttributeValues(attributeName, std::nullopt))
    {
        // Multi-component elements (points, tetrahedra, ...) span the trailing axis, so count along the first one.
        result.push_back(values.ndim() == 0 ? 0 : static_cast<size_t>(values.shape()[0]));
    }
    return result;
}

std::vector<size_t> PointBased::numPoints() const
{
    return this->_getRaggedAttributeSizes("points");
}

void PointBased::setPoints(const std::vector<array::Array>& points, const std::optional<array::Array>& indices) const
{
    std::vector<interfaces::AttributeWrite> writes;
    _appendRaggedAttributeWrites(writes, "points", points, "points", 3, indices);
    if (writes.empty())
    {
        return;
    }
    const auto extents = _computeExtents(points, indices);
    writes.push_back({ _resolveIndexedQuery(indices), "extent", interfaces::Values(extents) });
    prims::details::writeGeometry(*m_dataInterface, writes,
                                  [&]
                                  {
                                      this->_setRaggedAttributeValues("points", points, "points", 3, indices);
                                      this->setAttributeValues("extent", extents, indices);
                                  });
}

std::vector<array::Array> PointBased::getPoints(const std::optional<array::Array>& indices) const
{
    return this->_getRaggedAttributeValues("points", indices);
}

void PointBased::setNormals(const std::vector<array::Array>& normals, const std::optional<array::Array>& indices) const
{
    this->_setRaggedAttributeValues("normals", normals, "normals", 3, indices);
}

std::vector<array::Array> PointBased::getNormals(const std::optional<array::Array>& indices) const
{
    return this->_getRaggedAttributeValues("normals", indices);
}

void PointBased::setDisplayColors(const ColorType& colors, const std::optional<array::Array>& indices) const
{
    this->_setDisplayColors(colors, indices);
}

void PointBased::updateExtents(const std::optional<array::Array>& indices) const
{
    const auto points = this->getPoints(indices);
    if (points.empty())
    {
        return;
    }
    this->setAttributeValues("extent", _computeExtents(points, indices), indices);
}

array::Array PointBased::_computeExtents(const std::vector<array::Array>& points,
                                         const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PointBased.computeExtents");
    const std::size_t count = indices ? indices->size() : m_paths.size();
    std::vector<float> extents;
    extents.reserve(6 * count);
    for (std::size_t index = 0; index < count; ++index)
    {
        const auto& pointValues = details::resolveItem(points, index, count, "points");
        const std::vector<float> extent = details::computeExtent(pointValues.flatten().get<std::vector<float>>());
        extents.insert(extents.end(), extent.begin(), extent.end());
    }
    return array::Array(extents).reshape({ count, 2, 3 });
}

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
