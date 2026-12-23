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

#include "EngineData.hpp"

#include "../../details/Arguments.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/details/TransformAccess.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{
namespace details
{

std::vector<int64_t> readIntegerMetadata(const prims::Prim& prims, std::string_view name)
{
    const array::Array rows = std::get<array::Array>(prims.getAttributeValues(std::string(name), std::nullopt));
    if (rows.ndim() < 1 || rows.shape()[0] == 0)
    {
        throw std::runtime_error("Context metadata '" + std::string(name) + "' has no rows");
    }
    // Every row holds the same values, so read the first one.
    return rows.reshape({ rows.shape()[0], -1 }).get<std::vector<std::vector<int64_t>>>().front();
}

std::vector<int64_t> resolveIndices(const std::optional<array::Array>& indices, int64_t count, const std::string& label)
{
    if (!indices.has_value())
    {
        std::vector<int64_t> allIndices(static_cast<std::size_t>(count));
        std::iota(allIndices.begin(), allIndices.end(), int64_t{ 0 });
        return allIndices;
    }
    std::vector<int64_t> resolved = indices->flatten().get<std::vector<int64_t>>();
    for (int64_t& index : resolved)
    {
        const int64_t original = index;
        if (index < 0)
        {
            index += count;
        }
        if (index < 0 || index >= count)
        {
            throw std::out_of_range(label + " index " + std::to_string(original) + " is out of range [0, " +
                                    std::to_string(count) + ")");
        }
    }
    return resolved;
}

array::Array selectColumns(const array::Array& data,
                           const std::optional<array::Array>& columnIndices,
                           const std::string& label)
{
    if (!columnIndices.has_value())
    {
        return data;
    }
    if (data.ndim() < 2)
    {
        throw std::invalid_argument("Cannot select " + label + " columns of an array of shape " + data.shape().toString());
    }
    return array::take(data, resolveIndices(columnIndices, data.shape()[1], label), 1);
}

array::Array selectComponent(const array::Array& data, int64_t component)
{
    if (data.ndim() != 3)
    {
        throw std::invalid_argument("Expected a 3-D (N, C, K) array, got shape " + data.shape().toString());
    }
    if ((data.shape()[0] == 0 || data.shape()[1] == 0) && component >= 0 && component < data.shape()[2])
    {
        return array::empty({ data.shape()[0], data.shape()[1] }, data.dtype(), data.device());
    }
    // Copy so the result neither aliases a reused engine read buffer nor comes back strided.
    return data.at({ array::slice(), array::slice(), component }).copy();
}

void scatterColumns(array::Array& destination,
                    const std::optional<array::Array>& columnIndices,
                    const array::Array& values,
                    const std::string& label,
                    const std::optional<int64_t>& component)
{
    const std::vector<int64_t> shape = destination.shape().shape();
    if (shape.size() < 2 || (component.has_value() && shape.size() != 3))
    {
        throw std::invalid_argument("Cannot write " + label + " columns of an array of shape " +
                                    destination.shape().toString());
    }
    const std::vector<int64_t> columns =
        columnIndices.has_value() ? resolveIndices(columnIndices, shape[1], label) : std::vector<int64_t>{};
    std::vector<int64_t> sourceShape{ shape[0],
                                      columnIndices.has_value() ? static_cast<int64_t>(columns.size()) : shape[1] };
    if (!component.has_value())
    {
        sourceShape.insert(sourceShape.end(), shape.begin() + 2, shape.end());
    }
    const array::Shape targetShape(sourceShape);
    // An input with exactly the target element count, such as a flat (N*M,) or an (N, M, 1) array, is reshaped
    // rather than broadcast; anything else is broadcast by the write.
    const array::Array source =
        values.size() == targetShape.size() && values.shape() != targetShape ? values.reshape(targetShape) : values;
    if (!destination.isWriteable())
    {
        destination = destination.copy();
    }
    std::vector<array::IndexItem> selection;
    selection.emplace_back(array::slice());
    if (columnIndices.has_value())
    {
        selection.emplace_back(columns);
    }
    else
    {
        selection.emplace_back(array::slice());
    }
    if (component.has_value())
    {
        selection.emplace_back(*component);
    }
    destination.set(array::Index(std::move(selection)), source);
}

std::vector<array::Array> splitArray(const array::Array& data, size_t index)
{
    const auto split = static_cast<int64_t>(index);
    if (data.size() == 0)
    {
        // A view of an empty buffer cannot start past its first component.
        std::vector<int64_t> before = data.shape().shape();
        std::vector<int64_t> after = before;
        before.back() = split;
        after.back() -= split;
        return { array::empty(array::Shape(before), data.dtype(), data.device()),
                 array::empty(array::Shape(after), data.dtype(), data.device()) };
    }
    // Copy so the parts neither alias a reused engine read buffer nor come back strided.
    return { data.at({ array::Ellipsis{}, array::slice(std::nullopt, split) }).copy(),
             data.at({ array::Ellipsis{}, array::slice(split, std::nullopt) }).copy() };
}

array::Array joinArrays(const std::vector<array::Array>& arrays)
{
    // The arrays agree on everything but the last axis, which is the one they are joined along.
    const array::Array& reference = arrays.front();
    std::vector<int64_t> joinedDimensions = reference.shape().shape();
    joinedDimensions.back() = 0;
    for (const array::Array& current : arrays)
    {
        joinedDimensions.back() += current.shape()[-1];
    }
    array::Array joined = array::empty(array::Shape(joinedDimensions), reference.dtype(), reference.device());
    int64_t columnOffset = 0;
    for (const array::Array& current : arrays)
    {
        const int64_t columnCount = current.shape()[-1];
        joined.set({ array::Ellipsis{}, array::slice(columnOffset, columnOffset + columnCount) }, current);
        columnOffset += columnCount;
    }
    return joined;
}

void writeWorldPoseField(const prims::Prim& prims,
                         const std::string& field,
                         int64_t count,
                         const std::optional<array::Array>& positions,
                         const std::optional<array::Array>& orientations,
                         const std::optional<array::Array>& indices,
                         const std::string& rotationFormat)
{
    isaacsim::common::ovstage::details::validateRotationFormat(rotationFormat);
    prims::details::requireAny({ positions.has_value(), orientations.has_value() }, "'positions' and 'orientations'");
    if (count == 0)
    {
        return;
    }
    // Component width carries the selection through the context. A position-only write must preserve
    // the whole linear part of a USD transform, including shear from a non-uniformly scaled parent.
    const auto rows = [count](const array::Array& input, int64_t width) {
        return input.reshape({ -1, width }).broadcastTo({ count, width });
    };
    if (!orientations)
    {
        prims.setAttributeValues(field, rows(*positions, 3), indices);
        return;
    }
    auto rotation = toXyzw(rows(*orientations, 4), rotationFormat);
    if (!positions)
    {
        prims.setAttributeValues(field, rotation, indices);
        return;
    }
    const auto dtype = array::Dtype::promoteDtypes(positions->dtype(), rotation.dtype());
    prims.setAttributeValues(field, joinArrays({ rows(*positions, 3).toDtype(dtype), rotation.toDtype(dtype) }), indices);
}

namespace
{

/**
 * @brief Lay out the values of a context field as an engine does, with rows of @p rowShape.
 * @details An engine returns that layout. A stage holds the field as one flat array per row, which an OpenUSD stage
 *          and the simulation read as `(rows, elements)` and an ovstage stage as `(rows, elements, 1)`, since it keeps
 *          the component axis of a scalar array such as a `float[]` attribute.
 * @param[in] data     Values read from the context.
 * @param[in] name     Field name, used in error messages.
 * @param[in] rowShape Shape of one row, such as `{7}`; a -1 stands for any number of columns, as in `{-1, 7}`.
 * @return @p data, reshaped if its layout differs.
 * @throws interfaces::StatusError if @p data is in none of these layouts.
 */
array::Array toEngineLayout(const array::Array& data, std::string_view name, const std::vector<int64_t>& rowShape)
{
    const std::vector<int64_t> shape = data.shape().shape();
    const auto refuse = [&](const std::string& reason)
    {
        return interfaces::StatusError(
            { interfaces::StatusCode::eInvalidArgument,
              "Values of '" + std::string(name) + "' of shape " + data.shape().toString() + " " + reason,
              {} });
    };
    if (shape.empty())
    {
        throw refuse("have no rows");
    }
    const int64_t rows = shape.front();
    const int64_t rowValues = std::accumulate(shape.begin() + 1, shape.end(), int64_t{ 1 }, std::multiplies<>());
    std::vector<int64_t> layout{ rows };
    layout.insert(layout.end(), rowShape.begin(), rowShape.end());
    const auto anyCount = std::find(layout.begin() + 1, layout.end(), int64_t{ -1 });
    const int64_t components =
        std::accumulate(rowShape.begin(), rowShape.end(), int64_t{ 1 },
                        [](int64_t product, int64_t size) { return size < 0 ? product : product * size; });
    const bool columns = anyCount != layout.end();
    if (columns ? rowValues % components != 0 : rowValues != components)
    {
        throw refuse("hold " + std::to_string(rowValues) + " values per row, which are not " +
                     (columns ? "whole columns of " : "") + std::to_string(components) + " components");
    }
    if (columns)
    {
        *anyCount = rowValues / components;
    }
    if (shape == layout)
    {
        return data;
    }
    if (shape != std::vector<int64_t>{ rows, rowValues } && shape != std::vector<int64_t>{ rows, rowValues, 1 })
    {
        // Such as one vector per point of a mesh, which only matches by its number of values.
        throw refuse("are neither rows of " +
                     array::Shape(std::vector<int64_t>(layout.begin() + 1, layout.end())).toString() +
                     " nor one flat array per row");
    }
    return data.reshape(array::Shape(layout));
}

/**
 * @brief Lay out the values of a context field as toEngineLayout() does, and check the number of columns taken from a
 *        flat array per row against the context metadata @p columnCountName.
 * @details An engine returns as many columns as its topology has, but a flat array holds any whole number of them.
 * @param[in] prims           Prims whose context holds the metadata.
 * @param[in] data            Values read from the context, as for toEngineLayout().
 * @param[in] name            Field name, used in error messages.
 * @param[in] rowShape        Shape of one row, as for toEngineLayout().
 * @param[in] columnCountName Name of the metadata holding the number of columns. If empty, any number is accepted.
 * @return @p data, reshaped if its layout differs.
 * @throws interfaces::StatusError if @p data is in none of the layouts, or holds another number of columns.
 */
array::Array toCheckedEngineLayout(const prims::Prim& prims,
                                   const array::Array& data,
                                   std::string_view name,
                                   const std::vector<int64_t>& rowShape,
                                   std::string_view columnCountName)
{
    array::Array result = toEngineLayout(data, name, rowShape);
    if (columnCountName.empty() || result.shape() == data.shape() || result.shape()[0] == 0)
    {
        // Nothing to check, the values are in the engine's layout, or no row is selected.
        return result;
    }
    const int64_t columnCount = readIntegerMetadata(prims, columnCountName).at(0);
    if (result.shape()[1] != columnCount)
    {
        throw interfaces::StatusError({ interfaces::StatusCode::eInvalidArgument,
                                        "Values of '" + std::string(name) + "' of shape " + data.shape().toString() +
                                            " hold " + std::to_string(result.shape()[1]) + " columns per row, not " +
                                            std::to_string(columnCount),
                                        {} });
    }
    return result;
}

} // namespace

std::tuple<array::Array, array::Array> readSplitField(const prims::Prim& prims,
                                                      std::string_view name,
                                                      const std::vector<int64_t>& rowShape,
                                                      size_t splitIndex,
                                                      const std::optional<array::Array>& indices,
                                                      const std::optional<array::Array>& columnIndices,
                                                      const std::string& label,
                                                      std::string_view columnCountName)
{
    const array::Array values = std::get<array::Array>(prims.getAttributeValues(std::string(name), indices));
    std::vector<array::Array> parts =
        splitArray(toCheckedEngineLayout(prims, values, name, rowShape, columnCountName), splitIndex);
    return { selectColumns(parts[0], columnIndices, label), selectColumns(parts[1], columnIndices, label) };
}

void writeSplitField(const prims::Prim& prims,
                     std::string_view name,
                     const std::vector<int64_t>& rowShape,
                     size_t splitIndex,
                     const std::optional<array::Array>& first,
                     const std::optional<array::Array>& second,
                     const std::optional<array::Array>& indices,
                     const std::optional<array::Array>& columnIndices,
                     const std::string& label,
                     std::string_view columnCountName)
{
    const array::Array current = std::get<array::Array>(prims.getAttributeValues(std::string(name), indices));
    if (current.ndim() > 0 && current.shape()[0] == 0)
    {
        // Nothing is selected.
        return;
    }
    const array::Array engineValues = toCheckedEngineLayout(prims, current, name, rowShape, columnCountName);
    if (engineValues.size() == 0)
    {
        // The rows have no columns.
        return;
    }
    std::vector<array::Array> parts = splitArray(engineValues, splitIndex);
    if (first.has_value())
    {
        scatterColumns(parts[0], columnIndices, *first, label);
    }
    if (second.has_value())
    {
        scatterColumns(parts[1], columnIndices, *second, label);
    }
    // Write in the layout read, since a stage takes one flat array per prim.
    prims.setAttributeValues(std::string(name), joinArrays(parts).reshape(current.shape()), indices);
}

array::Array fromXyzw(const array::Array& orientations, const std::string& rotationFormat)
{
    isaacsim::common::ovstage::details::validateRotationFormat(rotationFormat);
    return isaacsim::common::ovstage::details::fromBackendOrientations(orientations, rotationFormat);
}

array::Array toXyzw(const array::Array& orientations, const std::string& rotationFormat)
{
    isaacsim::common::ovstage::details::validateRotationFormat(rotationFormat);
    return isaacsim::common::ovstage::details::toBackendOrientations(orientations, rotationFormat);
}

} // namespace details
} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
