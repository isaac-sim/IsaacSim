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

#include "details/ValueTypes.hpp"
#include "details/WorldStateRows.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/StageLayout.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

namespace
{

namespace array = isaacsim::common::array;

/**
 * @brief The trailing shape that a stage read gives one prim's value of a type, holding @p count numbers.
 * @return The shape, or no value when the type is unknown or does not divide @p count.
 */
std::optional<std::vector<int64_t>> stageElementShape(const std::optional<std::string>& typeName, int64_t count)
{
    const auto type = typeName ? details::findValueType(*typeName) : std::nullopt;
    if (!type || type->dtype.lanes == 0)
    {
        return std::nullopt;
    }
    const auto lanes = static_cast<int64_t>(type->dtype.lanes);
    if (!type->array)
    {
        return count == lanes ? std::optional<std::vector<int64_t>>({ lanes }) : std::nullopt;
    }
    return count % lanes == 0 ? std::optional<std::vector<int64_t>>({ count / lanes, lanes }) : std::nullopt;
}

/** @brief Number of values in the trailing axes of a shape, from @p first on. */
int64_t trailingCount(const std::vector<int64_t>& shape, size_t first)
{
    int64_t count = 1;
    for (size_t axis = first; axis < shape.size(); ++axis)
    {
        count *= shape[axis];
    }
    return count;
}

} // namespace

std::optional<int64_t> valueComponents(std::string_view typeName)
{
    const auto type = details::findValueType(typeName);
    if (!type || type->array || type->dtype.lanes == 0 || details::isText(type->semantic))
    {
        return std::nullopt;
    }
    return static_cast<int64_t>(type->dtype.lanes);
}

common::interfaces::Values toStageLayout(common::interfaces::Values values)
{
    const auto* numbers = std::get_if<array::Array>(&values.getStorage());
    if (!numbers || numbers->ndim() == 0)
    {
        return values;
    }
    const auto shape = numbers->shape().shape();
    std::vector<int64_t> stage{ shape[0] };
    // Values without a type name keep their layout: a one-column shape could hold either a scalar or a one-element
    // array, so only the type says which axis to add.
    const auto element = stageElementShape(values.getTypeName(), trailingCount(shape, 1));
    if (!element)
    {
        return values;
    }
    stage.insert(stage.end(), element->begin(), element->end());
    common::interfaces::Values laidOut(numbers->reshape(array::Shape(stage)));
    laidOut.setTypeName(values.getTypeName());
    return laidOut;
}

common::array::Array toStageLayout(const common::array::Array& row, const std::optional<std::string>& typeName)
{
    const auto element = stageElementShape(typeName, trailingCount(row.shape().shape(), 0));
    if (element)
    {
        return row.reshape(array::Shape(*element));
    }
    return row.ndim() == 0 ? row.reshape(array::Shape({ 1 })) : row;
}

common::interfaces::AttributeTable toStageLayout(common::interfaces::AttributeTable table)
{
    for (auto& column : table.columns)
    {
        for (auto& row : column.rows)
        {
            if (row)
            {
                row = toStageLayout(*row, column.typeName);
            }
        }
    }
    return table;
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
