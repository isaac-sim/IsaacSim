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


/**
 * @file
 * @brief Several attributes of the same prims, read together from one consistent state, unless the provider documents
 * a table composed from live reads.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>

#include <algorithm>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief The rows of one attribute in an AttributeTable, one per path of the table.
 */
struct AttributeColumn
{
    std::string attribute; ///< Attribute name.
    std::vector<std::optional<array::Array>> rows; ///< One row per AttributeTable::paths; no value if absent.
    std::optional<std::string> typeName; ///< Declared type that every present row shares, or no value.
};

/**
 * @brief Several attributes of the same prims, read together from one consistent state, unless the provider documents
 * a table composed from live reads.
 *
 * @details Each row keeps its own shape, so rows of one attribute can differ in size, such as point clouds of
 * different sizes. A prim that lacks an attribute has no value in that attribute's row. Rows are CPU arrays copied
 * from the state they describe, which stay valid after the table and the state are gone. Small rows of one attribute
 * can share one buffer, so holding one keeps that buffer alive.
 */
struct AttributeTable
{
    std::vector<std::string> paths; ///< Selected prims, in query order.
    std::vector<AttributeColumn> columns; ///< One column per requested attribute, in request order.
    /// Simulation time, in nanoseconds, of the state that the table describes; for a table that a provider composes
    /// from several live reads, such as a context while no simulation run is in progress, a lower bound of the states
    /// they read.
    Timestamp time = 0;

    /**
     * @brief Find the column of an attribute.
     *
     * @param[in] attribute Attribute name.
     *
     * @return The column, or null if the table has no column for @p attribute.
     */
    const AttributeColumn* find(std::string_view attribute) const noexcept
    {
        const auto found = std::find_if(columns.begin(), columns.end(),
                                        [&](const AttributeColumn& column) { return column.attribute == attribute; });
        return found == columns.end() ? nullptr : &*found;
    }
};

namespace details
{

/**
 * @brief Copy the rows of a numeric column into a dense array on the first row's device.
 * @param[in] paths Prim paths in row order. At least one row is needed to determine the array type.
 * @param[in] column Attribute name and rows in the same order as the paths.
 * @return An array with a leading path dimension, or a failure for missing or incompatible rows.
 */
inline Result<array::Array> packDenseColumn(const std::vector<std::string>& paths, const AttributeColumn& column)
{
    if (paths.empty())
    {
        return Unexpected(Status{ StatusCode::eInvalidArgument, "Packing a dense column requires at least one row" });
    }
    if (column.rows.size() != paths.size())
    {
        return Unexpected(
            Status{ StatusCode::eInternalError, "Provider returned an invalid row count for " + column.attribute });
    }
    const auto absent = [&](size_t row)
    {
        return Unexpected(
            makeAbsent(paths[row], Absence::eAttribute, "No value for '" + column.attribute + "' at " + paths[row]));
    };
    if (!column.rows.front())
    {
        return absent(0);
    }
    const auto& first = *column.rows.front();
    for (size_t row = 1; row < paths.size(); ++row)
    {
        if (!column.rows[row])
        {
            return absent(row);
        }
        const auto& value = *column.rows[row];
        if (value.shape() != first.shape() || value.dtype() != first.dtype())
        {
            return Unexpected(Status{ StatusCode::eInvalidArgument,
                                      "Incompatible rows for " + column.attribute,
                                      { { std::string(g_kIncompatibleRowsDetail), true } } });
        }
    }
    auto shape = first.shape().shape();
    shape.insert(shape.begin(), static_cast<int64_t>(paths.size()));
    auto dense = array::empty(array::Shape(shape), first.dtype(), first.device());
    for (size_t row = 0; row < paths.size(); ++row)
    {
        dense.set(static_cast<int64_t>(row), *column.rows[row]);
    }
    return dense;
}

} // namespace details

} // namespace interfaces
} // namespace common
} // namespace isaacsim
