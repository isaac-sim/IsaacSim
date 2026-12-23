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
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Export.h>

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/**
 * @brief Lays out attribute values as a stage read of this library returns them (getPrimAttributeValues()).
 * @details A stage read keeps the components of one element on a trailing axis: a value per prim is `(rows,
 * components)`, such as `(rows, 1)` for a `float` and `(rows, 16)` for a `matrix4d`, and an array per prim is
 * `(rows, elements, components)`, such as `(rows, elements, 1)` for a `float[]`. A WorldState read shapes the
 * same values by their element shape instead, `(rows,)` and `(rows, 4, 4)`. The layout follows the values' type
 * name; values without one keep their shape, since one column could hold a scalar or a one-element array. Text is
 * unchanged. A populated `string` value whose name Isaac's schemas do not declare, which both reads return as an
 * unnamed dictionary identifier, therefore keeps the WorldState layout `(rows,)` where a stage read gives `(rows, 1)`.
 * @param[in] values Values read from a WorldState.
 * @return The same values in the stage's layout.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Values toStageLayout(common::interfaces::Values values);

/**
 * @brief Lays out one prim's value of an attribute table row as a stage read returns it, without the row axis.
 * @param[in] row Value of one prim, as a WorldState table row holds it.
 * @param[in] typeName Type name of the attribute's column, if every row shares one.
 * @return The value as `(components)` or `(elements, components)`.
 */
ISAACSIM_USD_OVSTAGE_API common::array::Array toStageLayout(const common::array::Array& row,
                                                            const std::optional<std::string>& typeName);

/**
 * @brief Lays out every row of an attribute table as a stage read returns one prim's value, by its column's type.
 * @param[in] table Table read from a WorldState.
 * @return The same table with each present row as toStageLayout() of the row and its column's type name lays it out.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::AttributeTable toStageLayout(common::interfaces::AttributeTable table);

/**
 * @brief Gets the number of components of one value of a numeric type that holds one value per prim, such as 3 for a
 * `float3` and 16 for a `matrix4d`, which a writer of that many numbers for several prims hands as one value.
 * @param[in] typeName Type name, in OV Sim Data API or USD spelling.
 * @return The component count; no value for an array, text or unknown type.
 */
ISAACSIM_USD_OVSTAGE_API std::optional<int64_t> valueComponents(std::string_view typeName);

/**
 * @brief Lays out the values of a successful read as a stage read returns them.
 * @param[in] values Result of a read from a WorldState.
 * @return toStageLayout() of the values, or the read's failure.
 */
inline common::interfaces::Result<common::interfaces::Values> toStageLayout(
    common::interfaces::Result<common::interfaces::Values> values)
{
    if (values)
    {
        values.getValue() = toStageLayout(std::move(values.getValue()));
    }
    return values;
}

/**
 * @brief Lays out every row of a successfully read table as a stage read returns one prim's value.
 * @param[in] table Result of a table read from a WorldState.
 * @return toStageLayout() of the table, or the read's failure.
 */
inline common::interfaces::Result<common::interfaces::AttributeTable> toStageLayout(
    common::interfaces::Result<common::interfaces::AttributeTable> table)
{
    if (table)
    {
        table.getValue() = toStageLayout(std::move(table.getValue()));
    }
    return table;
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
