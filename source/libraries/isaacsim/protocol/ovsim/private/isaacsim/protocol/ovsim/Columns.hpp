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
 * @brief World State prim filters and value columns: Query encoding and row helpers.
 */

#pragma once

#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Export.h>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <vector>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @brief Encode the predicates of a Query as a World State prim filter.
 * @details String operands travel as a `string` column and numeric operands as a one-value `double` column.
 * @param[in] query Query to encode.
 * @param[out] filter Filter to replace.
 * @return Success, or StatusCode::eInvalidArgument for a malformed Query.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<void> encodeQuery(
    const common::interfaces::Query& query, nvidia::omniverse::simulation::worldstate::v1::Filter& filter);

/**
 * @brief Decode a World State prim filter into a Query.
 * @details `IN` takes text operands; `CONTAINS` and `PREFIX` take one text operand; comparisons take one numeric
 * scalar. Other operands have no Query counterpart.
 * @param[in] filter Filter to decode.
 * @return The Query; StatusCode::eInvalidArgument for a malformed predicate; or StatusCode::eNotSupported for an
 * operand a Query cannot express, such as numeric `IN` operands or several `CONTAINS` operands.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<common::interfaces::Query> decodeFilter(
    const nvidia::omniverse::simulation::worldstate::v1::Filter& filter);

/**
 * @brief Whether two value columns share an encoding and semantic type name, so appendRows() can combine them.
 * @param[in] first A value column.
 * @param[in] second Another value column.
 * @return True if their rows can be combined.
 */
ISAACSIM_PROTOCOL_OVSIM_API bool sameEncoding(const nvidia::omniverse::simulation::worldstate::v1::ValueColumn& first,
                                              const nvidia::omniverse::simulation::worldstate::v1::ValueColumn& second);

/**
 * @brief Append rows of one value column to another, without decoding them.
 * @details An empty destination takes the source's encoding and semantic type name.
 * @param[in] source Column to copy rows from.
 * @param[in] rows Row indices of @p source, in the order to append them; a row may repeat.
 * @param[in,out] destination Column to append to.
 * @return Success; StatusCode::eInvalidArgument if @p source holds no values, or its encoding or semantic type name
 * differs from a non-empty destination's; or StatusCode::eOutOfRange for a row index outside @p source.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<void> appendRows(
    const nvidia::omniverse::simulation::worldstate::v1::ValueColumn& source,
    const std::vector<int>& rows,
    nvidia::omniverse::simulation::worldstate::v1::ValueColumn& destination);

/**
 * @brief Count the rows of a value column.
 * @param[in] column Column to count.
 * @return The number of rows, zero for a column without values.
 */
ISAACSIM_PROTOCOL_OVSIM_API int rowCount(const nvidia::omniverse::simulation::worldstate::v1::ValueColumn& column);

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
