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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <variant>

namespace isaacsim
{
namespace context
{
namespace remote
{
namespace details
{

/**
 * @brief Name the wire type of untyped numbers of rank three, which the codec carries only with a name: the array of
 * tuples per path that decodes to their shape and dtype, such as `float2[]` for float32 (N, L, 2), or `matrix3d[]` for
 * float64 (N, L, 9).
 * @details A participant's outputs, staged or in a step write's payload, name none: the host refuses a name other than
 * the stored type at the step write, which fails the run, and several stored types hold some layouts, such as a
 * quaternion, a `matrix2d` and a tuple of four. Flattened to (N, L * k), they travel untyped, which the host writes as
 * host code's. A direct write's client renames values the host refused with the type the host stores.
 * @param[in] values Values to write.
 * @param[in] participant Whether the values are a participant's output.
 * @return No value for values that travel as given; StatusCode::eInvalidArgument for untyped numbers of a higher rank,
 * or of rank three that no tuple decodes to: tuples of one component, which decode without their axis, rows of an
 * empty column, which decode without their length, or a dtype without tuple types, such as int64; and for a
 * participant's untyped numbers of rank three or more.
 */
inline common::interfaces::Result<std::optional<std::string>> wireTypeName(const common::interfaces::Values& values,
                                                                           bool participant = false)
{
    const auto* numbers = std::get_if<common::array::Array>(&values.getStorage());
    if (!numbers || values.getTypeName() || numbers->ndim() < 3)
    {
        return std::optional<std::string>{};
    }
    const auto& shape = numbers->shape();
    if (!participant && numbers->ndim() == 3 && shape[0] > 0 && shape[2] > 1)
    {
        if (auto name = isaacsim::protocol::ovsim::nameRowType(numbers->at(0)))
        {
            return name;
        }
    }
    const auto described = "Values of shape " + shape.toString() + " and dtype " + numbers->dtype().toString();
    return common::interfaces::Unexpected(common::interfaces::Status{
        common::interfaces::StatusCode::eInvalidArgument,
        described + (participant ? " have no wire form as a participant's output; flatten each prim's values to "
                                   "(N, L * k)" :
                                   " have no wire form; name their type, or give an array of tuples per path"),
        {} });
}

/**
 * @brief Encode values a client writes to an attribute as a wire column that the host decodes to the same values.
 * @details The host takes a column without `type_name` in the arm that untyped values travel in as untyped, as host
 * code writes them (isaacsim::protocol::ovsim::decodeWrittenValues()), and checks any type a column names against the
 * stored type. So the column names exactly the types its writer gives, and those the values' rank three implies:
 * - a type the caller named travels in `type_name`, also a structural one that the arm alone would imply, such as
 *   `double[]` or `string`;
 * - untyped numbers of rank three travel with the name wireTypeName() gives them, in `type_name`, or are refused with
 *   it, as a participant's always are.
 * @param[in] values Values to write.
 * @param[out] column Column to replace.
 * @param[in] participant Whether the values are a participant's output, as for wireTypeName().
 * @return Success; the failure of wireTypeName(); or the failure of isaacsim::protocol::ovsim::encodeValues().
 */
inline common::interfaces::Result<void> encodeWrittenValues(const common::interfaces::Values& values,
                                                            nvidia::omniverse::simulation::worldstate::v1::ValueColumn& column,
                                                            bool participant = false)
{
    auto typeName = wireTypeName(values, participant);
    if (!typeName)
    {
        return common::interfaces::Unexpected(std::move(typeName.getError()));
    }
    std::optional<common::interfaces::Values> sent;
    if (typeName.getValue())
    {
        sent = values;
        sent->setTypeName(std::move(typeName.getValue()));
    }
    const auto& written = sent ? *sent : values;
    if (auto encoded = isaacsim::protocol::ovsim::encodeValues(written, column); !encoded)
    {
        return encoded;
    }
    // The codec names only semantic types; a structural name the caller gave is named too, so the host checks it.
    if (written.getTypeName() && !column.has_type_name())
    {
        std::string_view arm = column.GetDescriptor()->FindFieldByNumber(column.packed_case())->name();
        arm.remove_prefix(std::string_view("packed_").size());
        column.set_type_name(std::string(arm));
    }
    return {};
}

} // namespace details
} // namespace remote
} // namespace context
} // namespace isaacsim
