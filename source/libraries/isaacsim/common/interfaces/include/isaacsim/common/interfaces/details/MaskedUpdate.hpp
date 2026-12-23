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
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace isaacsim::common::interfaces::details
{

/** @brief Copy a dense field and apply the flagged values of a trailing (value, flag) pair to its cells.
 * @param[in] current Published field in the input's path order.
 * @param[in] input Replacement values and flags, with the same shape as the field plus a final axis of length two.
 * @return The updated field, no value when all flags are zero, or a shape error.
 */
inline Result<std::optional<array::Array>> mergeMaskedUpdate(const array::Array& current, const array::Array& input)
{
    auto shape = current.shape().shape();
    shape.push_back(2);
    if (input.shape() != array::Shape(shape))
    {
        return Unexpected(Status{ StatusCode::eInvalidArgument, "The masked update does not match the field shape" });
    }
    const auto flags = input.at({ array::Ellipsis{}, 1 }).flatten().get<std::vector<bool>>();
    std::vector<int64_t> selected;
    for (size_t i = 0; i < flags.size(); ++i)
    {
        if (flags[i])
        {
            selected.push_back(static_cast<int64_t>(i));
        }
    }
    if (selected.empty())
    {
        return std::optional<array::Array>{};
    }
    auto updated = current.copy();
    auto flat = updated.reshape(array::Shape({ -1 }));
    const auto replacements = input.at({ array::Ellipsis{}, 0 }).flatten();
    flat.set({ selected }, replacements.at({ selected }));
    return std::optional<array::Array>(std::move(updated));
}
} // namespace isaacsim::common::interfaces::details
