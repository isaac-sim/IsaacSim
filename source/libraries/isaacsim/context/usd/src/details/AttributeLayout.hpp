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

#include <cstddef>
#include <optional>
#include <string>

namespace isaacsim
{
namespace context
{
namespace usd
{
namespace details
{

/**
 * @brief Reshapes numeric values to one row per path for a non-array scalar or vector attribute type.
 * @details A single attribute value, or a single element, is broadcast to every path. A flat array is split into
 * rows of the attribute's element count. Array attribute types and unknown type names are left unchanged.
 *
 * @param[in] values Numeric values to write.
 * @param[in] typeName Declared USD type name of the attribute, such as "float3".
 * @param[in] pathCount Number of paths written.
 *
 * @return The reshaped values, or no value if the type is not a non-array scalar or vector type.
 *
 * @throws std::invalid_argument If the values cannot be broadcast to one row per path.
 */
std::optional<isaacsim::common::array::Array> broadcastToPaths(const isaacsim::common::array::Array& values,
                                                               const std::string& typeName,
                                                               size_t pathCount);

/**
 * @brief Reshapes numeric values to one row of the given element count per path.
 *
 * @param[in] values Numeric values to write.
 * @param[in] elementCount Number of elements per path.
 * @param[in] pathCount Number of paths written.
 *
 * @return The values with shape (pathCount, elementCount).
 *
 * @throws std::invalid_argument If the values cannot be broadcast to one row per path.
 */
isaacsim::common::array::Array broadcastRows(const isaacsim::common::array::Array& values,
                                             int64_t elementCount,
                                             size_t pathCount);

} // namespace details
} // namespace usd
} // namespace context
} // namespace isaacsim
