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

#include <algorithm>
#include <cctype>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace details
{

/**
 * @brief Throws if none of a method's optional arguments is defined.
 * @param[in] defined Whether each optional argument is defined.
 * @param[in] names   The arguments' names for the error message, such as @c "'positions' and 'orientations'".
 * @throws std::invalid_argument If no element of @p defined is true.
 */
inline void requireAny(std::initializer_list<bool> defined, const std::string& names)
{
    if (std::none_of(defined.begin(), defined.end(), [](bool value) { return value; }))
    {
        throw std::invalid_argument("None of " + names + " are defined. Define at least one of them");
    }
}

/**
 * @brief Returns a single string or a list of strings as a list.
 * @param[in] values A single string or a list of strings, such as prim paths or tokens.
 * @return @p values as a list; a single string becomes a one-element list.
 */
inline std::vector<std::string> toStringList(const std::variant<std::string, std::vector<std::string>>& values)
{
    if (const auto* single = std::get_if<std::string>(&values))
    {
        return { *single };
    }
    return std::get<std::vector<std::string>>(values);
}

/**
 * @brief Normalizes an axis token to an uppercase @c "X", @c "Y" or @c "Z".
 * @param[in] axis Axis token; the case is ignored.
 * @return The uppercase axis.
 * @throws std::invalid_argument If @p axis is not one of @c "X", @c "Y" or @c "Z" in either case.
 */
inline std::string normalizeAxis(const std::string& axis)
{
    const char value = axis.size() == 1 ? static_cast<char>(std::toupper(static_cast<unsigned char>(axis[0]))) : '\0';
    if (value != 'X' && value != 'Y' && value != 'Z')
    {
        throw std::invalid_argument("Invalid axis '" + axis + "'. Expected 'X', 'Y' or 'Z'");
    }
    return std::string(1, value);
}

/**
 * @brief Normalizes one or more axis tokens with @ref normalizeAxis.
 * @param[in] axes A single axis token or a list of them.
 * @return The uppercase axes, one per input token.
 * @throws std::invalid_argument If a token is not one of @c "X", @c "Y" or @c "Z" in either case.
 */
inline std::vector<std::string> normalizeAxes(const std::variant<std::string, std::vector<std::string>>& axes)
{
    std::vector<std::string> result = toStringList(axes);
    for (std::string& axis : result)
    {
        axis = normalizeAxis(axis);
    }
    return result;
}

} // namespace details
} // namespace prims
} // namespace client
} // namespace isaacsim
