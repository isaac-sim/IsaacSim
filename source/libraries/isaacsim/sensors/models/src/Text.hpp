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
 * @brief Private number formatting that the error messages of the models share.
 */

#pragma once

#include <array>
#include <charconv>
#include <string>

namespace isaacsim
{
namespace sensors
{
namespace models
{
namespace details
{

/**
 * @brief Writes a number in its shortest form that reads back as the same double, such as "0.5", "1.0000001", "-1",
 * "nan" or "inf", whatever the locale.
 *
 * @param[in] value Number to write.
 * @return The text of @p value.
 */
inline std::string text(double value)
{
    std::array<char, 32> buffer{};
    const auto written = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    return std::string(buffer.data(), written.ptr);
}

} // namespace details
} // namespace models
} // namespace sensors
} // namespace isaacsim
