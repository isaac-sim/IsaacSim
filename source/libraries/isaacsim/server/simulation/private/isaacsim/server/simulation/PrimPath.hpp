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

#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <algorithm>
#include <string_view>

namespace isaacsim
{
namespace server
{
namespace simulation
{

/**
 * @brief Whether a key names one prim, as the server requires before a context's provider can take it as a pattern
 * that selects several prims.
 * @details The root `/` and literal paths (common::interfaces::details::isLiteralPath()) name one prim, unless they
 * hold a control character or one of `#<>"`, which no prim path holds.
 * @param[in] path The key.
 * @return True if the server reads the path as one prim.
 */
inline bool namesOnePrim(std::string_view path) noexcept
{
    const bool control =
        std::any_of(path.begin(), path.end(), [](char c) { return static_cast<unsigned char>(c) < 0x20; });
    return (path == "/" || common::interfaces::details::isLiteralPath(path)) && !control &&
           path.find_first_of(R"(#<>")") == std::string_view::npos;
}

} // namespace simulation
} // namespace server
} // namespace isaacsim
