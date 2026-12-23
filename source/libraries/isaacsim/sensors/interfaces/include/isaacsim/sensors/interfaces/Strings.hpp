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
 * @brief Converts between std::string and the ovsensors C string view, and names ovsensors statuses.
 */

#pragma once

#include <ovsensors/ovsensors.h>

#include <string>

namespace isaacsim
{
namespace sensors
{
namespace interfaces
{

/**
 * @brief Creates an ovsensors string view of a string.
 *
 * @param[in] text String to view. It must outlive the view, which does not copy it.
 * @return A view of @p text. The view is null and has length zero if @p text is empty.
 */
inline ovx_string_t view(const std::string& text) noexcept
{
    return text.empty() ? ovx_string_t{ nullptr, 0 } : ovx_string_t{ text.data(), text.size() };
}

/**
 * @brief Copies an ovsensors string view to a string.
 *
 * @param[in] text View to copy.
 * @return A copy of the characters of @p text. The result is empty if the view is null or has length zero.
 */
inline std::string toString(ovx_string_t text)
{
    return (text.ptr != nullptr && text.length > 0) ? std::string(text.ptr, text.length) : std::string{};
}

/**
 * @brief Names an ovsensors status, for messages.
 *
 * @param[in] status Status to name.
 * @return The status name without its `OVSENSORS_API_` prefix, such as `"INTERNAL"`, or `"unknown status <N>"` with
 * the number for a value that ovsensors does not define.
 */
inline std::string statusName(ovsensors_api_status_t status)
{
    switch (status)
    {
    case OVSENSORS_API_SUCCESS:
        return "SUCCESS";
    case OVSENSORS_API_ERROR:
        return "ERROR";
    case OVSENSORS_API_TIMEOUT:
        return "TIMEOUT";
    case OVSENSORS_API_INVALID_ARGUMENT:
        return "INVALID_ARGUMENT";
    case OVSENSORS_API_INVALID_HANDLE:
        return "INVALID_HANDLE";
    case OVSENSORS_API_BUSY:
        return "BUSY";
    case OVSENSORS_API_NOT_SUPPORTED:
        return "NOT_SUPPORTED";
    case OVSENSORS_API_OUT_OF_MEMORY:
        return "OUT_OF_MEMORY";
    case OVSENSORS_API_OP_FAILED:
        return "OP_FAILED";
    case OVSENSORS_API_RESET_REQUIRED:
        return "RESET_REQUIRED";
    case OVSENSORS_API_NOT_ATTACHED:
        return "NOT_ATTACHED";
    case OVSENSORS_API_INTERNAL:
        return "INTERNAL";
    }
    return "unknown status " + std::to_string(static_cast<int>(status));
}

} // namespace interfaces
} // namespace sensors
} // namespace isaacsim
