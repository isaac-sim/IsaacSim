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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/rendering/manager/Frame.hpp>

#include <charconv>
#include <cmath>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{

/** @brief Pick identifiers travel as float64, which represents every integer below 2^53 exactly. */
constexpr uint64_t g_kMaxPickId = uint64_t{ 1 } << 53;

/** @brief Whether a request has a positive id below 2^53 and a non-empty region within [0, 1]. */
inline bool isValidPick(const PickRequest& request)
{
    return request.id > 0 && request.id < g_kMaxPickId && request.left >= 0.0 && request.left < request.right &&
           request.right <= 1.0 && request.top >= 0.0 && request.top < request.bottom && request.bottom <= 1.0;
}

/** @brief Decodes the five float64 values of a stored request, or nothing if they do not form a valid request. */
inline std::optional<PickRequest> decodePickRequest(const std::vector<double>& values)
{
    if (values.size() != 5 || !std::isfinite(values[0]) || values[0] < 1.0 ||
        values[0] >= static_cast<double>(g_kMaxPickId) || values[0] != std::floor(values[0]))
    {
        return std::nullopt;
    }
    PickRequest request{ static_cast<uint64_t>(values[0]), values[1], values[2], values[3], values[4] };
    if (!isValidPick(request))
    {
        return std::nullopt;
    }
    return request;
}

/** @brief Encodes an answer as one string: the id, then each path, on its own line. */
inline std::string encodePickResult(const PickResult& result)
{
    std::string encoded = std::to_string(result.id);
    for (const auto& path : result.paths)
    {
        encoded.append("\n").append(path);
    }
    return encoded;
}

/** @brief Decodes an answer encoded by encodePickResult(), or nothing if it is malformed. */
inline std::optional<PickResult> decodePickResult(const std::string& encoded)
{
    const size_t idEnd = std::min(encoded.find('\n'), encoded.size());
    PickResult result;
    const auto parsed = std::from_chars(encoded.data(), encoded.data() + idEnd, result.id);
    if (parsed.ec != std::errc() || parsed.ptr != encoded.data() + idEnd || result.id == 0)
    {
        return std::nullopt;
    }
    // Prim paths cannot contain newlines.
    for (size_t start = idEnd + 1; start < encoded.size();)
    {
        const size_t end = std::min(encoded.find('\n', start), encoded.size());
        if (end > start)
        {
            result.paths.push_back(encoded.substr(start, end - start));
        }
        start = end + 1;
    }
    return result;
}

/** @brief Encodes a request as the value stored in g_kPickRequestAttribute, or fails for an invalid request. */
inline common::interfaces::Result<common::array::Array> encodePickRequest(const PickRequest& request)
{
    if (!isValidPick(request))
    {
        return common::interfaces::Unexpected(common::interfaces::Status{
            common::interfaces::StatusCode::eInvalidArgument,
            "Pick request needs a positive id below 2^53 and a non-empty region within [0, 1]",
            {} });
    }
    const std::vector<double> encoded{ static_cast<double>(request.id), request.left, request.top, request.right,
                                       request.bottom };
    return common::array::Array(encoded).reshape({ 1, 5 });
}

/** @brief Decodes the value read from g_kPickResultAttribute, or fails for a malformed one. */
inline common::interfaces::Result<PickResult> decodeStoredPickResult(const common::interfaces::Values& answer)
{
    // The id and the paths are one value, so a read cannot mix two answers.
    const auto* stored = std::get_if<common::interfaces::Values::StringList>(&answer.getStorage());
    std::optional<PickResult> decoded;
    if (stored && stored->size() == 1)
    {
        decoded = decodePickResult(stored->front());
    }
    if (!decoded)
    {
        return common::interfaces::Unexpected(common::interfaces::Status{
            common::interfaces::StatusCode::eInvalidArgument, "Pick result is malformed", {} });
    }
    return *decoded;
}

} // namespace details
} // namespace manager
} // namespace rendering
} // namespace isaacsim
