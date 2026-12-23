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

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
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
namespace physics_scenes
{
namespace details
{

namespace array = isaacsim::common::array;

/** @brief Largest step frequency that the integer @c timeStepsPerSecond attributes hold. */
constexpr double g_kMaximumTimeStepsPerSecond = static_cast<double>(std::numeric_limits<int32_t>::max());

/** @brief Build a column array (shape @c (N,1)) from one value per row, so that an empty input keeps two dimensions. */
template <typename T>
array::Array toColumn(const std::vector<T>& values)
{
    return array::Array(values).reshape({ -1, 1 });
}

/**
 * @brief Check that delta times can be stored as integer step frequencies.
 * @param[in] deltaTimes Delta times in seconds, any shape.
 * @throws std::invalid_argument if a delta time is outside the range @c (0.0, 1.0], or is so small that its step
 *         frequency does not fit in a 32-bit integer.
 */
inline void validateDeltaTimes(const array::Array& deltaTimes)
{
    for (const double deltaTime : deltaTimes.flatten().get<std::vector<double>>())
    {
        if (!(deltaTime > 0.0) || deltaTime > 1.0)
        {
            throw std::invalid_argument("Each value of 'delta_times' must be in the range (0.0, 1.0], got " +
                                        std::to_string(deltaTime));
        }
        if (std::round(1.0 / deltaTime) > g_kMaximumTimeStepsPerSecond)
        {
            throw std::invalid_argument(
                "Each value of 'delta_times' must give a step frequency (1 / dt) that fits in a "
                "32-bit integer, got " +
                std::to_string(deltaTime));
        }
    }
}

/**
 * @brief Check that step frequencies are integers that the @c timeStepsPerSecond attributes hold.
 * @details The range matches the delta times that @ref validateDeltaTimes accepts: @c (0.0, 1.0] seconds.
 * @param[in] timeStepsPerSecond Step frequencies in hertz, any shape.
 * @throws std::invalid_argument if a step frequency is not an integer in the range @c [1, 2147483647].
 */
inline void validateTimeStepsPerSecond(const array::Array& timeStepsPerSecond)
{
    for (const double frequency : timeStepsPerSecond.flatten().get<std::vector<double>>())
    {
        if (!(frequency >= 1.0) || frequency > g_kMaximumTimeStepsPerSecond || std::floor(frequency) != frequency)
        {
            throw std::invalid_argument(
                "Each value of 'time_steps_per_second' must be an integer in the range [1, 2147483647], got " +
                std::to_string(frequency));
        }
    }
}

/**
 * @brief Convert delta times to integer step frequencies, rounding @c 1/dt to the nearest integer.
 * @details Rounding rather than truncating keeps a delta time held as a 32-bit float, such as 1/120 read back as
 *          119.99997 Hz, at its intended frequency. Use @ref validateDeltaTimes first to reject the delta times that
 *          cannot be converted; here, a delta time that is not positive gives @c 0, and one too small for a 32-bit
 *          integer gives the largest 32-bit integer.
 * @param[in] deltaTimes Delta times in seconds, any shape.
 * @return Step frequencies in hertz (dtype int32, shape @c (N,1)), one per element of @p deltaTimes.
 */
inline array::Array deltaTimesToTimeStepsPerSecond(const array::Array& deltaTimes)
{
    const std::vector<double> values = deltaTimes.flatten().get<std::vector<double>>();
    std::vector<int32_t> timeStepsPerSecond;
    timeStepsPerSecond.reserve(values.size());
    for (const double deltaTime : values)
    {
        const double frequency = deltaTime > 0.0 ? std::round(1.0 / deltaTime) : 0.0;
        timeStepsPerSecond.push_back(static_cast<int32_t>(std::min(frequency, g_kMaximumTimeStepsPerSecond)));
    }
    return toColumn(timeStepsPerSecond);
}

/**
 * @brief Convert step frequencies to delta times.
 * @param[in] timeStepsPerSecond Step frequencies in hertz, any shape.
 * @return Delta times in seconds (dtype float64, shape @c (N,1)), one per element of @p timeStepsPerSecond. A
 *         frequency that is not positive gives @c 0.
 */
inline array::Array timeStepsPerSecondToDeltaTimes(const array::Array& timeStepsPerSecond)
{
    const std::vector<double> values = timeStepsPerSecond.flatten().get<std::vector<double>>();
    std::vector<double> deltaTimes;
    deltaTimes.reserve(values.size());
    for (const double frequency : values)
    {
        deltaTimes.push_back(frequency > 0.0 ? 1.0 / frequency : 0.0);
    }
    return toColumn(deltaTimes);
}

/**
 * @brief Check that every token is one of the allowed tokens.
 * @param[in] tokens        Single token or list of tokens to check.
 * @param[in] allowedTokens Accepted tokens.
 * @param[in] argumentName  Python name of the argument, used in the error message, such as @c "solver_types".
 * @throws std::invalid_argument if a token is not in @p allowedTokens.
 */
inline void validateTokens(const std::variant<std::string, std::vector<std::string>>& tokens,
                           const std::vector<std::string>& allowedTokens,
                           const std::string& argumentName)
{
    const auto check = [&](const std::string& token)
    {
        if (std::find(allowedTokens.begin(), allowedTokens.end(), token) != allowedTokens.end())
        {
            return;
        }
        std::string joinedTokens;
        for (const std::string& allowedToken : allowedTokens)
        {
            joinedTokens += (joinedTokens.empty() ? "'" : ", '") + allowedToken + "'";
        }
        throw std::invalid_argument("Each token of '" + argumentName + "' must be one of " + joinedTokens + ", got '" +
                                    token + "'");
    };
    if (const auto* list = std::get_if<std::vector<std::string>>(&tokens))
    {
        std::for_each(list->begin(), list->end(), check);
        return;
    }
    check(std::get<std::string>(tokens));
}

/**
 * @brief Validate tokens and write them to a token-valued attribute of the selected prims.
 * @param[in] scenes        Wrapped scene prims.
 * @param[in] attributeName Name of the attribute.
 * @param[in] tokens        Single token, applied to every selected prim, or one token per selected prim.
 * @param[in] allowedTokens Accepted tokens.
 * @param[in] argumentName  Python name of the argument, used in the error message.
 * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
 * @throws std::invalid_argument if a token is not in @p allowedTokens.
 */
inline void writeTokens(const Prim& scenes,
                        const std::string& attributeName,
                        const std::variant<std::string, std::vector<std::string>>& tokens,
                        const std::vector<std::string>& allowedTokens,
                        const std::string& argumentName,
                        const std::optional<array::Array>& indices)
{
    validateTokens(tokens, allowedTokens, argumentName);
    // The context broadcasts a single token over the selection.
    const InputValueType values = std::visit([](const auto& value) -> InputValueType { return value; }, tokens);
    scenes.setAttributeValues(attributeName, values, indices);
}

/** @brief Read a token-valued attribute of the selected prims, one token per prim. */
inline std::vector<std::string> readTokens(const Prim& scenes,
                                           const std::string& attributeName,
                                           const std::optional<array::Array>& indices)
{
    return std::get<std::vector<std::string>>(scenes.getAttributeValues(attributeName, indices));
}

/** @brief Read a numeric attribute of the selected prims, one row per prim. */
inline array::Array readArray(const Prim& scenes,
                              const std::string& attributeName,
                              const std::optional<array::Array>& indices)
{
    return std::get<array::Array>(scenes.getAttributeValues(attributeName, indices));
}

/**
 * @brief Whether every selected prim has an API schema applied.
 * @details A solver-specific scene reads its own attribute only if every selected prim has its schema, and falls back
 *          to the solver-agnostic attribute otherwise, since reading the attribute of a prim without the schema throws.
 */
inline bool allHaveApi(const Prim& scenes, const std::string& schemaType, const std::optional<array::Array>& indices)
{
    return array::all(scenes.hasApi(schemaType, std::nullopt, indices)).item<bool>();
}

} // namespace details
} // namespace physics_scenes
} // namespace prims
} // namespace client
} // namespace isaacsim
