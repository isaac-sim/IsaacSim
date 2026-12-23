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
 * @brief Private argument checks that the physics sensor models share.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/models/RigidBodyStates.hpp>

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{
namespace details
{

/**
 * @brief Checks that a schema name is not empty.
 *
 * @param[in] schema Schema name to check.
 * @param[in] what Description of the checked object, used in the error message.
 * @throws std::invalid_argument if @p schema is empty. The message starts with @p what.
 */
inline void requireSchema(const std::string& schema, const std::string& what)
{
    if (schema.empty())
    {
        throw std::invalid_argument(what + " needs a schema");
    }
}

/**
 * @brief Checks that every element of an array is finite.
 *
 * @param[in] values Array to check.
 * @param[in] what Description of the checked value, used in the error message.
 * @throws std::invalid_argument if any element of @p values is not finite. The message starts with @p what.
 */
inline void requireFinite(const common::array::Array& values, const std::string& what)
{
    if (!models::allFinite(values))
    {
        throw std::invalid_argument(what + " must be finite");
    }
}

/**
 * @brief Checks that an array is a finite vector of a given length.
 *
 * @param[in] values Array to check.
 * @param[in] count Required number of elements.
 * @param[in] what Description of the checked value, used in the error messages.
 * @throws std::invalid_argument if @p values is not shaped `(count,)`, or if any element is not finite. The message
 * starts with @p what.
 */
inline void requireVector(const common::array::Array& values, std::size_t count, const std::string& what)
{
    const auto& shape = values.shape();
    if (shape.ndim() != 1 || shape[0] != static_cast<int64_t>(count))
    {
        throw std::invalid_argument(what + " must be shaped (" + std::to_string(count) + ",)");
    }
    requireFinite(values, what);
}

/**
 * @brief Checks that a sensor has the expected number of source prims.
 *
 * @param[in] sources Paths of the source prims.
 * @param[in] expected Required number of source prims.
 * @param[in] what Description of the sensor kind, used in the error message.
 * @throws common::interfaces::StatusError with StatusCode::eInvalidArgument if @p sources does not hold exactly
 * @p expected paths. The message starts with @p what.
 */
inline void requireSourceCount(const std::vector<std::string>& sources, std::size_t expected, const std::string& what)
{
    if (sources.size() != expected)
    {
        throw common::interfaces::StatusError(common::interfaces::Status{
            common::interfaces::StatusCode::eInvalidArgument,
            what + " must name exactly " + (expected == 1 ? std::string("one prim") : std::to_string(expected) + " prims") +
                ", not " + std::to_string(sources.size()) });
    }
}

} // namespace details
} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
