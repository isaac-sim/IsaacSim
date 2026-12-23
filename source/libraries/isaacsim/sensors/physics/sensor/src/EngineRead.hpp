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
 * @brief Private helpers that the physics sensor models share to find and read the prim that they sense.
 */

#pragma once

#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/StatusError.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <variant>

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
 * @brief Gets the parent of a prim from its path, as a stage defines it: the path less its last element.
 *
 * @param[in] primPath Path of the prim.
 * @return The path of the parent, "/" for a prim under the pseudo-root, or an empty string if @p primPath is not the
 * path of a prim, which is absolute and does not end in a separator.
 */
inline std::string parentOfPath(const std::string& primPath)
{
    if (primPath.size() < 2 || primPath.front() != '/' || primPath.back() == '/')
    {
        return {};
    }
    const std::size_t slash = primPath.find_last_of('/');
    return slash == 0 ? "/" : primPath.substr(0, slash);
}

/**
 * @brief Gets the path of the parent prim of a sensor prim, which is the prim that the sensor reads.
 * @details The simulation data context resolves the parent, as it serves the generated attribute "usd-parent" on its
 * stage. A context that has no stage, such as a physics context, cannot: it reports the attribute absent, or the read
 * unsupported, so the parent is then taken from the path of the prim, which is what the stage would report.
 *
 * @param[in] context Simulation data context that holds the sensor prim.
 * @param[in] sensorPrimPath Absolute path of the sensor prim.
 * @param[in] parentKind What the parent must be, such as "rigid body". Used in the error message.
 * @return The path of the parent prim.
 * @throws common::interfaces::StatusError with StatusCode::eInvalidArgument if the path is not the path of a prim or
 * the prim has no parent other than the pseudo-root. It throws the status of the context if the context fails to read.
 */
inline std::string getParentPrimPath(const common::interfaces::IData& context,
                                     const std::string& sensorPrimPath,
                                     const char* parentKind)
{
    namespace interfaces = common::interfaces;
    std::string parent;
    const auto read = context.read(interfaces::Paths{ sensorPrimPath }, "usd-parent");
    if (read)
    {
        const auto* parents = std::get_if<interfaces::Values::StringList>(&read.getValue().getStorage());
        if (parents != nullptr && parents->size() == 1)
        {
            parent = parents->front();
        }
    }
    else if (interfaces::details::getAbsence(read.getError()) == interfaces::details::Absence::eAttribute ||
             read.getError().code == interfaces::StatusCode::eNotFound ||
             read.getError().code == interfaces::StatusCode::eNotSupported)
    {
        parent = parentOfPath(sensorPrimPath);
    }
    else
    {
        throw interfaces::StatusError(read.getError());
    }
    if (parent.empty() || parent == "/")
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                "sensor prim '" + sensorPrimPath + "' has no parent " + parentKind });
    }
    return parent;
}

/**
 * @brief Gets the path of the parent prim of a sensor prim through the data capability of a context.
 *
 * @param[in] context Simulation data context that holds the sensor prim.
 * @param[in] sensorPrimPath Absolute path of the sensor prim.
 * @param[in] parentKind What the parent must be, such as "rigid body". Used in the error message.
 * @return The path of the parent prim.
 * @throws std::invalid_argument if @p context is null.
 * @throws common::interfaces::StatusError as the IData overload throws, or with StatusCode::eNotSupported if
 * @p context does not implement IData.
 */
inline std::string getParentPrimPath(const std::shared_ptr<common::interfaces::IContext>& context,
                                     const std::string& sensorPrimPath,
                                     const char* parentKind)
{
    return getParentPrimPath(client::utils::getDataInterface(context), sensorPrimPath, parentKind);
}

/**
 * @brief Tells whether a failed read means that the context does not serve the quantity at all.
 * @details An engine that registers the operation as unsupported, as Newton does for an output that its configuration
 * did not ask for, reports StatusCode::eNotSupported; a context that holds no such data reports StatusCode::eNotFound
 * or an absent attribute. Any other failure has a cause of its own.
 *
 * @param[in] status Status of the failed read.
 * @return True if the context does not serve the quantity.
 */
inline bool isUnserved(const common::interfaces::Status& status)
{
    namespace interfaces = common::interfaces;
    return status.code == interfaces::StatusCode::eNotSupported || status.code == interfaces::StatusCode::eNotFound ||
           interfaces::details::getAbsence(status) == interfaces::details::Absence::eAttribute;
}

/**
 * @brief Converts a one-row engine result to a float64 vector on the CPU.
 *
 * @param[in] values Engine result. It must be shaped `(1, width)`.
 * @param[in] width Required number of columns.
 * @param[in] what Name of the quantity, used in the error message.
 * @return The row as a float64 array shaped `(width,)` on the CPU.
 * @throws std::runtime_error if @p values has another shape.
 */
inline common::array::Array readRow(const common::array::Array& values, std::size_t width, const char* what)
{
    const auto& shape = values.shape();
    if (shape.ndim() != 2 || shape[0] != 1 || shape[1] != static_cast<int64_t>(width))
    {
        throw std::runtime_error(std::string("the engine returned an unexpected shape for ") + what);
    }
    return values.toDevice(common::array::Device::Cpu())
        .toDtype(common::array::Dtype::Float64(), true)
        .reshape(common::array::Shape({ static_cast<int64_t>(width) }));
}

} // namespace details
} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
