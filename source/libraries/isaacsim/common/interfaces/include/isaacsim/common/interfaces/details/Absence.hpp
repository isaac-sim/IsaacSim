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

#include <isaacsim/common/interfaces/Types.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

/**
 * @brief Status detail of a path-list read that failed because a listed prim lacks the value: `prim` when the prim
 * does not exist, `attribute` when it lacks the attribute.
 * @details The OV Sim Data API answers such a read INVALID_ARGUMENT, as a shorter result would shift its rows. The
 * detail tells the absence apart from a malformed request in the process; it does not cross the wire.
 */
constexpr std::string_view g_kAbsentDetail = "absent";

/** @brief Status detail of an absence failure: the first listed path that lacks the value. */
constexpr std::string_view g_kAbsentPathDetail = "path";

/** @brief What a path-list read found absent. */
enum class Absence
{
    /** @brief The listed prim does not exist. */
    ePrim,
    /** @brief The prim exists but lacks the attribute's value. */
    eAttribute,
};

/**
 * @brief Make the failure of a path-list read whose listed prim lacks the value.
 * @param[in] path The first listed path that lacks the value.
 * @param[in] absence Whether the prim or only its attribute is absent.
 * @param[in] message Diagnostic message.
 * @return StatusCode::eInvalidArgument with g_kAbsentDetail and g_kAbsentPathDetail.
 */
inline Status makeAbsent(std::string path, Absence absence, std::string message)
{
    return Status{ StatusCode::eInvalidArgument,
                   std::move(message),
                   { { std::string(g_kAbsentPathDetail), std::move(path) },
                     { std::string(g_kAbsentDetail), std::string(absence == Absence::ePrim ? "prim" : "attribute") } } };
}

/**
 * @brief Report whether a failure is a path-list read's absent prim or value, as makeAbsent() makes it.
 * @param[in] status Failure to test.
 * @return True for StatusCode::eInvalidArgument carrying g_kAbsentDetail.
 */
inline bool isAbsent(const Status& status)
{
    return status.code == StatusCode::eInvalidArgument &&
           status.details.find(std::string(g_kAbsentDetail)) != status.details.end();
}

/**
 * @brief Get what an absence failure found absent.
 * @param[in] status Failure to inspect.
 * @return Absence::ePrim or Absence::eAttribute, or no value for a failure that isAbsent() rejects.
 */
inline std::optional<Absence> getAbsence(const Status& status)
{
    if (!isAbsent(status))
    {
        return std::nullopt;
    }
    const auto* kind = std::get_if<std::string>(&status.details.at(std::string(g_kAbsentDetail)));
    return kind && *kind == "prim" ? Absence::ePrim : Absence::eAttribute;
}

/**
 * @brief Status detail of a read that failed because the selected prims' rows cannot form one array: they differ in
 * element type or in shape, such as point clouds of different sizes.
 * @details Such a read fails with StatusCode::eInvalidArgument, as other refused selections do; the detail tells it
 * apart, so a caller can read the rows one array per prim instead. A provider may refuse values that differ in element
 * type without it, as an OVStage stage read does, so that they are not taken for rows of one type. It crosses the wire
 * in the `isaacsim-status-details` trailer of a SimulationServer's reply; a RemoteSimulationData read also sets it
 * itself for numeric arrays of different lengths that a service answers one array per prim.
 */
constexpr std::string_view g_kIncompatibleRowsDetail = "incompatible_rows";

/**
 * @brief Report whether a failure is a read refusing rows that differ in element type or shape.
 * @param[in] status Failure to test.
 * @return True for StatusCode::eInvalidArgument carrying g_kIncompatibleRowsDetail.
 */
inline bool isIncompatibleRows(const Status& status)
{
    return status.code == StatusCode::eInvalidArgument &&
           status.details.find(std::string(g_kIncompatibleRowsDetail)) != status.details.end();
}

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
