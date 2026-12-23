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

#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/context/usd/Export.h>

namespace isaacsim::context::usd::details
{
namespace interfaces = isaacsim::common::interfaces;

/** @brief Returns whether the field can be derived from the USD articulation topology. */
ISAACSIM_CONTEXT_USD_API bool isArticulationAttribute(std::string_view name);

/** @brief Whether the stage maps numeric columns of the field to individual joints or links. */
ISAACSIM_CONTEXT_USD_API bool isArticulationProperty(std::string_view name);

/**
 * @brief Whether a write of the field is converted into joint and link attributes: an articulation property, whole or
 * `:masked`, other than the derived `inv-masses`.
 */
ISAACSIM_CONTEXT_USD_API bool isConvertedArticulationWrite(std::string_view name);

/**
 * @brief Converts a write of an articulation property into the joint and link attribute writes that an OVStage stage
 * with a run input takes, using the stage's topology, as an untimed write during a run converts it.
 * @details The writes are not authored and no schema is applied: a run input takes attribute values only. A masked
 * write yields only the flagged cells, so it reads no current value.
 * @param[in] stageId OVStage stage whose topology maps the field.
 * @param[in] paths Wrapped articulation paths.
 * @param[in] name Articulation property, whole or `:masked` (isConvertedArticulationWrite()).
 * @param[in] values Dense field or pairs of values and selection flags.
 * @return The writes, none for an edit that selects no cell; StatusCode::eInvalidArgument for values the field does
 * not take.
 */
ISAACSIM_CONTEXT_USD_API interfaces::Result<std::vector<interfaces::AttributeWrite>> convertArticulationWrite(
    int64_t stageId, const std::vector<std::string>& paths, std::string_view name, const interfaces::Values& values);

/** @brief Uses a companion OVStage's topology to read joint and link properties from the supplied data interface.
 * @param[in] stageId Companion stage identifier.
 * @param[in] data Provider of authored joint and link values.
 * @param[in] paths Wrapped articulation paths.
 * @param[in] name Generated articulation field.
 * @param[in] time Requested sample time, or no value for current data.
 * @param[in] columns Optional member selection on axis one.
 * @return Batched field values or the provider failure.
 */
ISAACSIM_CONTEXT_USD_API interfaces::Result<interfaces::Values> readCompanionArticulationAttribute(
    int64_t stageId,
    interfaces::IData& data,
    const std::vector<std::string>& paths,
    std::string_view name,
    std::optional<interfaces::Timestamp> time,
    const std::vector<int64_t>* columns = nullptr);
} // namespace isaacsim::context::usd::details
