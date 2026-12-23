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
 * @brief The simulation stage convention: the stage metadata that every stage a simulation runs on holds.
 * @details Every simulation stage is Z-up, with metersPerUnit = 1 and kilogramsPerUnit = 1, each unit within 1e-6 of 1.
 * An OVStage stage holds this stage metadata on its root prim, in the attributes `usd-metadata:upAxis`,
 * `usd-metadata:metersPerUnit` and `usd-metadata:kilogramsPerUnit`: population copies a USD source's root layer
 * metadata there, with USD's fallback for a field that the source does not author, and createSimulationStage() writes
 * the convention there. Nothing checks the attributes again after a stage is created, so a writer must not change
 * them.
 */

#pragma once
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Export.h>

#include <cstdint>
#include <string>
#include <string_view>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/**
 * @brief Creates a new in-memory USD stage that holds only the stage metadata of the simulation stage convention.
 * @details As createStage(), except that its root prim holds the metadata as openStage() holds a source's:
 * `usd-metadata:upAxis` "Z", and `usd-metadata:metersPerUnit` and `usd-metadata:kilogramsPerUnit` 1, written and
 * sealed at ordinal 1. Writes start at ordinal 2. createStage() stays an empty native instance, for callers that
 * populate it at ordinal 1 themselves. From Python, `make_usd_context(Backend.OVSTAGE).create()` of
 * isaacsim.context.usd, without a source, creates such a stage.
 * @return Stage identifier registered in the stage cache, or -1 on failure.
 * @throws std::runtime_error if bundled schema resources cannot be located or registered.
 */
ISAACSIM_USD_OVSTAGE_API int64_t createSimulationStage();

/**
 * @brief Checks that an open stage follows the simulation stage convention, and logs a departure as an error.
 * @details Reads the metadata on the stage's root prim. An attribute that the root prim does not hold is unauthored
 * and reads as USD's fallback: an unauthored up axis ("Y") or meters per unit (0.01) departs from the convention, and
 * an unauthored kilograms per unit (1) follows it. An attribute that the root prim holds with a value that is not one
 * token, for the up axis, or one number, for a unit, is unreadable and departs from the convention.
 * @param[in] stageId Open stage.
 * @param[in] stageName Name of the stage at the start of the message, such as "Stage 'scene.usda'".
 * @return Success; StatusCode::eInvalidArgument for a stage that departs from the convention, or that is not open, with
 *         a message that names the metadata found, the metadata required and how to author it: in the source's root
 *         layer for a stage populated from USD, or with createSimulationStage() (C++),
 *         `make_usd_context(Backend.OVSTAGE).create()` (Python) or the `usd-metadata:` attributes for a native
 *         stage; or the failure of reading the metadata.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<void> checkSimulationStage(int64_t stageId,
                                                                               const std::string& stageName);

/**
 * @brief Checks a value for a stage parameter of the USD contexts against the simulation stage convention.
 * @details The parameters "up-axis", "meters-per-unit" and "kilograms-per-unit" author the convention's metadata. The
 * value is compared as a context stores it: the up axis in upper case, so "z" is accepted, and a unit in single
 * precision, within 1e-6 of 1. Other parameters are not checked.
 * @param[in] name Stage parameter name.
 * @param[in] value Value given for the parameter.
 * @return Success, or StatusCode::eInvalidArgument with a message that gives the value required and the value given,
 *         such as "Parameter 'meters-per-unit' must be 1 (simulation stages are in meters); got 2". Nothing is logged.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<void> checkStageParameter(std::string_view name,
                                                                              const common::interfaces::Parameter& value);

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
