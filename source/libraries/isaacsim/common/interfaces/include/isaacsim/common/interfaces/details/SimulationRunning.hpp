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

#include <string>
#include <string_view>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

/**
 * @brief Status detail of a call that a context refused because a simulation runs over its stage.
 * @details Outside a participant activation, a context serves the data that the simulation published while a run is in
 * progress, so reads of engine data that it did not publish are refused with this detail where it cannot read the
 * engine's state, as where physics runs in another process or does not find the data, and so are writes that nothing
 * takes during the run: engine data and world poses where the engine does not run in the context's process,
 * and a batch that mixes them with stage attributes, which the run takes as input and physics as a command.
 */
inline constexpr std::string_view g_kSimulationRunningDetail = "simulation_running";

/**
 * @brief Status detail of a read that a context refuses because the published state it serves does not hold the
 * attribute, such as engine data at a time or with publication times, or a generated transform.
 */
inline constexpr std::string_view g_kUnpublishedDetail = "unpublished";

/**
 * @brief Makes the refusal of an attribute that a running simulation does not publish or take outside a participant.
 * @param[in] attribute Attribute that was refused.
 * @return StatusCode::ePreconditionFailed with the g_kSimulationRunningDetail detail, set to true, and a message that
 * names the remedies: read or write it in a participant activation, or once the simulation is paused, which after
 * pause() it is only once wait_until_paused() returns.
 */
inline Status makeSimulationRunning(std::string_view attribute)
{
    Status status{ StatusCode::ePreconditionFailed,
                   "'" + std::string(attribute) +
                       "' is unavailable outside a participant while the simulation runs; use it in a participant, or "
                       "once the simulation is paused (after pause(), wait_until_paused())",
                   {} };
    status.details.insert_or_assign(std::string(g_kSimulationRunningDetail), true);
    return status;
}

/**
 * @brief Whether a failure is a refusal because a simulation runs over the stage.
 * @param[in] status Failure to check.
 * @return True if @p status carries the g_kSimulationRunningDetail detail set to true.
 */
inline bool isSimulationRunning(const Status& status)
{
    const auto entry = status.details.find(std::string(g_kSimulationRunningDetail));
    return entry != status.details.end() && entry->second == DetailValue(true);
}

/**
 * @brief Makes the refusal of a write that sets a simulation time from a caller without participant identity.
 * @details A context's write or batch, and a World State write without participant identity, take no time: a running
 * simulation takes such a write at its next input position, as omniverse-simulation's outside-in endpoint does. A
 * participant writes its own output at its activation's time through its view or endpoint.
 * @return StatusCode::eInvalidArgument with a message that names the remedies.
 */
inline Status makeTimedWriteRefusal()
{
    return Status{ StatusCode::eInvalidArgument,
                   "A write without participant identity sets no simulation time: write without a time, which the "
                   "simulation takes at its next input, or write a participant's output through its view",
                   {} };
}

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
