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
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/simulation/Simulation.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace remote
{

/**
 * @brief The stage a joined simulation's native participants run on, and what keeps it open while they do.
 */
struct JoinedStage
{
    /** @brief The OVStage stage identifier. */
    int64_t stageId{ -1 };
    /** @brief Keeps the stage open while a native participant runs on it. */
    std::shared_ptr<const void> owner;
};

/**
 * @brief Gives the stage native participants run on, or no value while the context has none.
 */
using StageProvider = std::function<std::optional<JoinedStage>()>;

/**
 * @brief Check the settings that joinSimulation() relies on, before anything is created.
 * @param[in] config The simulation to join.
 * @return StatusCode::eInvalidArgument for a poll interval that is not positive, or an input of
 * RemoteContextConfig::syncedInputs without prims, with a path that is not absolute, or with an attribute that is
 * empty, contains `*`, or starts with `_` or `usd-`.
 */
interfaces::Result<void> checkJoinConfig(const RemoteContextConfig& config);

/**
 * @brief Set once the joined simulation's close() is admitted; from then on the join refuses the data calls of the
 * context over it with the run_retired detail (interfaces::details::makeRunRetired()).
 */
using JoinClosed = std::shared_ptr<std::atomic<bool>>;

/**
 * @brief The refusal of a data call once the joined simulation closed.
 * @param[in] closed The join's flag (JoinClosed).
 * @return StatusCode::ePreconditionFailed with the run_retired detail once @p closed is set; no value before.
 */
std::optional<interfaces::Status> refuseClosedJoin(const std::atomic<bool>& closed);

/**
 * @brief Sends data writes to the host's run as this process's part in it.
 * @details Refused, before anything is sent, once this process's part in the run has ended: after the join's close()
 * was admitted (refuseClosedJoin()), after its part failed, while it leaves, or once the join has seen the run end.
 * Otherwise, including after a host end the join has not seen yet, the writes go to the host as
 * RemoteSimulationData::writeBatch() sends them, and the host refuses those after its run ended.
 */
using JoinedWriter = std::function<interfaces::Result<void>(const std::vector<interfaces::AttributeWrite>& writes)>;

/** @brief A joined run: the simulation over it and the writer of the context's data into it. */
struct JoinedRun
{
    /** @brief The simulation, in SimulationState::eCreated. */
    std::shared_ptr<isaacsim::simulation::Simulation> simulation;
    /** @brief Writes into the run (JoinedWriter), through the host connection the simulation shares. */
    JoinedWriter write;
};

/**
 * @brief Join the simulation the settings name, as a Simulation over the host's run.
 * @param[in] config The simulation to join; checkJoinConfig() must have accepted it.
 * @param[in] host Connection to the host's data, which the simulation shares.
 * @param[in] stage The stage of the joining process's native participants.
 * @param[in] closed The flag the simulation's close() sets once admitted, which the caller's context also checks.
 * @return The simulation and the writer into its run.
 */
interfaces::Result<JoinedRun> joinSimulation(const RemoteContextConfig& config,
                                             std::shared_ptr<RemoteSimulationData> host,
                                             StageProvider stage,
                                             JoinClosed closed);

} // namespace remote
} // namespace context
} // namespace isaacsim
