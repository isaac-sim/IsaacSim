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

#include <isaacsim/physics/registration/Physics.hpp>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace manager
{
namespace details
{

/**
 * @brief Snapshot of a registered simulation's state.
 */
struct SimulationSnapshotRecord
{
    /** @brief The registered function tables, shared with the registry, which never changes them. */
    std::shared_ptr<const registration::SimulationBackend> tables;

    /** @brief The registered simulation callbacks, kept alive by @ref tables. */
    const registration::SimulationBackend& simulation;

    /** @brief Name the simulation was registered under. */
    std::string simulationName;

    /** @brief Whether the simulation was active when the snapshot was taken. */
    bool isActive;
};

/** @brief Snapshots of registered simulations by identifier. */
using SimulationSnapshots =
    std::unordered_map<registration::SimulationId, SimulationSnapshotRecord, registration::SimulationIdHash>;

/**
 * @brief Takes the currently registered simulations.
 * @details Callers iterate the snapshot so that backend callbacks they invoke can register, unregister or activate
 * simulations without invalidating the iteration. The registry reports the simulations in one consistent view, and
 * each record shares its function tables without copying them, so they stay alive also if another thread unregisters
 * the simulation meanwhile.
 *
 * @return Snapshot of each registered simulation, keyed by its identifier.
 */
inline SimulationSnapshots getSimulationSnapshots()
{
    const std::vector<registration::SimulationEntry> entries = registration::getSimulationEntries();

    SimulationSnapshots snapshots;
    snapshots.reserve(entries.size());
    for (const registration::SimulationEntry& entry : entries)
    {
        snapshots.emplace(entry.id, SimulationSnapshotRecord{ entry.simulation, *entry.simulation, entry.simulationName,
                                                              entry.isActive });
    }
    return snapshots;
}

} // namespace details
} // namespace manager
} // namespace physics
} // namespace isaacsim
