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

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @class ISimulation
 * @brief Lifecycle control shared by simulation implementations.
 * @details Applications receive this interface from an explicitly selected implementation. It does not construct
 * a runtime or expose a native stage. Participant configuration and view creation belong to the implementation.
 * Durations and timestamps use nanoseconds. Result failures describe rejected operations or execution failures.
 * Data goes through contexts and participant views, not through the simulation.
 */
class ISimulation
{
public:
    /** @brief Destroy the simulation interface. */
    virtual ~ISimulation() = default;

    /**
     * @brief Prepare the simulation for configuration and execution.
     * @return Success, or the failure.
     */
    virtual Result<void> create() = 0;

    /**
     * @brief Start continuous execution without waiting for progress.
     * @return Success, or the failure.
     */
    virtual Result<void> play() = 0;

    /**
     * @brief Run for a bounded duration, waiting for completion, a pause or a normal stop.
     * @param[in] duration Positive simulation-time duration.
     * @return Success, or a rejected duration, state or execution failure.
     */
    virtual Result<void> step(Duration duration) = 0;

    /** @brief Stop execution permanently and wake waiting callers without waiting for workers to finish. */
    virtual void stop() = 0;

    /**
     * @brief End execution with a failure, preserving any prior terminal outcome.
     * @param[in] error Failure reported to waiting callers.
     */
    virtual void fail(Status error) = 0;

    /**
     * @brief Stop execution and release owned resources.
     * @return Success, or a cleanup failure.
     */
    virtual Result<void> close() = 0;

    /**
     * @brief Observe the lifecycle state.
     * @return The current simulation state.
     */
    virtual SimulationState getState() const = 0;

    /**
     * @brief Observe confirmed progress.
     * @return Simulation time in nanoseconds.
     */
    virtual Timestamp getCurrentTime() const = 0;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
