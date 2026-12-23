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
 * @brief Test provider that wraps another provider and injects failures on chosen step calls.
 */

#pragma once

#include <ovsensors/ovsensors_provider.h>

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{

/** Number of fetches that time out for a step with the `eFetchStall` fault, before the step resolves. */
inline constexpr int g_kStallFetches = 4;

/** How long the first fetch of a step with the `eFetchSlow` fault takes, in nanoseconds. */
inline constexpr uint64_t g_kSlowFetchNs = 1'200'000'000;

/** How long a reset with the `eResetSlow` fault takes, in nanoseconds. */
inline constexpr uint64_t g_kSlowResetNs = 600'000'000;

/** What to inject for one step call of the wrapped provider. */
enum class Fault
{
    eStepReset, // step returns RESET_REQUIRED and enqueues nothing
    eFetchFailed, // the step runs and resolves, but its fetch fails terminally (OP_FAILED)
    eFetchTimeout, // the step runs, but its first fetch times out; later fetches succeed
    eFetchStall, // the step runs, but its first g_kStallFetches fetches time out, so it stays pending across
                 // activations
    eMalformed, // the step runs, but its fetch returns no groups, which ovsensors rejects as malformed
    eFetchSlow, // the step takes g_kSlowFetchNs: a first fetch waits that long, or times out after its shorter limit
    eMapFailed, // the step runs and resolves, but mapping any of its outputs fails, as a renderer that lists an output
                // without data does (OP_FAILED)
    eMapInternal, // the step runs and resolves, but mapping any of its outputs fails with INTERNAL
    eMapResetRequired, // the step runs and resolves, but mapping any of its outputs answers RESET_REQUIRED
    eMapInvalidArgument, // the step runs and resolves, but mapping any of its outputs answers INVALID_ARGUMENT
    eMapProducerFailed, // the step runs and resolves, and its outputs map, but their producer reports FAILURE
    eMapPending, // the step runs and resolves, and its outputs map, but their producer has not finished (PENDING)
    eMapCudaWait, // the step runs and resolves, and its outputs map with a CUDA event to wait on
    eMapTwoTensors, // the step runs and resolves, and each of its outputs maps with every tensor twice
};

/** What to inject for one reset call of the wrapped provider. */
enum class ResetFault
{
    eTimeout, // the reset times out before the provider starts it; ovsensors keeps it pending for a retry
    eSlow, // the reset takes g_kSlowResetNs: it waits that long, or times out after its shorter limit
    eFailed, // the reset fails terminally (OP_FAILED)
};

/** Statuses that the next calls of a slot return, in order, instead of calling the wrapped provider. */
struct SlotFaults
{
    std::deque<ovsensors_api_status_t> release{};
    std::deque<ovsensors_api_status_t> unmap{};
    std::deque<ovsensors_api_status_t> destroySensor{};
    /// Cleared by a reset: a create that asks for one is created after it.
    std::deque<ovsensors_api_status_t> create{};
    size_t destroySensorCalls = 0; ///< Calls of the destroy slot, failed ones included.
};

/**
 * Wrap ``inner`` so that step call k (1-based, counting every call of the step slot) gets ``faults[k]``, and reset call
 * k (1-based, counting every call of the reset slot, retries included) gets ``resetFaults[k]``. When ``resetLog`` is
 * set, it receives the time, in seconds, of every reset call; ``cleanup``, when set, fails cleanup calls. Destroy with
 * destroyFaultyProvider, which also destroys
 * ``inner`` with ``destroyInner``.
 */
ovsensors_provider_t createFaultyProvider(ovsensors_provider_t inner,
                                          void (*destroyInner)(ovsensors_provider_t),
                                          std::map<uint64_t, Fault> faults,
                                          std::map<uint64_t, ResetFault> resetFaults = {},
                                          std::shared_ptr<std::vector<double>> resetLog = nullptr,
                                          std::shared_ptr<SlotFaults> cleanup = nullptr);
void destroyFaultyProvider(ovsensors_provider_t provider);

} // namespace participant
} // namespace sensors
} // namespace isaacsim
