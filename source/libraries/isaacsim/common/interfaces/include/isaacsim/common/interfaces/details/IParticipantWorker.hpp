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

#include <functional>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

/**
 * @brief Internal capability for scoping runtime state around a participant's host worker.
 * @details LocalExecution keeps its worker identity registered until this call returns. Implementations
 * can retain interpreter or other thread-affine state across callbacks and release it before worker exit,
 * without relying on thread-local destructor ordering across shared libraries.
 */
class IParticipantWorker
{
public:
    /** @brief Destroy the worker capability. */
    virtual ~IParticipantWorker() = default;

    /**
     * @brief Run the host's callback loop within the implementation's worker context.
     * @details Invoke run exactly once, synchronously on the calling thread. Release all scoped state before
     * returning or propagating an exception. The loop includes initialization, activations and stopped hooks.
     * @param[in] run Host-owned participant callback loop.
     */
    virtual void runWorker(const std::function<void()>& run) = 0;
};

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
