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
#include <ovstage/ovstage.h>


namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

/**
 * @class CudaReadiness
 * @brief Waits for the CUDA work that produced a native read group before its device memory is copied.
 * @details The process-wide CUDA driver is loaded lazily on the first wait that has dependencies, so CPU-only use
 * never requires it. Waiting blocks the calling thread. Events and explicit streams
 * are waited for directly. The legacy and per-thread default streams are waited for in the device's primary context,
 * the one the CUDA runtime uses, and the thread's current context is restored afterwards. The per-thread default
 * stream resolves to the waiting thread's own stream, so a producer on another thread must publish an event or an
 * explicit stream instead.
 */
class CudaReadiness
{
public:
    /**
     * @brief Wait for a read group's CUDA dependencies on a device.
     * @param[in] device CUDA device ordinal of the group's tensors.
     * @param[in] dependencies Native stream and event to wait for; empty dependencies return immediately.
     * @return Success, eInvalidArgument for a negative device, or eInternalError if the CUDA driver is unavailable
     * or a wait fails.
     */
    common::interfaces::Result<void> wait(int device, ovstage_cuda_sync_t dependencies) const;
};

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
