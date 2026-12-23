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

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @class IWaitHandle
 * @brief Ownership of one asynchronous completion wait.
 * @details Destruction cancels the registration. Cancellation suppresses an unstarted callback and waits for
 * an executing callback to return, except when invoked by that callback itself. It does not cancel the
 * operation or stop the simulation. A callback must be short, non-throwing, and may release its handle.
 */
class IWaitHandle
{
public:
    /**
     * @brief Destroys the handle; implementations cancel their registration on destruction.
     */
    virtual ~IWaitHandle() = default;

    /**
     * @brief Cancels completion delivery and waits for an executing callback, without cancelling the operation.
     */
    virtual void cancel() noexcept = 0;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
