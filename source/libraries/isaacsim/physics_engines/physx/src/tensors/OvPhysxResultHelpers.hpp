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

// Shared ovphysx task result -> exception helper for the tensors backend TUs.
// Kept separate from OvPhysxTensorHelpers.hpp, which must remain free of ovphysx
// headers so the in-process doctest suite can compile those helpers alone.

#include "../OvPhysxTasks.hpp"

#include <stdexcept>
#include <string>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

/**
 * @brief Throws when an ovphysx task did not succeed.
 * @param[in] result Result of the task, from details::completeTask().
 * @param[in] context Text prefixed to the exception message.
 * @throws std::runtime_error If @p result is not successful; the message includes ovphysx's error and the reason of
 *         each failed task.
 */
inline void checkOvphysxResult(const details::TaskResult& result, const char* context)
{
    if (result.status != OVPHYSX_API_SUCCESS)
    {
        throw std::runtime_error(std::string(context) + ": " +
                                 (result.error.empty() ? std::string("unknown error") : result.error));
    }
}

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
