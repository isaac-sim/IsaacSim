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
#include <isaacsim/usd/ovstage/Export.h>

#include <cstdint>
#include <memory>
#include <optional>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/**
 * @brief Kind of simulation activation that the calling thread is in.
 */
enum class ActivationKind
{
    /** @brief An activation that shares the stage with other activations; it excludes publication. */
    eShared,
    /**
     * @brief A native participant's call, which holds the stage's exclusive use, so the simulation refuses calls the
     * participant makes through it meanwhile that would wait for that use to end.
     */
    eExclusive,
};

/**
 * @brief Marks the calling thread as inside a simulation activation until destroyed.
 * @details Scopes nest. Create and destroy a scope on the same thread: one destroyed on another thread removes no mark
 * there, and leaves the creating thread marked.
 */
class ISAACSIM_USD_OVSTAGE_API ActivationScope
{
public:
    /**
     * @brief Marks the calling thread.
     * @param[in] stageId Stage the simulation runs over, or a negative value if it has none.
     * @param[in] owner Simulation that runs the activation; identifies it to findActivationOf().
     * @param[in] kind Kind of activation.
     */
    ActivationScope(int64_t stageId, const void* owner, ActivationKind kind);
    /** @brief Removes the mark this scope added. */
    ~ActivationScope();
    ActivationScope(const ActivationScope&) = delete;
    ActivationScope& operator=(const ActivationScope&) = delete;

private:
    /** @brief Identifies this scope's mark among the thread's marks. */
    uint64_t m_id;
};

/**
 * @brief Marks the calling thread as inside a shared activation until @p token expires.
 * @details For an activation that the calling thread holds across calls, such as an application view between its
 * activation and its step write. Marking the same owner again replaces its earlier mark on this thread.
 * @param[in] stageId Stage the simulation runs over, or a negative value if it has none.
 * @param[in] owner Simulation that runs the activation.
 * @param[in] token Expires when the activation ends.
 */
ISAACSIM_USD_OVSTAGE_API void markActivation(int64_t stageId, const void* owner, std::weak_ptr<const void> token);

/**
 * @brief Finds the innermost activation of a simulation that the calling thread is in.
 * @param[in] owner Simulation that runs the activation; null matches no activation.
 * @return The kind of that activation, or no value outside any.
 */
ISAACSIM_USD_OVSTAGE_API std::optional<ActivationKind> findActivationOf(const void* owner) noexcept;

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
