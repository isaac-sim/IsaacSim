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

#include <isaacsim/context/usd/Export.h>

#include <functional>

namespace isaacsim
{
namespace context
{
namespace usd
{
namespace details
{

/**
 * @brief Calls a function on the calling thread each time one of its UsdContext writes hands values to a running
 * simulation, just before the run takes them, until destroyed.
 * @details The run may wait for a publication without the interpreter lock, so a caller that holds a lock across
 * UsdContext::write() releases it there, as the context releases its own; a write that authors the stage directly
 * calls nothing, so the caller's lock still covers it. Scopes nest: the innermost one is called.
 */
class ISAACSIM_CONTEXT_USD_API RunInputRelease
{
public:
    /**
     * @brief Registers the function for the calling thread.
     * @param[in] release Function to call; it may be called several times, once for each write the run takes.
     */
    explicit RunInputRelease(std::function<void()> release);
    /** @brief Restores the function of the enclosing scope, if any. */
    ~RunInputRelease();
    RunInputRelease(const RunInputRelease&) = delete;
    RunInputRelease& operator=(const RunInputRelease&) = delete;

    /** @brief Calls the registered function, as UsdContext does before handing a write to a running simulation. */
    void release() const
    {
        m_release();
    }

private:
    std::function<void()> m_release;
    RunInputRelease* m_enclosing;
};

} // namespace details
} // namespace usd
} // namespace context
} // namespace isaacsim
