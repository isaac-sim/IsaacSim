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

#include <condition_variable>
#include <cstddef>
#include <mutex>

namespace isaacsim
{
namespace simulation
{
namespace details
{
/**
 * @brief Counter of simulation teardowns running on background threads, so that process exit can wait for them.
 * @details A teardown moves to a background thread when the last owner reference is released on one of the
 * simulation's own workers. The simulation library shares one counter for all
 * owners it created. The instance is never destroyed.
 */
class PendingTeardowns
{
public:
    /**
     * @brief Get the counter of this library.
     * @return The counter.
     */
    static PendingTeardowns& instance()
    {
        static auto* s_pending = new PendingTeardowns();
        return *s_pending;
    }
    /** @brief Record that a background teardown has started. */
    void begin()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        ++m_count;
    }
    /** @brief Record that a background teardown has finished and wake waiters. */
    void end()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            --m_count;
        }
        m_changed.notify_all();
    }
    /** @brief Block until no background teardown is outstanding. */
    void wait()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_changed.wait(lock, [this] { return m_count == 0; });
    }

private:
    std::mutex m_mutex;
    std::condition_variable m_changed;
    size_t m_count = 0;
};

} // namespace details

} // namespace simulation
} // namespace isaacsim
