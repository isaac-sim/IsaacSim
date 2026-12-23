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
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <thread>

#if defined(__linux__)
#    include <pthread.h>
#endif

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace adapter
{

/** @brief A thread that runs calls in order; it owns the GL context of its renderer. */
class Worker
{
public:
    Worker()
        : m_thread(
              [this]
              {
#if defined(__linux__)
                  // Names the thread for profilers; threads it starts, such as the GL driver's, inherit the name.
                  pthread_setname_np(pthread_self(), "opengl-renderer");
#endif
                  while (true)
                  {
                      std::function<void()> call;
                      {
                          std::unique_lock<std::mutex> lock(m_mutex);
                          m_wake.wait(lock, [this] { return m_stopping || !m_calls.empty(); });
                          if (m_calls.empty())
                          {
                              return;
                          }
                          call = std::move(m_calls.front());
                          m_calls.pop_front();
                      }
                      call();
                  }
              })
    {
    }
    Worker(const Worker&) = delete;
    Worker& operator=(const Worker&) = delete;

    ~Worker()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stopping = true;
        }
        m_wake.notify_one();
        m_thread.join();
    }

    /** @brief Run a call on the worker and return its result, or rethrow its exception. */
    template <class Call>
    auto run(Call call) -> decltype(call())
    {
        if (std::this_thread::get_id() == m_thread.get_id())
        {
            return call();
        }
        auto task = std::make_shared<std::packaged_task<decltype(call())()>>(std::move(call));
        auto result = task->get_future();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_calls.emplace_back([task] { (*task)(); });
        }
        m_wake.notify_one();
        return result.get();
    }

private:
    std::mutex m_mutex;
    std::condition_variable m_wake;
    std::deque<std::function<void()>> m_calls;
    bool m_stopping = false;
    std::thread m_thread;
};

} // namespace adapter
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
