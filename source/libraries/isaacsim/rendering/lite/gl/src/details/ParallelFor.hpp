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

#include <oneapi/tbb/blocked_range.h>
#include <oneapi/tbb/parallel_for.h>
#include <oneapi/tbb/task_arena.h>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace details
{

/** @brief Elements per parallel task below which scheduling costs more than splitting the work saves. */
constexpr int g_kParallelElementGrain = 16384;

/**
 * @brief Calls `body(index)` for every index in [begin, end), splitting the range across TBB workers.
 *
 * @tparam Index Integral index type.
 * @tparam Body Callable taking one index; calls for different indices may run concurrently.
 * @param[in] begin First index.
 * @param[in] end One past the last index.
 * @param[in] grain Ranges of at most this many indices are not split further.
 * @param[in] body Work for one index.
 */
template <typename Index, typename Body>
void parallelFor(Index begin, Index end, Index grain, const Body& body)
{
    // Orchestration and GL threads call this from outside TBB, where isolation changes nothing. From inside a TBB
    // task, it keeps the caller from picking up unrelated outer tasks while it waits for these.
    tbb::this_task_arena::isolate(
        [&]
        {
            tbb::parallel_for(tbb::blocked_range<Index>(begin, end, grain),
                              [&](const tbb::blocked_range<Index>& range)
                              {
                                  for (Index index = range.begin(); index != range.end(); ++index)
                                  {
                                      body(index);
                                  }
                              });
        });
}

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
