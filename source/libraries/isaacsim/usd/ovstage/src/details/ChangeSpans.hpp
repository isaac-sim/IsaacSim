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

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

/**
 * @brief Find the ordinal of each prim's newest change by splitting spans of the ordinals it may lie at.
 * @details Each prim's newest change lies in a span [low, high], at first [frontier - 1, end], where frontier - 1
 * stands for "before the retained history". Splitting a span at start asks @p changedSince which of its prims last
 * changed at or after start. Spans are split first at @p frontier, then at @p hint and the ordinal after it, then at
 * the @p recent ordinals and the ordinals after them, the median one in the span first, and otherwise at their middle,
 * until each span is one ordinal wide. Every split starts at or after @p frontier.
 * @tparam Prim Prim id type, ordered by operator<.
 * @tparam ChangedSince Callable as `void(const std::vector<Prim>& span, int64_t start, std::vector<Prim>& changed)`,
 *         which replaces changed with the prims of span, sorted, whose newest change is at or after start.
 * @param[in] prims Prims, sorted and each once; not empty.
 * @param[in] frontier Oldest ordinal whose changes @p changedSince tells apart; at most @p end.
 * @param[in] end Ordinal no prim changed after.
 * @param[in] hint Ordinal most prims are likely to have changed at.
 * @param[in] recent Ordinals prims are likely to have changed at, sorted.
 * @param[in] changedSince Splits a span, as described above.
 * @return The newest change of each prim, in the order of @p prims; frontier - 1 for a prim before the retained
 *         history.
 */
template <typename Prim, typename ChangedSince>
std::vector<int64_t> findNewestChanges(const std::vector<Prim>& prims,
                                       int64_t frontier,
                                       int64_t end,
                                       int64_t hint,
                                       const std::vector<int64_t>& recent,
                                       ChangedSince&& changedSince)
{
    std::vector<int64_t> newest(prims.size());
    struct Span
    {
        int64_t low;
        int64_t high;
        std::vector<Prim> prims;
    };
    std::vector<Span> pending;
    std::vector<Prim> changed;
    const auto split = [&](Span span, int64_t start)
    {
        changedSince(span.prims, start, changed);
        Span upper{ start, span.high, {} };
        Span lower{ span.low, start - 1, {} };
        for (const auto& prim : span.prims)
        {
            (std::binary_search(changed.begin(), changed.end(), prim) ? upper : lower).prims.push_back(prim);
        }
        for (auto* part : { &upper, &lower })
        {
            if (part->prims.empty())
            {
                continue;
            }
            if (part->low == part->high)
            {
                for (const auto& prim : part->prims)
                {
                    newest[std::lower_bound(prims.begin(), prims.end(), prim) - prims.begin()] = part->low;
                }
            }
            else
            {
                pending.push_back(std::move(*part));
            }
        }
    };
    // A split leaves its lower part last, which the next start splits.
    split(Span{ frontier - 1, end, prims }, frontier);
    for (const auto start : { hint + 1, hint })
    {
        if (!pending.empty() && start > pending.back().low && start <= pending.back().high)
        {
            auto span = std::move(pending.back());
            pending.pop_back();
            split(std::move(span), start);
        }
    }
    // A prim changed at a recent ordinal is told apart by the splits at that ordinal and the one after it.
    std::vector<int64_t> starts;
    for (const auto ordinal : recent)
    {
        starts.push_back(ordinal);
        starts.push_back(ordinal + 1);
    }
    std::sort(starts.begin(), starts.end());
    starts.erase(std::unique(starts.begin(), starts.end()), starts.end());
    while (!pending.empty())
    {
        auto span = std::move(pending.back());
        pending.pop_back();
        // A start above low, so that every split starts within the retained history.
        const auto from = std::upper_bound(starts.begin(), starts.end(), span.low);
        const auto to = std::upper_bound(from, starts.end(), span.high);
        const auto start = from != to ? *(from + (to - from) / 2) : span.low + (span.high - span.low + 1) / 2;
        split(std::move(span), start);
    }
    return newest;
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
