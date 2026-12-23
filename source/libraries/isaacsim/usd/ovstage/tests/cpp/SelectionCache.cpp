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

// A header-only internal helper; the module does not export it.
#include "../../src/details/SelectionCache.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cstddef>
#include <list>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

using isaacsim::usd::ovstage::details::SelectionCache;

namespace
{

/** @brief A value that counts the instances alive, as a native query holds a native handle. */
struct Counted
{
    explicit Counted(int value) : value(value)
    {
        ++s_alive;
    }

    ~Counted()
    {
        --s_alive;
    }

    Counted(const Counted&) = delete;
    Counted& operator=(const Counted&) = delete;

    int value;
    static inline int s_alive = 0;
};

/** @brief The brute-force reference: lists most recently used first, evicted from the back past a bound. */
struct Model
{
    struct Item
    {
        std::vector<std::string> paths;
        int value;
    };

    size_t maximumEntries;
    size_t maximumPaths;
    size_t maximumBytes;
    std::list<Item> items;
    bool closed = false;

    static size_t bytesOf(const std::vector<std::string>& paths)
    {
        size_t bytes = 0;
        for (const auto& path : paths)
        {
            bytes += path.size();
        }
        return bytes;
    }

    size_t paths() const
    {
        size_t count = 0;
        for (const auto& item : items)
        {
            count += item.paths.size();
        }
        return count;
    }

    size_t bytes() const
    {
        size_t count = 0;
        for (const auto& item : items)
        {
            count += bytesOf(item.paths);
        }
        return count;
    }

    std::optional<int> find(const std::vector<std::string>& paths)
    {
        for (auto item = items.begin(); item != items.end(); ++item)
        {
            if (item->paths == paths)
            {
                items.splice(items.begin(), items, item);
                return items.front().value;
            }
        }
        return std::nullopt;
    }

    std::vector<int> insert(const std::vector<std::string>& paths, int value)
    {
        std::vector<int> evicted;
        if (closed || paths.size() > maximumPaths || bytesOf(paths) > maximumBytes ||
            std::any_of(items.begin(), items.end(), [&](const Item& item) { return item.paths == paths; }))
        {
            return evicted;
        }
        while (!items.empty() && (items.size() >= maximumEntries || this->paths() + paths.size() > maximumPaths ||
                                  bytes() + bytesOf(paths) > maximumBytes))
        {
            evicted.push_back(items.back().value);
            items.pop_back();
        }
        items.push_front({ paths, value });
        return evicted;
    }
};

std::vector<int> valuesOf(const std::vector<std::shared_ptr<const Counted>>& entries)
{
    std::vector<int> values;
    for (const auto& entry : entries)
    {
        values.push_back(entry->value);
    }
    return values;
}

} // namespace

TEST_SUITE("isaacsim.usd.ovstage.tests")
{
    TEST_CASE("Selection cache keeps the most recently used lists within its bounds, as a brute-force model does")
    {
        // Seeded operations over lists of a small pool, in both orders, of lengths that cross the path and byte bounds.
        const std::vector<std::string> pool{ "/A", "/B", "/Cc", "/Ddd", "/E/F", "/G/Hhhh" };
        for (const unsigned seed : { 3u, 17u, 2026u, 77u })
        {
            CAPTURE(seed);
            std::mt19937 random(seed);
            const size_t entries = 1 + random() % 4;
            const size_t paths = 3 + random() % 6;
            const size_t bytes = 10 + random() % 20;
            SelectionCache<Counted> cache(entries, paths, bytes);
            Model model{ entries, paths, bytes, {}, false };
            int next = 0;
            size_t hits = 0;
            size_t evictions = 0;
            for (int step = 0; step < 10000; ++step)
            {
                CAPTURE(step);
                std::vector<std::string> list;
                const size_t length = 1 + random() % 5;
                for (size_t index = 0; index < length; ++index)
                {
                    list.push_back(pool[random() % pool.size()]);
                }
                if (step == 9000)
                {
                    // Closing hands over every kept value and keeps none afterwards.
                    const auto released = cache.close();
                    std::vector<int> expected;
                    for (const auto& item : model.items)
                    {
                        expected.push_back(item.value);
                    }
                    CHECK_EQ(valuesOf(released), expected);
                    model.items.clear();
                    model.closed = true;
                    continue;
                }
                const auto found = cache.find(list);
                const auto expected = model.find(list);
                REQUIRE_EQ(found != nullptr, expected.has_value());
                if (found)
                {
                    // A hit is the object that was kept.
                    CHECK_EQ(found->value, *expected);
                    ++hits;
                    continue;
                }
                auto value = std::make_shared<const Counted>(next);
                const auto evicted = cache.insert(list, value);
                CHECK_EQ(valuesOf(evicted), model.insert(list, next));
                evictions += evicted.size();
                ++next;
            }
            // Every value the cache handed over or no longer keeps is destroyed with its last holder.
            CHECK_EQ(Counted::s_alive, 0);
            CHECK_GT(hits, 100);
            CHECK_GT(evictions, 100);
        }
    }

    TEST_CASE("Selection cache matches lists in order, keeps no oversized list and refuses inserts after close")
    {
        SelectionCache<Counted> cache(2, 3, 100);
        const auto first = std::make_shared<const Counted>(1);
        CHECK_UNARY(cache.insert({ "/A", "/B" }, first).empty());
        CHECK_UNARY(cache.find({ "/A", "/B" }) == first);
        CHECK_UNARY(cache.find({ "/B", "/A" }) == nullptr);
        // A list past the path bound alone is not kept and evicts nothing.
        CHECK_UNARY(cache.insert({ "/A", "/B", "/C", "/D" }, std::make_shared<const Counted>(2)).empty());
        CHECK_UNARY(cache.find({ "/A", "/B", "/C", "/D" }) == nullptr);
        CHECK_UNARY(cache.find({ "/A", "/B" }) == first);
        // A list kept already keeps its first value.
        CHECK_UNARY(cache.insert({ "/A", "/B" }, std::make_shared<const Counted>(3)).empty());
        CHECK_UNARY(cache.find({ "/A", "/B" }) == first);
        const auto released = cache.close();
        REQUIRE_EQ(released.size(), 1);
        CHECK_UNARY(released.front() == first);
        CHECK_UNARY(cache.insert({ "/C" }, std::make_shared<const Counted>(4)).empty());
        CHECK_UNARY(cache.find({ "/C" }) == nullptr);
        CHECK_UNARY(cache.close().empty());
    }
}
