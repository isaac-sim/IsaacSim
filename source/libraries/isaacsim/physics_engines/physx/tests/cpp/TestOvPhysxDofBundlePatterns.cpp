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

#include "OvPhysxDofBundlePatterns.hpp"

#include <doctest/doctest.h>

#include <cstddef>
#include <string>
#include <vector>

using isaacsim::physics_engines::physx::details::DofBundlePatterns;
using isaacsim::physics_engines::physx::details::RowSelection;

namespace
{

RowSelection selection(size_t id)
{
    return RowSelection({ "/World/Robot" + std::to_string(id) });
}

} // namespace

TEST_CASE("RowSelection compares its paths in order")
{
    const RowSelection ab({ "/A", "/B" });

    SUBCASE("a copy shares the paths and compares equal")
    {
        const RowSelection copy = ab;
        CHECK(copy == ab);
        CHECK(&copy.getPaths() == &ab.getPaths());
    }

    SUBCASE("a separate selection of the same paths compares equal")
    {
        CHECK(RowSelection({ "/A", "/B" }) == ab);
    }

    SUBCASE("another order, a prefix, or other paths compare unequal")
    {
        CHECK(RowSelection({ "/B", "/A" }) != ab);
        CHECK(RowSelection({ "/A" }) != ab);
        CHECK(RowSelection({ "/A", "/B", "/C" }) != ab);
        CHECK(RowSelection({ "/A", "/C" }) != ab);
    }

    SUBCASE("an empty selection equals only an empty selection")
    {
        CHECK(RowSelection() == RowSelection(std::vector<std::string>{}));
        CHECK(RowSelection().getPaths().empty());
        CHECK(RowSelection() != ab);
    }
}

TEST_CASE("DofBundlePatterns reports the attributes of an earlier epoch")
{
    DofBundlePatterns patterns;
    DofBundlePatterns::Seen seen{};

    SUBCASE("an unknown selection has no earlier epoch")
    {
        CHECK_FALSE(patterns.previous(1, selection(0), 2, seen));
    }

    SUBCASE("the epoch that is still running is not an earlier epoch")
    {
        patterns.note(1, selection(0), 1, 0);
        CHECK_FALSE(patterns.previous(1, selection(0), 1, seen));
    }

    SUBCASE("a later epoch sees every attribute read in the epoch before")
    {
        patterns.note(1, selection(0), 1, 0);
        patterns.note(1, selection(0), 1, 2);
        REQUIRE(patterns.previous(1, selection(0), 2, seen));
        CHECK(seen[0]);
        CHECK_FALSE(seen[1]);
        CHECK(seen[2]);
    }

    SUBCASE("the first note of a new epoch discards the attributes of the old epoch")
    {
        patterns.note(1, selection(0), 1, 0);
        patterns.note(1, selection(0), 2, 1);
        REQUIRE(patterns.previous(1, selection(0), 3, seen));
        CHECK_FALSE(seen[0]);
        CHECK(seen[1]);
    }

    SUBCASE("a selection is told apart by its handle and its row order")
    {
        patterns.note(1, RowSelection({ "/A", "/B" }), 1, 0);
        CHECK_FALSE(patterns.previous(2, RowSelection({ "/A", "/B" }), 2, seen));
        CHECK_FALSE(patterns.previous(1, RowSelection({ "/B", "/A" }), 2, seen));
        CHECK(patterns.previous(1, RowSelection({ "/A", "/B" }), 2, seen));
    }

    SUBCASE("an index outside the bundle records the epoch only")
    {
        patterns.note(1, selection(0), 1, -1);
        patterns.note(1, selection(0), 1, DofBundlePatterns::s_kBundleSize);
        REQUIRE(patterns.previous(1, selection(0), 2, seen));
        CHECK_FALSE(seen[0]);
        CHECK_FALSE(seen[1]);
        CHECK_FALSE(seen[2]);
    }
}

TEST_CASE("DofBundlePatterns stays within its limit")
{
    DofBundlePatterns patterns;
    DofBundlePatterns::Seen seen{};
    constexpr size_t limit = DofBundlePatterns::s_kMaxPatterns;

    SUBCASE("many distinct selections do not grow the table past the limit")
    {
        for (size_t id = 0; id < 4 * limit; ++id)
        {
            patterns.note(1, selection(id), 1 + id, 0);
        }
        CHECK(patterns.size() == limit);
    }

    SUBCASE("a new selection at the limit replaces the one noted longest ago")
    {
        for (size_t id = 0; id < limit; ++id)
        {
            patterns.note(1, selection(id), 1 + id, 0);
        }
        // The oldest selection is read again, so the next oldest one is the one to replace.
        patterns.note(1, selection(0), 1 + limit, 0);
        patterns.note(1, selection(limit), 2 + limit, 0);

        CHECK(patterns.size() == limit);
        CHECK(patterns.previous(1, selection(0), 3 + limit, seen));
        CHECK_FALSE(patterns.previous(1, selection(1), 3 + limit, seen));
        CHECK(patterns.previous(1, selection(limit), 3 + limit, seen));
    }
}

TEST_CASE("DofBundlePatterns forgets one instance")
{
    DofBundlePatterns patterns;
    DofBundlePatterns::Seen seen{};
    patterns.note(1, selection(0), 1, 0);
    patterns.note(1, selection(1), 1, 0);
    patterns.note(2, selection(0), 1, 0);

    patterns.forget(1);

    CHECK(patterns.size() == 1);
    CHECK_FALSE(patterns.previous(1, selection(0), 2, seen));
    CHECK_FALSE(patterns.previous(1, selection(1), 2, seen));
    CHECK(patterns.previous(2, selection(0), 2, seen));
}
