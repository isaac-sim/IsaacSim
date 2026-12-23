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

#include "BatchPaths.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

TEST_SUITE("opengl batch path identity")
{
    TEST_CASE("batch group paths are resolved by list identity and cached per read")
    {
        using Handle = uint64_t;
        const Handle queryList = 11;
        const Handle reorderedList = 22;
        const Handle sameOrderOtherList = 33;
        const std::vector<std::string> queryPaths{ "/A", "/B", "/C" };
        const std::vector<std::string> reorderedPaths{ "/C", "/A", "/B" };

        std::unordered_map<Handle, std::vector<std::string>> resolved;
        int resolveCalls = 0;
        bool resolverValid = true;
        auto resolver = [&](Handle handle)
        {
            ++resolveCalls;
            if (handle == reorderedList)
            {
                return reorderedPaths;
            }
            if (handle == sameOrderOtherList)
            {
                return queryPaths;
            }
            resolverValid = false;
            return std::vector<std::string>{};
        };

        /* Equal cardinality must not select query order when the returned handle differs. */
        const auto* reordered = isaacsim::rendering::lite::gl::details::resolveBatchGroupPaths(
            reorderedList, queryList, queryPaths, resolved, resolver);
        CHECK(resolverValid);
        CHECK(reordered != &queryPaths);
        CHECK(*reordered == reorderedPaths);
        CHECK(resolveCalls == 1);

        /* The distinct list is resolved once, then served from the per-read cache. */
        const auto* reorderedAgain = isaacsim::rendering::lite::gl::details::resolveBatchGroupPaths(
            reorderedList, queryList, queryPaths, resolved, resolver);
        CHECK(reorderedAgain == reordered);
        CHECK(resolveCalls == 1);

        /* Even an equal-cardinality, same-order list needs resolution when its handle differs. */
        const auto* sameOrderOther = isaacsim::rendering::lite::gl::details::resolveBatchGroupPaths(
            sameOrderOtherList, queryList, queryPaths, resolved, resolver);
        CHECK(sameOrderOther != &queryPaths);
        CHECK(*sameOrderOther == queryPaths);
        CHECK(resolveCalls == 2);

        /* Only exact query-list identity may bypass path resolution. */
        const auto* original = isaacsim::rendering::lite::gl::details::resolveBatchGroupPaths(
            queryList, queryList, queryPaths, resolved, resolver);
        CHECK(original == &queryPaths);
        CHECK(resolveCalls == 2);
    }
}
