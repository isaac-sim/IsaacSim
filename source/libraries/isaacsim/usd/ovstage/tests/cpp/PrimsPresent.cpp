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

// Internal helpers; the module does not export them. ValueTypes.cpp, WorldStateRows.cpp and NameTable.cpp, which they
// use, are compiled into this test binary by the tests of those files.
#include "../../src/details/NameTable.hpp"
#include "../../src/details/UsdHelpers.cpp"
#include "../../src/details/UsdHelpers.hpp"
#include "../../src/details/WorldStateNative.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

using namespace isaacsim::usd::ovstage;

TEST_SUITE("PrimsPresent")
{
    TEST_CASE("Batched existence answers the per-path check for imported prims mixed with runtime ones")
    {
        // Imported prims and prims defined later can come back in read groups that list them through different path
        // lists than the query's.
        const int64_t stageId = importStageFromString(R"usda(#usda 1.0
def Xform "World"
{
    def Cube "A" {}
    def Xform "B"
    {
        def Cube "C" {}
    }
}
)usda");
        REQUIRE(stageId >= 0);
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
        definePrim(stageId, "/World/Runtime", "Xform");
        definePrim(stageId, "/World/B/Runtime", "Xform");
        const std::vector<std::string> listed{ "/World/B/Runtime", "/World/A", "/World/Missing", "/World/B/C",
                                               "/World/Runtime",   "/World/B", "/World/A",       "/World/Gone" };
        {
            // The query is released before its stage closes.
            details::NameTable queryNames;
            const details::NativePathQuery query(instance, queryNames, listed);
            for (const bool withQuery : { false, true })
            {
                CAPTURE(withQuery);
                details::NameTable names;
                const auto present = details::primsPresent(instance, names, listed, withQuery ? &query : nullptr);
                REQUIRE(present.size() == listed.size());
                for (size_t row = 0; row < listed.size(); ++row)
                {
                    CAPTURE(listed[row]);
                    CHECK(present[row] == details::validatePrimAtPath(instance, listed[row]));
                }
            }
            // The query keeps where each of its prims is listed, but presence is read again on every call.
            removePrim(stageId, "/World/A");
            definePrim(stageId, "/World/Missing", "Xform");
            details::NameTable names;
            const auto present = details::primsPresent(instance, names, listed, &query, true);
            REQUIRE(present.size() == listed.size());
            for (size_t row = 0; row < listed.size(); ++row)
            {
                CAPTURE(listed[row]);
                CHECK(present[row] == details::validatePrimAtPath(instance, listed[row]));
            }
            CHECK_FALSE(present[1]);
            CHECK(present[2]);
            // A query created from the path strings knows no ids, so the read finds each prim's positions itself.
            const details::NativePathQuery strings(instance, listed);
            const auto fromStrings = details::primsPresent(instance, names, listed, &strings, true);
            CHECK(fromStrings == present);
        }
        closeStage(stageId);
    }

    TEST_CASE("Batched existence answers what the per-path check answers, for every kind of path")
    {
        const int64_t stageId = createStage();
        REQUIRE(stageId >= 0);
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
        REQUIRE(instance != nullptr);
        for (int index = 0; index < 20; ++index)
        {
            definePrim(stageId, "/World/P" + std::to_string(index), "Xform");
        }
        definePrim(stageId, "/World/Untyped", "");
        definePrim(stageId, "/World/Gone", "Xform");
        removePrim(stageId, "/World/Gone");
        // Repeats, missing prims between present ones, the root, strings the path check refuses before any native
        // read (not absolute, empty, a trailing or doubled slash), a removed prim, an untyped prim, and present prims
        // in reverse order with missing ones among them. The dictionary accepts every string that reaches it.
        std::vector<std::string> paths{ "/World/P3", "/World/P3",  "/World/Missing", "/",           "relative",
                                        "",          "/World/P0/", "/World//P1",     "/World/Gone", "/World/Untyped",
                                        "/World",    "/World/P3" };
        for (int index = 19; index >= 0; --index)
        {
            paths.push_back("/World/P" + std::to_string(index));
            if (index % 3 == 0)
            {
                paths.push_back("/World/X" + std::to_string(index));
            }
        }
        const auto expectSame = [&](details::NameTable& names, const std::vector<std::string>& list)
        {
            const auto present = details::primsPresent(instance, names, list);
            REQUIRE(present.size() == list.size());
            for (size_t row = 0; row < list.size(); ++row)
            {
                CAPTURE(row);
                CAPTURE(list[row]);
                CHECK(present[row] == details::validatePrimAtPath(instance, list[row]));
            }
        };
        auto* dictionary = ovstage_get_path_dictionary(instance);
        SUBCASE("One native read for the whole list")
        {
            details::NameTable names;
            expectSame(names, paths);
            // The batched read learned the ids of the paths it read, which the per-path fallback does not.
            const auto learned = names.size();
            CHECK(learned > 20);
            // The second pass is served by those ids and learns nothing more.
            expectSame(names, paths);
            CHECK(names.size() == learned);
            // A table whose limit the list exceeds answers the same.
            details::NameTable tiny(3);
            expectSame(tiny, paths);
        }
        SUBCASE("A query over the paths serves the read only when the read takes every path")
        {
            // Every path a native read takes: absolute, valid, and not the root.
            std::vector<std::string> listed;
            for (const auto& path : paths)
            {
                if (details::isValidPathString(path) && path[0] == '/' && path != "/")
                {
                    listed.push_back(path);
                }
            }
            details::NameTable queryNames;
            const details::NativePathQuery query(instance, queryNames, listed);
            details::NameTable names;
            const auto present = details::primsPresent(instance, names, listed, &query);
            REQUIRE(present.size() == listed.size());
            for (size_t row = 0; row < listed.size(); ++row)
            {
                CAPTURE(listed[row]);
                CHECK(present[row] == details::validatePrimAtPath(instance, listed[row]));
            }

            // With the root or invalid paths, the read takes only part of the list, so it ignores the query it is given
            // and selects the paths it takes itself: even a query over other paths changes nothing.
            const std::vector<std::string> reversed(listed.rbegin(), listed.rend());
            const details::NativePathQuery other(instance, queryNames, reversed);
            const auto mixed = details::primsPresent(instance, names, paths, &other);
            REQUIRE(mixed.size() == paths.size());
            for (size_t row = 0; row < paths.size(); ++row)
            {
                CAPTURE(paths[row]);
                CHECK(mixed[row] == details::validatePrimAtPath(instance, paths[row]));
            }
        }
        SUBCASE("Paths known to be valid tell only the root apart")
        {
            std::vector<std::string> valid;
            for (const auto& path : paths)
            {
                if (details::isValidPathString(path) && path[0] == '/')
                {
                    valid.push_back(path);
                }
            }
            REQUIRE(std::find(valid.begin(), valid.end(), "/") != valid.end());
            details::NameTable names;
            const auto present = details::primsPresent(instance, names, valid, nullptr, true);
            REQUIRE(present.size() == valid.size());
            for (size_t row = 0; row < valid.size(); ++row)
            {
                CAPTURE(valid[row]);
                CHECK(present[row] == details::validatePrimAtPath(instance, valid[row]));
            }
        }
        SUBCASE("A path the dictionary rejects decides each path alone")
        {
            const std::string rejected = "/bad path";
            const ovx_string_t text{ rejected.data(), rejected.size() };
            ovx_primpath_t id = OVX_INVALID_PRIMPATH;
            const auto result = path_dictionary_create_paths_from_strings(dictionary, &text, 1, &id);
            REQUIRE_MESSAGE(result.status != OVX_API_SUCCESS, "The dictionary accepts '/bad path'");
            path_dictionary_release_error(dictionary, result.error);
            REQUIRE(details::isValidPathString(rejected));
            auto mixed = paths;
            mixed.insert(mixed.begin() + 3, rejected);
            details::NameTable names;
            expectSame(names, mixed);
            // Only the usd-path token was learned: no path list reached the dictionary whole.
            CHECK(names.size() == 1);
        }
        SUBCASE("A table of another stage is refused rather than worked around")
        {
            const int64_t otherStage = createStage();
            REQUIRE(otherStage >= 0);
            auto* otherDictionary =
                ovstage_get_path_dictionary(static_cast<ovstage_instance_t*>(getStagePtr(otherStage)));
            details::NameTable names;
            names.token(otherDictionary, "mass");
            CHECK_THROWS_AS(details::primsPresent(instance, names, paths), isaacsim::common::interfaces::Status);
            closeStage(otherStage);
        }
        closeStage(stageId);
    }
}
