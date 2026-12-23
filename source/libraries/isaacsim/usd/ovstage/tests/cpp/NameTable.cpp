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

#include "../../src/details/NameTable.cpp" // Internal name table; the module does not export it.

#include "../../src/details/NameTable.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace interfaces = isaacsim::common::interfaces;
using details::NameTable;

namespace
{

/** @brief An independently owned stage and its path dictionary. */
class OwnedStage
{
public:
    int64_t stageId;
    path_dictionary_instance_t* dictionary = nullptr;

    OwnedStage() : stageId(createStage())
    {
        REQUIRE(stageId >= 0);
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
        REQUIRE(instance != nullptr);
        dictionary = ovstage_get_path_dictionary(instance);
        REQUIRE(dictionary != nullptr);
    }

    ~OwnedStage()
    {
        closeStage(stageId);
    }

    OwnedStage(const OwnedStage&) = delete;
    OwnedStage& operator=(const OwnedStage&) = delete;

    /** @brief The dictionary's own id of one path, interned without the table. */
    ovx_primpath_t idOf(const std::string& path) const
    {
        const ovx_string_t text{ path.data(), path.size() };
        ovx_primpath_t id = OVX_INVALID_PRIMPATH;
        REQUIRE(path_dictionary_create_paths_from_strings(dictionary, &text, 1, &id).status == OVX_API_SUCCESS);
        return id;
    }
};

} // namespace

TEST_SUITE("NameTable")
{
    TEST_CASE("Path ids are the dictionary's ids, in order, and repeated paths share one entry")
    {
        OwnedStage stage;
        NameTable names;
        const std::vector<std::string> paths{ "/World/B/C", "/World/A", "/World/B/C", "/Missing" };
        const auto ids = names.paths(stage.dictionary, paths);
        REQUIRE(ids.size() == paths.size());
        for (size_t row = 0; row < paths.size(); ++row)
        {
            CAPTURE(paths[row]);
            CHECK(ids[row] == stage.idOf(paths[row]));
        }
        CHECK(ids[0] == ids[2]);
        CHECK(ids[0] != ids[1]);
        CHECK(names.size() == 3);
    }

    TEST_CASE("Known paths are served without learning them again")
    {
        OwnedStage stage;
        NameTable names;
        const std::vector<std::string> first{ "/A", "/B" };
        const auto ids = names.paths(stage.dictionary, first);
        CHECK(names.paths(stage.dictionary, first) == ids);
        CHECK(names.size() == 2);
        // A list mixing known and new paths learns only the new ones, and keeps the order of the list.
        const auto mixed = names.paths(stage.dictionary, { "/C", "/B", "/A" });
        REQUIRE(mixed.size() == 3);
        CHECK(mixed[0] == stage.idOf("/C"));
        CHECK(mixed[1] == ids[1]);
        CHECK(mixed[2] == ids[0]);
        CHECK(names.size() == 3);
        CHECK(names.paths(stage.dictionary, {}).empty());
    }

    TEST_CASE("Path strings of ids round trip, including the root")
    {
        OwnedStage stage;
        NameTable names;
        for (const std::string path : { "/World/Robot/link_1", "/A", "/" })
        {
            CAPTURE(path);
            const auto id = names.paths(stage.dictionary, { path }).front();
            CHECK(names.path(stage.dictionary, id) == path);
            // A second lookup is served by the table.
            CHECK(names.path(stage.dictionary, id) == path);
        }
        // An id the table has not seen resolves through the dictionary.
        NameTable fresh;
        CHECK(fresh.path(stage.dictionary, stage.idOf("/Other/Prim")) == "/Other/Prim");
    }

    TEST_CASE("Attribute tokens are the dictionary's tokens")
    {
        OwnedStage stage;
        NameTable names;
        const std::string name = "omni:fabric:localMatrix";
        const ovx_string_t text{ name.data(), name.size() };
        ovx_token_t expected = OVX_INVALID_TOKEN;
        REQUIRE(path_dictionary_create_tokens_from_strings(stage.dictionary, &text, 1, &expected).status ==
                OVX_API_SUCCESS);
        CHECK(names.token(stage.dictionary, name) == expected);
        CHECK(names.token(stage.dictionary, name) == expected);
        CHECK(names.token(stage.dictionary, "visibility") != expected);
        CHECK(names.size() == 2);
    }

    TEST_CASE("A list with a path the dictionary rejects fails, and the table learns none of it")
    {
        OwnedStage stage;
        NameTable names;
        // The first of these strings that the dictionary rejects.
        std::string rejected;
        for (const std::string candidate : { "relative/path", "/bad path", "/a//b", "/a/", "" })
        {
            const ovx_string_t text{ candidate.data(), candidate.size() };
            ovx_primpath_t id = OVX_INVALID_PRIMPATH;
            const auto result = path_dictionary_create_paths_from_strings(stage.dictionary, &text, 1, &id);
            if (result.status != OVX_API_SUCCESS)
            {
                path_dictionary_release_error(stage.dictionary, result.error);
                rejected = candidate;
                break;
            }
        }
        REQUIRE_MESSAGE(!rejected.empty(), "The dictionary accepts every probed string");
        bool failed = false;
        try
        {
            names.paths(stage.dictionary, { "/Good", rejected });
        }
        catch (const interfaces::Status& status)
        {
            failed = true;
            CHECK(status.code == interfaces::StatusCode::eInternalError);
        }
        CHECK(failed);
        CHECK(names.size() == 0);
        // The table still serves later lists.
        CHECK(names.paths(stage.dictionary, { "/Good" }).front() == stage.idOf("/Good"));
    }

    TEST_CASE("A table serves the dictionary of one stage and refuses another's")
    {
        OwnedStage first;
        OwnedStage second;
        // Learning names in different orders gives the two dictionaries different ids for the same string.
        second.idOf("/Other");
        NameTable names;
        const auto id = names.paths(first.dictionary, { "/Shared" }).front();
        CHECK(id == first.idOf("/Shared"));
        for (const auto& call :
             { +[](NameTable& table, path_dictionary_instance_t* dictionary) { table.paths(dictionary, { "/Shared" }); },
               +[](NameTable& table, path_dictionary_instance_t* dictionary)
               { table.path(dictionary, ovx_primpath_t{ 1 }); },
               +[](NameTable& table, path_dictionary_instance_t* dictionary) { table.token(dictionary, "mass"); } })
        {
            bool refused = false;
            try
            {
                call(names, second.dictionary);
            }
            catch (const interfaces::Status& status)
            {
                refused = status.code == interfaces::StatusCode::eInternalError;
            }
            CHECK(refused);
        }
        CHECK(names.paths(first.dictionary, { "/Shared" }).front() == id);
    }

    TEST_CASE("Threads sharing one table get the right ids and strings while it clears itself")
    {
        OwnedStage stage;
        NameTable names(50);
        std::atomic<int> wrong{ 0 };
        std::vector<std::thread> threads;
        for (int thread = 0; thread < 8; ++thread)
        {
            threads.emplace_back(
                [&, thread]
                {
                    for (int iteration = 0; iteration < 500; ++iteration)
                    {
                        const std::vector<std::string> paths{ "/T" + std::to_string((iteration * 7 + thread) % 97),
                                                              "/T" + std::to_string(iteration % 13) };
                        const auto ids = names.paths(stage.dictionary, paths);
                        for (size_t row = 0; row < paths.size(); ++row)
                        {
                            if (names.path(stage.dictionary, ids[row]) != paths[row])
                            {
                                ++wrong;
                            }
                        }
                        names.token(stage.dictionary, "attribute" + std::to_string(iteration % 31));
                    }
                });
        }
        for (auto& thread : threads)
        {
            thread.join();
        }
        CHECK(wrong == 0);
        // Each of the three kinds of names stays within the limit.
        CHECK(names.size() <= 3 * 50);
    }

    TEST_CASE("Filling one kind of name past the limit keeps the others")
    {
        OwnedStage stage;
        NameTable names(4);
        const auto ids = names.paths(stage.dictionary, { "/A", "/B" });
        names.token(stage.dictionary, "mass");
        // Path strings fill up and clear on their own: after six, with a limit of four, the last two remain.
        for (const std::string path : { "/S1", "/S2", "/S3", "/S4", "/S5", "/S6" })
        {
            CHECK(names.path(stage.dictionary, stage.idOf(path)) == path);
        }
        // Two path ids, one token and two path strings: clearing the strings kept the ids and the token.
        CHECK(names.size() == 5);
        CHECK(names.paths(stage.dictionary, { "/A", "/B" }) == ids);
        CHECK(names.size() == 5);
    }

    TEST_CASE("Past its limit the table forgets its names and keeps answering correctly")
    {
        OwnedStage stage;
        NameTable names(4);
        names.paths(stage.dictionary, { "/A", "/B", "/C" });
        CHECK(names.size() == 3);
        const auto ids = names.paths(stage.dictionary, { "/D", "/E" });
        CHECK(names.size() == 2);
        CHECK(ids[0] == stage.idOf("/D"));
        CHECK(ids[1] == stage.idOf("/E"));
        CHECK(names.paths(stage.dictionary, { "/A" }).front() == stage.idOf("/A"));
        CHECK(names.path(stage.dictionary, stage.idOf("/B")) == "/B");
    }
}
