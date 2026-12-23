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

#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

using namespace isaacsim::client::utils;

TEST_SUITE("Prim")
{

    TEST_CASE("findMatchingPrimPaths")
    {
        auto context = test::makeTestContext();

        // Build the prim hierarchy for the test case:
        //   / ()
        //   ├─ World ()
        //   │  ├─ A (Xform)
        //   │  ├─ A0 (Xform)
        //   │  │  ├─ B (Xform)
        //   │  │  ├─ B0 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B1 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B2 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  ├─ A1 (Xform)
        //   │  │  ├─ B (Xform)
        //   │  │  ├─ B0 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B1 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B2 (Xform)
        //   │  │  │  ├─ C (Xform)
        test::definePrim(context, "/World/A");
        for (int i = 0; i < 2; ++i)
        {
            test::definePrim(context, "/World/A" + std::to_string(i));
            test::definePrim(context, "/World/A" + std::to_string(i) + "/B");
            for (int j = 0; j < 3; ++j)
            {
                test::definePrim(context, "/World/A" + std::to_string(i) + "/B" + std::to_string(j));
                test::definePrim(context, "/World/A" + std::to_string(i) + "/B" + std::to_string(j) + "/C");
            }
        }

        // Valid prim path
        CHECK_EQ(findMatchingPrimPaths(context, "/World/A0/B0"), std::vector<std::string>{ "/World/A0/B0" });
        CHECK_EQ(findMatchingPrimPaths(context, "/World/A0/B0", true),
                 (std::vector<std::string>{ "/World/A0/B0", "/World/A0/B0/C" }));
        // Regex
        // --
        CHECK_EQ(findMatchingPrimPaths(context, "/World/A0/B[0-9]"),
                 (std::vector<std::string>{ "/World/A0/B0", "/World/A0/B1", "/World/A0/B2" }));
        CHECK_EQ(findMatchingPrimPaths(context, "/World/A0/B[0-9]", true), (std::vector<std::string>{
                                                                               "/World/A0/B0",
                                                                               "/World/A0/B0/C",
                                                                               "/World/A0/B1",
                                                                               "/World/A0/B1/C",
                                                                               "/World/A0/B2",
                                                                               "/World/A0/B2/C",
                                                                           }));
        // --
        CHECK_EQ(findMatchingPrimPaths(context, "/World/.*/.*[1,2]"),
                 (std::vector<std::string>{ "/World/A0/B1", "/World/A0/B2", "/World/A1/B1", "/World/A1/B2" }));
        CHECK_EQ(findMatchingPrimPaths(context, "/World/.*/.*[1,2]", true), (std::vector<std::string>{
                                                                                "/World/A0/B1",
                                                                                "/World/A0/B1/C",
                                                                                "/World/A0/B2",
                                                                                "/World/A0/B2/C",
                                                                                "/World/A1/B1",
                                                                                "/World/A1/B1/C",
                                                                                "/World/A1/B2",
                                                                                "/World/A1/B2/C",
                                                                            }));
        // --
        CHECK_EQ(findMatchingPrimPaths(context, ".*C.*"), std::vector<std::string>{});
        CHECK_EQ(findMatchingPrimPaths(context, ".*C.*", true), (std::vector<std::string>{
                                                                    "/World/A0/B0/C",
                                                                    "/World/A0/B1/C",
                                                                    "/World/A0/B2/C",
                                                                    "/World/A1/B0/C",
                                                                    "/World/A1/B1/C",
                                                                    "/World/A1/B2/C",
                                                                }));

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("getAllMatchingChildPrims")
    {
        auto context = test::makeTestContext();

        test::definePrim(context, "/World");
        test::definePrim(context, "/World/A0", "Sphere");
        for (int i = 0; i < 3; ++i)
        {
            test::definePrim(context, "/World/A0/B" + std::to_string(i), i % 2 ? "Cube" : "Sphere");
        }
        for (int i = 0; i < 3; ++i)
        {
            test::definePrim(context, "/World/A0/B0/C" + std::to_string(i), i % 2 ? "Cube" : "Sphere");
        }

        auto isSphere = [&](const std::string& path)
        { return readStrings(context, { path }, "usd-prim-type")[0] == "Sphere"; };

        // max_depth: nullopt (unlimited)
        CHECK_EQ(getAllMatchingChildPrims(context, "/World/A0", isSphere),
                 (std::vector<std::string>{ "/World/A0/B0", "/World/A0/B2", "/World/A0/B0/C0", "/World/A0/B0/C2" }));
        // max_depth: 0
        CHECK_EQ(getAllMatchingChildPrims(context, "/World/A0", isSphere, false, 0), std::vector<std::string>{});
        // max_depth: 1
        CHECK_EQ(getAllMatchingChildPrims(context, "/World/A0", isSphere, false, 1),
                 (std::vector<std::string>{ "/World/A0/B0", "/World/A0/B2" }));
        // max_depth: 2
        CHECK_EQ(getAllMatchingChildPrims(context, "/World/A0", isSphere, false, 2),
                 (std::vector<std::string>{ "/World/A0/B0", "/World/A0/B2", "/World/A0/B0/C0", "/World/A0/B0/C2" }));
        // include_self, max_depth: nullopt
        CHECK_EQ(getAllMatchingChildPrims(context, "/World/A0", isSphere, true),
                 (std::vector<std::string>{ "/World/A0", "/World/A0/B0", "/World/A0/B2", "/World/A0/B0/C0",
                                            "/World/A0/B0/C2" }));
        // include_self, max_depth: 0
        CHECK_EQ(getAllMatchingChildPrims(context, "/World/A0", isSphere, true, 0),
                 (std::vector<std::string>{ "/World/A0" }));

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("getFirstMatchingChildPrim")
    {
        auto context = test::makeTestContext();

        test::definePrim(context, "/World");
        test::definePrim(context, "/World/A");
        for (int i = 0; i < 5; ++i)
        {
            test::definePrim(context, "/World/A/B" + std::to_string(i), i % 2 ? "Cube" : "Sphere");
        }
        // Sphere is only reachable two levels below /World/D0.
        test::definePrim(context, "/World/D0", "Cube");
        test::definePrim(context, "/World/D0/E0", "Cube");
        test::definePrim(context, "/World/D0/E0/F0", "Sphere");

        auto isSphere = [&](const std::string& path)
        { return readStrings(context, { path }, "usd-prim-type")[0] == "Sphere"; };
        auto isXform = [&](const std::string& path)
        { return readStrings(context, { path }, "usd-prim-type")[0] == "Xform"; };
        auto neverMatch = [](const std::string&) { return false; };

        // first sphere under root (BFS)
        CHECK_EQ(getFirstMatchingChildPrim(context, "/", isSphere, true), std::optional<std::string>{ "/World/A/B0" });
        // no match returns nullopt
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World/A", neverMatch), std::nullopt);
        // include_self: /World matches Xform
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World", isXform, true), std::optional<std::string>{ "/World" });
        // exclude_self: first Xform child of /World is /World/A
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World", isXform, false), std::optional<std::string>{ "/World/A" });

        // max_depth: nullopt (unlimited) - reaches the sphere two levels down
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World/D0", isSphere, false),
                 std::optional<std::string>{ "/World/D0/E0/F0" });
        // max_depth: 0 - no descendants visited
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World/D0", isSphere, false, 0), std::nullopt);
        // max_depth: 1 - sphere is at depth 2, not reached
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World/D0", isSphere, false, 1), std::nullopt);
        // max_depth: 2 - sphere is reached
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World/D0", isSphere, false, 2),
                 std::optional<std::string>{ "/World/D0/E0/F0" });
        // include_self, max_depth: 0 - self is tested at depth 0 and matches
        CHECK_EQ(getFirstMatchingChildPrim(context, "/World/D0/E0/F0", isSphere, true, 0),
                 std::optional<std::string>{ "/World/D0/E0/F0" });

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("getFirstMatchingParentPrim")
    {
        auto context = test::makeTestContext();

        test::definePrim(context, "/World");
        test::definePrim(context, "/World/Cube", "Cube");
        test::definePrim(context, "/World/Cube/Sphere", "Sphere");

        auto isXform = [&](const std::string& path)
        { return readStrings(context, { path }, "usd-prim-type")[0] == "Xform"; };
        auto isSphere = [&](const std::string& path)
        { return readStrings(context, { path }, "usd-prim-type")[0] == "Sphere"; };
        auto neverMatch = [](const std::string&) { return false; };
        auto isRoot = [](const std::string& path) { return path == "/"; };

        // first Xform ancestor (exclude self)
        CHECK_EQ(
            getFirstMatchingParentPrim(context, "/World/Cube/Sphere", isXform), std::optional<std::string>{ "/World" });
        // no match returns nullopt
        CHECK_EQ(getFirstMatchingParentPrim(context, "/World/Cube/Sphere", neverMatch), std::nullopt);
        // pseudo-root "/" is not visited - returns nullopt
        CHECK_EQ(getFirstMatchingParentPrim(context, "/World/Cube/Sphere", isRoot), std::nullopt);
        // include_self: /World/Cube/Sphere itself is Sphere
        CHECK_EQ(getFirstMatchingParentPrim(context, "/World/Cube/Sphere", isSphere, true),
                 std::optional<std::string>{ "/World/Cube/Sphere" });
        // exclude_self: no other Sphere ancestor
        CHECK_EQ(getFirstMatchingParentPrim(context, "/World/Cube/Sphere", isSphere, false), std::nullopt);

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("isValidPrimPath")
    {
        CHECK_UNARY(isValidPrimPath("/World"));
        CHECK_UNARY(isValidPrimPath("/World/Robot_0/link1"));
        CHECK_UNARY_FALSE(isValidPrimPath("/"));
        CHECK_UNARY_FALSE(isValidPrimPath(""));
        CHECK_UNARY_FALSE(isValidPrimPath("World"));
        CHECK_UNARY_FALSE(isValidPrimPath("/World/"));
        CHECK_UNARY_FALSE(isValidPrimPath("/World//A"));
        CHECK_UNARY_FALSE(isValidPrimPath("/World/0A"));
        CHECK_UNARY_FALSE(isValidPrimPath("/World/A.*"));
    }

    TEST_CASE("findMatchingPrimPaths | pseudo-root and literal subtrees")
    {
        auto context = test::makeTestContext();
        test::definePrim(context, "/World/A/B");
        test::definePrim(context, "/World/C");
        test::definePrim(context, "/Other");

        CHECK_EQ(findMatchingPrimPaths(context, "/"), std::vector<std::string>{ "/" });
        // Traversing the pseudo-root lists it first, then every prim in depth-first pre-order
        CHECK_EQ(findMatchingPrimPaths(context, "/", true),
                 (std::vector<std::string>{ "/", "/World", "/World/A", "/World/A/B", "/World/C", "/Other" }));
        CHECK_EQ(findMatchingPrimPaths(context, "/World", true),
                 (std::vector<std::string>{ "/World", "/World/A", "/World/A/B", "/World/C" }));
        CHECK_UNARY(findMatchingPrimPaths(context, "/World/Missing").empty());
        CHECK_UNARY(findMatchingPrimPaths(context, "/World/Missing", true).empty());
        CHECK_UNARY(findMatchingPrimPaths(context, "/World/[").empty());
        CHECK_UNARY(findMatchingPrimPaths(context, "/World/[", true).empty());

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("null context")
    {
        const std::shared_ptr<interfaces::IContext> missing;
        auto always = [](const std::string&) { return true; };
        CHECK_THROWS_AS(findMatchingPrimPaths(missing, "/World"), std::invalid_argument);
        CHECK_THROWS_AS(getAllMatchingChildPrims(missing, "/World", always), std::invalid_argument);
        CHECK_THROWS_AS(getFirstMatchingChildPrim(missing, "/World", always), std::invalid_argument);
        CHECK_THROWS_AS(getFirstMatchingParentPrim(missing, "/World", always), std::invalid_argument);
    }

    TEST_CASE("getFirstMatchingParentPrim | invalid paths")
    {
        auto context = test::makeTestContext();
        test::definePrim(context, "/World/A");
        auto always = [](const std::string&) { return false; };

        CHECK_FALSE(getFirstMatchingParentPrim(context, "/World/A", always, true).has_value());
        CHECK_THROWS_AS(getFirstMatchingParentPrim(context, "/World/Missing", always), interfaces::StatusError);
        CHECK_THROWS_AS(getFirstMatchingParentPrim(context, "World", always, true), interfaces::StatusError);

        REQUIRE_UNARY(test::closeStage(context));
    }
}

TEST_CASE("missing prims are empty matches and other read failures propagate")
{
    namespace interfaces = isaacsim::common::interfaces;
    class MissingContext final : public interfaces::IContext, public interfaces::IData
    {
    public:
        /** @brief The failure of a read, or no value for the absence of a missing prim. */
        std::optional<interfaces::StatusCode> code;
        interfaces::Result<interfaces::Values> read(const interfaces::Query&,
                                                    std::string_view attribute,
                                                    std::optional<interfaces::Timestamp>) const override
        {
            if (attribute == "usd-children")
            {
                return interfaces::Values::NestedStringList{ {} };
            }
            if (!code)
            {
                return interfaces::Unexpected(
                    interfaces::details::makeAbsent("/Missing", interfaces::details::Absence::ePrim, "Missing prim"));
            }
            return interfaces::Unexpected(interfaces::Status{ *code, "Missing prim", {} });
        }
        interfaces::Result<void> write(const interfaces::Query&,
                                       std::string_view,
                                       interfaces::Values,
                                       std::optional<interfaces::Timestamp>) override
        {
            return {};
        }
    };
    auto context = std::make_shared<MissingContext>();
    CHECK(findMatchingPrimPaths(context, "/Missing").empty());
    context->code = interfaces::StatusCode::eInvalidArgument;
    CHECK_THROWS_AS(findMatchingPrimPaths(context, "/Missing"), interfaces::StatusError);
    context->code = interfaces::StatusCode::eInternalError;
    CHECK_THROWS_AS(findMatchingPrimPaths(context, "/Missing"), interfaces::StatusError);
}
