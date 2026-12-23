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

#include "PopulatedStage.hpp"

#include <doctest/doctest.h>
#include <isaacsim/physics_engines/runtime/PathResolution.hpp>

#include <algorithm>
#include <cstddef>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace
{

using isaacsim::physics_engines::runtime::resolvePaths;
using isaacsim::physics_engines::runtime::tests::PopulatedStage;
using Strings = std::vector<std::string>;
using Paths = std::tuple<Strings, Strings>;

constexpr const char* g_kScene = R"usda(#usda 1.0
(
    defaultPrim = "World"
)

def Xform "World"
{
    def Xform "Robot_0" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    def Xform "Robot_1" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    def Xform "Body_0" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysxContactReportAPI"]) {}
    def Xform "Body_1" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Body_2" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysxContactReportAPI"]) {}
    def Xform "Body_10" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        def Xform "Robot_0" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    }
    def Mesh "Sdf" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxSDFMeshCollisionAPI"]) {}
    def Mesh "Collider" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {}
    def Mesh "Volume" (prepend apiSchemas = ["OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI"]) {}
    def Mesh "Surface" (prepend apiSchemas = ["OmniPhysicsDeformableBodyAPI", "OmniPhysicsSurfaceDeformableSimAPI"]) {}
    def Material "Material" (prepend apiSchemas = ["OmniPhysicsDeformableMaterialAPI"]) {}
    def Xform "Plain" {}
}
)usda";

} // namespace

TEST_CASE("resolvePaths resolves valid prim paths and per-segment regular expressions")
{
    const PopulatedStage stage(g_kScene);

    SUBCASE("a valid prim path is existing or non-existing, and the pseudo-root exists")
    {
        CHECK_EQ(resolvePaths(stage.get(), "/World/Robot_0"), Paths{ { "/World/Robot_0" }, {} });
        CHECK_EQ(resolvePaths(stage.get(), "/World/Missing"), Paths{ {}, { "/World/Missing" } });
        CHECK_EQ(resolvePaths(stage.get(), "/"), Paths{ { "/" }, {} });
    }

    SUBCASE("each segment fully matches one prim name at its depth, and the matches are sorted")
    {
        CHECK_EQ(resolvePaths(stage.get(), "/World/Robot_.*"), Paths{ { "/World/Robot_0", "/World/Robot_1" }, {} });
        CHECK_EQ(resolvePaths(stage.get(), "/World/Body_[0-9]"),
                 Paths{ { "/World/Body_0", "/World/Body_1", "/World/Body_2" }, {} });
        CHECK_EQ(resolvePaths(stage.get(), "/World/Body_.*/Robot_0"), Paths{ { "/World/Body_10/Robot_0" }, {} });
        CHECK_EQ(resolvePaths(stage.get(), "/Wor.*"), Paths{ { "/World" }, {} });
    }

    SUBCASE("a pattern ignores outer separators, but an empty inner segment matches nothing")
    {
        CHECK_EQ(resolvePaths(stage.get(), "World/Robot_0/"), Paths{ { "/World/Robot_0" }, {} });
        CHECK_EQ(resolvePaths(stage.get(), "/World//Robot_0", false), Paths{});
        CHECK_EQ(resolvePaths(stage.get(), "", false), Paths{});
    }

    SUBCASE("a root-level regular expression matches root prims, including the stage's own, but not the pseudo-root")
    {
        const Strings roots = std::get<0>(resolvePaths(stage.get(), "/.*"));
        CHECK(std::find(roots.begin(), roots.end(), "/World") != roots.end());
        CHECK(std::find(roots.begin(), roots.end(), "/") == roots.end());
    }

    SUBCASE("the matches of each input are listed in input order, with repeats")
    {
        CHECK_EQ(resolvePaths(stage.get(), Strings{ "/World/Robot_1", "/World/Robot_.*" }),
                 Paths{ { "/World/Robot_1", "/World/Robot_0", "/World/Robot_1" }, {} });
    }
}

TEST_CASE("resolvePaths rejects mixed and invalid inputs unless asked not to")
{
    const PopulatedStage stage(g_kScene);

    SUBCASE("existing and non-existing paths are mixed")
    {
        const Strings mixed{ "/World/Robot_0", "/World/Missing" };
        CHECK_THROWS_AS(resolvePaths(stage.get(), mixed), std::runtime_error);
        CHECK_EQ(resolvePaths(stage.get(), mixed, false), Paths{ { "/World/Robot_0" }, { "/World/Missing" } });
    }

    SUBCASE("only non-existing paths are accepted")
    {
        CHECK_EQ(resolvePaths(stage.get(), Strings{ "/World/Missing", "/World/Other" }),
                 Paths{ {}, { "/World/Missing", "/World/Other" } });
    }

    SUBCASE("an input is neither a match nor a valid prim path")
    {
        CHECK_THROWS_AS(resolvePaths(stage.get(), "/World/None_.*"), std::runtime_error);
        CHECK_THROWS_AS(resolvePaths(stage.get(), Strings{ "/World/Robot_0", "/World/None_.*" }), std::runtime_error);
        CHECK_THROWS_AS(resolvePaths(stage.get(), Strings{ "/World/Missing", "/World/None_.*" }), std::runtime_error);
        CHECK_EQ(resolvePaths(stage.get(), Strings{ "/World/Robot_0", "/World/None_.*" }, false),
                 Paths{ { "/World/Robot_0" }, {} });
    }

    SUBCASE("there are no inputs")
    {
        CHECK_THROWS_AS(resolvePaths(stage.get(), Strings{}), std::runtime_error);
        CHECK_EQ(resolvePaths(stage.get(), Strings{}, false), Paths{});
    }

    SUBCASE("an invalid regular expression or a null stage is an invalid argument")
    {
        CHECK_THROWS_AS(resolvePaths(stage.get(), "/World/Robot_(", false), std::invalid_argument);
        CHECK_THROWS_AS(resolvePaths(nullptr, "/World"), std::invalid_argument);
    }
}

TEST_CASE("resolvePaths resolves literal paths as it resolves them alongside a pattern")
{
    // Literal paths alone are looked up as a list; with a pattern among the inputs every prim of the stage is read.
    // A pattern that matches no prim adds nothing to either list, so it selects the second way for the same inputs.
    PopulatedStage stage(g_kScene);
    stage.removePrim("/World/Plain", 2);
    const std::string unmatched = "/Unmatched_.*_pattern";
    const auto resolveAll = [&](const Strings& inputs)
    {
        Strings withPattern = inputs;
        withPattern.push_back(unmatched);
        return resolvePaths(stage.get(), withPattern, false);
    };

    // Every prim of the stage, including those it keeps for itself, and paths near them that name no prim.
    const Strings prims = std::get<0>(resolvePaths(stage.get(), Strings{ "/.*", "/.*/.*", "/.*/.*/.*" }, false));
    REQUIRE(std::find(prims.begin(), prims.end(), "/World/Body_10/Robot_0") != prims.end());
    CHECK(std::find(prims.begin(), prims.end(), "/World/Plain") == prims.end());
    Strings pool = prims;
    for (const std::string& prim : prims)
    {
        pool.push_back(prim + "/Missing");
        pool.push_back(prim + "_1");
    }
    for (const char* other : { "/", "/World/Plain", "/World/Body", "/World/Body_1/Robot_0", "/Missing", "/World/Robot" })
    {
        pool.emplace_back(other);
    }

    std::mt19937 random(20261205);
    std::uniform_int_distribution<size_t> pick(0, pool.size() - 1);
    std::uniform_int_distribution<size_t> length(0, 8);
    for (int trial = 0; trial < 300; ++trial)
    {
        Strings inputs(length(random));
        for (auto& input : inputs)
        {
            input = pool[pick(random)];
        }
        if (trial % 3 == 0 && !inputs.empty())
        {
            inputs.push_back(inputs.front());
        }
        CAPTURE(trial);
        const Paths expected = resolveAll(inputs);
        CHECK_EQ(resolvePaths(stage.get(), inputs, false), expected);
        // Literal inputs either all exist, all do not, or are refused as mixed, and no inputs are refused too.
        const bool refused = inputs.empty() || (!std::get<0>(expected).empty() && !std::get<1>(expected).empty());
        if (refused)
        {
            CHECK_THROWS_AS(resolvePaths(stage.get(), inputs), std::runtime_error);
        }
        else
        {
            CHECK_EQ(resolvePaths(stage.get(), inputs), expected);
        }
    }
}
