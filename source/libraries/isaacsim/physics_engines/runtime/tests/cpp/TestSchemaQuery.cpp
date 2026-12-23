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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/physics_engines/runtime/SchemaQuery.hpp>

#include <cstddef>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using isaacsim::common::array::Dtype;
using isaacsim::physics_engines::runtime::countAppliedSchemasInPrimRange;
using isaacsim::physics_engines::runtime::haveAppliedSchemas;
using isaacsim::physics_engines::runtime::tests::PopulatedStage;
using Strings = std::vector<std::string>;
using Results = std::vector<bool>;
using Counts = std::vector<int64_t>;

// A bare OVStage instance records only the schemas it has registered, which excludes the PhysX ones, so the scene
// uses core UsdPhysics schemas.
constexpr const char* g_kScene = R"usda(#usda 1.0
def Xform "World"
{
    def Xform "Robot" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    def Xform "Body_0" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {}
    def Xform "Body_1" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Mesh "Collider" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI"]) {}
    def Xform "Plain" {}
}
)usda";

// "Robot_1" and "Robot0" share the "Robot" prefix without being its descendants; "Robot0" also sorts right after the
// "/World/Robot/" descendants.
constexpr const char* g_kPrimRangeScene = R"usda(#usda 1.0
def Xform "World"
{
    def Xform "Robot" (prepend apiSchemas = ["IsaacRobotAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
        {
            def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        }
    }
    def Xform "Robot_1" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    def Xform "Robot0" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    def Xform "Arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    def Xform "Pair"
    {
        def Xform "Left" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
        def Xform "Right" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
}
)usda";

Results query(const PopulatedStage& stage, const Strings& primPaths, const Strings& schemas)
{
    const isaacsim::common::array::Array results = haveAppliedSchemas(stage.get(), primPaths, schemas);
    CHECK_EQ(results.dtype(), Dtype::Bool());
    CHECK_EQ(results.ndim(), 1);
    return results.get<Results>();
}

Counts count(const PopulatedStage& stage, const Strings& primPaths, const Strings& schemas)
{
    const isaacsim::common::array::Array counts = countAppliedSchemasInPrimRange(stage.get(), primPaths, schemas);
    CHECK_EQ(counts.dtype(), Dtype::Int64());
    CHECK_EQ(counts.ndim(), 1);
    return counts.get<Counts>();
}

} // namespace

TEST_CASE("haveAppliedSchemas reports one result per prim path")
{
    const PopulatedStage stage(g_kScene);
    const Strings bodies{ "/World/Body_0", "/World/Body_1" };

    SUBCASE("a prim is true when it has every schema applied")
    {
        CHECK_EQ(query(stage, bodies, { "PhysicsRigidBodyAPI" }), Results{ true, true });
        CHECK_EQ(query(stage, bodies, { "PhysicsRigidBodyAPI", "PhysicsMassAPI" }), Results{ true, false });
        CHECK_EQ(query(stage, bodies, { "IsaacRobotAPI" }), Results{ false, false });
        CHECK_EQ(
            query(stage, { "/World/Collider", "/World/Robot" }, { "PhysicsCollisionAPI", "PhysicsMeshCollisionAPI" }),
            Results{ true, false });
    }

    SUBCASE("each entry gets its own result, in input order, with repeats")
    {
        CHECK_EQ(query(stage, { "/World/Body_1", "/World/Body_0", "/World/Body_1" }, { "PhysicsMassAPI" }),
                 Results{ false, true, false });
    }

    SUBCASE("a repeated matching prim is true each time, and a non-canonical path is false")
    {
        CHECK_EQ(query(stage, { "/World/Body_0", "/World/Body_0" }, { "PhysicsRigidBodyAPI" }), Results{ true, true });
        CHECK_EQ(query(stage, { "/World/Body_0", "/World/Body_0/" }, { "PhysicsRigidBodyAPI" }), Results{ true, false });
    }

    SUBCASE("mixed results in both halves of a longer selection are labeled per path")
    {
        CHECK_EQ(query(stage, { "/World/Robot", "/World/Body_0", "/World/Plain", "/World/Body_1", "/World/Collider" },
                       { "PhysicsRigidBodyAPI" }),
                 Results{ false, true, false, true, false });
    }

    SUBCASE("a missing prim is false, and no schemas report whether each prim exists")
    {
        CHECK_EQ(query(stage, { "/World/Body_0", "/World/Missing" }, { "PhysicsRigidBodyAPI" }), Results{ true, false });
        CHECK_EQ(query(stage, { "/World/Plain", "/World/Missing" }, {}), Results{ true, false });
    }

    SUBCASE("no prim paths give an empty array")
    {
        const isaacsim::common::array::Array results = haveAppliedSchemas(stage.get(), {}, { "PhysicsRigidBodyAPI" });
        CHECK_EQ(results.dtype(), Dtype::Bool());
        CHECK_EQ(results.size(), 0);
    }
}

TEST_CASE("haveAppliedSchemas reports canonical paths as it reports them alongside a non-canonical one")
{
    // Canonical paths alone are read as a list; with any other spelling among them the prims are counted with a
    // filter. A trailing "/" names no prim, so its own result is false and the others must not change.
    PopulatedStage stage(g_kScene);
    stage.removePrim("/World/Plain", 2);
    stage.removePrim("/World/Body_1", 3);
    const Strings pool{ "/World",          "/World/Robot",   "/World/Body_0",  "/World/Body_1",
                        "/World/Collider", "/World/Plain",   "/World/Missing", "/World/Body_0/Missing",
                        "/World/Body",     "/World/Robot_1", "/Missing" };
    const Strings schemaPool{ "PhysicsRigidBodyAPI", "PhysicsMassAPI",          "IsaacRobotAPI",
                              "PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "UnknownAPI" };

    std::mt19937 random(20261205);
    std::uniform_int_distribution<size_t> pickPath(0, pool.size() - 1);
    std::uniform_int_distribution<size_t> pickSchema(0, schemaPool.size() - 1);
    std::uniform_int_distribution<size_t> pathCount(1, 8);
    std::uniform_int_distribution<size_t> schemaCount(1, 3);
    // The second half runs after a schema write that is not sealed, which a read of the latest values refuses.
    for (int trial = 0; trial < 600; ++trial)
    {
        if (trial == 300)
        {
            stage.writeSchemas("/World/Collider", { "PhysicsCollisionAPI", "PhysicsMassAPI" }, 4);
            CHECK_EQ(query(stage, { "/World/Collider" }, { "PhysicsMassAPI" }), Results{ true });
        }
        Strings paths(pathCount(random));
        for (auto& path : paths)
        {
            path = pool[pickPath(random)];
        }
        Strings schemas(schemaCount(random));
        for (auto& schema : schemas)
        {
            schema = schemaPool[pickSchema(random)];
        }
        Strings counted = paths;
        counted.push_back(paths.front() + "/");
        Results expected = query(stage, counted, schemas);
        CAPTURE(trial);
        CHECK_FALSE(expected.back());
        expected.pop_back();
        CHECK_EQ(query(stage, paths, schemas), expected);
    }
}

TEST_CASE("haveAppliedSchemas rejects a null stage and an empty schema name")
{
    const PopulatedStage stage(g_kScene);
    CHECK_THROWS_AS(haveAppliedSchemas(nullptr, { "/World/Body_0" }, { "PhysicsRigidBodyAPI" }), std::invalid_argument);
    CHECK_THROWS_AS(
        haveAppliedSchemas(stage.get(), { "/World/Body_0" }, { "PhysicsRigidBodyAPI", "" }), std::invalid_argument);
}

TEST_CASE("countAppliedSchemasInPrimRange counts the matching prims among each prim and its descendants")
{
    const PopulatedStage stage(g_kPrimRangeScene);
    const Strings roots{ "PhysicsArticulationRootAPI" };

    SUBCASE("a prim is counted along with all its descendants")
    {
        CHECK_EQ(count(stage, { "/World/Robot", "/World/Robot/Base", "/World/Arm", "/World/Pair" }, roots),
                 Counts{ 1, 1, 1, 2 });
        CHECK_EQ(count(stage, { "/World/Robot/Base/Link" }, roots), Counts{ 0 });
    }

    SUBCASE("prims that only share a path prefix are not descendants")
    {
        CHECK_EQ(count(stage, { "/World/Robot", "/World/Robot_1", "/World/Robot0" }, roots), Counts{ 1, 1, 1 });
    }

    SUBCASE("the pseudo-root and a top-level prim count every matching prim")
    {
        CHECK_EQ(count(stage, { "/", "/World" }, roots), Counts{ 6, 6 });
    }

    SUBCASE("each entry gets its own count, in input order, with repeats")
    {
        CHECK_EQ(count(stage, { "/World/Pair", "/World/Robot", "/World/Pair" }, roots), Counts{ 2, 1, 2 });
    }

    SUBCASE("a counted prim must have every schema, and no schemas count every prim")
    {
        // "/World/Robot/Base/Link" has only one of the two schemas, so only "/World/Arm" counts.
        CHECK_EQ(count(stage, { "/World", "/World/Robot" }, { "PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI" }),
                 (Counts{ 1, 0 }));
        CHECK_EQ(count(stage, { "/World/Robot", "/World/Pair/Left" }, {}), (Counts{ 3, 1 }));
    }

    SUBCASE("a missing, non-canonical, empty or relative path counts zero")
    {
        CHECK_EQ(count(stage, { "/World/Missing", "/World/Robot/" }, roots), (Counts{ 0, 0 }));
        CHECK_EQ(count(stage, { "", "World/Robot" }, roots), (Counts{ 0, 0 }));
    }

    SUBCASE("no prim paths give an empty array")
    {
        const isaacsim::common::array::Array counts = countAppliedSchemasInPrimRange(stage.get(), {}, roots);
        CHECK_EQ(counts.dtype(), Dtype::Int64());
        CHECK_EQ(counts.size(), 0);
    }
}

TEST_CASE("countAppliedSchemasInPrimRange rejects a null stage and an empty schema name")
{
    const PopulatedStage stage(g_kPrimRangeScene);
    CHECK_THROWS_AS(
        countAppliedSchemasInPrimRange(nullptr, { "/World" }, { "PhysicsArticulationRootAPI" }), std::invalid_argument);
    CHECK_THROWS_AS(countAppliedSchemasInPrimRange(stage.get(), { "/World" }, { "PhysicsArticulationRootAPI", "" }),
                    std::invalid_argument);
}
