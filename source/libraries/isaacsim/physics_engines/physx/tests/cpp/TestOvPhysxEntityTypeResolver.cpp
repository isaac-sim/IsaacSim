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

#include "OvPhysxEntityTypeResolver.hpp"

#include <doctest/doctest.h>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovstage/ovstage.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace
{

using isaacsim::physics_engines::physx::resolveOvPhysxEntityTypes;
using Strings = std::vector<std::string>;

constexpr const char* g_kScene = R"usda(#usda 1.0
(
    defaultPrim = "World"
)

def Xform "World"
{
    def Xform "Robot_0" (prepend apiSchemas = ["IsaacRobotAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
    def Xform "Robot_1" (prepend apiSchemas = ["IsaacRobotAPI", "PhysicsArticulationRootAPI"]) {}
    def Xform "Bare"
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
    def Xform "Hollow" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    def Xform "Twin" (prepend apiSchemas = ["IsaacRobotAPI"])
    {
        def Xform "Left" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
        def Xform "Right" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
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

/**
 * @brief Stage imported from a USDA string as a simulation's stage is, closed with the fixture.
 */
class PopulatedStage
{
public:
    explicit PopulatedStage(const std::string& usda) : m_stageId(isaacsim::usd::ovstage::importStageFromString(usda))
    {
        REQUIRE(m_stageId >= 0);
    }

    ~PopulatedStage()
    {
        isaacsim::usd::ovstage::closeStage(m_stageId);
    }

    PopulatedStage(const PopulatedStage&) = delete;
    PopulatedStage& operator=(const PopulatedStage&) = delete;

    ovstage_instance_t* get() const
    {
        return static_cast<ovstage_instance_t*>(isaacsim::usd::ovstage::getStagePtr(m_stageId));
    }

private:
    int64_t m_stageId;
};

} // namespace

TEST_CASE("resolveOvPhysxEntityTypes reports the entity types whose schemas every prim has")
{
    const PopulatedStage stage(g_kScene);

    SUBCASE("Classifying distinct prims together matches individual resolution in input order")
    {
        const Strings paths{ "/World/Sdf", "/World/Missing", "/World/Robot_0", "/World/Body_0", "/World/Hollow" };
        const auto rows = isaacsim::physics_engines::physx::resolveOvPhysxEntityTypesByPath(stage.get(), paths);
        REQUIRE_EQ(rows.size(), paths.size());
        for (size_t index = 0; index < paths.size(); ++index)
        {
            CHECK_EQ(rows[index], resolveOvPhysxEntityTypes(stage.get(), { paths[index] }));
        }
    }
    SUBCASE("articulation needs exactly one articulation root among every prim and its descendants")
    {
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Robot_.*" }), Strings{ "articulation" });
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Robot_0/Base" }), Strings{ "articulation" });
        // A prim without IsaacRobotAPI is still reported, with a warning.
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Bare" }), Strings{ "articulation" });
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Hollow" }).empty());
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Twin" }).empty());
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Robot_0", "/World/Hollow" }).empty());
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World" }).empty());
        // A prim and its own articulation root are each counted on their own, so the selection is accepted.
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Robot_0", "/World/Robot_0/Base" }),
                 Strings{ "articulation" });
    }

    SUBCASE("single-schema entity types")
    {
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_1" }), Strings{ "rigid-body" });
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Material" }), Strings{ "deformable-material" });
    }

    SUBCASE("multi-schema entity types require every schema")
    {
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Volume" }), Strings{ "volume-deformable-body" });
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Surface" }), Strings{ "surface-deformable-body" });
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Sdf" }), Strings{ "sdf-shape" });
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Collider" }).empty());
    }

    SUBCASE("rigid-contact needs the contact-report schema on every prim")
    {
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_0" }), (Strings{ "rigid-body", "rigid-contact" }));
        CHECK_EQ(
            resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_[02]" }), (Strings{ "rigid-body", "rigid-contact" }));
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_[0-9]" }), Strings{ "rigid-body" });
    }

    SUBCASE("rigid-contact is reported for several paths")
    {
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_0", "/World/Body_2" }),
                 (Strings{ "rigid-body", "rigid-contact" }));
        // Every prim needs the contact-report schema, whichever path selects it.
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_0", "/World/Body_1" }), Strings{ "rigid-body" });
    }

    SUBCASE("single-pattern entity types are not reported for several paths")
    {
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Sdf" }), Strings{ "sdf-shape" });
        // The factory counts input paths, so repeating one path also leaves the single-pattern types out.
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Sdf", "/World/Sdf" }).empty());
    }

    SUBCASE("overlapping paths count each prim once, and missing paths select nothing")
    {
        CHECK_EQ(
            resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_1", "/World/Body_[0-9]" }), Strings{ "rigid-body" });
        CHECK_EQ(resolveOvPhysxEntityTypes(stage.get(), { "/World/Body_1", "/World/Missing" }), Strings{ "rigid-body" });
    }

    SUBCASE("a selection mixing entity kinds has no common type")
    {
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Robot_0", "/World/Body_1" }).empty());
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/.*" }).empty());
    }

    SUBCASE("no type is reported for prims without physics schemas or for an empty selection")
    {
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Plain" }).empty());
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Missing" }).empty());
        CHECK(resolveOvPhysxEntityTypes(stage.get(), { "/World/Robot_[5-9]" }).empty());
        CHECK(resolveOvPhysxEntityTypes(stage.get(), {}).empty());
    }

    SUBCASE("no type is reported without an attached stage")
    {
        CHECK(resolveOvPhysxEntityTypes(nullptr, { "/World/Robot_0" }).empty());
    }
}
