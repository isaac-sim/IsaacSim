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

// Run input of the names PhysX computes, as a USD context's writes over the stage give it to the run
// (isaacsim::usd::ovstage::IRunAccess::writeInput()): taken before PhysX starts, refused while it is attached.

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>

#include <IsaacSimTest.hpp>
#include <optional>
#include <string>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace manager = isaacsim::physics::manager;
namespace runtime = isaacsim::simulation;
namespace ovstage = isaacsim::usd::ovstage;

using interfaces::StatusCode;
using interfaces::Values;

// Rigid bodies without an authored velocity, a prim without a rigid body, and an articulation, without gravity.
constexpr char g_kScene[] =
    ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Unauthored" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
{
    double size = 0.5
    double3 xformOp:translate = (3, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Third" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsCollisionAPI"])
{
    double size = 0.5
    float physics:mass = 6
    double3 xformOp:translate = (9, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Plain"
{
    float weight = 1
    float3 offset = (1, 2, 3)
    double3 xformOp:translate = (0, 5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Xform "Child"
    {
        double3 xformOp:translate = (0, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    double3 xformOp:translate = (0, -5, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "base" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
    }
    def Cube "arm" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        double3 xformOp:translate = (0, 0, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "rootJoint"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "hinge"
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/arm>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, 0, -0.5)
    }
}
)usda";

} // namespace

TEST_SUITE("OVPhysX run input")
{
    TEST_CASE(
        "while PhysX is attached, the run refuses velocities and joint state as input, and takes those written before "
        "it started and joint forces")
    {
        REQUIRE(isaacsim::physics_engines::physx::activate());
        const auto stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        {
            auto simulation = runtime::makeSimulation(stageId).getValue();
            REQUIRE(simulation->create());
            // The run's input as a USD context over the stage hands it over: without a time, at the earliest open
            // input position.
            const auto input = [&](const char* path, const std::string& name, Values values)
            {
                const auto access = ovstage::lookupRunAccess(stageId).access;
                REQUIRE(access != nullptr);
                return access->writeInput(interfaces::Query(path), name, values, std::nullopt);
            };
            const auto inputBatch = [&](const std::vector<interfaces::AttributeWrite>& writes)
            {
                const auto access = ovstage::lookupRunAccess(stageId).access;
                REQUIRE(access != nullptr);
                return access->writeInputBatch(writes, std::nullopt);
            };
            const auto row = [](float x) {
                return Values(array::Array(std::vector<float>{ x, 0.f, 0.f }).reshape(array::Shape({ 1, 3 })));
            };
            const auto column = [](float x) {
                return Values(array::Array(std::vector<float>{ x }).reshape(array::Shape({ 1, 1 })));
            };
            // The first x of what World State stores for a prim under a name.
            const auto stored = [&](const char* path, const std::string& name) -> std::optional<float>
            {
                const auto access = ovstage::lookupRunAccess(stageId).access;
                REQUIRE(access != nullptr);
                const auto lease = access->acquire();
                REQUIRE(lease);
                const auto read = ovstage::readPublished(stageId, interfaces::Query(path), name, std::nullopt, nullptr);
                if (!read)
                {
                    return std::nullopt;
                }
                return std::get<array::Array>(read.getValue().getStorage())
                    .toDtype(array::Dtype::Float32())
                    .flatten()
                    .get<std::vector<float>>()
                    .front();
            };
            const auto refused = [](const interfaces::Result<void>& result, const std::string& name)
            {
                REQUIRE_FALSE(result);
                CHECK_EQ(result.getError().code, StatusCode::ePreconditionFailed);
                const auto& message = result.getError().message;
                CHECK_NE(
                    message.find("'" + name + "' is computed by physics attached in this process"), std::string::npos);
                // The refusal names no other attribute to write instead.
                CHECK_EQ(message.find("physics:rigidBody"), std::string::npos);
                CHECK_EQ(message.find("physics:joint"), std::string::npos);
            };
            // Written before PhysX starts, they are taken as input under the name, as without an engine.
            REQUIRE(input("/Unauthored", "physics:velocity", row(1.f)));
            REQUIRE(input("/Third", "physics:velocity", row(2.f)));
            auto physics = manager::makePhysics({ "physx", { 60, 1 } });
            REQUIRE(physics);
            REQUIRE(simulation->attachParticipant("physics", physics.getValue(), 1));
            REQUIRE(simulation->stepTo(20'000'000));
            CHECK_EQ(stored("/Unauthored", "physics:velocity"), std::optional<float>(1.f));
            CHECK_EQ(stored("/Third", "physics:velocity"), std::optional<float>(2.f));
            // While it is attached, they are refused; a batch is refused whole.
            refused(input("/Unauthored", "physics:velocity", row(3.f)), "physics:velocity");
            refused(input("/Unauthored", "physics:angularVelocity", row(3.f)), "physics:angularVelocity");
            refused(input("/Third", "physics:velocity", row(4.f)), "physics:velocity");
            refused(inputBatch({ { interfaces::Query("/Plain"), "weight", column(7.f) },
                                 { interfaces::Query("/Robot"), "articulation:dof-positions", column(0.25f) } }),
                    "articulation:dof-positions");
            refused(inputBatch({ { interfaces::Query("/Plain"), "weight", column(8.f) },
                                 { interfaces::Query("/Robot"), "articulation:root-velocities",
                                   Values(array::Array(std::vector<float>(6, 0.f)).reshape(array::Shape({ 1, 6 }))) } }),
                    "articulation:root-velocities");
            // Other names in the same calls are taken, also joint forces, an input that physics keeps rather than
            // computes.
            REQUIRE(inputBatch({ { interfaces::Query("/Plain"), "weight", column(9.f) } }));
            REQUIRE(input("/Robot", "articulation:dof-actuation-forces", column(2.f)));
            REQUIRE(simulation->stepTo(60'000'000));
            CHECK_EQ(stored("/Plain", "weight"), std::optional<float>(9.f));
            CHECK_EQ(stored("/Robot", "articulation:dof-actuation-forces"), std::optional<float>(2.f));
            CHECK_FALSE(stored("/Robot", "articulation:dof-positions"));
            simulation->stop();
            REQUIRE(simulation->close());
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
        }
        ovstage::closeStage(stageId);
        isaacsim::physics_engines::physx::shutdown();
    }
}
