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
#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/client/prims/physics/SurfaceDeformableBody.hpp>
#include <isaacsim/client/prims/physics/VolumeDeformableBody.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::client::prims::physics;
using isaacsim::client::prims::Prim;

namespace
{

using Context = std::shared_ptr<interfaces::IContext>;

array::Array makeFloats(std::vector<float> values, const array::Shape& shape)
{
    return array::Array(std::move(values)).reshape(shape);
}

array::Array makeIntegers(std::vector<int32_t> values, const array::Shape& shape)
{
    return array::Array(std::move(values)).reshape(shape);
}

std::vector<float> toFloats(const array::Array& values)
{
    return values.toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
}

std::vector<int64_t> toIntegers(const array::Array& values)
{
    return values.toDtype(array::Dtype::Int64()).flatten().get<std::vector<int64_t>>();
}

bool hasApi(const Context& context, const std::string& path, const std::string& schemaType, const char* instance = nullptr)
{
    const Prim prim(context, path, /*resolvePaths=*/false);
    const auto flags = instance == nullptr ? prim.hasApi(schemaType) : prim.hasApi(schemaType, std::string(instance));
    return flags.flatten().get<std::vector<bool>>().at(0);
}

array::Array readAttribute(const Context& context, const std::string& path, const std::string& attribute)
{
    return std::get<array::Array>(Prim(context, path, /*resolvePaths=*/false).getAttributeValues(attribute));
}

const std::vector<float> g_kSquarePoints{ 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 1.f, 1.f, 0.f, 0.f, 1.f, 0.f };

/** @brief Define a unit square mesh, made of two triangles or of a single quad. */
void defineSquare(const Context& context, const std::string& path, bool triangles = true)
{
    isaacsim::client::stage::Stage(context).definePrim(path, "Mesh");
    const Prim mesh(context, path, /*resolvePaths=*/false);
    mesh.setAttributeValues("points", makeFloats(g_kSquarePoints, { 1, 4, 3 }));
    if (triangles)
    {
        mesh.setAttributeValues("faceVertexCounts", makeIntegers({ 3, 3 }, { 1, 2 }));
        mesh.setAttributeValues("faceVertexIndices", makeIntegers({ 0, 1, 2, 0, 2, 3 }, { 1, 6 }));
    }
    else
    {
        mesh.setAttributeValues("faceVertexCounts", makeIntegers({ 4 }, { 1, 1 }));
        mesh.setAttributeValues("faceVertexIndices", makeIntegers({ 0, 1, 2, 3 }, { 1, 4 }));
    }
}

/** @brief Define a tetrahedral mesh of the given tetrahedra over the corner points of a unit tetrahedron and (1,1,1).
 */
void defineTetrahedra(const Context& context, const std::string& path, std::vector<int32_t> tetrahedra)
{
    isaacsim::client::stage::Stage(context).definePrim(path, "TetMesh");
    const Prim mesh(context, path, /*resolvePaths=*/false);
    mesh.setAttributeValues(
        "points", makeFloats({ 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f, 1.f }, { 1, 5, 3 }));
    const auto count = static_cast<int64_t>(tetrahedra.size() / 4);
    mesh.setAttributeValues("tetVertexIndices", makeIntegers(std::move(tetrahedra), { 1, count, 4 }));
}

} // namespace

TEST_SUITE("DeformableBody")
{
    TEST_CASE("SurfaceDeformableBody::apply sets up a triangle mesh")
    {
        const auto context = test::makeTestContext();
        defineSquare(context, "/World/Cloth_0");
        defineSquare(context, "/World/Cloth_1");

        CHECK_EQ(toIntegers(SurfaceDeformableBody::areOfType(context, "/World/Cloth_.*")), std::vector<int64_t>{ 0, 0 });
        SurfaceDeformableBody bodies = SurfaceDeformableBody::apply(context, "/World/Cloth_.*");
        CHECK_UNARY(bodies.getContext() == context);
        CHECK_EQ(bodies.paths(), (std::vector<std::string>{ "/World/Cloth_0", "/World/Cloth_1" }));
        CHECK_EQ(toIntegers(SurfaceDeformableBody::areOfType(context, "/World/Cloth_.*")), std::vector<int64_t>{ 1, 1 });
        CHECK_EQ(toIntegers(VolumeDeformableBody::areOfType(context, "/World/Cloth_.*")), std::vector<int64_t>{ 0, 0 });

        for (const char* schemaType :
             { "OmniPhysicsDeformableBodyAPI", "OmniPhysicsSurfaceDeformableSimAPI", "PhysicsCollisionAPI" })
        {
            CAPTURE(schemaType);
            CHECK_UNARY(hasApi(context, "/World/Cloth_0", schemaType));
        }
        CHECK_EQ(toFloats(readAttribute(context, "/World/Cloth_0", "omniphysics:restShapePoints")), g_kSquarePoints);
        CHECK_EQ(toIntegers(readAttribute(context, "/World/Cloth_0", "omniphysics:restTriVtxIndices")),
                 std::vector<int64_t>{ 0, 1, 2, 0, 2, 3 });

        // The mesh is its own simulation and collision mesh.
        CHECK_EQ(bodies.getSimulationMeshPaths(), bodies.paths());
        CHECK_EQ(bodies.getCollisionMeshPaths(array::Array(std::vector<int64_t>{ 1 })),
                 std::vector<std::string>{ "/World/Cloth_1" });
        CHECK_EQ(bodies.numNodesPerElement(), 3u);
        CHECK_UNARY(bodies.numNodesPerBody() == std::make_pair(size_t{ 4 }, size_t{ 4 }));
        CHECK_UNARY(bodies.numElementsPerBody() == std::make_pair(size_t{ 2 }, size_t{ 2 }));

        // Applying again leaves the deformable bodies unchanged.
        CHECK_NOTHROW(SurfaceDeformableBody::apply(context, "/World/Cloth_0"));

        // The stage has no nodal simulation state.
        CHECK_THROWS_AS(bodies.getNodalPositions(), interfaces::StatusError);
        CHECK_THROWS_AS(bodies.setNodalPositions(makeFloats({ 0.f, 0.f, 0.f }, { 3 })), interfaces::StatusError);
        CHECK_THROWS_AS(bodies.getRestNodalPositions(), interfaces::StatusError);
        CHECK_THROWS_AS(bodies.getNodalVelocities(), interfaces::StatusError);
        CHECK_THROWS_AS(bodies.setNodalVelocities(makeFloats({ 0.f, 0.f, 0.f }, { 3 })), interfaces::StatusError);
        CHECK_THROWS_AS(bodies.getElementIndices(), interfaces::StatusError);
    }

    TEST_CASE("SurfaceDeformableBody::apply validates every prim before modifying any")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage stage(context);
        defineSquare(context, "/World/Triangles");
        defineSquare(context, "/World/Quad", /*triangles=*/false);
        defineTetrahedra(context, "/World/Block", { 0, 1, 2, 3 });
        defineSquare(context, "/World/Rigid");
        RigidBody::apply(context, "/World/Rigid");
        stage.definePrim("/World/Cube", "Cube");
        stage.definePrim("/World/Empty", "Xform");

        const std::vector<std::string> invalidPaths{ "/World/Quad", "/World/Block", "/World/Rigid", "/World/Cube" };
        for (const std::string& invalidPath : invalidPaths)
        {
            CAPTURE(invalidPath);
            CHECK_THROWS_AS(
                SurfaceDeformableBody::apply(context, std::vector<std::string>{ "/World/Triangles", invalidPath }),
                std::invalid_argument);
        }
        // Duplicate prims, and face vertex indices that do not match the faces, are rejected.
        CHECK_THROWS_AS(
            SurfaceDeformableBody::apply(context, std::vector<std::string>{ "/World/Triangles", "/World/Triangles" }),
            std::invalid_argument);
        defineSquare(context, "/World/Truncated");
        Prim(context, "/World/Truncated").setAttributeValues("faceVertexIndices", makeIntegers({ 0, 1, 2, 0, 2 }, { 1, 5 }));
        CHECK_THROWS_AS(
            SurfaceDeformableBody::apply(context, std::vector<std::string>{ "/World/Triangles", "/World/Truncated" }),
            std::invalid_argument);
        // A prim with the Deformable Body API but not the layout of a deformable body of this kind is rejected.
        defineSquare(context, "/World/Partial");
        Prim(context, "/World/Partial").applyApi("OmniPhysicsDeformableBodyAPI");
        stage.definePrim("/World/Manual", "Xform");
        defineSquare(context, "/World/Manual/Mesh");
        Prim(context, "/World/Manual").applyApi("OmniPhysicsDeformableBodyAPI");
        for (const char* partialPath : { "/World/Partial", "/World/Manual" })
        {
            CAPTURE(partialPath);
            CHECK_THROWS_AS(
                SurfaceDeformableBody::apply(context, std::vector<std::string>{ "/World/Triangles", partialPath }),
                std::runtime_error);
        }
        // An auto-deformable hierarchy needs a mesh to generate its simulation mesh from.
        CHECK_THROWS_AS(
            SurfaceDeformableBody::apply(context, std::vector<std::string>{ "/World/Triangles", "/World/Empty" }),
            std::runtime_error);
        CHECK_FALSE(hasApi(context, "/World/Triangles", "OmniPhysicsDeformableBodyAPI"));
        CHECK_FALSE(hasApi(context, "/World/Empty", "PhysxAutoDeformableBodyAPI"));
    }

    TEST_CASE("VolumeDeformableBody::apply sets up a tetrahedral mesh and its surface")
    {
        const auto context = test::makeTestContext();

        SUBCASE("single tetrahedron")
        {
            defineTetrahedra(context, "/World/Block", { 0, 1, 2, 3 });
            const VolumeDeformableBody bodies = VolumeDeformableBody::apply(context, "/World/Block");
            for (const char* schemaType :
                 { "OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI", "PhysicsCollisionAPI" })
            {
                CAPTURE(schemaType);
                CHECK_UNARY(hasApi(context, "/World/Block", schemaType));
            }
            CHECK_EQ(toIntegers(readAttribute(context, "/World/Block", "omniphysics:restTetVtxIndices")),
                     std::vector<int64_t>{ 0, 1, 2, 3 });
            CHECK_EQ(toFloats(readAttribute(context, "/World/Block", "omniphysics:restShapePoints")).size(), 15u);
            // The four faces, wound outward.
            CHECK_EQ(toIntegers(readAttribute(context, "/World/Block", "surfaceFaceVertexIndices")),
                     std::vector<int64_t>{ 1, 2, 3, 0, 3, 2, 0, 1, 3, 0, 2, 1 });
            CHECK_EQ(bodies.numNodesPerElement(), 4u);
            CHECK_UNARY(bodies.numNodesPerBody() == std::make_pair(size_t{ 5 }, size_t{ 5 }));
            CHECK_UNARY(bodies.numElementsPerBody() == std::make_pair(size_t{ 1 }, size_t{ 1 }));
            CHECK_EQ(toIntegers(VolumeDeformableBody::areOfType(context, "/World/Block")), std::vector<int64_t>{ 1 });
        }

        SUBCASE("left-handed tetrahedron")
        {
            defineTetrahedra(context, "/World/Block", { 0, 1, 2, 3 });
            Prim(context, "/World/Block").setAttributeValues("orientation", std::string("leftHanded"));
            VolumeDeformableBody::apply(context, "/World/Block");
            CHECK_EQ(toIntegers(readAttribute(context, "/World/Block", "surfaceFaceVertexIndices")),
                     std::vector<int64_t>{ 1, 3, 2, 0, 2, 3, 0, 3, 1, 0, 1, 2 });
        }

        SUBCASE("two tetrahedra sharing a face")
        {
            defineTetrahedra(context, "/World/Block", { 0, 1, 2, 3, 1, 2, 3, 4 });
            VolumeDeformableBody::apply(context, "/World/Block");
            // The shared face (1, 2, 3) is interior.
            CHECK_EQ(toIntegers(readAttribute(context, "/World/Block", "surfaceFaceVertexIndices")),
                     std::vector<int64_t>{ 0, 3, 2, 0, 1, 3, 0, 2, 1, 2, 3, 4, 1, 4, 3, 1, 2, 4 });
        }

        SUBCASE("invalid prims")
        {
            defineSquare(context, "/World/Cloth");
            CHECK_THROWS_AS(VolumeDeformableBody::apply(context, "/World/Cloth"), std::invalid_argument);
            defineTetrahedra(context, "/World/Empty", {});
            CHECK_THROWS_AS(VolumeDeformableBody::apply(context, "/World/Empty"), std::invalid_argument);
        }
    }

    TEST_CASE("DeformableBody::apply creates auto-deformable hierarchies")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage stage(context);
        stage.definePrim("/World/Body", "Xform");
        defineSquare(context, "/World/Body/Visual");
        // Geometry that discards the transforms of the hierarchy does not follow its deformation.
        stage.definePrim("/World/Body/Detached", "Xform");
        Prim(context, "/World/Body/Detached")
            .setAttributeValues("xformOpOrder", std::vector<std::vector<std::string>>{ { "!resetXformStack!" } });
        defineSquare(context, "/World/Body/Detached/Visual");

        SUBCASE("surface")
        {
            const SurfaceDeformableBody bodies = SurfaceDeformableBody::apply(context, "/World/Body");
            for (const char* schemaType : { "OmniPhysicsDeformableBodyAPI", "PhysxAutoDeformableBodyAPI" })
            {
                CAPTURE(schemaType);
                CHECK_UNARY(hasApi(context, "/World/Body", schemaType));
            }
            CHECK_EQ(Prim(context, "/World/Body").getRelationshipTargets("physxDeformableBody:cookingSourceMesh"),
                     std::vector<std::vector<std::string>>{ { "/World/Body/Visual" } });
            const std::string simulationPath = "/World/Body/simulation_mesh";
            CHECK_EQ(Prim(context, simulationPath).getTypeName(), std::vector<std::string>{ "Mesh" });
            for (const char* schemaType : { "OmniPhysicsSurfaceDeformableSimAPI", "PhysicsCollisionAPI" })
            {
                CAPTURE(schemaType);
                CHECK_UNARY(hasApi(context, simulationPath, schemaType));
            }
            CHECK_UNARY(hasApi(context, simulationPath, "OmniPhysicsDeformablePoseAPI", "default"));
            CHECK_UNARY(hasApi(context, "/World/Body/Visual", "OmniPhysicsDeformablePoseAPI", "default"));
            CHECK_EQ(toFloats(readAttribute(context, "/World/Body/Visual", "deformablePose:default:omniphysics:points")),
                     g_kSquarePoints);
            CHECK_FALSE(hasApi(context, "/World/Body/Detached/Visual", "OmniPhysicsDeformablePoseAPI", "default"));

            CHECK_EQ(toIntegers(SurfaceDeformableBody::areOfType(context, "/World/Body")), std::vector<int64_t>{ 1 });
            CHECK_EQ(bodies.getSimulationMeshPaths(), std::vector<std::string>{ simulationPath });
            CHECK_EQ(bodies.getCollisionMeshPaths(), std::vector<std::string>{ simulationPath });
            // The simulation mesh has no points until the physics engine cooks it.
            CHECK_THROWS_AS(bodies.numNodesPerBody(), std::runtime_error);
            CHECK_THROWS_AS(bodies.numElementsPerBody(), std::runtime_error);
            // Bodies cannot be nested in the hierarchy.
            CHECK_THROWS_AS(SurfaceDeformableBody::apply(context, simulationPath), std::invalid_argument);
            CHECK_THROWS_AS(SurfaceDeformableBody::apply(context, "/World"), std::invalid_argument);
            // Applying again wraps the hierarchy without changing it.
            CHECK_NOTHROW(SurfaceDeformableBody::apply(context, "/World/Body"));
            CHECK_THROWS_AS(VolumeDeformableBody::apply(context, "/World/Body"), std::runtime_error);
        }

        SUBCASE("volume")
        {
            // A visual mesh with the Collision API is not the collision mesh of the hierarchy.
            Prim(context, "/World/Body/Visual").applyApi("PhysicsCollisionAPI");
            const VolumeDeformableBody bodies = VolumeDeformableBody::apply(context, "/World/Body");
            CHECK_UNARY(hasApi(context, "/World/Body", "PhysxAutoDeformableHexahedralMeshAPI"));
            const std::string simulationPath = "/World/Body/simulation_mesh";
            const std::string collisionPath = "/World/Body/collision_mesh";
            CHECK_EQ(Prim(context, simulationPath).getTypeName(), std::vector<std::string>{ "TetMesh" });
            CHECK_EQ(Prim(context, collisionPath).getTypeName(), std::vector<std::string>{ "TetMesh" });
            CHECK_UNARY(hasApi(context, simulationPath, "OmniPhysicsVolumeDeformableSimAPI"));
            CHECK_FALSE(hasApi(context, simulationPath, "PhysicsCollisionAPI"));
            CHECK_UNARY(hasApi(context, collisionPath, "PhysicsCollisionAPI"));
            CHECK_UNARY(hasApi(context, collisionPath, "OmniPhysicsDeformablePoseAPI", "default"));

            CHECK_EQ(toIntegers(VolumeDeformableBody::areOfType(context, "/World/Body")), std::vector<int64_t>{ 1 });
            CHECK_EQ(bodies.getSimulationMeshPaths(), std::vector<std::string>{ simulationPath });
            CHECK_EQ(bodies.getCollisionMeshPaths(), std::vector<std::string>{ collisionPath });
        }
    }

    TEST_CASE("VolumeDeformableBody engine-only methods over a USD stage")
    {
        const auto context = test::makeTestContext();
        defineTetrahedra(context, "/World/Block", { 0, 1, 2, 3 });
        VolumeDeformableBody bodies = VolumeDeformableBody::apply(context, "/World/Block");
        // These simulation fields are unavailable on the stage.
        CHECK_THROWS_AS(bodies.getCollisionElementIndices(), interfaces::StatusError);
        CHECK_THROWS_AS(bodies.getNodalKinematicPositionTargets(), interfaces::StatusError);
        CHECK_THROWS_AS(bodies.setNodalKinematicPositionTargets(), std::invalid_argument);
    }

    TEST_CASE("DeformableBody (null context throws)")
    {
        const Context missing;
        CHECK_THROWS_AS(SurfaceDeformableBody(missing, "/World/Cloth"), std::invalid_argument);
        CHECK_THROWS_AS(SurfaceDeformableBody::apply(missing, "/World/Cloth"), std::invalid_argument);
        CHECK_THROWS_AS(VolumeDeformableBody(missing, "/World/Block"), std::invalid_argument);
        CHECK_THROWS_AS(VolumeDeformableBody::apply(missing, "/World/Block"), std::invalid_argument);
    }
}
