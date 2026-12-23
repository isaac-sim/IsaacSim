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
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics/Articulation.hpp>
#include <isaacsim/client/prims/physics/DeformableBody.hpp>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/client/prims/physics/SurfaceDeformableBody.hpp>
#include <isaacsim/client/prims/physics/VolumeDeformableBody.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>

#include <IsaacSimTest.hpp>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace isaacsim::client::prims::physics;

namespace
{

namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

const std::string g_kEngine = "client-prims-physics-engine-test";
const std::vector<std::string> g_kPaths{ "/World/A", "/World/B" };
constexpr int64_t g_kDofCount = 3;
constexpr int64_t g_kLinkCount = 4;
constexpr int64_t g_kTendonCount = 2;
constexpr int64_t g_kNodeCount = 4;

// Entity types the mock engine's resolver reports for any selection.
std::vector<std::string> g_entityTypes;
std::vector<int64_t> g_lastForcesShape;
std::vector<float> g_lastWrenches;

std::vector<float> toFloats(const array::Array& values)
{
    return values.toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
}

std::vector<bool> toBools(const array::Array& values)
{
    return values.toDtype(array::Dtype::Bool()).flatten().get<std::vector<bool>>();
}

array::Array makeFloats(std::vector<float> values, const array::Shape& shape)
{
    return array::Array(std::move(values)).reshape(shape);
}

array::Array makeIndices(const std::vector<int64_t>& indices)
{
    return array::Array(indices);
}

/**
 * @brief Mock entity view whose buffers keep the last written values.
 */
class MockStatefulView : public manager::EntityView
{
public:
    explicit MockStatefulView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        m_count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(m_count);
    }

protected:
    /** @brief Registers a readable and writable buffer with an initial value. */
    void _addBuffer(const std::string& name, array::Array initial, bool writable = true)
    {
        const array::Shape shape = initial.shape();
        registration::TensorSpecification specification;
        specification.dtype = initial.dtype();
        m_buffers.insert_or_assign(name, std::move(initial));
        specification.shapeHint = shape.shape();
        registerImplementation(name,
                               manager::GetImplementationFunction([this, name](const auto&, const auto&)
                                                                  { return m_buffers.at(name).copy(); }),
                               specification);
        if (writable)
        {
            registerImplementation(name,
                                   manager::SetImplementationFunction(
                                       [this, name, shape](const array::Array& data, const auto&)
                                       {
                                           array::Array& buffer = m_buffers.at(name);
                                           buffer = data.reshape(shape).toDtype(buffer.dtype()).copy();
                                       }),
                                   specification);
        }
    }

    int64_t m_count = 0;

private:
    std::map<std::string, array::Array> m_buffers;
};

/**
 * @brief Rigid bodies whose entity i is at position (i, i, i) with the identity orientation and a 2 kg mass. They
 * report accelerations unless @p reportAccelerations is false.
 */
class MockRigidBodyView : public MockStatefulView
{
public:
    MockRigidBodyView(std::vector<std::string> paths, bool reportAccelerations) : MockStatefulView(std::move(paths))
    {
        std::vector<float> transforms;
        for (int64_t i = 0; i < m_count; ++i)
        {
            const auto position = static_cast<float>(i);
            transforms.insert(transforms.end(), { position, position, position, 0.f, 0.f, 0.f, 1.f });
        }
        _addBuffer("transforms", makeFloats(transforms, { m_count, 7 }));
        _addBuffer("velocities", array::zeros({ m_count, 6 }, array::Dtype::Float32()));
        std::vector<float> accelerations;
        for (int64_t i = 0; i < m_count; ++i)
        {
            accelerations.insert(accelerations.end(), { 0.f, 0.f, -10.f, 0.f, 0.f, static_cast<float>(i) });
        }
        if (reportAccelerations)
        {
            _addBuffer("accelerations", makeFloats(accelerations, { m_count, 6 }));
        }
        _addBuffer("masses", makeFloats(std::vector<float>(static_cast<size_t>(m_count), 2.f), { m_count }));
        _addBuffer("inv-masses", makeFloats(std::vector<float>(static_cast<size_t>(m_count), 0.5f), { m_count }), false);
        _addBuffer("disable-gravities", array::zeros({ m_count }, array::Dtype::UInt8()));
        registration::TensorSpecification forces;
        forces.shapeHint = { m_count, 3 };
        registerImplementation("forces",
                               manager::SetImplementationFunction([](const array::Array& data, const auto&)
                                                                  { g_lastForcesShape = data.shape().shape(); }),
                               forces);
        registration::TensorSpecification wrenches;
        wrenches.shapeHint = { m_count, 9 };
        registerImplementation("apply-forces-and-torques-at-position",
                               manager::SetImplementationFunction([](const array::Array& data, const auto&)
                                                                  { g_lastWrenches = toFloats(data); }),
                               wrenches);
        registerMetadata("num-shapes", [] { return registration::Metadata(int64_t{ 2 }); });
    }
};

/**
 * @brief Articulations with 3 DOFs (drive types force, acceleration and none) and 4 links, whose roots are at the
 *        origin with the identity orientation.
 */
class MockArticulationView : public MockStatefulView
{
public:
    explicit MockArticulationView(std::vector<std::string> paths) : MockStatefulView(std::move(paths))
    {
        const auto entries = static_cast<size_t>(m_count * g_kDofCount);
        // Stiffness of DOF j is 10 * (j + 1) in every articulation.
        std::vector<float> stiffnesses;
        for (int64_t i = 0; i < m_count; ++i)
        {
            stiffnesses.insert(stiffnesses.end(), { 10.f, 20.f, 30.f });
        }
        _addBuffer("dof-stiffnesses", makeFloats(stiffnesses, { m_count, g_kDofCount }));
        std::vector<float> rootTransforms;
        for (int64_t i = 0; i < m_count; ++i)
        {
            rootTransforms.insert(rootTransforms.end(), { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 1.f });
        }
        _addBuffer("root-transforms", makeFloats(rootTransforms, { m_count, 7 }));
        _addBuffer("dof-dampings", makeFloats(std::vector<float>(entries, 1.f), { m_count, g_kDofCount }));
        std::vector<float> limits;
        for (size_t i = 0; i < entries; ++i)
        {
            limits.insert(limits.end(), { -1.f, 1.f });
        }
        _addBuffer("dof-limits", makeFloats(limits, { m_count, g_kDofCount, 2 }));
        _addBuffer("dof-positions", array::zeros({ m_count, g_kDofCount }, array::Dtype::Float32()));
        std::vector<uint8_t> driveTypes;
        for (int64_t i = 0; i < m_count; ++i)
        {
            driveTypes.insert(driveTypes.end(), { 1, 2, 0 });
        }
        _addBuffer("drive-types",
                   array::Array(std::vector<float>(driveTypes.begin(), driveTypes.end()))
                       .reshape({ m_count, g_kDofCount })
                       .toDtype(array::Dtype::UInt8()),
                   false);
        _addBuffer("link-transforms", array::zeros({ m_count, g_kLinkCount, 7 }, array::Dtype::Float32()), false);
        _addBuffer("coms", array::zeros({ m_count, g_kLinkCount, 7 }, array::Dtype::Float32()));
        _addBuffer(
            "link-incoming-joint-force", array::zeros({ m_count, g_kLinkCount, 6 }, array::Dtype::Float32()), false);
        _addBuffer("dof-drive-model-properties", array::zeros({ m_count, g_kDofCount, 3 }, array::Dtype::Float32()));
        _addBuffer("fixed-tendon-stiffnesses", array::zeros({ m_count, g_kTendonCount }, array::Dtype::Float32()));
        _addBuffer("fixed-tendon-limits", array::zeros({ m_count, g_kTendonCount, 2 }, array::Dtype::Float32()));
        registerMetadata("num-fixed-tendons", [] { return registration::Metadata(g_kTendonCount); });
        registerMetadata("num-dofs", [] { return registration::Metadata(g_kDofCount); });
        registerMetadata("dof-names",
                         [] {
                             return registration::Metadata(std::vector<std::string>{ "joint_0", "joint_1", "joint_2" });
                         });
        registerMetadata("num-joints", [] { return registration::Metadata(g_kDofCount); });
        registerMetadata("joint-names",
                         [] {
                             return registration::Metadata(std::vector<std::string>{ "joint_0", "joint_1", "joint_2" });
                         });
        registerMetadata("num-links", [] { return registration::Metadata(g_kLinkCount); });
        registerMetadata(
            "link-names",
            [] {
                return registration::Metadata(std::vector<std::string>{ "link_0", "link_1", "link_2", "link_3" });
            });
    }
};

/**
 * @brief Deformable bodies with 4 nodes, whose node j is at position (j, j, j) at rest and in the simulation.
 * @details The buffer names differ between surface and volume bodies. Volume bodies also have collision elements and
 *          kinematic targets, whose nodes are all dynamic (flag 1).
 */
class MockDeformableBodyView : public MockStatefulView
{
public:
    MockDeformableBodyView(std::vector<std::string> paths, bool surface) : MockStatefulView(std::move(paths))
    {
        std::vector<float> positions;
        for (int64_t i = 0; i < m_count; ++i)
        {
            for (int64_t j = 0; j < g_kNodeCount; ++j)
            {
                const auto position = static_cast<float>(j);
                positions.insert(positions.end(), { position, position, position });
            }
        }
        const array::Array nodalPositions = makeFloats(positions, { m_count, g_kNodeCount, 3 });
        const array::Array nodalVelocities = array::zeros({ m_count, g_kNodeCount, 3 }, array::Dtype::Float32());
        const int64_t nodesPerElement = surface ? 3 : 4;
        const array::Array elementIndices = array::zeros({ m_count, 2, nodesPerElement }, array::Dtype::Int32());
        _addBuffer(surface ? "sim-positions" : "sim-nodal-positions", nodalPositions);
        _addBuffer(surface ? "sim-velocities" : "sim-nodal-velocities", nodalVelocities);
        _addBuffer(surface ? "rest-positions" : "rest-nodal-positions", nodalPositions.copy(), false);
        _addBuffer("sim-element-indices", elementIndices, false);
        if (!surface)
        {
            _addBuffer("collision-element-indices", array::zeros({ m_count, 3, 4 }, array::Dtype::Int32()), false);
            std::vector<float> targets;
            for (size_t i = 0; i < positions.size(); i += 3)
            {
                targets.insert(targets.end(), { positions[i], positions[i + 1], positions[i + 2], 1.f });
            }
            _addBuffer("sim-kinematic-targets", makeFloats(targets, { m_count, g_kNodeCount, 4 }));
        }
    }
};

/**
 * @brief Registers the mock engine, with rigid-body, articulation and deformable entities, as the active engine. Its
 * resolver reports @p entityTypes for any selection, and its rigid bodies report accelerations unless
 * @p reportAccelerations is false.
 */
struct MockEngine
{
    explicit MockEngine(std::vector<std::string> entityTypes, bool reportAccelerations = true)
    {
        g_entityTypes = std::move(entityTypes);
        g_lastForcesShape.clear();
        g_lastWrenches.clear();
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(g_kEngine, "rigid-body",
                                [reportAccelerations](const std::vector<std::string>& paths,
                                                      const std::optional<registration::EntityOptions>&)
                                { return std::make_shared<MockRigidBodyView>(paths, reportAccelerations); });
        registry.registerEntity(
            g_kEngine, "articulation",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockArticulationView>(paths); });
        registry.registerEntity(
            g_kEngine, "surface-deformable-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockDeformableBodyView>(paths, /*surface=*/true); });
        registry.registerEntity(
            g_kEngine, "volume-deformable-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockDeformableBodyView>(paths, /*surface=*/false); });
        registry.registerEntityTypeResolver(g_kEngine, [](const std::vector<std::string>&) { return g_entityTypes; });
        registration::SimulationBackend simulation;
        simulation.simulationFunctions.initialize = [](void*, const char*) { return true; };
        simulation.simulationFunctions.close = [] { return true; };
        simulation.simulationFunctions.hasAttachedStage = [] { return false; };
        simulation.simulationFunctions.getAttachedStage = []() -> int64_t { return 0; };
        simulationId = registration::registerSimulation(simulation, g_kEngine);
        REQUIRE_UNARY(manager::PhysicsManager::getInstance().switchPhysicsEngine(g_kEngine));
    }

    ~MockEngine()
    {
        registration::unregisterSimulation(simulationId);
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "rigid-body");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "articulation");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "surface-deformable-body");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "volume-deformable-body");
    }

    registration::SimulationId simulationId;
};

} // namespace

TEST_SUITE("PhysicsEngine")
{
    TEST_CASE("RigidBody reads and writes the simulated state")
    {
        MockEngine engine({ "rigid-body", "rigid-contact" });
        RigidBody bodies(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
        CHECK_EQ(bodies.paths(), g_kPaths);
        CHECK_EQ(bodies.numShapes(), 2);

        SUBCASE("World poses")
        {
            auto [positions, orientations] = bodies.getWorldPoses();
            CHECK_EQ(toFloats(positions), std::vector<float>{ 0.f, 0.f, 0.f, 1.f, 1.f, 1.f });
            CHECK_EQ(toFloats(orientations), std::vector<float>{ 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f });
            auto [unused, reordered] = bodies.getWorldPoses(std::nullopt, "wxyz");
            CHECK_EQ(toFloats(reordered), std::vector<float>{ 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f });

            // Positions only: orientations keep their values. Orientations are converted from the given order.
            bodies.setWorldPoses(makeFloats({ 5.f, 6.f, 7.f }, { 1, 3 }));
            bodies.setWorldPoses(std::nullopt, makeFloats({ 0.f, 1.f, 0.f, 0.f }, { 1, 4 }), std::nullopt, "wxyz");
            std::tie(positions, orientations) = bodies.getWorldPoses();
            CHECK_EQ(toFloats(positions), std::vector<float>{ 5.f, 6.f, 7.f, 5.f, 6.f, 7.f });
            CHECK_EQ(toFloats(orientations), std::vector<float>{ 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f });

            CHECK_THROWS_AS(bodies.getWorldPoses(std::nullopt, "zyxw"), std::invalid_argument);
            CHECK_THROWS_AS(
                bodies.setWorldPoses(positions, std::nullopt, std::nullopt, "invalid"), std::invalid_argument);
            CHECK_THROWS_AS(bodies.setWorldPoses(), std::invalid_argument);
        }

        SUBCASE("Accelerations")
        {
            auto [linear, angular] = bodies.getAccelerations();
            CHECK_EQ(toFloats(linear), std::vector<float>{ 0.f, 0.f, -10.f, 0.f, 0.f, -10.f });
            CHECK_EQ(toFloats(angular), std::vector<float>{ 0.f, 0.f, 0.f, 0.f, 0.f, 1.f });
        }

        SUBCASE("Masses, gravity and forces")
        {
            const array::Array masses = bodies.getMasses();
            CHECK_EQ(masses.shape(), array::Shape({ 2, 1 }));
            CHECK_EQ(toFloats(masses), std::vector<float>{ 2.f, 2.f });
            CHECK_EQ(toFloats(bodies.getMasses(std::nullopt, true)), std::vector<float>{ 0.5f, 0.5f });
            bodies.setMasses(makeFloats({ 3.f, 4.f }, { 2, 1 }));
            CHECK_EQ(toFloats(bodies.getMasses()), std::vector<float>{ 3.f, 4.f });

            CHECK_EQ(bodies.getEnabledGravities().dtype(), array::Dtype::Bool());
            CHECK_EQ(toBools(bodies.getEnabledGravities()), std::vector<bool>{ true, true });
            bodies.setEnabledGravities(array::Array(std::vector<bool>{ false, true }));
            CHECK_EQ(toBools(bodies.getEnabledGravities()), std::vector<bool>{ false, true });

            bodies.applyForces(makeFloats({ 0.f, 0.f, 1.f }, { 1, 3 }), makeIndices({ -1 }));
            CHECK_EQ(g_lastForcesShape, std::vector<int64_t>{ 1, 3 });
            // A single row applies to every selected body.
            bodies.applyForces(makeFloats({ 0.f, 0.f, 1.f }, { 3 }));
            CHECK_EQ(g_lastForcesShape, std::vector<int64_t>{ 2, 3 });
            bodies.setMasses(makeFloats({ 6.f }, { 1 }));
            CHECK_EQ(toFloats(bodies.getMasses()), std::vector<float>{ 6.f, 6.f });

            // Undefined wrench components are zero.
            bodies.applyForcesAndTorquesAtPositions(makeFloats({ 1.f, 2.f, 3.f }, { 1, 3 }));
            CHECK_EQ(g_lastWrenches, std::vector<float>{ 1.f, 2.f, 3.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 1.f, 2.f, 3.f,
                                                         0.f, 0.f, 0.f, 0.f, 0.f, 0.f });
            CHECK_THROWS_AS(bodies.applyForcesAndTorquesAtPositions(), std::invalid_argument);
        }

        SUBCASE("Velocities")
        {
            bodies.setVelocities(std::nullopt, makeFloats({ 0.f, 0.f, 9.f }, { 1, 3 }));
            auto [linear, angular] = bodies.getVelocities();
            CHECK_EQ(toFloats(linear), std::vector<float>(6, 0.f));
            const auto angularValues = toFloats(angular);
            const std::vector<float> expected{ 0.f, 0.f, 9.f, 0.f, 0.f, 9.f };
            REQUIRE_EQ(angularValues.size(), expected.size());
            for (size_t i = 0; i < expected.size(); ++i)
            {
                CHECK_EQ(angularValues[i], doctest::Approx(expected[i]));
            }
        }
    }

    TEST_CASE("Deformable bodies read and write the simulated nodal state")
    {
        MockEngine engine({});
        const std::vector<float> restPositions{ 0.f, 0.f, 0.f, 1.f, 1.f, 1.f, 2.f, 2.f, 2.f, 3.f, 3.f, 3.f };
        auto checkNodalState = [&](DeformableBody& bodies, int64_t nodesPerElement)
        {
            const array::Array positions = bodies.getNodalPositions();
            CHECK_EQ(positions.shape(), array::Shape({ 2, g_kNodeCount, 3 }));
            // A single position applies to every node of every body.
            bodies.setNodalPositions(makeFloats({ 5.f, 6.f, 7.f }, { 3 }));
            std::vector<float> expected;
            for (int64_t i = 0; i < 2 * g_kNodeCount; ++i)
            {
                expected.insert(expected.end(), { 5.f, 6.f, 7.f });
            }
            CHECK_EQ(toFloats(bodies.getNodalPositions()), expected);
            const array::Array rest = bodies.getRestNodalPositions();
            CHECK_EQ(toFloats(rest),
                     [&]
                     {
                         std::vector<float> values = restPositions;
                         values.insert(values.end(), restPositions.begin(), restPositions.end());
                         return values;
                     }());

            bodies.setNodalVelocities(makeFloats({ 0.f, 0.f, 1.f }, { 1, 1, 3 }));
            const array::Array velocities = bodies.getNodalVelocities();
            CHECK_EQ(velocities.shape(), array::Shape({ 2, g_kNodeCount, 3 }));
            CHECK_EQ(toFloats(velocities)[2], 1.f);

            const array::Array elements = bodies.getElementIndices();
            CHECK_EQ(elements.shape(), array::Shape({ 2, 2, nodesPerElement }));
            CHECK_EQ(elements.dtype(), array::Dtype::Int32());
        };

        SUBCASE("Surface")
        {
            g_entityTypes = { "surface-deformable-body" };
            SurfaceDeformableBody bodies(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
            CHECK_EQ(bodies.paths(), g_kPaths);
            checkNodalState(bodies, 3);
            // The mesh layout is read from USD, which a physics context does not serve.
            CHECK_THROWS_AS((void)bodies.getSimulationMeshPaths(), interfaces::StatusError);
            CHECK_THROWS_AS((void)bodies.numNodesPerBody(), interfaces::StatusError);
        }

        SUBCASE("Volume")
        {
            g_entityTypes = { "volume-deformable-body" };
            VolumeDeformableBody bodies(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
            checkNodalState(bodies, 4);
            CHECK_EQ(bodies.getCollisionElementIndices().shape(), array::Shape({ 2, 3, 4 }));
        }
    }

    TEST_CASE("VolumeDeformableBody reads and writes the kinematic position targets")
    {
        MockEngine engine({ "volume-deformable-body" });
        VolumeDeformableBody bodies(isaacsim::context::physics::makePhysicsContext(), g_kPaths);

        auto [positions, enabled] = bodies.getNodalKinematicPositionTargets();
        CHECK_EQ(positions.shape(), array::Shape({ 2, g_kNodeCount, 3 }));
        CHECK_EQ(enabled.shape(), array::Shape({ 2, g_kNodeCount, 1 }));
        CHECK_EQ(enabled.dtype(), array::Dtype::Bool());
        CHECK_EQ(toBools(enabled), std::vector<bool>(8, false));

        // Enabling the kinematic control keeps the target positions.
        bodies.setNodalKinematicPositionTargets(std::nullopt, array::Array(std::vector<bool>{ true }));
        std::tie(positions, enabled) = bodies.getNodalKinematicPositionTargets();
        CHECK_EQ(toBools(enabled), std::vector<bool>(8, true));
        CHECK_EQ(toFloats(positions)[3], 1.f);

        // Setting the target positions keeps the flags.
        bodies.setNodalKinematicPositionTargets(makeFloats({ 9.f, 9.f, 9.f }, { 3 }));
        std::tie(positions, enabled) = bodies.getNodalKinematicPositionTargets();
        CHECK_EQ(toFloats(positions), std::vector<float>(24, 9.f));
        CHECK_EQ(toBools(enabled), std::vector<bool>(8, true));

        CHECK_THROWS_AS(bodies.setNodalKinematicPositionTargets(), std::invalid_argument);
    }

    TEST_CASE("World poses dispatch to the engine through an Xform reference")
    {
        // An articulation root that is also a rigid body: the rigid body reads the transforms the articulation lacks.
        MockEngine engine({ "articulation", "rigid-body" });
        RigidBody bodies(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
        Articulation robots(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
        using isaacsim::client::prims::Xform;
        for (Xform* xform : std::initializer_list<Xform*>{ &bodies, &robots })
        {
            xform->setWorldPoses(makeFloats({ 5.f, 6.f, 7.f }, { 1, 3 }));
            auto [positions, orientations] = xform->getWorldPoses();
            CHECK_EQ(toFloats(positions), std::vector<float>{ 5.f, 6.f, 7.f, 5.f, 6.f, 7.f });
            CHECK_EQ(toFloats(orientations), std::vector<float>{ 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f });
        }
    }

    TEST_CASE("RigidBody methods whose fields a stage context does not serve raise StatusError")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage(context).definePrim("/World/Cube", "Cube");
        RigidBody cube(context, "/World/Cube");
        CHECK_THROWS_AS((void)cube.numShapes(), interfaces::StatusError);
        CHECK_THROWS_AS(cube.applyForces(makeFloats({ 0.f, 0.f, 1.f }, { 1, 3 })), interfaces::StatusError);
        CHECK_THROWS_AS((void)cube.getInertias(), interfaces::StatusError);
        CHECK_THROWS_AS((void)cube.getAccelerations(), interfaces::StatusError);
        // Shared methods read the stage.
        auto [positions, orientations] = cube.getWorldPoses();
        CHECK_EQ(toFloats(positions), std::vector<float>(3, 0.f));
    }

    TEST_CASE("A rigid body requests each field independently from its context")
    {
        MockEngine engine({ "articulation" });
        RigidBody bodies(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
        CHECK_THROWS_AS((void)bodies.getAccelerations(), interfaces::StatusError);

        // Nor does an engine without an entity-type resolver
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        CHECK_THROWS_AS((void)bodies.getVelocities(), interfaces::StatusError);
    }

    TEST_CASE("RigidBody refuses accelerations an engine does not report")
    {
        MockEngine engine({ "rigid-body" }, false);
        RigidBody bodies(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
        CHECK_THROWS_AS((void)bodies.getAccelerations(), interfaces::StatusError);
        // Quantities the engine does report are unaffected.
        auto [linear, angular] = bodies.getVelocities();
        CHECK_EQ(toFloats(linear), std::vector<float>(6, 0.f));
    }

    TEST_CASE("Articulation reads its metadata from the engine")
    {
        MockEngine engine({ "articulation" });
        Articulation robots(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
        CHECK_EQ(robots.rootPaths(), g_kPaths);
        CHECK_EQ(robots.numDofs(), 3u);
        CHECK_EQ(robots.dofNames(), std::vector<std::string>{ "joint_0", "joint_1", "joint_2" });
        CHECK_EQ(robots.numJoints(), 3u);
        CHECK_EQ(robots.numLinks(), 4u);
        CHECK_EQ(robots.linkNames(), std::vector<std::string>{ "link_0", "link_1", "link_2", "link_3" });
        CHECK_EQ(robots.getDofIndices(std::vector<std::string>{ "joint_2", "joint_0" }).get<std::vector<int32_t>>(),
                 std::vector<int32_t>{ 2, 0 });

        // Stage-only metadata and authoring are unavailable.
        CHECK_THROWS_AS((void)robots.dofPaths(), interfaces::StatusError);
        CHECK_THROWS_AS((void)robots.dofTypes(), interfaces::StatusError);
        CHECK_THROWS_AS((void)robots.jointPaths(), interfaces::StatusError);
        CHECK_THROWS_AS((void)robots.jointTypes(), interfaces::StatusError);
        CHECK_THROWS_AS((void)robots.linkPaths(), interfaces::StatusError);
        CHECK_THROWS_AS(robots.setDofDriveTypes("force"), interfaces::StatusError);
    }

    TEST_CASE("Articulation honors DOF and link indices")
    {
        MockEngine engine({ "articulation", "rigid-body" });
        Articulation robots(isaacsim::context::physics::makePhysicsContext(), g_kPaths);

        SUBCASE("Gains")
        {
            auto [stiffnesses, dampings] = robots.getDofGains(std::nullopt, makeIndices({ 2, 0 }));
            CHECK_EQ(stiffnesses.shape(), array::Shape({ 2, 2 }));
            CHECK_EQ(toFloats(stiffnesses), std::vector<float>{ 30.f, 10.f, 30.f, 10.f });

            // Only DOF 1 changes; a (1, 1) input is broadcast to every articulation.
            robots.setDofGains(makeFloats({ 7.f }, { 1, 1 }), std::nullopt, std::nullopt, makeIndices({ -2 }));
            std::tie(stiffnesses, dampings) = robots.getDofGains();
            CHECK_EQ(toFloats(stiffnesses), std::vector<float>{ 10.f, 7.f, 30.f, 10.f, 7.f, 30.f });
            CHECK_EQ(toFloats(dampings), std::vector<float>(6, 1.f));

            CHECK_THROWS_AS(robots.getDofGains(std::nullopt, makeIndices({ 3 })), std::out_of_range);
            CHECK_THROWS_AS(
                robots.setDofGains(makeFloats({ 7.f }, { 1, 1 }), std::nullopt, std::nullopt, makeIndices({ -4 })),
                std::out_of_range);
        }

        SUBCASE("Control modes restore the gains in effect before the first switch")
        {
            robots.switchDofControlMode("velocity", std::nullopt, makeIndices({ 0 }));
            auto [stiffnesses, dampings] = robots.getDofGains();
            CHECK_EQ(toFloats(stiffnesses), std::vector<float>{ 0.f, 20.f, 30.f, 0.f, 20.f, 30.f });
            robots.switchDofControlMode("position");
            std::tie(stiffnesses, dampings) = robots.getDofGains();
            CHECK_EQ(toFloats(stiffnesses), std::vector<float>{ 10.f, 20.f, 30.f, 10.f, 20.f, 30.f });
        }

        SUBCASE("Limits keep the components that are not given")
        {
            robots.setDofLimits(makeFloats({ -5.f }, { 1, 1 }), std::nullopt, std::nullopt, makeIndices({ 0 }));
            auto [lower, upper] = robots.getDofLimits();
            CHECK_EQ(toFloats(lower), std::vector<float>{ -5.f, -1.f, -1.f, -5.f, -1.f, -1.f });
            CHECK_EQ(toFloats(upper), std::vector<float>(6, 1.f));
            std::tie(lower, upper) = robots.getDofLimits(std::nullopt, makeIndices({ 0 }));
            CHECK_EQ(lower.shape(), array::Shape({ 2, 1 }));
        }

        SUBCASE("Drive model properties keep the components that are not given")
        {
            robots.setDofDriveModelProperties(
                std::nullopt, makeFloats({ 4.f }, { 1, 1 }), std::nullopt, std::nullopt, makeIndices({ 2 }));
            auto [gradients, velocities, resistances] = robots.getDofDriveModelProperties();
            CHECK_EQ(toFloats(gradients), std::vector<float>(6, 0.f));
            CHECK_EQ(toFloats(velocities), std::vector<float>{ 0.f, 0.f, 4.f, 0.f, 0.f, 4.f });
            CHECK_EQ(toFloats(resistances), std::vector<float>(6, 0.f));
        }

        SUBCASE("Fixed tendons")
        {
            CHECK_EQ(robots.numFixedTendons(), 2);
            robots.setFixedTendonProperties(makeFloats({ 3.f }, { 1, 1 }), std::nullopt, std::nullopt, std::nullopt,
                                            makeFloats({ 8.f }, { 1, 1 }), std::nullopt, std::nullopt, std::nullopt,
                                            makeIndices({ 1 }));
            CHECK_EQ(toFloats(robots.getFixedTendonStiffnesses()), std::vector<float>{ 0.f, 3.f, 0.f, 3.f });
            auto [lower, upper] = robots.getFixedTendonLimits();
            CHECK_EQ(toFloats(lower), std::vector<float>(4, 0.f));
            CHECK_EQ(toFloats(upper), std::vector<float>{ 0.f, 8.f, 0.f, 8.f });
            CHECK_THROWS_AS(robots.setFixedTendonProperties(), std::invalid_argument);
        }

        SUBCASE("Link centers of mass and incoming joint forces")
        {
            robots.setLinkComs(
                makeFloats({ 1.f, 2.f, 3.f }, { 1, 1, 3 }), std::nullopt, std::nullopt, makeIndices({ 2 }));
            auto [positions, orientations] = robots.getLinkComs(std::nullopt, makeIndices({ 1, 2 }));
            CHECK_EQ(positions.shape(), array::Shape({ 2, 2, 3 }));
            CHECK_EQ(
                toFloats(positions), std::vector<float>{ 0.f, 0.f, 0.f, 1.f, 2.f, 3.f, 0.f, 0.f, 0.f, 1.f, 2.f, 3.f });
            CHECK_EQ(toFloats(orientations), std::vector<float>(16, 0.f));
            auto [forces, torques] = robots.getLinkIncomingJointForces(std::nullopt, makeIndices({ 0 }));
            CHECK_EQ(forces.shape(), array::Shape({ 2, 1, 3 }));
            CHECK_EQ(torques.shape(), array::Shape({ 2, 1, 3 }));
        }

        SUBCASE("A flat input with one value per selected entry is reshaped")
        {
            robots.setDofPositions(makeFloats({ 1.f, 2.f, 3.f, 4.f }, { 4 }), std::nullopt, makeIndices({ 0, 2 }));
            CHECK_EQ(toFloats(robots.getDofPositions()), std::vector<float>{ 1.f, 0.f, 2.f, 3.f, 0.f, 4.f });
        }

        SUBCASE("State, drive types and links")
        {
            robots.setDofPositions(makeFloats({ 0.5f, 0.25f }, { 2, 1 }), std::nullopt, makeIndices({ 1 }));
            CHECK_EQ(toFloats(robots.getDofPositions()), std::vector<float>{ 0.f, 0.5f, 0.f, 0.f, 0.25f, 0.f });

            CHECK_EQ(robots.getDofDriveTypes(),
                     std::vector<std::vector<std::string>>(2, { "force", "acceleration", "none" }));
            CHECK_EQ(robots.getDofDriveTypes(std::nullopt, makeIndices({ 1 })),
                     std::vector<std::vector<std::string>>(2, { "acceleration" }));

            auto [positions, orientations] = robots.getLinkWorldPoses(std::nullopt, makeIndices({ 3 }));
            CHECK_EQ(positions.shape(), array::Shape({ 2, 1, 3 }));
            CHECK_EQ(orientations.shape(), array::Shape({ 2, 1, 4 }));
        }
    }

    TEST_CASE("Articulation methods whose fields a stage context does not serve raise StatusError")
    {
        const auto context =
            test::openTestContext(isaacsim::common::test::resolveResourcePath("isaacsim.client.prims", "ant.usda"));
        Articulation ant(context, "/Ant");
        CHECK_THROWS_AS((void)ant.getDofPositions(), interfaces::StatusError);
        CHECK_THROWS_AS((void)ant.getJacobianMatrices(), interfaces::StatusError);
        CHECK_THROWS_AS((void)ant.numFixedTendons(), interfaces::StatusError);
        CHECK_THROWS_AS((void)ant.getLinkWorldPoses(), interfaces::StatusError);
        CHECK_GT(ant.dofPaths().size(), 0);
    }
}
