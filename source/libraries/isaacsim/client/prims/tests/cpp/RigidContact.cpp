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
#include <isaacsim/client/prims/physics/RigidContact.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::client::prims::physics;

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

const std::string g_kEngine = "client-prims-rigid-contact-test";
const std::vector<std::string> g_kPaths{ "/World/A", "/World/B" };
// Rows of the mock engine's contact record buffers.
constexpr int64_t g_kRecordCapacity = 4;

// Entity types the mock engine's resolver reports for any selection.
std::vector<std::string> g_entityTypes;
// Whether the mock contact views support the contact reads.
bool g_supportsContacts = true;

std::vector<float> toFloats(const array::Array& data)
{
    return data.flatten().get<std::vector<float>>();
}

registration::TensorSpecification makeSpecification(std::vector<int64_t> shapeHint)
{
    registration::TensorSpecification specification;
    specification.dtype = array::Dtype::Float32();
    specification.shapeHint = std::move(shapeHint);
    specification.supports = g_supportsContacts;
    return specification;
}

array::Array rows(std::vector<float> values, int64_t count, int64_t width)
{
    return array::Array(std::move(values)).reshape({ count, width });
}

/**
 * @brief Mock "rigid-contact" view: the body named by the last letter of a path, A or B, has a net force of
 * 10 (i + 1)^2 newtons along z, where i is 0 for A and 1 for B.
 */
class MockContactView : public manager::EntityView
{
public:
    explicit MockContactView(std::vector<std::string> paths) : EntityView(paths)
    {
        const auto count = static_cast<int64_t>(paths.size());
        setEntityCount(count);
        std::vector<float> netForces;
        for (const std::string& path : paths)
        {
            const int64_t i = path.back() - 'A';
            netForces.insert(netForces.end(), { 0.f, 0.f, 10.f * static_cast<float>((i + 1) * (i + 1)) });
        }
        const array::Array net = rows(netForces, count, 3);
        registerImplementation(
            "net-contact-forces",
            manager::GetImplementationFunction([net](const auto&, const auto&) { return net; }), // Shared, like an
                                                                                                 // engine buffer
            makeSpecification({ count, 3 }));

        // Contact records: body i has i + 1 records of force 10 (i + 1), laid out in the order of the paths, in
        // buffers of g_kRecordCapacity rows.
        std::vector<float> recordForces(static_cast<std::size_t>(g_kRecordCapacity), 0.f);
        std::vector<int32_t> counts;
        std::vector<int32_t> starts;
        int64_t record = 0;
        for (const std::string& path : paths)
        {
            const int64_t i = path.back() - 'A';
            starts.push_back(static_cast<int32_t>(record));
            counts.push_back(static_cast<int32_t>(i + 1));
            for (int64_t k = 0; k <= i; ++k, ++record)
            {
                recordForces[static_cast<std::size_t>(record)] = 10.f * static_cast<float>(i + 1);
            }
        }
        const std::size_t capacity = static_cast<std::size_t>(g_kRecordCapacity);
        const std::vector<array::Array> raw{ rows(recordForces, g_kRecordCapacity, 1),
                                             rows(std::vector<float>(capacity * 3, 0.f), g_kRecordCapacity, 3),
                                             rows(std::vector<float>(capacity * 3, 0.f), g_kRecordCapacity, 3),
                                             rows(std::vector<float>(capacity, 0.f), g_kRecordCapacity, 1),
                                             array::Array(counts),
                                             array::Array(starts),
                                             array::Array(std::vector<int64_t>(capacity, 7)) };
        registerImplementation("raw-contact-data",
                               manager::GetMultiImplementationFunction([raw](const auto&, const auto&) { return raw; }),
                               makeSpecification({ g_kRecordCapacity, 1 }));
    }
};

/**
 * @brief Registers a mock engine whose contact views the physics context serves, as the active engine.
 */
struct MockEngine
{
    explicit MockEngine(std::vector<std::string> entityTypes = { "rigid-contact" })
    {
        g_entityTypes = std::move(entityTypes);
        g_supportsContacts = true;
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            g_kEngine, "rigid-contact",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockContactView>(paths); });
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
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "rigid-contact");
    }

    registration::SimulationId simulationId;
};

} // namespace

TEST_SUITE("RigidContact")
{
    TEST_CASE("RigidContact reads net forces through the context")
    {
        MockEngine engine;
        const auto context = isaacsim::context::physics::makePhysicsContext();
        const RigidContact contacts(context, g_kPaths);
        CHECK_EQ(contacts.paths(), g_kPaths);
        const bool sameContext = contacts.getContext() == context;
        CHECK(sameContext);

        SUBCASE("Net contact forces")
        {
            const array::Array forces = contacts.getNetContactForces();
            CHECK_EQ(forces.shape(), array::Shape({ 2, 3 }));
            CHECK_EQ(toFloats(forces), std::vector<float>{ 0.f, 0.f, 10.f, 0.f, 0.f, 40.f });
            // Only the selected bodies are read.
            CHECK_EQ(toFloats(contacts.getNetContactForces(array::Array(std::vector<int64_t>{ -1 }))),
                     std::vector<float>{ 0.f, 0.f, 40.f });
        }

        SUBCASE("Results do not share the engine's buffers")
        {
            const array::Array first = contacts.getNetContactForces();
            const array::Array second = contacts.getNetContactForces();
            CHECK_NE(first.data(), second.data());
        }
    }

    TEST_CASE("RigidContact reads contact records through the context")
    {
        MockEngine engine;
        const auto context = isaacsim::context::physics::makePhysicsContext();
        const RigidContact contacts(context, g_kPaths);

        const RawContactData data = contacts.getRawContactData();
        CHECK_EQ(data.capacity, g_kRecordCapacity);
        const std::vector<float> expectedForces{ 10.f, 20.f, 20.f, 0.f };
        const std::vector<int32_t> expectedCounts{ 1, 2 };
        const std::vector<int32_t> expectedStarts{ 0, 1 };
        const std::vector<int64_t> expectedIds(4, 7);
        CHECK_EQ(data.forces.shape(), array::Shape({ g_kRecordCapacity, 1 }));
        CHECK_EQ(data.points.shape(), array::Shape({ g_kRecordCapacity, 3 }));
        CHECK_EQ(toFloats(data.forces), expectedForces);
        CHECK_EQ(data.counts.flatten().get<std::vector<int32_t>>(), expectedCounts);
        CHECK_EQ(data.startIndices.flatten().get<std::vector<int32_t>>(), expectedStarts);
        CHECK_EQ(data.otherActorIds.flatten().get<std::vector<int64_t>>(), expectedIds);
        // Three of four rows hold records, so the buffers are not full.
        CHECK_FALSE(data.isSaturated());

        SUBCASE("A read that fills the buffers is saturated")
        {
            RawContactData full = data;
            full.counts = array::Array(std::vector<int32_t>{ 2, 2 });
            CHECK(full.isSaturated());
        }

        SUBCASE("Results do not share the engine's buffers")
        {
            const RawContactData second = contacts.getRawContactData();
            CHECK_NE(data.forces.data(), second.forces.data());
        }
    }

    TEST_CASE("RigidContact reports what the engine cannot read")
    {
        SUBCASE("An engine that reports no contacts for the prims")
        {
            MockEngine engine({ "rigid-body" });
            const RigidContact contacts(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
            CHECK_THROWS_AS(contacts.getNetContactForces(), std::runtime_error);
        }

        SUBCASE("A context without a physics engine")
        {
            const auto context = test::makeTestContext();
            isaacsim::client::stage::Stage(context).definePrim("/World/Body", "Cube");
            const RigidContact contacts(context, "/World/Body");
            CHECK_THROWS(contacts.getNetContactForces());
            CHECK_THROWS_AS(RigidContact(context, "/World/Missing"), std::runtime_error);
        }

        SUBCASE("A null context")
        {
            CHECK_THROWS_AS(RigidContact(nullptr, g_kPaths), std::invalid_argument);
        }

        SUBCASE("An engine that does not support the reads")
        {
            MockEngine engine;
            g_supportsContacts = false;
            const RigidContact contacts(isaacsim::context::physics::makePhysicsContext(), g_kPaths);
            CHECK_THROWS_AS(contacts.getNetContactForces(), interfaces::StatusError);
        }
    }

    TEST_CASE("A RigidContact made before the engine exists reads once it does")
    {
        const auto context = isaacsim::context::physics::makePhysicsContext();
        // No engine is active yet: creating the wrapper is allowed, asking the engine is not.
        const RigidContact contacts(context, g_kPaths);
        CHECK_THROWS_AS(contacts.getNetContactForces(), interfaces::StatusError);

        MockEngine engine;
        CHECK_EQ(toFloats(contacts.getNetContactForces()), std::vector<float>{ 0.f, 0.f, 10.f, 0.f, 0.f, 40.f });
    }

    TEST_CASE("RigidContact::apply sets up bodies over a stage, and a physics context cannot")
    {
        SUBCASE("A stage")
        {
            const auto context = test::makeTestContext();
            isaacsim::client::stage::Stage(context).definePrim("/World/Body", "Cube");
            CHECK_FALSE(RigidContact::areOfType(context, "/World/Body").item<bool>());
            RigidContact::apply(context, "/World/Body");
            CHECK(RigidContact::areOfType(context, "/World/Body").item<bool>());
        }

        SUBCASE("A physics context")
        {
            MockEngine engine;
            CHECK_THROWS_AS(RigidContact::apply(isaacsim::context::physics::makePhysicsContext(), g_kPaths),
                            interfaces::StatusError);
        }
    }

    TEST_CASE("RigidContact::areOfType flags one row per prim")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage stage(context);
        stage.definePrim("/World/Body", "Cube");
        const array::Array flags = RigidContact::areOfType(context, "/World/Body");
        CHECK_EQ(flags.shape(), array::Shape({ 1, 1 }));
        CHECK_THROWS_AS(RigidContact::areOfType(context, "/World/Missing"), std::runtime_error);
    }
}
