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

// The physics registry hands out copies of a simulation's function tables that outlive its unregistration, and leaves
// what the callbacks refer to for the backend to keep valid. These tests call the PhysX tables after, and while, the
// engine shuts down.

#include "ovstage/ovstage.h"
#include "ovstage/ovstage_population.h"

#include <doctest/doctest.h>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/Types.hpp>
#include <isaacsim/physics/registration/simulator/ContactEvent.hpp>
#include <isaacsim/physics/registration/simulator/SceneQuery.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <ovphysx/ovphysx.h>
#include <ovphysx/ovphysx_population.h>
#include <ovphysx/ovphysx_types.h>
#include <ovstage/ovstage_types.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string_view>
#include <thread>
#include <vector>

namespace
{

namespace registration = isaacsim::physics::registration;
namespace physx = isaacsim::physics_engines::physx;

/// Ends the process if a test case outlives its bound, so a re-entrant call that deadlocks fails at the bound
/// instead of at the ctest timeout.
class Watchdog
{
public:
    Watchdog(std::chrono::seconds bound, const char* what)
        : m_thread(
              [this, bound, what]
              {
                  std::unique_lock<std::mutex> lock(m_mutex);
                  if (!m_done.wait_for(lock, bound, [this] { return m_finished; }))
                  {
                      std::fprintf(
                          stderr, "%s did not finish within %lld s\n", what, static_cast<long long>(bound.count()));
                      std::_Exit(EXIT_FAILURE);
                  }
              })
    {
    }
    Watchdog(const Watchdog&) = delete;
    Watchdog& operator=(const Watchdog&) = delete;
    ~Watchdog()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_finished = true;
        }
        m_done.notify_one();
        m_thread.join();
    }

private:
    std::mutex m_mutex;
    std::condition_variable m_done;
    bool m_finished{ false };
    std::thread m_thread;
};

/// Loads the engine and returns its registered function tables, which the caller keeps after the engine shuts down.
std::shared_ptr<const registration::SimulationBackend> activateAndTakeTables()
{
    REQUIRE(physx::activate());
    for (const registration::SimulationEntry& entry : registration::getSimulationEntries())
    {
        if (entry.simulationName == "physx")
        {
            return entry.simulation;
        }
    }
    FAIL("The PhysX engine is not registered");
    return nullptr;
}

/// Populates an ovstage from a file or inline USDA.
ovstage_instance_t* populate(std::string_view source, bool fromFile = true)
{
    ovstage_instance_desc_t description{};
    description.name = "ovphysx-adapter-lifetime-test";
    ovstage_instance_t* stage = nullptr;
    REQUIRE(ovstage_create_instance(&description, &stage) == OVSTAGE_OK);
    REQUIRE(stage != nullptr);
    struct StageGuard
    {
        ovstage_instance_t* stage;
        ~StageGuard()
        {
            if (stage)
            {
                ovstage_destroy_instance(stage);
            }
        }
    } guard{ stage };

    const ovx_string_t sourceText{ source.data(), source.size() };
    const auto* population = ovphysx_get_physics_population_desc();
    const ovstage_population_enqueue_result_t enqueued =
        fromFile ? ovstage_population_open_usd_from_file_with_desc(stage, sourceText, 1, 0.0, population, 1) :
                   ovstage_population_open_usd_from_string_with_desc(stage, sourceText, 1, 0.0, population, 1);
    REQUIRE(enqueued.status == OVSTAGE_OK);
    ovstage_population_op_wait_result_t wait{};
    REQUIRE(ovstage_population_wait_op(stage, enqueued.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait) == OVSTAGE_OK);
    REQUIRE(wait.error_op_id_count == 0);

    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = 1;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    const ovstage_enqueue_result_t floor = ovstage_advance_write_floor(stage, &floorDescription);
    REQUIRE(floor.status == OVSTAGE_OK);
    REQUIRE(ovstage_wait_op(stage, floor.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
    static_cast<void>(ovstage_release_op(stage, floor.op_index));
    guard.stage = nullptr;
    return stage;
}

/// Shuts the engine down on every exit path of a test, including after a failed check.
struct ShutdownGuard
{
    ~ShutdownGuard()
    {
        physx::shutdown();
    }
};

} // namespace

TEST_CASE("PhysX tables taken before the engine shuts down no longer reach it")
{
    ShutdownGuard shutdownGuard;
    const std::shared_ptr<const registration::SimulationBackend> tables = activateAndTakeTables();
    const auto& simulation = tables->simulationFunctions;
    const auto& queries = tables->sceneQueryFunctions;
    // An empty scene that reports a stage identifier, so that a stale read is visible.
    REQUIRE(simulation.initialize(nullptr, "12345"));
    REQUIRE(simulation.getAttachedStage() == 12345);

    physx::shutdown();

    const registration::Float3 origin{ 0.0f, 0.0f, 5.0f };
    const registration::Float3 down{ 0.0f, 0.0f, -1.0f };
    const registration::Float3 halfExtent{ 0.1f, 0.1f, 0.1f };
    const registration::Float4 rotation{ 0.0f, 0.0f, 0.0f, 1.0f };
    int reports = 0;
    const auto countRaycast = [&reports](const registration::RaycastHit&)
    {
        ++reports;
        return true;
    };
    const auto countSweep = [&reports](const registration::SweepHit&)
    {
        ++reports;
        return true;
    };
    const auto countOverlap = [&reports](const registration::OverlapHit&)
    {
        ++reports;
        return true;
    };

    CHECK(simulation.getAttachedStage() == 0);
    CHECK_FALSE(simulation.hasAttachedStage());
    CHECK_FALSE(simulation.initialize(nullptr, "1"));
    CHECK(simulation.close());
    simulation.simulateAsynchronously(1.0f / 60.0f, 0.0f);
    simulation.simulate(1.0f / 60.0f, 0.0f);
    simulation.fetchResults();
    CHECK(simulation.checkResults());
    CHECK_FALSE(simulation.publishTransformsToStage());
    simulation.flushChanges();
    simulation.pauseChangeTracking(true);
    CHECK_FALSE(simulation.isChangeTrackingPaused());
    CHECK(simulation.subscribePhysicsContactReportEvents(
              [](const registration::ContactEventHeaderVector&, const registration::ContactDataVector&,
                 const registration::FrictionAnchorsDataVector&) {}) == registration::g_kInvalidSubscriptionId);
    simulation.unsubscribePhysicsContactReportEvents(registration::SubscriptionId(1));
    CHECK(simulation.getSimulationTimeStepsPerSecond(12345, registration::PathToken{}) == 0);
    CHECK(simulation.getSimulationTimestamp() == 0);
    CHECK(simulation.getSimulationStepCount() == 0);
    CHECK(simulation.subscribePhysicsOnStepEvents(true, 0, [](float, const registration::PhysicsStepContext&) {}) ==
          registration::g_kInvalidSubscriptionId);
    simulation.unsubscribePhysicsOnStepEvents(registration::SubscriptionId(1));
    const char* schemaNames[]{ "PhysicsRigidBodyAPI" };
    bool capable[]{ false };
    CHECK_FALSE(simulation.isCapableOfSimulating(schemaNames, 1, capable));

    registration::RaycastHit raycastHit;
    registration::SweepHit sweepHit;
    CHECK_FALSE(queries.raycastClosest(origin, down, 10.0f, raycastHit, false));
    CHECK_FALSE(queries.raycastAny(origin, down, 10.0f, false));
    queries.raycastAll(origin, down, 10.0f, countRaycast, false);
    CHECK_FALSE(queries.sweepSphereClosest(0.1f, origin, down, 10.0f, sweepHit, false));
    CHECK_FALSE(queries.sweepSphereAny(0.1f, origin, down, 10.0f, false));
    queries.sweepSphereAll(0.1f, origin, down, 10.0f, countSweep, false);
    CHECK_FALSE(queries.sweepBoxClosest(halfExtent, origin, rotation, down, 10.0f, sweepHit, false));
    CHECK_FALSE(queries.sweepBoxAny(halfExtent, origin, rotation, down, 10.0f, false));
    queries.sweepBoxAll(halfExtent, origin, rotation, down, 10.0f, countSweep, false);
    CHECK(queries.overlapSphere(0.1f, origin, countOverlap) == 0);
    CHECK_FALSE(queries.overlapSphereAny(0.1f, origin));
    CHECK(queries.overlapBox(halfExtent, origin, rotation, countOverlap) == 0);
    CHECK_FALSE(queries.overlapBoxAny(halfExtent, origin, rotation));
    CHECK(reports == 0);
}

TEST_CASE("A PhysX scene query in progress keeps the engine loaded until it returns")
{
    // Declared first, so that the engine, which borrows the stage, is shut down before the stage is destroyed.
    struct StageOwner
    {
        ovstage_instance_t* stage = nullptr;
        ~StageOwner()
        {
            if (stage)
            {
                ovstage_destroy_instance(stage);
            }
        }
    } owner;
    ShutdownGuard shutdownGuard;
    const std::shared_ptr<const registration::SimulationBackend> tables = activateAndTakeTables();
    owner.stage = populate("ContactBox.usda");
    REQUIRE(tables->simulationFunctions.initialize(owner.stage, "1"));
    const auto& queries = tables->sceneQueryFunctions;

    // Each query shuts the engine down from its first report. While the engine is loaded, ovphysx stays initialized
    // and refuses a second initialization.
    int reports = 0;
    bool initializedWhileInProgress = false;
    const auto shutDownFromReport = [&]()
    {
        ++reports;
        physx::shutdown();
        initializedWhileInProgress = ovphysx_initialize().status == OVPHYSX_API_SUCCESS;
        if (initializedWhileInProgress)
        {
            // The engine was released under the query; undo this initialization.
            ovphysx_shutdown();
        }
        return false;
    };
    const auto onRaycastHit = [&](const registration::RaycastHit&) { return shutDownFromReport(); };
    const auto onSweepHit = [&](const registration::SweepHit&) { return shutDownFromReport(); };
    const auto onOverlapHit = [&](const registration::OverlapHit&) { return shutDownFromReport(); };
    const registration::Float3 above{ 0.0f, 0.0f, 5.0f };
    const registration::Float3 down{ 0.0f, 0.0f, -1.0f };
    const registration::Float3 box{ 0.0f, 0.0f, 0.49f };
    const registration::Float3 halfExtent{ 0.1f, 0.1f, 0.1f };
    const registration::Float4 rotation{ 0.0f, 0.0f, 0.0f, 1.0f };

    SUBCASE("raycastAll")
    {
        queries.raycastAll(above, down, 10.0f, onRaycastHit, false);
    }
    SUBCASE("sweepSphereAll")
    {
        queries.sweepSphereAll(0.1f, above, down, 10.0f, onSweepHit, false);
    }
    SUBCASE("sweepBoxAll")
    {
        queries.sweepBoxAll(halfExtent, above, rotation, down, 10.0f, onSweepHit, false);
    }
    SUBCASE("overlapSphere")
    {
        queries.overlapSphere(0.1f, box, onOverlapHit);
    }
    SUBCASE("overlapBox")
    {
        queries.overlapBox(halfExtent, box, rotation, onOverlapHit);
    }
    REQUIRE(reports == 1);
    CHECK_FALSE(initializedWhileInProgress);
}

TEST_CASE("PhysX scene query hits identify their collision shape, rigid body, and material")
{
    constexpr std::string_view scene = R"(#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "World"
{
    def PhysicsScene "PhysicsScene"
    {
        vector3f physics:gravityDirection = (0, 0, -1)
        float physics:gravityMagnitude = 9.81
    }
    def Material "Surface" (
        prepend apiSchemas = ["PhysicsMaterialAPI"]
    )
    {
        float physics:staticFriction = 0.6
        float physics:dynamicFriction = 0.5
    }
    def Xform "Body" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
        def Cube "Collider" (
            prepend apiSchemas = ["PhysicsCollisionAPI", "MaterialBindingAPI"]
        )
        {
            double size = 1
            rel material:binding:physics = </World/Surface> (
                bindMaterialAs = "weakerThanDescendants"
            )
        }
    }
    def Cube "Ground" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {
        double size = 1
        double3 xformOp:translate = (0, 0, -2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
)";
    // Callbacks below query again and close the stage; under the scene-query lock those calls would deadlock.
    const Watchdog watchdog(std::chrono::seconds(120), "The scene-query identity test");
    std::unique_ptr<ovstage_instance_t, decltype(&ovstage_destroy_instance)> stage(nullptr, ovstage_destroy_instance);
    ShutdownGuard shutdownGuard;
    const auto tables = activateAndTakeTables();
    stage.reset(populate(scene, false));
    REQUIRE(tables->simulationFunctions.initialize(stage.get(), "1"));
    tables->simulationFunctions.simulate(1.0f / 60.0f, 0.0f);

    constexpr auto pathView = [](std::string_view path) { return ovx_string_t{ path.data(), path.size() }; };
    constexpr std::array paths{ pathView("/World/Body/Collider"), pathView("/World/Body"), pathView("/World/Surface"),
                                pathView("/World/Ground") };
    std::array<ovx_primpath_t, paths.size()> tokens{};
    REQUIRE(path_dictionary_create_paths_from_strings(
                ovstage_get_path_dictionary(stage.get()), paths.data(), paths.size(), tokens.data())
                .status == OVX_API_SUCCESS);
    const auto checkObject = [&](const registration::SceneQueryHitObject& hit)
    {
        CHECK(hit.collision.path == tokens[0].raw_id);
        CHECK(hit.rigidBody.path == tokens[1].raw_id);
    };
    const auto checkLocation = [&](const registration::SceneQueryHitLocation& hit)
    {
        checkObject(hit);
        CHECK(hit.material.path == tokens[2].raw_id);
        CHECK(hit.distance > 0.0f);
    };
    const registration::Float3 above{ 0.0f, 0.0f, 5.0f };
    const registration::Float3 center{ 0.0f, 0.0f, 0.0f };
    const registration::Float3 down{ 0.0f, 0.0f, -1.0f };
    const registration::Float3 halfExtent{ 0.1f, 0.1f, 0.1f };
    const registration::Float4 rotation{ 0.0f, 0.0f, 0.0f, 1.0f };
    const auto& queries = tables->sceneQueryFunctions;

    registration::RaycastHit raycastHit{};
    REQUIRE(queries.raycastClosest(above, down, 10.0f, raycastHit, false));
    checkLocation(raycastHit);

    const registration::Float3 belowBody{ 0.0f, 0.0f, -1.0f };
    REQUIRE(queries.raycastClosest(belowBody, down, 10.0f, raycastHit, false));
    CHECK(raycastHit.collision.path == tokens[3].raw_id);
    CHECK(raycastHit.rigidBody.path == tokens[3].raw_id);
    // Ground binds no material, so its material slot is empty even though the slot before it is named.
    CHECK(raycastHit.material.path == 0);

    std::vector<uint64_t> reportedPaths;
    queries.raycastAll(
        above, down, 10.0f,
        [&](const registration::RaycastHit& hit)
        {
            reportedPaths.push_back(hit.collision.path);
            if (hit.collision.path == tokens[0].raw_id)
            {
                checkLocation(hit);
            }
            else if (hit.collision.path == tokens[3].raw_id)
            {
                CHECK(hit.rigidBody.path == tokens[3].raw_id);
                CHECK(hit.material.path == 0);
            }
            // A nested query may replace the native hit buffer before the next callback.
            registration::RaycastHit nestedHit{};
            CHECK(queries.raycastClosest(above, down, 10.0f, nestedHit, false));
            CHECK(nestedHit.collision.path == tokens[0].raw_id);
            return true;
        },
        false);
    std::sort(reportedPaths.begin(), reportedPaths.end());
    auto expectedPaths = std::vector<uint64_t>{ tokens[0].raw_id, tokens[3].raw_id };
    std::sort(expectedPaths.begin(), expectedPaths.end());
    CHECK(reportedPaths == expectedPaths);

    registration::SweepHit sweepHit{};
    REQUIRE(queries.sweepSphereClosest(0.1f, above, down, 10.0f, sweepHit, false));
    checkLocation(sweepHit);
    REQUIRE(queries.sweepBoxClosest(halfExtent, above, rotation, down, 10.0f, sweepHit, false));
    checkLocation(sweepHit);

    const auto reportOverlap = [&](const registration::OverlapHit& hit)
    {
        checkObject(hit);
        return false;
    };
    CHECK(queries.overlapSphere(0.1f, center, reportOverlap) == 1);
    CHECK(queries.overlapBox(halfExtent, center, rotation, reportOverlap) == 1);

    reportedPaths.clear();
    queries.raycastAll(
        above, down, 10.0f,
        [&](const registration::RaycastHit& hit)
        {
            if (reportedPaths.empty())
            {
                CHECK(tables->simulationFunctions.close());
            }
            reportedPaths.push_back(hit.collision.path);
            return true;
        },
        false);
    std::sort(reportedPaths.begin(), reportedPaths.end());
    CHECK(reportedPaths == expectedPaths);
}
