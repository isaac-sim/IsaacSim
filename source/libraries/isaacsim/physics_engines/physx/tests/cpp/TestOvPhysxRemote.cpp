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

// The Physics participant run by a process that joins a simulation another process hosts, against its own copy of the
// stage, compared with the same participant in the host's process.

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovphysx/ovphysx_population.h>

#include <IsaacSimTest.hpp>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{

using namespace std::chrono_literals;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace local = isaacsim::context::local;
namespace manager = isaacsim::physics::manager;
namespace remote = isaacsim::context::remote;
namespace runtime = isaacsim::simulation;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace ovstage = isaacsim::usd::ovstage;

constexpr char g_kFallingCube[] =
    ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Parent"
{
    double3 xformOp:translate = (1, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 1
        vector3f physics:angularVelocity = (0, 90, 30)
        double3 xformOp:translate = (0, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Xform "Marker"
        {
            double3 xformOp:translate = (0, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
}
)usda";

/** @brief A body under a translated parent that tumbles as it falls, and a prim under the body. */
const std::vector<std::string> g_kWatched{ "/Parent/Cube", "/Parent/Cube/Marker" };

/**
 * @brief The world matrices of the watched prims that the host reads after each of five 100 ms steps.
 * @param[out] hostWrite When set, a host view at position 2 has a helper thread write the body's velocity through the
 * host's context during its first activation, a call outside an activation during the run, and this receives the
 * write's outcome.
 */
std::vector<std::vector<double>> fall(bool joined,
                                      bool joinedImportsFirst = false,
                                      std::optional<interfaces::Result<void>>* hostWrite = nullptr)
{
    REQUIRE(isaacsim::physics_engines::physx::activate());
    const auto hostStage = ovstage::importStageFromString(g_kFallingCube);
    REQUIRE(hostStage >= 0);
    std::vector<std::vector<double>> matrices;
    {
        auto host = runtime::makeSimulation(hostStage).getValue();
        REQUIRE(host->create());
        std::shared_ptr<local::LocalContext> hostContext;
        std::shared_ptr<transport::GrpcListener> listener;
        std::unique_ptr<server::SimulationServer> grpcServer;
        std::shared_ptr<remote::RemoteContext> context;
        std::shared_ptr<runtime::Simulation> other;
        int64_t joinStage = -1;
        auto physics = manager::makePhysics({ "physx", { 60, 1 } });
        REQUIRE(physics);
        if (joined)
        {
            // The host serves physics, with an initialization activation so its initial state precedes time zero.
            REQUIRE(host->attachParticipant("physics", false, 1, {}, true));
            listener = transport::GrpcListener::create({}).getValue();
            server::SimulationServerConfig config;
            config.simulationId = "sim";
            config.listeners = { listener };
            config.bindParticipant = runtime::makeEndpointBinder(host, interfaces::RationalRate{ 60, 1 }).getValue();
            // The host's context over its stage serves the joined context's table reads.
            hostContext = local::makeLocalContext(hostStage, isaacsim::context::usd::Backend::eOvStage).getValue();
            auto started = server::SimulationServer::start(host, hostContext, config);
            REQUIRE(started);
            grpcServer = std::move(started.getValue());
            // The physics process opens the same scene, and its context joins.
            if (joinedImportsFirst)
            {
                // The joining process imports before the engine registers its population, as a process that opens
                // the scene before it loads the engine does.
                REQUIRE(ovstage::unregisterPopulation("physx"));
            }
            joinStage = ovstage::importStageFromString(g_kFallingCube);
            if (joinedImportsFirst)
            {
                ovstage::registerPopulation("physx", ovphysx_get_physics_population_desc(), 1);
                REQUIRE(ovstage::getAppliedPopulations(joinStage).empty());
            }
            REQUIRE(joinStage >= 0);
            remote::RemoteContextConfig settings;
            settings.connection =
                transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(listener->getPort()) }).getValue();
            settings.simulationId = "sim";
            settings.pollInterval = 50ms;
            context =
                remote::makeRemoteContext(settings, joinStage, isaacsim::context::usd::Backend::eOvStage).getValue();
            other = context->getSimulation();
            REQUIRE(other->create());
            REQUIRE(other->attachParticipant("physics", physics.getValue(), 1));
        }
        else
        {
            REQUIRE(host->attachParticipant("physics", physics.getValue(), 1));
        }
        std::shared_ptr<runtime::SimulationView> probe;
        std::thread probing;
        if (hostWrite)
        {
            REQUIRE(host->attachParticipant("probe", false, 2));
            probe =
                host->bindView(interfaces::SimulationViewContext{ "probe", interfaces::RationalRate{ 60, 1 } }).getValue();
            const auto writer =
                hostContext ? hostContext :
                              local::makeLocalContext(hostStage, isaacsim::context::usd::Backend::eOvStage).getValue();
            probing = std::thread(
                [probe, writer, hostWrite]
                {
                    for (auto stepped = probe->step(); stepped && stepped.getValue(); stepped = probe->step())
                    {
                        if (!*hostWrite)
                        {
                            const interfaces::Query cube(std::vector<std::string>{ "/Parent/Cube" });
                            const array::Array velocity(std::vector<float>{ 5.f, 0.f, 0.f });
                            hostWrite->emplace(std::async(std::launch::async,
                                                          [&] {
                                                              return writer->write(cube, "physics:velocity",
                                                                                   interfaces::Values(velocity.reshape(
                                                                                       array::Shape({ 1, 3 }))));
                                                          })
                                                   .get());
                        }
                    }
                });
        }
        // A failed check below leaves the scope early: the host's run stops, so the probe's thread ends, and is joined.
        const std::shared_ptr<void> joinProbe(nullptr,
                                              [&](void*)
                                              {
                                                  if (probing.joinable())
                                                  {
                                                      host->stop();
                                                      probing.join();
                                                  }
                                              });
        // The host reads what its simulation published through a context over its stage.
        const auto reader = local::makeLocalContext(hostStage, isaacsim::context::usd::Backend::eOvStage).getValue();
        for (interfaces::Timestamp target = 100'000'000; target <= 500'000'000; target += 100'000'000)
        {
            auto stepped = host->stepTo(target);
            REQUIRE_MESSAGE(stepped, (stepped ? std::string() : stepped.getError().message));
            auto values = reader->read(g_kWatched, "omni:fabric:worldMatrix", host->getCurrentTime());
            REQUIRE_MESSAGE(values, (values ? std::string() : values.getError().message));
            const auto& data = std::get<array::Array>(values.getValue().getStorage());
            matrices.push_back(data.reshape({ static_cast<int64_t>(data.size()) })
                                   .toDtype(array::Dtype::Float64())
                                   .get<std::vector<double>>());
        }
        if (joinStage >= 0)
        {
            // The joined start populated the stage for its engine before the engine initialized.
            CHECK(ovstage::getAppliedPopulations(joinStage) == std::vector<std::string>{ "physx" });
        }
        host->stop();
        if (probing.joinable())
        {
            probing.join();
        }
        probe.reset();
        if (other)
        {
            CHECK(other->wait());
            REQUIRE(other->close());
            other.reset();
            context.reset();
        }
        grpcServer.reset();
        REQUIRE(host->close());
        host.reset();
        hostContext.reset();
        if (joinStage >= 0)
        {
            ovstage::closeStage(joinStage);
        }
    }
    ovstage::closeStage(hostStage);
    isaacsim::physics_engines::physx::shutdown();
    return matrices;
}

} // namespace

TEST_SUITE("OVPhysX Physics participant in another process")
{
    TEST_CASE("physics run by a joining process moves bodies as it would in the host's process")
    {
        const auto local = fall(false);
        const auto joined = fall(true);
        REQUIRE_EQ(local.size(), 5u);
        REQUIRE_EQ(local.back().size(), 32u);
        // The body falls under gravity, rotates, and its child follows; the host derives both world matrices.
        CHECK(local.back()[14] == doctest::Approx(2.0 - 0.5 * 9.81 * 0.5 * 0.5).epsilon(0.08));
        CHECK(local.back()[0] != doctest::Approx(1.0));
        CHECK(local.back()[16 + 14] != doctest::Approx(local.back()[14] + 0.5));
        CHECK_EQ(joined, local);
    }

    TEST_CASE("an engine write through the host's context during a run is refused when physics joined from elsewhere")
    {
        // The host's process attaches no physics to its stage, so its context does not write engine data during a
        // run, as without the engine.
        std::optional<interfaces::Result<void>> written;
        static_cast<void>(fall(true, false, &written));
        REQUIRE(written.has_value());
        REQUIRE_FALSE(written->hasValue());
        CHECK(isaacsim::common::interfaces::details::isSimulationRunning(written->getError()));
    }

    TEST_CASE("a joining process populates a stage imported before its engine registered")
    {
        const auto local = fall(false);
        const auto joined = fall(true, /*joinedImportsFirst=*/true);
        REQUIRE_EQ(joined.size(), 5u);
        CHECK_EQ(joined, local);
    }
}
