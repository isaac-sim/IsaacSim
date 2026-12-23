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

// A Python subscriber reaches the engine as a callable whose copy, call and destruction take the interpreter lock, and
// a Python thread subscribes while it holds that lock. These tests model the interpreter lock with a timed mutex and
// check that the engine never copies, calls or destroys a subscriber while it holds the lock that subscribing takes.

#include "ovstage/ovstage.h"
#include "ovstage/ovstage_population.h"

#include <doctest/doctest.h>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsSimulation.hpp>
#include <isaacsim/physics/registration/simulator/ContactEvent.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <ovphysx/ovphysx_population.h>
#include <ovstage/ovstage_types.h>
#include <ovx/string_types.h>

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <string>
#include <utility>

namespace
{

namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;
namespace physx = isaacsim::physics_engines::physx;

/// Bounds every hand-off between the threads of a test, so a regression fails instead of hanging.
constexpr auto g_kHandOffBound = std::chrono::seconds(10);

/// How long a copy or destruction waits for the interpreter lock before it reports the deadlock.
constexpr auto g_kInterpreterLockBound = std::chrono::seconds(2);

/**
 * Stands in for the Python interpreter lock. Once armed, the next copy, call or destruction of a subscriber starts a
 * thread that takes the lock and subscribes, as a Python thread does, and then waits, bounded, for the lock, as
 * nanobind does before it changes a Python object's reference count.
 */
struct InterpreterLock
{
    std::timed_mutex mutex;
    std::atomic<bool> armed{ false };
    std::atomic<bool> reached{ false };
    std::atomic<bool> deadlocked{ false };
    std::atomic<int> calls{ 0 };
    bool contactSubscriber = false;
    registration::SubscriptionId contenderSubscription{ registration::g_kInvalidSubscriptionId };
    std::future<void> contender;

    void takeInterpreterLock()
    {
        if (!armed.exchange(false))
        {
            return;
        }
        reached = true;
        std::promise<void> holding;
        std::future<void> held = holding.get_future();
        contender = std::async(
            std::launch::async,
            [this, holding = std::move(holding)]() mutable
            {
                std::lock_guard<std::timed_mutex> lock(mutex);
                holding.set_value();
                contenderSubscription =
                    contactSubscriber ?
                        manager::subscribePhysicsContactReportEvents(
                            [](const registration::ContactEventHeaderVector&, const registration::ContactDataVector&,
                               const registration::FrictionAnchorsDataVector&) {}) :
                        manager::subscribePhysicsOnStepEvents(
                            true, 0, [](float, const registration::PhysicsStepContext&) {});
            });
        if (held.wait_for(g_kHandOffBound) != std::future_status::ready || !mutex.try_lock_for(g_kInterpreterLockBound))
        {
            deadlocked = true;
            return;
        }
        mutex.unlock();
    }

    /// Waits, bounded, for the subscribing thread; true if it finished or never started.
    bool contenderFinished()
    {
        if (!contender.valid())
        {
            return true;
        }
        if (contender.wait_for(g_kHandOffBound) != std::future_status::ready)
        {
            return false;
        }
        contender.get();
        return true;
    }
};

/// A subscriber whose copy, call and destruction take the interpreter lock, like nanobind's wrapper of a Python
/// callable.
class PythonLikeSubscriber
{
public:
    explicit PythonLikeSubscriber(InterpreterLock* interpreterLock) : m_interpreterLock(interpreterLock)
    {
    }

    PythonLikeSubscriber(const PythonLikeSubscriber& other) : m_interpreterLock(other.m_interpreterLock)
    {
        m_interpreterLock->takeInterpreterLock();
    }

    PythonLikeSubscriber(PythonLikeSubscriber&& other) noexcept
        : m_interpreterLock(std::exchange(other.m_interpreterLock, nullptr))
    {
    }

    PythonLikeSubscriber& operator=(const PythonLikeSubscriber&) = delete;
    PythonLikeSubscriber& operator=(PythonLikeSubscriber&&) = delete;

    ~PythonLikeSubscriber()
    {
        if (m_interpreterLock)
        {
            m_interpreterLock->takeInterpreterLock();
        }
    }

    void operator()(float, const registration::PhysicsStepContext&) const
    {
        m_interpreterLock->takeInterpreterLock();
        ++m_interpreterLock->calls;
    }

    void operator()(const registration::ContactEventHeaderVector&,
                    const registration::ContactDataVector&,
                    const registration::FrictionAnchorsDataVector&) const
    {
        m_interpreterLock->takeInterpreterLock();
        ++m_interpreterLock->calls;
    }

private:
    InterpreterLock* m_interpreterLock;
};

/// Populates an ovstage from a bundled scene.
ovstage_instance_t* populate(const std::string& path)
{
    ovstage_instance_desc_t description{};
    description.name = "ovphysx-subscribers-test";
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

    ovx_string_t file{ path.c_str(), path.size() };
    const ovstage_population_enqueue_result_t enqueued =
        ovstage_population_open_usd_from_file_with_desc(stage, file, 1, 0.0, ovphysx_get_physics_population_desc(), 1);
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

/// Steps the contact scene through the physics manager on a CPU simulation; the destructor undoes the setup.
struct Simulation
{
    Simulation() = default;

    void start()
    {
        REQUIRE(physx::activate());
        stage = populate("ContactBox.usda");
        auto& physicsManager = manager::PhysicsManager::getInstance();
        physicsManager.setup(1.0f / 60.0f);
        REQUIRE(physicsManager.initialize(stage, 0));
    }

    ~Simulation()
    {
        auto& physicsManager = manager::PhysicsManager::getInstance();
        if (physicsManager.isInitialized())
        {
            static_cast<void>(physicsManager.invalidate());
        }
        physx::shutdown();
        if (stage)
        {
            ovstage_destroy_instance(stage);
        }
    }

    Simulation(const Simulation&) = delete;
    Simulation& operator=(const Simulation&) = delete;

    ovstage_instance_t* stage = nullptr;
};

} // namespace

TEST_CASE("ovphysx never copies, calls or destroys a subscriber under the lock that subscribing takes")
{
    // Declared first, so that it outlives the simulation's teardown after a failed check.
    InterpreterLock interpreterLock;
    Simulation simulation;
    simulation.start();
    auto& physicsManager = manager::PhysicsManager::getInstance();

    const auto finish = [&](registration::SubscriptionId subscription)
    {
        interpreterLock.armed = false;
        REQUIRE(interpreterLock.contenderFinished());
        CHECK_FALSE(interpreterLock.deadlocked.load());
        if (interpreterLock.contactSubscriber)
        {
            manager::unsubscribePhysicsContactReportEvents(subscription);
            manager::unsubscribePhysicsContactReportEvents(interpreterLock.contenderSubscription);
        }
        else
        {
            manager::unsubscribePhysicsOnStepEvents(subscription);
            manager::unsubscribePhysicsOnStepEvents(interpreterLock.contenderSubscription);
        }
    };

    const auto dispatchStep = [&](bool preStep)
    {
        const registration::SubscriptionId subscription =
            manager::subscribePhysicsOnStepEvents(preStep, 0, PythonLikeSubscriber(&interpreterLock));
        REQUIRE(subscription != registration::g_kInvalidSubscriptionId);
        interpreterLock.armed = true;
        physicsManager.step();
        CHECK(interpreterLock.calls.load() == 1);
        finish(subscription);
    };

    SUBCASE("while it dispatches a pre-step event")
    {
        dispatchStep(true);
    }

    SUBCASE("while it dispatches a post-step event")
    {
        dispatchStep(false);
    }

    SUBCASE("while it dispatches a contact report")
    {
        interpreterLock.contactSubscriber = true;
        const registration::SubscriptionId subscription =
            manager::subscribePhysicsContactReportEvents(PythonLikeSubscriber(&interpreterLock));
        REQUIRE(subscription != registration::g_kInvalidSubscriptionId);
        interpreterLock.armed = true;
        physicsManager.step();
        CHECK(interpreterLock.calls.load() == 1);
        finish(subscription);
    }

    SUBCASE("while it removes a step subscriber")
    {
        const registration::SubscriptionId subscription =
            manager::subscribePhysicsOnStepEvents(true, 0, PythonLikeSubscriber(&interpreterLock));
        REQUIRE(subscription != registration::g_kInvalidSubscriptionId);
        interpreterLock.armed = true;
        manager::unsubscribePhysicsOnStepEvents(subscription);
        CHECK(interpreterLock.reached.load());
        finish(registration::g_kInvalidSubscriptionId);
    }

    SUBCASE("while it removes a contact subscriber")
    {
        interpreterLock.contactSubscriber = true;
        const registration::SubscriptionId subscription =
            manager::subscribePhysicsContactReportEvents(PythonLikeSubscriber(&interpreterLock));
        REQUIRE(subscription != registration::g_kInvalidSubscriptionId);
        interpreterLock.armed = true;
        manager::unsubscribePhysicsContactReportEvents(subscription);
        CHECK(interpreterLock.reached.load());
        finish(registration::g_kInvalidSubscriptionId);
    }
}
