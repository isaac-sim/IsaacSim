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

#include <doctest/doctest.h>
#include <isaacsim/physics/manager/PhysicsEvent.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

using namespace isaacsim::physics::manager;
using namespace isaacsim::physics::registration;

namespace
{

constexpr int g_kWorkers = 6;
constexpr int g_kIterations = 2000;

/** @brief Counts the step subscriptions a stub engine accepted and released, from any thread. */
struct StepSubscriptions
{
    std::atomic<uint64_t> nextId{ 1 };
    std::atomic<int> subscribed{ 0 };
    std::atomic<int> unsubscribed{ 0 };
};

StepSubscriptions g_steps;

/** @brief Registers an inactive engine that accepts step subscriptions, so step callbacks get identifiers. */
SimulationId registerStepEngine()
{
    SimulationBackend backend;
    backend.simulationFunctions.subscribePhysicsOnStepEvents = [](bool, int, OnPhysicsStepEventFunction)
    {
        g_steps.subscribed.fetch_add(1);
        return SubscriptionId(g_steps.nextId.fetch_add(1));
    };
    backend.simulationFunctions.unsubscribePhysicsOnStepEvents = [](SubscriptionId)
    { g_steps.unsubscribed.fetch_add(1); };
    return registerSimulation(backend, "CallbackStressEngine");
}

/** @brief Keeps the step engine registered for a test case, also when a check fails. */
struct StepEngine
{
    StepEngine(const StepEngine&) = delete;
    StepEngine& operator=(const StepEngine&) = delete;
    StepEngine() : id(registerStepEngine())
    {
    }
    ~StepEngine()
    {
        unregisterSimulation(id);
    }
    const SimulationId id;
};

/**
 * @brief Runs a cleanup when a test case leaves its scope, also through a failed REQUIRE, so that no callback left in
 * the singleton outlives the locals it captured.
 */
class OnExit
{
public:
    explicit OnExit(std::function<void()> cleanup) : m_cleanup(std::move(cleanup))
    {
    }
    OnExit(const OnExit&) = delete;
    OnExit& operator=(const OnExit&) = delete;
    ~OnExit()
    {
        m_cleanup();
    }

private:
    std::function<void()> m_cleanup;
};

/** @brief Triggers lifecycle events until @p stop is set; invalidate() succeeds while no engine is active. */
std::thread startDispatcher(const std::atomic<bool>& stop, std::atomic<int>& failures)
{
    return std::thread(
        [&stop, &failures]
        {
            while (!stop.load())
            {
                if (!PhysicsManager::getInstance().invalidate())
                {
                    failures.fetch_add(1);
                }
            }
        });
}

} // namespace

//=============================================================================
// TEST: callbacks registered and deregistered on several threads while another
// thread triggers lifecycle events are each deregistered once and never run
// after the threads finish.
//=============================================================================
TEST_CASE("PhysicsManager callbacks survive concurrent registration, deregistration and dispatch")
{
    g_steps.subscribed = 0;
    g_steps.unsubscribed = 0;
    const StepEngine engine;
    REQUIRE(engine.id != g_kInvalidSimulationId);
    auto& manager = PhysicsManager::getInstance();

    std::atomic<bool> stop{ false };
    std::atomic<bool> threadsDone{ false };
    std::atomic<int> failures{ 0 };
    std::atomic<int> lateCalls{ 0 };
    std::atomic<int> removedInDispatch{ 0 };
    const auto onEvent = [&threadsDone, &lateCalls](const SimulationEventPayload&)
    {
        if (threadsDone.load())
        {
            lateCalls.fetch_add(1);
        }
    };
    // Registers a callback that deregisters itself and one other callback from inside the dispatch.
    const auto registerSelfRemoving = [&manager, &removedInDispatch]
    {
        const auto ids = std::make_shared<std::array<std::atomic<size_t>, 2>>();
        (*ids)[1] = manager.registerCallback([](const SimulationEventPayload&) {}, PhysicsEvent::ePhysicsInvalidated);
        (*ids)[0] = manager.registerCallback(
            [ids, &removedInDispatch](const SimulationEventPayload&)
            {
                for (auto& id : *ids)
                {
                    if (PhysicsManager::getInstance().deregisterCallback(id.exchange(0)))
                    {
                        removedInDispatch.fetch_add(1);
                    }
                }
            },
            PhysicsEvent::ePhysicsInvalidated, -1);
        return ids;
    };

    std::thread dispatcher = startDispatcher(stop, failures);
    std::thread selfRemover(
        [&]
        {
            while (!stop.load())
            {
                // Removes whatever the dispatch did not.
                // Kept, as the dispatch may release the callback that also owns the identifiers.
                const auto ids = registerSelfRemoving();
                for (auto& id : *ids)
                {
                    manager.deregisterCallback(id.exchange(0));
                }
            }
        });

    std::vector<std::thread> workers;
    for (int worker = 0; worker < g_kWorkers; ++worker)
    {
        workers.emplace_back(
            [&, worker]
            {
                for (int iteration = 0; iteration < g_kIterations; ++iteration)
                {
                    const PhysicsEvent lifecycle = (iteration + worker) % 2 ? PhysicsEvent::ePhysicsInvalidated :
                                                                              PhysicsEvent::ePhysicsInitialized;
                    const PhysicsEvent step =
                        iteration % 2 ? PhysicsEvent::ePhysicsPreStep : PhysicsEvent::ePhysicsPostStep;
                    const size_t lifecycleId = manager.registerCallback(onEvent, lifecycle, iteration % 3);
                    const size_t stepId = manager.registerCallback(onEvent, step);
                    if (lifecycleId == 0 || stepId == 0 || lifecycleId == stepId)
                    {
                        failures.fetch_add(1);
                    }
                    if (!manager.deregisterCallback(lifecycleId) || !manager.deregisterCallback(stepId) ||
                        manager.deregisterCallback(lifecycleId))
                    {
                        failures.fetch_add(1);
                    }
                }
            });
    }
    for (auto& worker : workers)
    {
        worker.join();
    }
    stop = true;
    dispatcher.join();
    selfRemover.join();
    // A dispatch running when a callback was deregistered may still call it; none runs once the threads are done.
    threadsDone = true;

    removedInDispatch = 0;
    const auto ids = registerSelfRemoving();
    const OnExit removeLeft(
        [&manager, &ids]
        {
            for (auto& id : *ids)
            {
                manager.deregisterCallback(id.exchange(0));
            }
        });
    REQUIRE(manager.invalidate());
    CHECK(removedInDispatch.load() == 2);
    CHECK(failures.load() == 0);
    CHECK(lateCalls.load() == 0);
    CHECK(g_steps.subscribed.load() == g_kWorkers * g_kIterations);
    CHECK(g_steps.unsubscribed.load() == g_steps.subscribed.load());
}

//=============================================================================
// TEST: deregisterAllCallbacks() racing with registration, deregistration and
// dispatch leaves no callback registered once it runs last.
//=============================================================================
TEST_CASE("PhysicsManager deregisterAllCallbacks races with registration and dispatch")
{
    g_steps.subscribed = 0;
    g_steps.unsubscribed = 0;
    const StepEngine engine;
    REQUIRE(engine.id != g_kInvalidSimulationId);
    auto& manager = PhysicsManager::getInstance();

    std::atomic<bool> stop{ false };
    std::atomic<int> failures{ 0 };
    std::atomic<bool> cleared{ false };
    std::atomic<int> lateCalls{ 0 };
    const auto onEvent = [&cleared, &lateCalls](const SimulationEventPayload&)
    {
        if (cleared.load())
        {
            lateCalls.fetch_add(1);
        }
    };

    // Removes what the workers leave, also when a check below fails before deregisterAllCallbacks() runs.
    const OnExit clearLeft([&manager] { manager.deregisterAllCallbacks(); });

    std::thread dispatcher = startDispatcher(stop, failures);
    std::thread clearer(
        [&]
        {
            while (!stop.load())
            {
                manager.deregisterAllCallbacks();
            }
        });
    std::vector<std::thread> workers;
    for (int worker = 0; worker < g_kWorkers; ++worker)
    {
        workers.emplace_back(
            [&]
            {
                for (int iteration = 0; iteration < g_kIterations; ++iteration)
                {
                    const size_t lifecycleId = manager.registerCallback(onEvent, PhysicsEvent::ePhysicsInvalidated);
                    const size_t stepId = manager.registerCallback(onEvent, PhysicsEvent::ePhysicsPreStep);
                    // Either call may find its callback already removed by deregisterAllCallbacks().
                    manager.deregisterCallback(lifecycleId);
                    manager.deregisterCallback(stepId);
                    // Leave some registered for deregisterAllCallbacks() to remove.
                    manager.registerCallback(onEvent, PhysicsEvent::ePhysicsInvalidated);
                    manager.registerCallback(onEvent, PhysicsEvent::ePhysicsPostStep);
                }
            });
    }
    for (auto& worker : workers)
    {
        worker.join();
    }
    stop = true;
    dispatcher.join();
    clearer.join();

    // The clearer may have removed every callback the workers left, so leave one of each kind here too.
    const size_t lifecycleId = manager.registerCallback(onEvent, PhysicsEvent::ePhysicsInvalidated);
    const size_t stepId = manager.registerCallback(onEvent, PhysicsEvent::ePhysicsPreStep);
    REQUIRE(lifecycleId != 0);
    REQUIRE(stepId != 0);
    manager.deregisterAllCallbacks();
    cleared = true;
    REQUIRE(manager.invalidate());
    CHECK_FALSE(manager.deregisterCallback(lifecycleId));
    CHECK_FALSE(manager.deregisterCallback(stepId));
    CHECK(failures.load() == 0);
    CHECK(lateCalls.load() == 0);
    CHECK(g_steps.unsubscribed.load() == g_steps.subscribed.load());
}

//=============================================================================
// TEST: each lifecycle dispatch invokes its own copy of a callback, so state a
// callback keeps does not carry over from one dispatch to the next.
//=============================================================================
TEST_CASE("PhysicsManager lifecycle dispatches each invoke their own copy of a callback")
{
    auto& manager = PhysicsManager::getInstance();
    std::vector<int> calls;
    const size_t callbackId = manager.registerCallback([&calls, count = 0](const SimulationEventPayload&) mutable
                                                       { calls.push_back(++count); },
                                                       PhysicsEvent::ePhysicsInvalidated);
    const OnExit deregister([&manager, callbackId] { manager.deregisterCallback(callbackId); });
    REQUIRE(callbackId != 0);
    REQUIRE(manager.invalidate());
    REQUIRE(manager.invalidate());
    CHECK(manager.deregisterCallback(callbackId));
    CHECK_EQ(calls, std::vector<int>{ 1, 1 });
}
