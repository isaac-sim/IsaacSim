// SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#    include <process.h>
#else
#    include <unistd.h>
#endif


using namespace isaacsim::physics::registration;

//-----------------------------------------------------------------------------
// Simulation Registry Tests
TEST_CASE("Simulation Registry Tests")
{

    SUBCASE("Create a new simulation")
    {
        SimulationBackend simulation;
        const std::string simulationName = "TestSimulation";

        SimulationId simulationId = registerSimulation(simulation, simulationName);
        REQUIRE(simulationId != g_kInvalidSimulationId);

        // Test getting simulation name
        REQUIRE(getSimulationName(simulationId) == simulationName);

        unregisterSimulation(simulationId);
    }

    SUBCASE("Register and unregister simulation")
    {
        SimulationBackend simulation;
        const std::string simulationName = "TestSimulation";

        // Test registration
        SimulationId simulationId = registerSimulation(simulation, simulationName);
        REQUIRE(simulationId != g_kInvalidSimulationId);

        // Test getting simulation by ID
        const SimulationBackend* retrievedSimulation = getSimulation(simulationId);
        REQUIRE(retrievedSimulation != nullptr);

        // Test getting simulation name
        REQUIRE(getSimulationName(simulationId) == simulationName);

        // Test unregistration
        unregisterSimulation(simulationId);
        const SimulationBackend* afterUnregister = getSimulation(simulationId);
        REQUIRE(afterUnregister == nullptr);
    }

    SUBCASE("Get number of simulations")
    {
        size_t initialCount = getSimulationCount();

        SimulationBackend simulation;
        SimulationId simulationId = registerSimulation(simulation, "CountTest");

        size_t newCount = getSimulationCount();
        REQUIRE(newCount == initialCount + 1);

        unregisterSimulation(simulationId);

        size_t finalCount = getSimulationCount();
        REQUIRE(finalCount == initialCount);
    }

    SUBCASE("Activate and deactivate simulation")
    {
        SimulationBackend simulation;
        SimulationId simulationId = registerSimulation(simulation, "ActivationTest");

        // Simulation should start active
        bool isActive = isSimulationActive(simulationId);
        REQUIRE(isActive == true);

        // Deactivate
        deactivateSimulation(simulationId);
        isActive = isSimulationActive(simulationId);
        REQUIRE(isActive == false);

        // Reactivate
        activateSimulation(simulationId);
        isActive = isSimulationActive(simulationId);
        REQUIRE(isActive == true);

        unregisterSimulation(simulationId);
    }

    SUBCASE("Get simulation IDs")
    {
        // Register multiple simulations
        SimulationId ids[3];
        for (int i = 0; i < 3; i++)
        {
            SimulationBackend simulation;
            ids[i] = registerSimulation(simulation, "Sim" + std::to_string(i));
        }

        const std::vector<SimulationId> allIds = getSimulationIds();
        REQUIRE(allIds.size() == getSimulationCount());
        for (const SimulationId& id : ids)
        {
            REQUIRE(std::find(allIds.begin(), allIds.end(), id) != allIds.end());
        }

        // Clean up
        for (int i = 0; i < 3; i++)
        {
            unregisterSimulation(ids[i]);
        }
    }

    SUBCASE("Unregistered simulations leave the identifier list")
    {
        SimulationBackend simulation;
        const SimulationId simulationId = registerSimulation(simulation, "UnregisterListTest");
        unregisterSimulation(simulationId);

        const std::vector<SimulationId> remainingIds = getSimulationIds();
        REQUIRE(std::find(remainingIds.begin(), remainingIds.end(), simulationId) == remainingIds.end());
    }

    SUBCASE("Invalid simulation operations")
    {
        // Test with invalid ID
        const SimulationBackend* invalidSimulation = getSimulation(g_kInvalidSimulationId);
        REQUIRE(invalidSimulation == nullptr);

        const std::string invalidName = getSimulationName(g_kInvalidSimulationId);
        REQUIRE(invalidName.empty());

        bool invalidActive = isSimulationActive(g_kInvalidSimulationId);
        REQUIRE(invalidActive == false);
    }
}

namespace
{

/** @brief Process identifier, so parallel test processes never share a capture file. */
long currentProcessId()
{
#ifdef _WIN32
    return static_cast<long>(_getpid());
#else
    return static_cast<long>(getpid());
#endif
}

/**
 * @brief Route file logging to a unique temporary file for the guard's lifetime.
 *
 * The logging API has no getter, so the previous file destination cannot be read back. The test
 * binary (testing/cpp/DoctestMain.cpp) never configures one, so disabling file logging is the
 * restore. Only the file path is changed: the backend's default file threshold already admits errors.
 */
class LogFileCapture
{
public:
    LogFileCapture()
        : m_path(std::filesystem::temp_directory_path() /
                 ("isaacsim-simulation-registry-" + std::to_string(currentProcessId()) + "-" +
                  std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".log"))
    {
        isaacsim::common::logging::GlobalLoggingConfiguration capture;
        capture.filePath = m_path.string();
        m_configured = isaacsim::common::logging::configureGlobalLogging(capture) ==
                       isaacsim::common::logging::ConfigureResult::eSuccess;
    }

    LogFileCapture(const LogFileCapture&) = delete;
    LogFileCapture& operator=(const LogFileCapture&) = delete;

    ~LogFileCapture()
    {
        isaacsim::common::logging::GlobalLoggingConfiguration restore;
        restore.filePath = "";
        isaacsim::common::logging::configureGlobalLogging(restore);
        std::error_code ignored;
        std::filesystem::remove(m_path, ignored);
    }

    /** @brief Whether the backend accepted the capture file. */
    bool configured() const
    {
        return m_configured;
    }

    /** @brief Flush pending records and read the capture file. */
    std::string contents() const
    {
        isaacsim::common::logging::flush();
        std::ifstream file(m_path);
        return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    }

private:
    std::filesystem::path m_path;
    bool m_configured = false;
};

} // namespace

TEST_CASE("getSimulationName names itself when the simulation is not found")
{
    const LogFileCapture capture;
    REQUIRE(capture.configured());

    const std::string invalidName = getSimulationName(g_kInvalidSimulationId);
    const std::string contents = capture.contents();

    CHECK(invalidName.empty());
    CHECK(contents.find("SimulationRegistry::getSimulationName: simulation not found") != std::string::npos);
    CHECK(contents.find("SimulationRegistry::getSimulation:") == std::string::npos);
}

namespace
{

/**
 * @brief Runs @p body on a detached thread and reports whether it finished within @p limit, so a deadlock fails a check
 * instead of hanging the binary. The body touches only state it owns, as a thread left hanging runs until the binary
 * exits. A body that deadlocked may leave the process-wide registry locked, so a later test in this binary may hang;
 * that is accepted, as the failed check comes first and ctest --timeout bounds the run.
 */
bool finishesWithin(std::chrono::seconds limit, std::function<void()> body)
{
    auto finished = std::make_shared<std::promise<void>>();
    auto done = finished->get_future();
    std::thread(
        [finished, body = std::move(body)]
        {
            body();
            finished->set_value();
        })
        .detach();
    return done.wait_for(limit) == std::future_status::ready;
}

} // namespace

TEST_CASE("The registry serves readers while other threads register, activate and unregister simulations")
{
    struct Shared
    {
        std::atomic<bool> done{ false };
        std::atomic<size_t> readerIterations{ 0 };
        std::atomic<size_t> deliveries{ 0 };
        bool stableFound = false;
    };
    auto shared = std::make_shared<Shared>();
    REQUIRE(finishesWithin(std::chrono::seconds(120),
                           [shared]
                           {
                               const SimulationId stable =
                                   registerSimulation(SimulationBackend{}, "concurrent-reader-stable");
                               std::vector<std::thread> threads;
                               for (int reader = 0; reader < 4; ++reader)
                               {
                                   threads.emplace_back(
                                       [shared]
                                       {
                                           while (!shared->done.load())
                                           {
                                               for (const SimulationId id : getSimulationIds())
                                               {
                                                   (void)isSimulationActive(id);
                                                   (void)getSimulationName(id);
                                                   (void)getSimulationEntry(id);
                                               }
                                               (void)getSimulationEntries();
                                               (void)getSimulationInfos();
                                               (void)getActiveSimulationId("concurrent-reader-stable");
                                               (void)getSimulationCount();
                                               ++shared->readerIterations;
                                           }
                                       });
                               }
                               // Subscriptions come and go while the writers' events are delivered.
                               threads.emplace_back(
                                   [shared]
                                   {
                                       while (!shared->done.load())
                                       {
                                           unsubscribeSimulationRegistryEvents(subscribeSimulationRegistryEvents(
                                               [shared](SimulationRegistryEventType, const SimulationId&,
                                                        const std::string&) { ++shared->deliveries; }));
                                       }
                                   });
                               std::vector<std::thread> writers;
                               for (int writer = 0; writer < 2; ++writer)
                               {
                                   writers.emplace_back(
                                       [writer]
                                       {
                                           const std::string name = "concurrent-writer-" + std::to_string(writer);
                                           for (int round = 0; round < 500; ++round)
                                           {
                                               const SimulationId id = registerSimulation(SimulationBackend{}, name);
                                               deactivateSimulation(id);
                                               activateSimulation(id);
                                               unregisterSimulation(id);
                                           }
                                       });
                               }
                               for (auto& writer : writers)
                               {
                                   writer.join();
                               }
                               shared->done = true;
                               for (auto& thread : threads)
                               {
                                   thread.join();
                               }
                               shared->stableFound = getActiveSimulationId("concurrent-reader-stable") == stable;
                               unregisterSimulation(stable);
                           }));
    CHECK_GT(shared->readerIterations.load(), 0u);
    CHECK(shared->stableFound);
}

TEST_CASE("Registry event callbacks run without the registry's lock, so they may call the registry")
{
    struct Shared
    {
        std::vector<std::string> seen;
        SubscriptionId subscription = g_kInvalidSubscriptionId;
    };
    auto shared = std::make_shared<Shared>();
    REQUIRE(finishesWithin(
        std::chrono::seconds(30),
        [shared]
        {
            shared->subscription = subscribeSimulationRegistryEvents(
                [shared](SimulationRegistryEventType type, const SimulationId& id, const std::string& name)
                {
                    // Each of these takes the registry's lock, which a callback run under it would wait for forever.
                    shared->seen.push_back(name + ":" + std::to_string(getSimulationCount()) + ":" +
                                           getSimulationName(id));
                    if (type == SimulationRegistryEventType::eSimulationUnregistered)
                    {
                        unsubscribeSimulationRegistryEvents(shared->subscription);
                    }
                });
            const SimulationId id = registerSimulation(SimulationBackend{}, "reentrant");
            deactivateSimulation(id);
            unregisterSimulation(id);
            // Unsubscribed by its own callback, so this event reaches no one.
            unregisterSimulation(registerSimulation(SimulationBackend{}, "after"));
        }));
    REQUIRE_NE(shared->subscription, g_kInvalidSubscriptionId);
    REQUIRE_EQ(shared->seen.size(), 3u);
    CHECK_EQ(shared->seen[0].substr(0, 10), "reentrant:");
    CHECK_EQ(shared->seen[0].substr(shared->seen[0].size() - 10), ":reentrant");
    CHECK_EQ(shared->seen[2].substr(shared->seen[2].size() - 1), ":");
}

TEST_CASE("Registry entries report each simulation in one view and keep its tables alive after it is unregistered")
{
    auto closes = std::make_shared<int>(0);
    SimulationBackend simulation;
    simulation.simulationFunctions.close = [closes]
    {
        ++*closes;
        return true;
    };
    const SimulationId id = registerSimulation(simulation, "entry-simulation");
    deactivateSimulation(id);
    std::vector<SimulationEntry> entries = getSimulationEntries();
    const auto entry = std::find_if(entries.begin(), entries.end(), [&](const SimulationEntry& e) { return e.id == id; });
    REQUIRE(entry != entries.end());
    CHECK_EQ(entry->simulationName, "entry-simulation");
    CHECK_FALSE(entry->isActive);
    REQUIRE(entry->simulation);
    // The lookup by identifier reports the same entry, and nothing for an unknown one.
    const std::optional<SimulationEntry> one = getSimulationEntry(id);
    REQUIRE(one.has_value());
    CHECK_EQ(one->simulationName, "entry-simulation");
    CHECK_EQ(one->simulation, entry->simulation);
    CHECK_FALSE(getSimulationEntry(g_kInvalidSimulationId).has_value());
    // The view without tables reports the same identity and activation.
    const std::vector<SimulationInfo> infos = getSimulationInfos();
    const auto info = std::find_if(infos.begin(), infos.end(), [&](const SimulationInfo& i) { return i.id == id; });
    REQUIRE(info != infos.end());
    CHECK_EQ(info->simulationName, "entry-simulation");
    CHECK_FALSE(info->isActive);
    unregisterSimulation(id);
    // Each result on its own still holds the tables the registry released: the view's entry first, then, with the
    // view released, the single entry.
    CHECK(entry->simulation->simulationFunctions.close());
    CHECK_EQ(*closes, 1);
    entries.clear();
    CHECK(one->simulation->simulationFunctions.close());
    CHECK_EQ(*closes, 2);
    const std::vector<SimulationEntry> after = getSimulationEntries();
    CHECK(std::none_of(after.begin(), after.end(), [&](const SimulationEntry& e) { return e.id == id; }));
}


namespace
{

/** @brief A callback that counts its copies, as copying a Python-backed one takes the interpreter lock. */
struct CountedCallback
{
    static inline std::atomic<int> s_copies{ 0 };

    CountedCallback() = default;
    CountedCallback(const CountedCallback&)
    {
        ++s_copies;
    }
    CountedCallback(CountedCallback&&) noexcept = default;
    CountedCallback& operator=(const CountedCallback&) = delete;
    CountedCallback& operator=(CountedCallback&&) = delete;
    ~CountedCallback() = default;

    void operator()(SimulationRegistryEventType /*type*/, const SimulationId& /*id*/, const std::string& /*name*/) const
    {
    }
};

} // namespace

TEST_CASE("Registry events never copy a subscriber's callback, which the registry's lock could then wait on")
{
    const SubscriptionId subscription = subscribeSimulationRegistryEvents(CountedCallback{});
    REQUIRE_NE(subscription, g_kInvalidSubscriptionId);
    CountedCallback::s_copies = 0;
    const SimulationId id = registerSimulation(SimulationBackend{}, "uncopied-callback");
    deactivateSimulation(id);
    activateSimulation(id);
    unregisterSimulation(id);
    CHECK_EQ(CountedCallback::s_copies.load(), 0);
    unsubscribeSimulationRegistryEvents(subscription);
}

TEST_CASE("Registry events from one thread arrive in the order of its changes, whatever other threads change")
{
    // Callbacks for changes on different threads may run at the same time and in any order; only each thread's own
    // order is promised.
    struct Shared
    {
        std::mutex mutex;
        std::vector<std::pair<std::string, SimulationRegistryEventType>> events;
        std::map<std::string, std::thread::id> writers;
        bool onWritingThread = true;
    };
    auto shared = std::make_shared<Shared>();
    REQUIRE(finishesWithin(
        std::chrono::seconds(60),
        [shared]
        {
            const SubscriptionId subscription = subscribeSimulationRegistryEvents(
                [shared](SimulationRegistryEventType type, const SimulationId& /*id*/, const std::string& name)
                {
                    if (name.rfind("ordered-", 0) == 0)
                    {
                        std::lock_guard<std::mutex> lock(shared->mutex);
                        shared->events.emplace_back(name, type);
                        // Each change's event arrives on the thread that made it.
                        shared->onWritingThread =
                            shared->onWritingThread && shared->writers.at(name) == std::this_thread::get_id();
                    }
                });
            std::vector<std::thread> writers;
            for (int writer = 0; writer < 3; ++writer)
            {
                writers.emplace_back(
                    [shared, writer]
                    {
                        const std::string name = "ordered-" + std::to_string(writer);
                        {
                            std::lock_guard<std::mutex> lock(shared->mutex);
                            shared->writers[name] = std::this_thread::get_id();
                        }
                        for (int round = 0; round < 20; ++round)
                        {
                            const SimulationId id = registerSimulation(SimulationBackend{}, name);
                            deactivateSimulation(id);
                            activateSimulation(id);
                            unregisterSimulation(id);
                        }
                    });
            }
            for (auto& writer : writers)
            {
                writer.join();
            }
            unsubscribeSimulationRegistryEvents(subscription);
        }));
    const std::vector<SimulationRegistryEventType> cycle{ SimulationRegistryEventType::eSimulationRegistered,
                                                          SimulationRegistryEventType::eSimulationDeactivated,
                                                          SimulationRegistryEventType::eSimulationActivated,
                                                          SimulationRegistryEventType::eSimulationUnregistered };
    std::lock_guard<std::mutex> lock(shared->mutex);
    CHECK(shared->onWritingThread);
    for (int writer = 0; writer < 3; ++writer)
    {
        const std::string name = "ordered-" + std::to_string(writer);
        std::vector<SimulationRegistryEventType> own;
        for (const auto& [eventName, type] : shared->events)
        {
            if (eventName == name)
            {
                own.push_back(type);
            }
        }
        CAPTURE(name);
        REQUIRE_EQ(own.size(), cycle.size() * 20);
        for (size_t index = 0; index < own.size(); ++index)
        {
            CHECK_EQ(own[index], cycle[index % cycle.size()]);
        }
    }
}

TEST_CASE("A change a callback makes is delivered within that callback, also beside a subscriber that throws")
{
    struct Shared
    {
        std::vector<std::string> seen;
        bool nestedSeenBeforeReturn = false;
        SimulationId nested = g_kInvalidSimulationId;
    };
    auto shared = std::make_shared<Shared>();
    REQUIRE(finishesWithin(
        std::chrono::seconds(30),
        [shared]
        {
            const SubscriptionId throwing =
                subscribeSimulationRegistryEvents([](SimulationRegistryEventType, const SimulationId&,
                                                     const std::string&) { throw std::runtime_error("throws"); });
            const SubscriptionId recording = subscribeSimulationRegistryEvents(
                [shared](SimulationRegistryEventType type, const SimulationId&, const std::string& name)
                {
                    if (type != SimulationRegistryEventType::eSimulationRegistered)
                    {
                        return;
                    }
                    shared->seen.push_back(name);
                    if (name == "outer")
                    {
                        shared->nested = registerSimulation(SimulationBackend{}, "nested");
                        shared->nestedSeenBeforeReturn =
                            std::find(shared->seen.begin(), shared->seen.end(), "nested") != shared->seen.end();
                    }
                });
            const SimulationId outer = registerSimulation(SimulationBackend{}, "outer");
            unsubscribeSimulationRegistryEvents(throwing);
            unsubscribeSimulationRegistryEvents(recording);
            unregisterSimulation(shared->nested);
            unregisterSimulation(outer);
        }));
    CHECK(shared->nestedSeenBeforeReturn);
    CHECK_EQ(shared->seen, std::vector<std::string>{ "outer", "nested" });
}

TEST_CASE("A later subscriber may receive a change a callback makes before the event that callback received")
{
    // Whichever subscriber receives the registration first unregisters the simulation; the unregistration reaches
    // every subscriber within that callback, so the other one receives it before the registration.
    struct Shared
    {
        std::vector<std::string> seen[2];
        bool unregistered = false;
    };
    auto shared = std::make_shared<Shared>();
    REQUIRE(finishesWithin(
        std::chrono::seconds(30),
        [shared]
        {
            const auto recorder = [shared](int index)
            {
                return [shared, index](SimulationRegistryEventType type, const SimulationId& id, const std::string& name)
                {
                    if (name != "flipped")
                    {
                        return;
                    }
                    const bool registered = type == SimulationRegistryEventType::eSimulationRegistered;
                    shared->seen[index].push_back(registered ? "registered" : "unregistered");
                    if (registered && !shared->unregistered)
                    {
                        shared->unregistered = true;
                        unregisterSimulation(id);
                    }
                };
            };
            const SubscriptionId first = subscribeSimulationRegistryEvents(recorder(0));
            const SubscriptionId second = subscribeSimulationRegistryEvents(recorder(1));
            (void)registerSimulation(SimulationBackend{}, "flipped");
            unsubscribeSimulationRegistryEvents(first);
            unsubscribeSimulationRegistryEvents(second);
        }));
    const std::vector<std::string> inOrder{ "registered", "unregistered" };
    const std::vector<std::string> reversed{ "unregistered", "registered" };
    // One subscriber made the nested change and saw the events in order; the other saw them reversed.
    CHECK(((shared->seen[0] == inOrder && shared->seen[1] == reversed) ||
           (shared->seen[0] == reversed && shared->seen[1] == inOrder)));
}

namespace
{

/**
 * @brief A table entry that changes the registry when it is copied or destroyed, as a Python-backed one takes the GIL;
 * a change waits under either mode of the registry's lock.
 */
struct ReentrantClose
{
    static void touchRegistry()
    {
        unsubscribeSimulationRegistryEvents(subscribeSimulationRegistryEvents(
            [](SimulationRegistryEventType, const SimulationId&, const std::string&) {}));
    }

    ReentrantClose() = default;
    ReentrantClose(const ReentrantClose& /*other*/)
    {
        touchRegistry();
    }
    ReentrantClose(ReentrantClose&& /*other*/) noexcept = default;
    ReentrantClose& operator=(const ReentrantClose&) = delete;
    ReentrantClose& operator=(ReentrantClose&&) = delete;
    ~ReentrantClose()
    {
        touchRegistry();
    }

    bool operator()() const
    {
        return true;
    }
};

} // namespace

TEST_CASE("The registry copies and releases function tables without its lock, which they may call")
{
    // A table copied or released under the registry's lock would wait for that lock forever.
    REQUIRE(finishesWithin(std::chrono::seconds(30),
                           []
                           {
                               SimulationBackend simulation;
                               simulation.simulationFunctions.close = ReentrantClose{};
                               const SimulationId id = registerSimulation(simulation, "reentrant-table");
                               (void)getSimulationEntries();
                               (void)getSimulationEntry(id);
                               deactivateSimulation(id);
                               unregisterSimulation(id);
                           }));
}

namespace
{

/** @brief A subscriber whose release changes the registry, as a Python-backed one takes the GIL to be released. */
struct ReentrantSubscriber
{
    std::shared_ptr<SubscriptionId> self;

    void operator()(SimulationRegistryEventType type, const SimulationId&, const std::string& name) const
    {
        // Unsubscribing itself leaves the delivery's snapshot as the last owner.
        if (type == SimulationRegistryEventType::eSimulationRegistered && name == "released-in-delivery")
        {
            unsubscribeSimulationRegistryEvents(*self);
        }
    }

    ReentrantSubscriber(const ReentrantSubscriber&) = default;
    explicit ReentrantSubscriber(std::shared_ptr<SubscriptionId> id) : self(std::move(id))
    {
    }
    ~ReentrantSubscriber()
    {
        ReentrantClose::touchRegistry();
    }
};

} // namespace

TEST_CASE("A subscriber's final release may change the registry, after an unsubscription or a delivery")
{
    REQUIRE(finishesWithin(std::chrono::seconds(30),
                           []
                           {
                               // Released by the unsubscription itself.
                               auto direct = std::make_shared<SubscriptionId>();
                               *direct = subscribeSimulationRegistryEvents(ReentrantSubscriber(direct));
                               unsubscribeSimulationRegistryEvents(*direct);
                               // Released when the delivery that it unsubscribed from ends.
                               auto delivered = std::make_shared<SubscriptionId>();
                               *delivered = subscribeSimulationRegistryEvents(ReentrantSubscriber(delivered));
                               unregisterSimulation(registerSimulation(SimulationBackend{}, "released-in-delivery"));
                           }));
}

TEST_CASE("Listing engines and taking registry views while another thread unregisters logs nothing and stays whole")
{
    const LogFileCapture capture;
    REQUIRE(capture.configured());
    struct Shared
    {
        std::atomic<bool> done{ false };
        bool whole = true;
        size_t rounds = 0;
    };
    auto shared = std::make_shared<Shared>();
    REQUIRE(finishesWithin(
        std::chrono::seconds(120),
        [shared]
        {
            const SimulationId active = registerSimulation(SimulationBackend{}, "listed-active");
            const SimulationId inactive = registerSimulation(SimulationBackend{}, "listed-inactive");
            deactivateSimulation(inactive);
            std::thread churn(
                [shared]
                {
                    while (!shared->done.load())
                    {
                        const SimulationId id = registerSimulation(SimulationBackend{}, "listed-churn");
                        deactivateSimulation(id);
                        unregisterSimulation(id);
                    }
                });
            // Every entry has its table, and the two stable engines are there with their names and activation. Rows
            // other tests left registered are only checked for their table.
            const auto check = [&](const std::string& name, bool isActive, bool hasTable)
            { shared->whole = shared->whole && hasTable && (name != "listed-inactive" || !isActive); };
            const auto isStable = [&](const SimulationInfo& info)
            {
                return (info.id == active && info.isActive && info.simulationName == "listed-active") ||
                       (info.id == inactive && !info.isActive && info.simulationName == "listed-inactive");
            };
            for (; shared->rounds < 2000; ++shared->rounds)
            {
                bool listedActive = false;
                bool listedInactive = false;
                for (const auto& [name, isActive] :
                     isaacsim::physics::manager::PhysicsManager::getInstance().getRegisteredPhysicsEngines())
                {
                    check(name, isActive, true);
                    listedActive = listedActive || (name == "listed-active" && isActive);
                    listedInactive = listedInactive || (name == "listed-inactive" && !isActive);
                }
                size_t stable = 0;
                for (const SimulationEntry& entry : getSimulationEntries())
                {
                    check(entry.simulationName, entry.isActive, entry.simulation != nullptr);
                    stable += isStable(entry);
                }
                for (const SimulationInfo& info : getSimulationInfos())
                {
                    check(info.simulationName, info.isActive, true);
                    stable += isStable(info);
                }
                shared->whole = shared->whole && listedActive && listedInactive && stable == 4;
            }
            shared->done = true;
            churn.join();
            unregisterSimulation(active);
            unregisterSimulation(inactive);
        }));
    CHECK_EQ(shared->rounds, 2000u);
    CHECK(shared->whole);
    CHECK_EQ(capture.contents().find("simulation not found"), std::string::npos);
}
