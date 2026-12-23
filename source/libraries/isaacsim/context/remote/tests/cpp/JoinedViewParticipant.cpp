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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace remote = isaacsim::context::remote;
namespace runtime = isaacsim::simulation;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace ovstage = isaacsim::usd::ovstage;
using interfaces::StatusCode;

namespace
{

constexpr interfaces::RationalRate g_kRate{ 100, 1 };
constexpr interfaces::Timestamp g_kPeriod = 10'000'000;

interfaces::Values number(double value)
{
    return interfaces::Values(array::Array(std::vector<double>{ value }));
}

double numberOf(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage()).flatten().get<std::vector<double>>().front();
}

/** @brief A new stage with /A, /B and /C, whose `value` is a double, as the host and a joining process both author it.
 */
int64_t makeStage()
{
    const auto stageId = ovstage::createSimulationStage();
    for (const char* path : { "/A", "/B", "/C" })
    {
        ovstage::definePrim(stageId, path, "Xform");
    }
    return stageId;
}

/** @brief Whatever a participant's call returned, as text: "OK" or the status code's number and message. */
template <class Result>
std::string outcome(const Result& result)
{
    return result ? std::string("OK") :
                    std::to_string(static_cast<int>(result.getError().code)) + ": " + result.getError().message;
}

/** @brief Calls of several participants in the order they came, across participants. */
struct Journal
{
    void record(std::string call)
    {
        std::lock_guard<std::mutex> lock(mutex);
        calls.push_back(std::move(call));
    }

    std::vector<std::string> taken()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return calls;
    }

    std::mutex mutex;
    std::vector<std::string> calls;
};

/**
 * @brief A view participant at 100 Hz that writes its activation time, in seconds, into `value` of its prim, and
 * records what the host's worker contract promises it: which calls came, in which order, on which thread.
 */
class Writer final : public interfaces::IViewParticipant
{
public:
    explicit Writer(std::string prim, interfaces::RationalRate rate = g_kRate)
        : m_prim(std::move(prim)), m_cadence(interfaces::Cadence::create(rate).getValue())
    {
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        if (requestedTime)
        {
            return *requestedTime;
        }
        return m_cadence.getNextTime();
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> view) override
    {
        _record("initialize");
        m_view = view;
        if (readInInitialize)
        {
            initializeRead = outcome(view->read(interfaces::Query(m_prim), "value"));
            initializeWrite = outcome(view->write(interfaces::Query(m_prim), "value", number(-1.0)));
        }
        if (failInitialize)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, "initialize failed", {} });
        }
        return {};
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        _record("execute");
        if (auto accepted = m_cadence.accept(activation.time); !accepted)
        {
            return interfaces::Unexpected(accepted.getError());
        }
        epochs.insert(activation.epoch);
        ++executions;
        if (onExecute)
        {
            if (auto custom = onExecute(*m_view, activation); !custom)
            {
                return interfaces::Unexpected(custom.getError());
            }
        }
        if (!writes)
        {
            return true;
        }
        auto written =
            m_view->write(interfaces::Query(m_prim), "value", number(static_cast<double>(activation.time) / 1e9));
        if (!written)
        {
            if (!activation.publishesOutput)
            {
                gapWrites.push_back(outcome(written));
                return true;
            }
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> onPublished() override
    {
        _record("onPublished");
        ++published;
        return {};
    }

    interfaces::Result<void> onStopped() override
    {
        _record("onStopped");
        ++stopped;
        if (failStopped)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, m_prim + " stop failed", {} });
        }
        return {};
    }

    interfaces::Result<void> close() override
    {
        _record("close");
        ++closes;
        if (journal)
        {
            journal->record("close " + m_prim);
        }
        return {};
    }

    /** @brief The calls in order, with consecutive executes and publications folded into one. */
    std::vector<std::string> calls() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_calls;
    }

    /** @brief The threads every call before close() came on. */
    std::set<std::thread::id> threads() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_threads;
    }

    std::shared_ptr<interfaces::ISimulationView> view() const
    {
        return m_view;
    }

    bool writes = true;
    /** @brief Read and write its prim in initialize(), recording the outcomes. */
    bool readInInitialize = false;
    bool failInitialize = false;
    bool failStopped = false;
    /** @brief The next activation time it requests instead of its cadence's, if any. */
    std::optional<interfaces::Timestamp> requestedTime;
    /** @brief Where close() records itself across participants, if any. */
    std::shared_ptr<Journal> journal;
    std::string initializeRead;
    std::string initializeWrite;
    /** @brief Runs in each activation before the write, on the worker. */
    std::function<interfaces::Result<void>(interfaces::ISimulationView&, const interfaces::ParticipantActivation&)> onExecute;
    std::atomic<int> executions{ 0 };
    std::atomic<int> published{ 0 };
    std::atomic<int> stopped{ 0 };
    std::atomic<int> closes{ 0 };
    std::set<uint64_t> epochs;
    std::vector<std::string> gapWrites;

private:
    void _record(const std::string& call)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (call != "close")
        {
            m_threads.insert(std::this_thread::get_id());
        }
        if (m_calls.empty() || m_calls.back() != call || (call != "execute" && call != "onPublished"))
        {
            m_calls.push_back(call);
        }
    }

    std::string m_prim;
    interfaces::Cadence m_cadence;
    std::shared_ptr<interfaces::ISimulationView> m_view;
    mutable std::mutex m_mutex;
    std::vector<std::string> m_calls;
    std::set<std::thread::id> m_threads;
};

/** @brief A participant with no capability, which a joined simulation does not run. */
class Incapable final : public interfaces::IParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return 0;
    }
    interfaces::Result<void> close() override
    {
        return {};
    }
};

/** @brief A stage the test owns, closed on every exit after the contexts that borrow it. */
struct OwnedStage
{
    OwnedStage() = default;
    OwnedStage(const OwnedStage&) = delete;
    OwnedStage& operator=(const OwnedStage&) = delete;
    ~OwnedStage()
    {
        ovstage::closeStage(id);
    }

    int64_t id = makeStage();
};

/** @brief A host over its own stage that serves the slots it binds by name to other processes, at 100 Hz. */
struct Host
{
    /** @param[in] reactive Identities the host binds as reactive; every other one at 100 Hz. */
    explicit Host(std::set<std::string> reactive = {}) : stageId(makeStage())
    {
        simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
        listener = transport::GrpcListener::create({}).getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { listener };
        config.bindParticipant = [simulation = simulation, reactive](const std::string& participantId)
            -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
        {
            return simulation->bindEndpoint({ participantId, reactive.count(participantId) ?
                                                                 std::nullopt :
                                                                 std::optional<interfaces::RationalRate>(g_kRate) });
        };
        auto made = isaacsim::context::local::makeLocalContext(
            simulation->servedStageId(), isaacsim::context::usd::Backend::eOvStage);
        REQUIRE(made.hasValue());
        context = made.getValue();
        auto started = server::SimulationServer::start(simulation, context, config);
        REQUIRE(started.hasValue());
        grpcServer = std::move(started.getValue());
    }

    ~Host()
    {
        grpcServer.reset();
        (void)simulation->close();
        simulation.reset();
        context.reset();
        ovstage::closeStage(stageId);
    }

    /** @brief The context of a joining process in its authoring phase, over a new stage. */
    std::shared_ptr<remote::RemoteContext> joinAuthoring() const
    {
        auto context = join(-1, false);
        REQUIRE(context->create());
        REQUIRE_FALSE(context->isSimulating());
        return context;
    }

    /** @brief The context of a joining process: stage-free, or over a stage it opened. */
    std::shared_ptr<remote::RemoteContext> join(int64_t stage = -1, bool stageFree = true) const
    {
        remote::RemoteContextConfig settings;
        auto connection = transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(listener->getPort()) });
        REQUIRE(connection.hasValue());
        settings.connection = connection.getValue();
        settings.simulationId = "sim";
        settings.pollInterval = 50ms;
        settings.stageFree = stage < 0 && stageFree;
        auto made = stage < 0 ? remote::makeRemoteContext(settings) :
                                remote::makeRemoteContext(settings, stage, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE_MESSAGE(made.hasValue(), (made ? std::string() : made.getError().message));
        return made.getValue();
    }

    int64_t stageId;
    std::shared_ptr<runtime::Simulation> simulation;
    std::shared_ptr<isaacsim::context::local::LocalContext> context;
    std::shared_ptr<transport::GrpcListener> listener;
    std::unique_ptr<server::SimulationServer> grpcServer;
};

/** @brief Stops a simulation when it goes out of scope, so a failed check cannot leave its participants waiting. */
struct StopOnExit
{
    runtime::Simulation& simulation;
    ~StopOnExit()
    {
        simulation.stop();
    }
};

/** @brief Run an action when a test ends, also on a failed REQUIRE, before the futures declared earlier wait. */
struct OnExit
{
    std::function<void()> action;
    ~OnExit()
    {
        action();
    }
};

/**
 * @brief Close a joined simulation when a test ends, also on a failed REQUIRE: a worker that waits for a host run that
 * never comes holds the simulation, so only close() ends it.
 */
struct CloseOnExit
{
    runtime::Simulation& simulation;
    ~CloseOnExit()
    {
        (void)simulation.close();
    }
};

/**
 * @brief A host reader at position 9 that records, per activation time, the `value` of each prim it is given, as
 * the host's run serves it to a later position of the same step.
 */
struct Reader
{
    Reader(runtime::Simulation& simulation, std::vector<std::string> prims)
        : m_simulation(simulation), m_prims(std::move(prims))
    {
        REQUIRE(simulation.attachParticipant("reader", false, 9));
        m_view = simulation.bindView({ "reader", g_kRate }).getValue();
        m_reading = std::async(std::launch::async,
                               [this]
                               {
                                   while (m_view->step().getValue())
                                   {
                                       std::map<std::string, double> row;
                                       for (const auto& prim : m_prims)
                                       {
                                           if (auto value = m_view->read(interfaces::Query(prim), "value"))
                                           {
                                               row[prim] = numberOf(value.getValue());
                                           }
                                       }
                                       std::lock_guard<std::mutex> lock(m_mutex);
                                       m_rows[m_view->getCurrentTime()] = std::move(row);
                                   }
                               });
    }

    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;

    /** @brief End the host's run, also when a test failed before it ran, so the reader's thread ends. */
    ~Reader()
    {
        m_simulation.stop();
        // Before the rows and their mutex go, the thread that writes them ends.
        if (m_reading.valid())
        {
            m_reading.wait();
        }
    }

    /** @brief Wait for the reader to see the run end, then the rows it read. */
    std::map<interfaces::Timestamp, std::map<std::string, double>> rows()
    {
        REQUIRE(m_reading.wait_for(30s) == std::future_status::ready);
        m_reading.get();
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_rows;
    }

private:
    runtime::Simulation& m_simulation;
    std::vector<std::string> m_prims;
    std::shared_ptr<runtime::SimulationView> m_view;
    std::future<void> m_reading;
    std::mutex m_mutex;
    std::map<interfaces::Timestamp, std::map<std::string, double>> m_rows;
};

/** @brief Require that the reader saw, at every activation time, the value each writer wrote for that time. */
void requireSameStep(const std::map<interfaces::Timestamp, std::map<std::string, double>>& rows,
                     const std::vector<std::string>& prims,
                     size_t minimum)
{
    size_t checked = 0;
    for (const auto& [time, row] : rows)
    {
        for (const auto& prim : prims)
        {
            const auto found = row.find(prim);
            REQUIRE_MESSAGE(found != row.end(), "No value of " << prim << " at " << time);
            CHECK_EQ(found->second, doctest::Approx(static_cast<double>(time) / 1e9));
        }
        ++checked;
    }
    CHECK_GE(checked, minimum);
}

/**
 * @brief Step the host's run, up to a bound: a joined participant that leaves its part without failing it would block
 * the step, so one that does not return within @p limit stops the run and fails the test.
 */
interfaces::Result<void> stepHost(runtime::Simulation& simulation,
                                  interfaces::Duration duration,
                                  std::chrono::steady_clock::duration limit = 60s)
{
    auto stepping = std::async(std::launch::async, [&simulation, duration] { return simulation.step(duration); });
    if (stepping.wait_for(limit) != std::future_status::ready)
    {
        FAIL_CHECK("The host's step did not return within its time limit");
        simulation.stop();
    }
    return stepping.get();
}

/**
 * @brief Step the host's run a period at a time until a step fails or @p done holds after a step, and return the last
 * step's result. Every step is bounded by what is left of @p limit; if neither happens within it, the test fails,
 * naming @p awaited. An outcome that another process reports can arrive after a step ended, and fails the next one.
 */
interfaces::Result<void> stepUntil(runtime::Simulation& simulation,
                                   std::chrono::seconds limit,
                                   const std::function<bool()>& done,
                                   const std::string& awaited)
{
    const auto until = std::chrono::steady_clock::now() + limit;
    for (;;)
    {
        const auto left = until - std::chrono::steady_clock::now();
        if (left <= std::chrono::steady_clock::duration::zero())
        {
            FAIL_CHECK("Not within " << limit.count() << " s of the host's steps: " << awaited);
            return {};
        }
        auto stepped = stepHost(simulation, interfaces::Duration(g_kPeriod), left);
        if (!stepped || done())
        {
            return stepped;
        }
    }
}

/** @brief Step the host's run a period at a time until a step fails, within @p limit; see stepUntil(). */
interfaces::Result<void> stepUntilFailed(runtime::Simulation& simulation, std::chrono::seconds limit)
{
    return stepUntil(
        simulation, limit, [] { return false; }, "a step of the host failed");
}

/** @brief Step the host's run, up to a bound, and require that it succeeded, naming its failure otherwise. */
void requireStep(runtime::Simulation& simulation, interfaces::Duration duration)
{
    auto stepped = stepHost(simulation, duration);
    REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
}

/**
 * @brief Wait for a joined simulation's part to end, up to a bound: one that does not end within 60 s is stopped, and
 * the test fails.
 */
interfaces::Result<void> waitJoined(runtime::Simulation& simulation)
{
    auto waiting = std::async(std::launch::async, [&simulation] { return simulation.wait(); });
    if (waiting.wait_for(60s) != std::future_status::ready)
    {
        FAIL_CHECK("The joined simulation's wait() did not return within 60 s");
        simulation.stop();
    }
    return waiting.get();
}

/** @brief Wait until a predicate holds, up to a bound, and require that it did. */
void waitUntil(const std::function<bool()>& predicate)
{
    const auto deadline = std::chrono::steady_clock::now() + 20s;
    while (!predicate() && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(1ms);
    }
    REQUIRE(predicate());
}

} // namespace

TEST_SUITE("isaacsim.context.remote joined view participants")
{
    TEST_CASE("A joined simulation drives a view participant whose writes are its activation's output")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        Reader reader(*host.simulation, { "/A" });
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        // A fixed-rate participant at the host binder's rate: its rate is the host's.
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        // The simulation drives it, so it has no view to bind.
        CHECK_EQ(joined->bindView({ "writer", g_kRate }).getError().code, StatusCode::eInvalidArgument);
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(10 * g_kPeriod));
        }
        requireSameStep(reader.rows(), { "/A" }, 10);
        REQUIRE(waitJoined(*joined));
        CHECK_EQ(joined->getState(), interfaces::SimulationState::eCompleted);
        CHECK_EQ(writer->epochs, std::set<uint64_t>{ 0 });
        // Each accepted step write that ended an activation was acknowledged; the last activation's may not be.
        CHECK_GE(writer->published.load(), writer->executions.load() - 1);
        CHECK_EQ(writer->closes.load(), 0);
        REQUIRE(joined->close());
        // close() joined the worker, which ran onStopped() as it exited.
        CHECK_EQ(writer->stopped.load(), 1);
        CHECK_EQ(writer->closes.load(), 1);
        const auto calls = writer->calls();
        REQUIRE_GE(calls.size(), 4u);
        CHECK_EQ(calls.front(), "initialize");
        CHECK_EQ(calls[calls.size() - 2], "onStopped");
        CHECK_EQ(calls.back(), "close");
        // Every call but close() came on the participant's own worker.
        CHECK_EQ(writer->threads().size(), 1u);
        CHECK(writer->threads().count(std::this_thread::get_id()) == 0);
        // A view the participant kept no longer reaches the run.
        CHECK_EQ(writer->view()->write(interfaces::Query(std::string("/A")), "value", number(1.0)).getError().code,
                 StatusCode::eUnavailable);
    }

    TEST_CASE("A joined simulation drives several view participants beside each other")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("first", false, 1));
        REQUIRE(host.simulation->attachParticipant("second", false, 2));
        Reader reader(*host.simulation, { "/A", "/B" });
        const OwnedStage stage;
        auto context = host.join(stage.id);
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto first = std::make_shared<Writer>("/A");
        auto second = std::make_shared<Writer>("/B");
        REQUIRE(joined->attachParticipant("first", first, 1));
        REQUIRE(joined->attachParticipant("second", second, 2));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(5 * g_kPeriod));
        }
        requireSameStep(reader.rows(), { "/A", "/B" }, 5);
        REQUIRE(waitJoined(*joined));
        REQUIRE(joined->close());
        for (const auto& writer : { first, second })
        {
            CHECK_EQ(writer->stopped.load(), 1);
            CHECK_EQ(writer->closes.load(), 1);
        }
        // Each participant has a worker of its own.
        CHECK(*first->threads().begin() != *second->threads().begin());
    }

    TEST_CASE("A joined simulation closes while its view participant waits for the host's run")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        // The host never starts: close() ends the worker that waits for its run.
        auto closing = std::async(std::launch::async, [&] { return joined->close(); });
        if (closing.wait_for(30s) != std::future_status::ready)
        {
            FAIL_CHECK("close() did not end the worker that waits for the host's run within 30 s");
            // End the host's server, so the worker's wait for the run fails and close() returns.
            host.grpcServer.reset();
        }
        CHECK(closing.get());
        CHECK_EQ(writer->executions.load(), 0);
        CHECK_EQ(writer->stopped.load(), 0);
        CHECK_EQ(writer->closes.load(), 0);
    }

    TEST_CASE("A joined simulation refuses participants that are neither views nor native")
    {
        Host host;
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto refused = joined->attachParticipant("incapable", std::make_shared<Incapable>(), 1);
        REQUIRE_FALSE(refused);
        CHECK_EQ(refused.getError().code, StatusCode::eNotSupported);
        CHECK(refused.getError().message.find("IViewParticipant") != std::string::npos);
    }

    TEST_CASE("A view participant of a joined simulation has no data access in initialize()")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        writer->readInInitialize = true;
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        }
        REQUIRE(waitJoined(*joined));
        CHECK(writer->initializeRead.rfind(std::to_string(static_cast<int>(StatusCode::ePreconditionFailed)), 0) == 0);
        CHECK(writer->initializeRead.find("first activation") != std::string::npos);
        CHECK(writer->initializeWrite.rfind(std::to_string(static_cast<int>(StatusCode::ePreconditionFailed)), 0) == 0);
        CHECK(writer->initializeWrite.find("first activation") != std::string::npos);
        // Its activations still read and write.
        CHECK_GE(writer->executions.load(), 3);
    }

    TEST_CASE("A view participant of a joined simulation sees the host's refusals at the call")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        std::map<std::string, std::string> outcomes;
        writer->onExecute = [&](interfaces::ISimulationView& view,
                                const interfaces::ParticipantActivation& activation) -> interfaces::Result<void>
        {
            if (activation.time != g_kPeriod)
            {
                return {};
            }
            const interfaces::Query prim(std::string("/B"));
            outcomes["later time"] = outcome(view.write(prim, "value", number(1.0), activation.time + 1));
            outcomes["own time"] = outcome(view.write(prim, "value", number(2.0), activation.time));
            outcomes["again"] = outcome(view.write(prim, "value", number(3.0)));
            outcomes["timed read"] = outcome(view.read(prim, "value", activation.time - 1));
            outcomes["filter read"] = outcome(view.read(interfaces::Query().contains("usd-type", "Xform"), "value"));
            outcomes["filter table"] =
                outcome(view.readAttributes(interfaces::Query().contains("usd-type", "Xform"), { "value" }));
            outcomes["repeated prim"] =
                outcome(view.readAttributes(interfaces::Query(std::vector<std::string>{ "/A", "/A" }), { "value" }));
            outcomes["clone"] = outcome(view.clonePrim("/A", { "/C" }));
            outcomes["remove"] = outcome(view.removePrim(prim));
            return {};
        };
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        }
        REQUIRE(waitJoined(*joined));
        CHECK_EQ(joined->getState(), interfaces::SimulationState::eCompleted);
        const auto code = [](StatusCode status) { return std::to_string(static_cast<int>(status)) + ": "; };
        REQUIRE_EQ(outcomes.size(), 9u);
        CHECK(outcomes["later time"].rfind(code(StatusCode::eNotSupported), 0) == 0);
        CHECK_EQ(outcomes["own time"], "OK");
        CHECK(outcomes["again"].rfind(code(StatusCode::eWriteConflict), 0) == 0);
        CHECK(outcomes["timed read"].rfind(code(StatusCode::eNotSupported), 0) == 0);
        CHECK(outcomes["filter read"].rfind(code(StatusCode::eNotSupported), 0) == 0);
        CHECK(outcomes["filter table"].rfind(code(StatusCode::eNotSupported), 0) == 0);
        CHECK(outcomes["repeated prim"].rfind(code(StatusCode::eInvalidArgument), 0) == 0);
        CHECK(outcomes["clone"].rfind(code(StatusCode::eNotSupported), 0) == 0);
        // removePrim() reads usd-path first, which the route does not serve.
        CHECK(outcomes["remove"].rfind(code(StatusCode::eNotSupported), 0) == 0);
        // The write at its own time reached the host.
        CHECK_EQ(numberOf(host.context->read(interfaces::Query(std::string("/B")), "value").getValue()), 2.0);
    }

    TEST_CASE("A failing view participant of a joined simulation fails the host's run with its message")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        SUBCASE("in execute()")
        {
            writer->onExecute = [](interfaces::ISimulationView& /*view*/,
                                   const interfaces::ParticipantActivation& activation) -> interfaces::Result<void>
            {
                if (activation.time == 2 * g_kPeriod)
                {
                    return interfaces::Unexpected(
                        interfaces::Status{ StatusCode::eInternalError, "the controller broke", {} });
                }
                return {};
            };
        }
        SUBCASE("in initialize()")
        {
            writer->failInitialize = true;
        }
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        const StopOnExit stop{ *host.simulation };
        auto stepped = stepHost(*host.simulation, interfaces::Duration(5 * g_kPeriod));
        REQUIRE_FALSE(stepped);
        const auto message = writer->failInitialize ? "initialize failed" : "the controller broke";
        CHECK_MESSAGE(stepped.getError().message.find(message) != std::string::npos, stepped.getError().message);
        CHECK_FALSE(waitJoined(*joined));
        CHECK_EQ(joined->getState(), interfaces::SimulationState::eFailed);
        REQUIRE(joined->close());
        // onStopped() is owed only after a successful initialize(); close() after initialize() was called.
        CHECK_EQ(writer->stopped.load(), writer->failInitialize ? 0 : 1);
        CHECK_EQ(writer->closes.load(), 1);
        if (!writer->failInitialize)
        {
            // The failed activation's output never reached the host.
            CHECK_EQ(numberOf(host.context->read(interfaces::Query(std::string("/A")), "value").getValue()),
                     doctest::Approx(static_cast<double>(g_kPeriod) / 1e9));
        }
    }

    TEST_CASE("A host's refusal of a joined view participant's output fails the run")
    {
        Host host;
        // The host holds /B.label as a string.
        REQUIRE(host.context->write(interfaces::Query(std::string("/B")), "label",
                                    interfaces::Values(interfaces::Values::StringList{ "text" }), std::nullopt));
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        writer->onExecute = [](interfaces::ISimulationView& view,
                               const interfaces::ParticipantActivation& activation) -> interfaces::Result<void>
        {
            if (activation.time == g_kPeriod)
            {
                // Staged, then refused by the host with the step write.
                return view.write(interfaces::Query(std::string("/B")), "label", number(1.0));
            }
            return {};
        };
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        const StopOnExit stop{ *host.simulation };
        auto stepped = stepHost(*host.simulation, interfaces::Duration(5 * g_kPeriod));
        REQUIRE_FALSE(stepped);
        // The joined process's part fails with the host's status, and the host's run with its message.
        auto waited = waitJoined(*joined);
        REQUIRE_FALSE(waited);
        CHECK_EQ(waited.getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(stepped.getError().code, StatusCode::eInternalError);
        CHECK_MESSAGE(stepped.getError().message.find(waited.getError().message) != std::string::npos,
                      stepped.getError().message);
        REQUIRE(joined->close());
        // The generator ran no activation after the refused one.
        CHECK_EQ(writer->executions.load(), 2);
        CHECK_EQ(writer->stopped.load(), 1);
    }

    TEST_CASE("A run's end inside a joined view participant's activation is not its failure")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        std::atomic<bool> inside{ false };
        std::atomic<bool> release{ false };
        std::string afterEnd;
        writer->onExecute = [&](interfaces::ISimulationView& view,
                                const interfaces::ParticipantActivation& activation) -> interfaces::Result<void>
        {
            if (activation.time != 2 * g_kPeriod)
            {
                return {};
            }
            inside = true;
            const auto deadline = std::chrono::steady_clock::now() + 20s;
            while (!release && std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(1ms);
            }
            // The run ended meanwhile: the view's call fails, and so does the activation.
            auto read = view.read(interfaces::Query(std::string("/A")), "value");
            afterEnd = outcome(read);
            if (!read)
            {
                return interfaces::Unexpected(read.getError());
            }
            return {};
        };
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        auto stepping =
            std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(10 * g_kPeriod)); });
        // Declared before the guard below, which stops the host first if a check fails, so its close() can return.
        std::future<interfaces::Result<void>> closingJoined;
        const OnExit ending{ [&]
                             {
                                 release = true;
                                 host.simulation->stop();
                             } };
        waitUntil([&] { return inside.load(); });
        bool joinedStops = false;
        SUBCASE("the host stops")
        {
            host.simulation->stop();
        }
        SUBCASE("the joined process stops")
        {
            joinedStops = true;
            joined->stop();
        }
        SUBCASE("the joined process closes")
        {
            joinedStops = true;
            // close() joins the worker, which is inside the activation until it is released.
            closingJoined = std::async(std::launch::async, [&] { return joined->close(); });
            // close() ended the part (eCompleted) before the activation's next call.
            waitUntil([&] { return joined->getState() == interfaces::SimulationState::eCompleted; });
        }
        release = true;
        if (closingJoined.valid())
        {
            REQUIRE(closingJoined.wait_for(30s) == std::future_status::ready);
            CHECK(closingJoined.get());
        }
        REQUIRE(stepping.wait_for(30s) == std::future_status::ready);
        auto stepped = stepping.get();
        host.simulation->stop();
        (void)waitJoined(*joined);
        // The joined part did not fail because the activation could no longer reach the run.
        CHECK_NE(joined->getState(), interfaces::SimulationState::eFailed);
        if (joinedStops)
        {
            // A host that does not accept control fails its run when a participant's process leaves it, as for any
            // joined participant; the failure is the process leaving, not the activation's failed read.
            REQUIRE_FALSE(stepped);
            CHECK_MESSAGE(stepped.getError().message.find("stopped taking part") != std::string::npos,
                          stepped.getError().message);
        }
        else
        {
            CHECK_NE(host.simulation->getState(), interfaces::SimulationState::eFailed);
        }
        REQUIRE(joined->close());
        // close() joined the worker, so the activation's read after the run's end is over.
        CHECK_FALSE(afterEnd.empty());
        CHECK(afterEnd != "OK");
        CHECK_EQ(writer->stopped.load(), 1);
        CHECK_EQ(writer->closes.load(), 1);
    }

    TEST_CASE("A joined view participant may attach once the host's run started, to a slot the host added late")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("first", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto first = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("first", first, 1));
        const StopOnExit stop{ *host.simulation };
        requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        // A late host slot, then the joined participant that takes its part.
        REQUIRE(host.simulation->attachParticipant("late", false, 2));
        auto late = std::make_shared<Writer>("/B");
        REQUIRE(joined->attachParticipant("late", late, 2));
        // The host's run does not wait for a late slot's process to connect, so the participant takes part once it
        // has: the host steps until it ran three activations.
        auto stepped = stepUntil(
            *host.simulation, 30s, [&] { return late->executions.load() >= 3; }, "the late participant ran three times");
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        CHECK_GE(late->executions.load(), 3);
        host.simulation->stop();
        REQUIRE(waitJoined(*joined));
        REQUIRE(joined->close());
        CHECK_EQ(late->closes.load(), 1);
    }

    TEST_CASE("A joined view participant whose host slot does not exist or has another binding fails its part")
    {
        Host host;
        SUBCASE("no host slot")
        {
        }
        SUBCASE("a host slot with an initialization activation")
        {
            REQUIRE(host.simulation->attachParticipant("writer", false, 1, {}, true));
        }
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        const StopOnExit stop{ *host.simulation };
        auto stepping =
            std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(3 * g_kPeriod)); });
        auto waited = std::async(std::launch::async, [&] { return joined->wait(); });
        const OnExit ending{ [&]
                             {
                                 joined->stop();
                                 host.simulation->stop();
                             } };
        REQUIRE(waited.wait_for(30s) == std::future_status::ready);
        CHECK_FALSE(waited.get());
        CHECK_EQ(joined->getState(), interfaces::SimulationState::eFailed);
        CHECK_EQ(writer->executions.load(), 0);
        host.simulation->stop();
        REQUIRE(stepping.wait_for(30s) == std::future_status::ready);
        (void)stepping.get();
        REQUIRE(joined->close());
        CHECK_EQ(writer->closes.load(), 0);
    }

    TEST_CASE("A joined view participant with an output rate writes only on publishing activations")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1, {}, false, interfaces::RationalRate{ 50, 1 }));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("writer", writer, 1, false, {}, interfaces::RationalRate{ 50, 1 }));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(6 * g_kPeriod));
        }
        REQUIRE(waitJoined(*joined));
        REQUIRE_FALSE(writer->gapWrites.empty());
        CHECK(writer->gapWrites.front().rfind(std::to_string(static_cast<int>(StatusCode::ePreconditionFailed)), 0) == 0);
        // Gap activations are acknowledged as well.
        CHECK_GE(writer->published.load(), writer->executions.load() - 1);
        REQUIRE(joined->close());
    }

    TEST_CASE("A reactive joined view participant activates on the host producer's output")
    {
        Host host({ "writer" });
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        REQUIRE(host.simulation->attachParticipant("writer", true, 2, { "producer" }));
        auto producer = host.simulation->bindView({ "producer", g_kRate }).getValue();
        auto producing =
            std::async(std::launch::async,
                       [&]
                       {
                           while (producer->step().getValue())
                           {
                               (void)producer->write(interfaces::Query(std::string("/B")), "value", number(1.0));
                           }
                       });
        const OnExit ending{ [&] { host.simulation->stop(); } };
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("writer", writer, 2, true, { "producer" }));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(5 * g_kPeriod));
        }
        REQUIRE(producing.wait_for(30s) == std::future_status::ready);
        producing.get();
        REQUIRE(waitJoined(*joined));
        CHECK_GE(writer->executions.load(), 4);
        REQUIRE(joined->close());
    }

    TEST_CASE("The host's removal of a joined view participant's slot ends the joined process's part")
    {
        // As for a joined native participant: the route reports the removal as the host's refusal, which ends the
        // part of every participant of the process.
        Host host;
        REQUIRE(host.simulation->attachParticipant("first", false, 1));
        REQUIRE(host.simulation->attachParticipant("second", false, 2));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto first = std::make_shared<Writer>("/A");
        auto second = std::make_shared<Writer>("/B");
        REQUIRE(joined->attachParticipant("first", first, 1));
        REQUIRE(joined->attachParticipant("second", second, 2));
        const StopOnExit stop{ *host.simulation };
        requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        REQUIRE(host.simulation->removeParticipant("second"));
        // The host's run fails too, as for any joined participant whose process leaves a host without control: at once,
        // naming the participant whose part ended, as the other participant of its process leaves with that failure.
        // The failure arrives as the other participant leaves, which a step of the host can end before.
        const auto started = std::chrono::steady_clock::now();
        auto stepped = stepUntilFailed(*host.simulation, 5s);
        const auto elapsed = std::chrono::steady_clock::now() - started;
        REQUIRE_FALSE(stepped);
        CHECK_MESSAGE(stepped.getError().message.find("'second'") != std::string::npos, stepped.getError().message);
        CHECK_LT(elapsed, 5s);
        CHECK_FALSE(waitJoined(*joined));
        CHECK_EQ(joined->getState(), interfaces::SimulationState::eFailed);
        host.simulation->stop();
        REQUIRE(joined->close());
        // Both workers stopped once and both participants closed.
        CHECK_EQ(first->stopped.load(), 1);
        CHECK_EQ(second->stopped.load(), 1);
        CHECK_EQ(first->closes.load(), 1);
        CHECK_EQ(second->closes.load(), 1);
    }

    TEST_CASE("A joined view participant's cadence sets its activation times, as on the host")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        // 60 Hz under a 100 Hz binding: the deadlines it requests are its own.
        auto writer = std::make_shared<Writer>("/A", interfaces::RationalRate{ 60, 1 });
        std::vector<interfaces::Timestamp> times;
        writer->onExecute = [&](interfaces::ISimulationView& /*view*/,
                                const interfaces::ParticipantActivation& activation) -> interfaces::Result<void>
        {
            times.push_back(activation.time);
            return {};
        };
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(5 * g_kPeriod));
        }
        REQUIRE(waitJoined(*joined));
        REQUIRE(joined->close());
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 0, 16'666'667, 33'333'333, 50'000'000 });
    }

    TEST_CASE("A joined simulation closes its view participants in reverse pipeline position order, as the host does")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("alpha", false, 1));
        REQUIRE(host.simulation->attachParticipant("zeta", false, 2));
        REQUIRE(host.simulation->attachParticipant("mu", false, 3));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto journal = std::make_shared<Journal>();
        auto alpha = std::make_shared<Writer>("/A");
        auto zeta = std::make_shared<Writer>("/B");
        auto mu = std::make_shared<Writer>("/C");
        for (const auto& writer : { alpha, zeta, mu })
        {
            writer->journal = journal;
        }
        // Attach, identity and position orders all differ from the reverse position order, C B A.
        REQUIRE(joined->attachParticipant("zeta", zeta, 2));
        REQUIRE(joined->attachParticipant("alpha", alpha, 1));
        REQUIRE(joined->attachParticipant("mu", mu, 3));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        }
        REQUIRE(waitJoined(*joined));
        REQUIRE(joined->close());
        CHECK_EQ(journal->taken(), std::vector<std::string>{ "close /C", "close /B", "close /A" });
    }

    TEST_CASE("The host names the joined view participant that failed, not another of its process")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("alpha", false, 1));
        REQUIRE(host.simulation->attachParticipant("beta", false, 2));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto alpha = std::make_shared<Writer>("/A");
        auto beta = std::make_shared<Writer>("/B");
        beta->onExecute = [](interfaces::ISimulationView& /*view*/,
                             const interfaces::ParticipantActivation& activation) -> interfaces::Result<void>
        {
            if (activation.time == 2 * g_kPeriod)
            {
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, "beta broke", {} });
            }
            return {};
        };
        REQUIRE(joined->attachParticipant("alpha", alpha, 1));
        REQUIRE(joined->attachParticipant("beta", beta, 2));
        const StopOnExit stop{ *host.simulation };
        auto stepped = stepHost(*host.simulation, interfaces::Duration(5 * g_kPeriod));
        REQUIRE_FALSE(stepped);
        const auto& message = stepped.getError().message;
        CHECK_MESSAGE(message.find("beta broke") != std::string::npos, message);
        CHECK_MESSAGE(message.find("'beta'") != std::string::npos, message);
        CHECK_MESSAGE(message.find("'alpha'") == std::string::npos, message);
        CHECK_FALSE(waitJoined(*joined));
        REQUIRE(joined->close());
    }

    TEST_CASE("A joined simulation's close() reports every failed onStopped() of its view participants")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("first", false, 1));
        REQUIRE(host.simulation->attachParticipant("second", false, 2));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto first = std::make_shared<Writer>("/A");
        auto second = std::make_shared<Writer>("/B");
        first->failStopped = true;
        second->failStopped = true;
        // Attached against position order: the reports follow the position order, as on the host.
        REQUIRE(joined->attachParticipant("second", second, 2));
        REQUIRE(joined->attachParticipant("first", first, 1));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        }
        (void)waitJoined(*joined);
        auto closed = joined->close();
        REQUIRE_FALSE(closed);
        // The first in position order is the status, as on the host; the other is in its details.
        CHECK_MESSAGE(closed.getError().message.find("/A stop failed") != std::string::npos, closed.getError().message);
        const auto other = closed.getError().details.find("on_stopped:second");
        REQUIRE(other != closed.getError().details.end());
        CHECK_EQ(other->second, interfaces::DetailValue(std::string("/B stop failed")));
        // Reported once.
        CHECK(joined->close());
    }

    TEST_CASE("A joined view participant that requests the reserved largest time fails its part")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        writer->requestedTime = std::numeric_limits<interfaces::Timestamp>::max();
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        const StopOnExit stop{ *host.simulation };
        auto stepped = stepHost(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        REQUIRE_FALSE(stepped);
        CHECK_MESSAGE(stepped.getError().message.find("largest time") != std::string::npos, stepped.getError().message);
        CHECK_FALSE(waitJoined(*joined));
        CHECK_EQ(writer->executions.load(), 0);
    }

    TEST_CASE("A joined view participant reads its activation's input and writes one attribute of several prims")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        writer->writes = false;
        std::vector<std::pair<double, double>> reads;
        writer->onExecute = [&](interfaces::ISimulationView& view,
                                const interfaces::ParticipantActivation& activation) -> interfaces::Result<void>
        {
            const interfaces::Query a(std::string("/A"));
            const double seconds = static_cast<double>(activation.time) / 1e9;
            const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
            const interfaces::Values rows(array::Array(std::vector<double>{ seconds, seconds + 100 }));
            if (activation.time == 0)
            {
                // Nothing to read yet: the first activation writes the first values.
                return view.write(both, "value", rows);
            }
            auto before = view.read(a, "value");
            if (!before)
            {
                return interfaces::Unexpected(before.getError());
            }
            auto written = view.write(both, "value", rows);
            if (!written)
            {
                return interfaces::Unexpected(written.getError());
            }
            auto after = view.read(a, "value");
            if (!after)
            {
                return interfaces::Unexpected(after.getError());
            }
            reads.emplace_back(numberOf(before.getValue()), numberOf(after.getValue()));
            return {};
        };
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        }
        REQUIRE(waitJoined(*joined));
        REQUIRE_GE(reads.size(), 2u);
        // A read after the activation's own write still returns the activation's input: the previous one's output.
        CHECK_EQ(reads[0].first, doctest::Approx(0.0));
        CHECK_EQ(reads[0].second, doctest::Approx(0.0));
        CHECK_EQ(reads[1].first, doctest::Approx(static_cast<double>(g_kPeriod) / 1e9));
        CHECK_EQ(reads[1].second, doctest::Approx(static_cast<double>(g_kPeriod) / 1e9));
        // One write reached both prims, each its own row.
        const double a = numberOf(host.context->read(interfaces::Query(std::string("/A")), "value").getValue());
        const double b = numberOf(host.context->read(interfaces::Query(std::string("/B")), "value").getValue());
        CHECK_GE(a, 0.0);
        CHECK_EQ(b, doctest::Approx(a + 100));
    }

    TEST_CASE("A joined view participant waits while the host's run pauses, at epoch 0")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("writer", writer, 1));
        const StopOnExit stop{ *host.simulation };
        requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        const int paused = writer->executions.load();
        std::this_thread::sleep_for(300ms);
        CHECK_EQ(writer->executions.load(), paused);
        requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        CHECK_GT(writer->executions.load(), paused);
        host.simulation->stop();
        REQUIRE(waitJoined(*joined));
        CHECK_EQ(writer->epochs, std::set<uint64_t>{ 0 });
    }

    TEST_CASE("A joined view participant cannot take over a host slot that already took part")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto firstContext = host.join();
        auto first = firstContext->getSimulation();
        const CloseOnExit closingFirst{ *first };
        REQUIRE(first->create());
        REQUIRE(first->attachParticipant("writer", std::make_shared<Writer>("/A"), 1));
        const StopOnExit stop{ *host.simulation };
        requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        // Another process joins and attaches to the slot that already took part.
        auto secondContext = host.join();
        auto second = secondContext->getSimulation();
        const CloseOnExit closingSecond{ *second };
        REQUIRE(second->create());
        auto late = std::make_shared<Writer>("/B");
        REQUIRE(second->attachParticipant("writer", late, 1));
        // The second process's refused step write fails the host's run when its report arrives, which can be after a
        // step of the host has already ended.
        auto stepping = std::async(std::launch::async, [&] { return stepUntilFailed(*host.simulation, 30s); });
        // The host rejects the second join, which ends the second process's part ...
        CHECK_FALSE(waitJoined(*second));
        // ... and fails the host's run, with the refusal of its stale step write.
        REQUIRE(stepping.wait_for(120s) == std::future_status::ready);
        const auto stepped = stepping.get();
        REQUIRE_FALSE(stepped);
        CHECK_MESSAGE(stepped.getError().message.find("not at -1 ns") != std::string::npos, stepped.getError().message);
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::eFailed);
        CHECK_EQ(late->executions.load(), 0);
    }

    TEST_CASE("A joined view participant attached late without a host slot fails the host's run at once, naming it")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("alpha", false, 1));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto alpha = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("alpha", alpha, 1));
        const StopOnExit stop{ *host.simulation };
        requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        // The host has no slot for it, so its endpoint cannot report its failure: the running peer leaves with it.
        auto ghost = std::make_shared<Writer>("/B");
        REQUIRE(joined->attachParticipant("ghost", ghost, 2));
        // Its open fails while the peer serves the host's steps, which can end before the peer leaves with it.
        const auto started = std::chrono::steady_clock::now();
        auto stepped = stepUntilFailed(*host.simulation, 5s);
        const auto elapsed = std::chrono::steady_clock::now() - started;
        REQUIRE_FALSE(stepped);
        CHECK_MESSAGE(stepped.getError().message.find("'ghost'") != std::string::npos, stepped.getError().message);
        // Not the host's activation timeout of the peer.
        CHECK_LT(elapsed, 5s);
        CHECK_FALSE(waitJoined(*joined));
        host.simulation->stop();
        REQUIRE(joined->close());
        CHECK_EQ(ghost->executions.load(), 0);
        CHECK_EQ(alpha->stopped.load(), 1);
        CHECK_EQ(alpha->closes.load(), 1);
    }

    TEST_CASE("A joined simulation refuses a participant instance that is already attached, as the host does")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("first", false, 1));
        REQUIRE(host.simulation->attachParticipant("second", false, 2));
        auto context = host.join();
        auto joined = context->getSimulation();
        const CloseOnExit closing{ *joined };
        REQUIRE(joined->create());
        auto writer = std::make_shared<Writer>("/A");
        REQUIRE(joined->attachParticipant("first", writer, 1));
        CHECK_EQ(joined->attachParticipant("second", writer, 2).getError().code, StatusCode::eAlreadyExists);
        // The refusal reserved neither the identity nor the position.
        auto second = std::make_shared<Writer>("/B");
        REQUIRE(joined->attachParticipant("second", second, 2));
        {
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
        }
        REQUIRE(waitJoined(*joined));
        REQUIRE(joined->close());
        // One worker drove the instance, which was initialized and closed once.
        CHECK_EQ(writer->threads().size(), 1u);
        CHECK_EQ(writer->closes.load(), 1);
        CHECK_EQ(writer->stopped.load(), 1);
    }

    TEST_CASE("Closing a joining process's context leaves its simulation open only in the stage's authoring phase")
    {
        Host host;
        REQUIRE(host.simulation->attachParticipant("writer", false, 1));
        auto writer = std::make_shared<Writer>("/A");
        SUBCASE("in its authoring phase")
        {
            auto context = host.joinAuthoring();
            auto joined = context->getSimulation();
            const CloseOnExit closing{ *joined };
            REQUIRE(joined->create());
            REQUIRE(joined->attachParticipant("writer", writer, 1));
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
            REQUIRE(context->close());
            // The joined simulation is open: its participant still takes part.
            const int before = writer->executions.load();
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
            CHECK_GT(writer->executions.load(), before);
            CHECK_EQ(writer->closes.load(), 0);
            host.simulation->stop();
            REQUIRE(joined->close());
            CHECK_EQ(writer->closes.load(), 1);
        }
        SUBCASE("over an OVStage stage, in its simulation phase")
        {
            const OwnedStage stage;
            auto context = host.join(stage.id);
            REQUIRE(context->isSimulating());
            auto joined = context->getSimulation();
            const CloseOnExit closing{ *joined };
            REQUIRE(joined->create());
            REQUIRE(joined->attachParticipant("writer", writer, 1));
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
            // The context's close() closes its simulation first, which closed the participant.
            REQUIRE(context->close());
            CHECK_EQ(writer->closes.load(), 1);
        }
        SUBCASE("stage-free")
        {
            auto context = host.join();
            auto joined = context->getSimulation();
            const CloseOnExit closing{ *joined };
            REQUIRE(joined->create());
            REQUIRE(joined->attachParticipant("writer", writer, 1));
            const StopOnExit stop{ *host.simulation };
            requireStep(*host.simulation, interfaces::Duration(3 * g_kPeriod));
            // A stage-free context's close() closes its simulation, which closed the participant.
            REQUIRE(context->close());
            CHECK_EQ(writer->closes.load(), 1);
        }
    }
}
