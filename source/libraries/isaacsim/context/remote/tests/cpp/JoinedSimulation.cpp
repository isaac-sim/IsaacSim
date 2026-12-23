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
#include <grpcpp/client_context.h>
#include <grpcpp/create_channel.h>
#include <grpcpp/security/credentials.h>
#include <grpcpp/security/server_credentials.h>
#include <grpcpp/server.h>
#include <grpcpp/server_builder.h>
#include <grpcpp/server_context.h>
#include <grpcpp/support/status.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/Period.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>

#include <FakeConnection.hpp>
#include <IsaacSimTest.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace nativeapi = isaacsim::common::ovstage;
namespace remote = isaacsim::context::remote;
namespace runtime = isaacsim::simulation;
namespace protocol = isaacsim::protocol::ovsim;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace ovstage = isaacsim::usd::ovstage;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;
using interfaces::StatusCode;
using isaacsim::testing::FakeConnection;

namespace
{

/** @brief A gRPC connection to an address; nothing is sent before the first call. */
std::shared_ptr<transport::GrpcConnection> connectTo(const std::string& target)
{
    auto created = transport::GrpcConnection::create({ target });
    REQUIRE(created.hasValue());
    return created.getValue();
}

constexpr interfaces::Timestamp g_kPeriod = 10'000'000;

/** @brief A new in-memory stage with /Controller and /Body, as host and joining process both author it. */
int64_t makeStage()
{
    const auto stageId = ovstage::createSimulationStage();
    ovstage::definePrim(stageId, "/Controller", "Xform");
    ovstage::definePrim(stageId, "/Body", "Xform");
    return stageId;
}

interfaces::Values number(double value)
{
    return interfaces::Values(array::Array(std::vector<double>{ value }));
}

double numberOf(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage()).flatten().get<std::vector<double>>().front();
}

std::string textOf(const interfaces::Values& values)
{
    return std::get<interfaces::Values::StringList>(values.getStorage()).front();
}

/**
 * @brief A native engine at 100 Hz that integrates the command of /Controller into the position of /Body, and labels
 * /Body with its step count, reading and writing its stage at the ordinals it is given.
 */
class Integrator final : public interfaces::IParticipant, public nativeapi::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<void> close() override
    {
        ++closes;
        if (auto simulation = closeOwner.lock())
        {
            const auto nested = simulation->close();
            nestedClose = nested.getError().code;
            nestedMessage = nested.getError().message;
        }
        if (failClose)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, "cannot close", {} });
        }
        return {};
    }

    interfaces::Result<void> initializeNative(const nativeapi::NativeInitialization& initialization) override
    {
        ++initializations;
        auto state = ovstage::WorldState::create(initialization.stage.stageId);
        if (!state)
        {
            return interfaces::Unexpected(state.getError());
        }
        m_state = std::move(state.getValue());
        return m_state->write(interfaces::Paths{ "/Body" }, "position", number(0.0), initialization.outputOrdinal);
    }

    interfaces::Result<bool> executeNative(const nativeapi::NativeActivation& activation) override
    {
        // Releases the last reference to the simulation that runs this engine, on its worker, when a test set it.
        owner.reset();
        m_next = activation.time + g_kPeriod;
        auto command = m_state->read(interfaces::Paths{ "/Controller" }, "command", activation.inputOrdinal);
        auto position = m_state->read(interfaces::Paths{ "/Body" }, "position", activation.inputOrdinal);
        if (!position)
        {
            return interfaces::Unexpected(position.getError());
        }
        const double next = numberOf(position.getValue()) + (command ? numberOf(command.getValue()) : 0.0);
        ++m_steps;
        if (rateAware)
        {
            publishes.push_back(activation.publishesOutput);
            if (!activation.publishesOutput)
            {
                return claimsSkippedOutput;
            }
        }
        if (removeController && m_steps == 2)
        {
            if (auto removed = m_state->removePrims({ "/Controller" }, activation.outputOrdinal); !removed)
            {
                return interfaces::Unexpected(removed.getError());
            }
        }
        if (writeTags)
        {
            static const std::vector<std::vector<std::string>> s_kTagged{ { "/Body", "/Controller" },
                                                                          { "/Controller" },
                                                                          { "/Controller", "/Body" } };
            const auto& prims = s_kTagged[static_cast<size_t>(m_steps - 1) % s_kTagged.size()];
            std::vector<double> tags;
            for (const auto& prim : prims)
            {
                tags.push_back(prim == "/Body" ? 1.0 : 2.0);
            }
            if (auto tagged =
                    m_state->write(interfaces::Paths(prims), "tag",
                                   interfaces::Values(isaacsim::common::array::Array(tags)), activation.outputOrdinal);
                !tagged)
            {
                return interfaces::Unexpected(tagged.getError());
            }
        }
        const interfaces::Values label(interfaces::Values::StringList{ "step " + std::to_string(m_steps) });
        auto written = m_state->writeAttributes(
            { { { "/Body" }, "position", number(next) }, { { "/Body" }, "label", label } }, activation.outputOrdinal);
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        if (writeDerived)
        {
            auto derived = m_state->writeAttributes({ { { "/Body" }, "omni:fabric:worldMatrix", number(next) },
                                                      { { "/Body" }, "omni:isaac:transformJournal", number(next) } },
                                                    activation.outputOrdinal);
            if (!derived)
            {
                return interfaces::Unexpected(derived.getError());
            }
        }
        return true;
    }

    bool supportsOutputRate() const noexcept override
    {
        return rateAware;
    }

    bool rateAware = false;
    /** @brief Whether an activation between output slots wrongly reports output. */
    bool claimsSkippedOutput = false;
    std::vector<bool> publishes;

    std::vector<nativeapi::NativeInput> getNativeInputs() const override
    {
        ++inputQueries;
        return inputs;
    }

    std::optional<std::vector<std::string>> getNativeOutputs() const override
    {
        ++outputQueries;
        return outputs;
    }

    /** @brief The attributes the engine declares it writes, or no value to leave them undeclared. */
    std::optional<std::vector<std::string>> outputs;
    mutable std::atomic<int> outputQueries{ 0 };
    /**
     * @brief Also write "tag" to /Body (1) and /Controller (2) each step, over prims that change between steps: both,
     * then /Controller alone, then both in the other order.
     */
    bool writeTags = false;

    std::vector<nativeapi::NativeInput> inputs{ { { "/Controller" }, "command" } };
    /** @brief Remove /Controller at the second activation, a structural change no step write carries. */
    bool removeController = false;
    /** @brief Also write the attributes a joined process keeps to itself: a world matrix and a transform journal. */
    bool writeDerived = false;
    std::shared_ptr<runtime::Simulation> owner;
    /** @brief A context this engine keeps alive until it is released. */
    std::shared_ptr<remote::RemoteContext> context;
    /** @brief A simulation this engine's close() closes, and how that close ended. */
    std::weak_ptr<runtime::Simulation> closeOwner;
    std::optional<StatusCode> nestedClose;
    std::string nestedMessage;
    bool failClose = false;
    std::atomic<int> initializations{ 0 };
    std::atomic<int> closes{ 0 };
    mutable std::atomic<int> inputQueries{ 0 };

private:
    std::unique_ptr<ovstage::WorldState> m_state;
    interfaces::Timestamp m_next = 0;
    int m_steps = 0;
};

/**
 * @brief A host that enacts control commands late, at its next control step, as the reference service does: a
 * run-until command starts the run after a delay, which then pauses at its target.
 */
class LateHost final : public nvidia::omniverse::simulation::worldstate::v1::WorldStateService::Service
{
public:
    explicit LateHost(std::chrono::milliseconds delay, int64_t runUntil = 0) : m_delay(delay), m_runUntil(runUntil)
    {
    }

    ~LateHost() override
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_closing = true;
            m_changed.notify_all();
        }
        for (auto& enacting : m_enacting)
        {
            enacting.join();
        }
    }

    interfaces::Timestamp time() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_time;
    }

    /** @brief Hold a change-wait read at most this long, however long the reader asks; zero answers at once. */
    void capChangeWaits(std::chrono::milliseconds cap)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_waitCap = cap;
    }

    /** @brief Fail every run-state read from now on, as a host that cannot be reached. */
    void failRunReads()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_failRunReads = true;
    }

    /** @brief Run-state reads failed so far. */
    int failedRunReads() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_failedRunReads;
    }

    /** @brief Start the run right after answering the next run-state read. */
    void runAfterNextRead()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_runAfterNextRead = true;
    }

    /** @brief Hold the next time read until releaseTimeRead(); waitForHeldTimeRead() returns once it is held. */
    void holdNextTimeRead()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_holdNext = true;
    }

    /** @brief Wait until a time read is held; false after 10 s. */
    bool waitForHeldTimeRead()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        return m_changed.wait_for(lock, 10s, [&] { return m_holding; });
    }

    /** @brief Answer the held time read. */
    void releaseTimeRead()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_holding = false;
        m_changed.notify_all();
    }

    /** @brief Change-wait reads served so far. */
    int changeWaits() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_changeWaits;
    }

    /** @brief Change-wait reads that waited on a version the reader saw, not plain state reads, served so far. */
    int versionedWaits() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_versionedWaits;
    }

    ::grpc::Status ReadSimulationTime(
        ::grpc::ServerContext* /*context*/,
        const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest* /*request*/,
        nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse* response) override
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        if (m_holdNext)
        {
            m_holdNext = false;
            m_holding = true;
            m_changed.notify_all();
            m_changed.wait(lock, [&] { return !m_holding || m_closing; });
        }
        // The time-to-ordinal mapping below makes an ordinal a time.
        response->set_simulation_time_ns(m_time);
        return ::grpc::Status::OK;
    }

    ::grpc::Status ReadWorldState(::grpc::ServerContext* context,
                                  const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest* request,
                                  nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse* response) override
    {
        auto* set = response->add_result_sets();
        set->add_attributes("usd-path");
        CHECK(protocol::encodeValues(interfaces::Values(interfaces::Values::StringList{ "/__sp" }), *set->add_columns()));
        const auto& metadata = context->client_metadata();
        const auto seenEntry = metadata.find(std::string(protocol::g_kChangeWaitMetadata));
        if (seenEntry == metadata.end())
        {
            // The time-to-ordinal mapping: one position per time step, time zero at ordinal zero.
            for (const auto& name : request->read().select())
            {
                if (name == "__sp:timeZeroOrdinal" || name == "__sp:roleCount")
                {
                    set->add_attributes(name);
                    CHECK(protocol::encodeValues(
                        interfaces::Values(array::Array(std::vector<int64_t>{ name == "__sp:roleCount" ? 1 : 0 })),
                        *set->add_columns()));
                }
            }
            return ::grpc::Status::OK;
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_failRunReads)
            {
                ++m_failedRunReads;
                return ::grpc::Status(::grpc::StatusCode::UNAVAILABLE, "the host is away");
            }
        }
        const auto seen = std::stoll(std::string(seenEntry->second.data(), seenEntry->second.size()));
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(request->max_wait_ms());
        std::unique_lock<std::mutex> lock(m_mutex);
        ++m_changeWaits;
        if (seen != std::numeric_limits<int64_t>::max())
        {
            ++m_versionedWaits;
        }
        // A host that waits at most its own cap, or not at all.
        const auto capped = std::min(end, std::chrono::steady_clock::now() + m_waitCap);
        m_changed.wait_until(lock, capped, [&] { return m_version != seen; });
        set->add_attributes("__sp:runState");
        interfaces::Values state(interfaces::Values::StringList{ m_state });
        state.setTypeName(std::string("token"));
        CHECK(protocol::encodeValues(state, *set->add_columns()));
        set->add_attributes("__sp:runUntilNs");
        CHECK(protocol::encodeValues(
            interfaces::Values(array::Array(std::vector<int64_t>{ m_runUntil })), *set->add_columns()));
        context->AddTrailingMetadata(std::string(protocol::g_kChangeVersionMetadata), std::to_string(m_version));
        if (m_runAfterNextRead)
        {
            // The run starts right after this answer, before the reader's next read.
            m_runAfterNextRead = false;
            m_state = "running";
            m_runUntil = std::numeric_limits<int64_t>::max();
            ++m_version;
            m_changed.notify_all();
        }
        return ::grpc::Status::OK;
    }

    ::grpc::Status WriteWorldState(::grpc::ServerContext* /*context*/,
                                   const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest* request,
                                   nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse* /*response*/) override
    {
        for (const auto& column : request->write(0).update().values())
        {
            if (column.attribute().attribute_name() == "__sp:requestedRunUntilNs")
            {
                const auto target = column.values().packed_int64().values(0);
                std::lock_guard<std::mutex> lock(m_mutex);
                m_enacting.emplace_back(
                    [this, target]
                    {
                        {
                            std::unique_lock<std::mutex> lock(m_mutex);
                            if (m_changed.wait_for(lock, m_delay, [&] { return m_closing; }))
                            {
                                return;
                            }
                        }
                        _set("running", target, std::nullopt);
                        std::this_thread::sleep_for(20ms);
                        _set("paused", target, target);
                    });
            }
        }
        return ::grpc::Status::OK;
    }

private:
    void _set(std::string state, int64_t runUntil, std::optional<interfaces::Timestamp> time)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_state = std::move(state);
        m_runUntil = runUntil;
        if (time)
        {
            m_time = *time;
        }
        ++m_version;
        m_changed.notify_all();
    }

    std::chrono::milliseconds m_delay;
    mutable std::mutex m_mutex;
    std::condition_variable m_changed;
    std::string m_state = "paused";
    int64_t m_runUntil;
    bool m_closing = false;
    bool m_holdNext = false;
    bool m_runAfterNextRead = false;
    bool m_failRunReads = false;
    std::chrono::milliseconds m_waitCap{ std::chrono::hours(1) };
    int m_failedRunReads = 0;
    bool m_holding = false;
    int m_changeWaits = 0;
    int m_versionedWaits = 0;
    interfaces::Timestamp m_time = 0;
    int64_t m_version = 1;
    std::vector<std::thread> m_enacting;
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

/** @brief A host simulation over its own stage, serving the participants it binds by name to other processes. */
/**
 * @brief A connection whose `ReadSimulationTime` calls, once stalled, end only at their deadline, as with a host that
 * stopped answering; other calls pass through.
 */
class StallingTimeConnection final : public protocol::IWorldStateConnection
{
public:
    explicit StallingTimeConnection(std::shared_ptr<protocol::IWorldStateConnection> forwarded)
        : m_forwarded(std::move(forwarded))
    {
    }

    protocol::Capabilities getCapabilities() const noexcept override
    {
        return m_forwarded->getCapabilities();
    }

    std::unique_ptr<protocol::IClientCall> prepareCall(protocol::CallOptions options) override
    {
        m_deadline = options.deadline;
        return m_forwarded->prepareCall(std::move(options));
    }

    protocol::CallStatus readWorldState(protocol::IClientCall& call,
                                        const wire::ReadWorldStateRequest& request,
                                        wire::ReadWorldStateResponse& response) override
    {
        return m_forwarded->readWorldState(call, request, response);
    }

    protocol::CallStatus writeWorldState(protocol::IClientCall& call,
                                         const wire::WriteWorldStateRequest& request,
                                         wire::WriteWorldStateResponse& response) override
    {
        return m_forwarded->writeWorldState(call, request, response);
    }

    protocol::CallStatus readSimulationTime(protocol::IClientCall& call,
                                            const wire::ReadSimulationTimeRequest& request,
                                            wire::ReadSimulationTimeResponse& response) override
    {
        if (!stalled.load())
        {
            return m_forwarded->readSimulationTime(call, request, response);
        }
        // The call was prepared on this thread just before, so its deadline is the one recorded.
        std::this_thread::sleep_until(std::min(m_deadline.load(), std::chrono::system_clock::now() + 30s));
        return protocol::CallStatus{ protocol::CallCode::eDeadlineExceeded, "the host did not answer", {}, false };
    }

    /** @brief Set to stall `ReadSimulationTime` calls until their deadline. */
    std::atomic<bool> stalled{ false };

private:
    std::shared_ptr<protocol::IWorldStateConnection> m_forwarded;
    std::atomic<std::chrono::system_clock::time_point> m_deadline{ std::chrono::system_clock::time_point::max() };
};

struct Host
{
    /** @param[in] stage A stage the host owns and closes, or -1 for makeStage()'s. */
    explicit Host(std::vector<interfaces::SimulationViewContext> remote, bool acceptControl = false, int64_t stage = -1)
        : stageId(stage >= 0 ? stage : makeStage())
    {
        simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
        listener = transport::GrpcListener::create({}).getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { listener };
        config.acceptControl = acceptControl;
        config.bindParticipant = [simulation = simulation, remote](const std::string& participantId)
            -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
        {
            for (const auto& context : remote)
            {
                if (context.identity == participantId)
                {
                    return simulation->bindEndpoint(context);
                }
            }
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotFound, "not served", {} });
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

    /** @brief The host's value of an attribute of one prim, as its context reads the state of the current time. */
    interfaces::Result<interfaces::Values> read(const std::string& path, std::string_view attribute) const
    {
        return context->read(interfaces::Query(path), attribute, simulation->getCurrentTime());
    }

    /**
     * @brief The value of an attribute of one prim as the host's run stored it in World State, under the lease of the
     * stage's run access, so no derivation, refusal or fallback of a context plays a part.
     */
    interfaces::Result<interfaces::Values> readStored(const std::string& path, std::string_view attribute) const
    {
        const auto access = ovstage::lookupRunAccess(stageId).access;
        REQUIRE(access != nullptr);
        const auto lease = access->acquire();
        REQUIRE_MESSAGE(lease.hasValue(), (lease ? std::string() : lease.getError().message));
        return ovstage::readPublished(stageId, interfaces::Query(path), attribute, std::nullopt);
    }

    /** @brief Input to the host's run at its earliest open input position, which a paused run keeps until it steps. */
    void seed(const std::string& path, std::string_view attribute, const interfaces::Values& values) const
    {
        REQUIRE(simulation->inspectTiming().getValue().nextInputTime.has_value());
        REQUIRE(context->write(interfaces::Query(path), attribute, values));
    }

    remote::RemoteContextConfig config() const
    {
        remote::RemoteContextConfig settings;
        settings.connection = connectTo("127.0.0.1:" + std::to_string(listener->getPort()));
        settings.simulationId = "sim";
        settings.pollInterval = 50ms;
        return settings;
    }

    /** @brief The context of a joining process over an OVStage stage it opened, or over none for views only. */
    std::shared_ptr<remote::RemoteContext> join(int64_t stage = -1) const
    {
        auto made = stage < 0 ? remote::makeRemoteContext(config()) :
                                remote::makeRemoteContext(config(), stage, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE_MESSAGE(made.hasValue(), (made ? std::string() : made.getError().message));
        return made.getValue();
    }

    int64_t stageId;
    std::shared_ptr<runtime::Simulation> simulation;
    /** @brief The host's context over its stage, through which the server serves the run. */
    std::shared_ptr<isaacsim::context::local::LocalContext> context;
    std::shared_ptr<transport::GrpcListener> listener;
    std::unique_ptr<server::SimulationServer> grpcServer;
};

/** @brief A host that serves an integrator at position 2, and a created joined simulation over its own stage. */
struct Joined
{
    explicit Joined(bool initialization = true, std::optional<interfaces::RationalRate> outputRate = std::nullopt)
        : host({ { "integrator", interfaces::RationalRate{ 100, 1 } } }), stageId(makeStage())
    {
        REQUIRE(host.simulation->attachParticipant("integrator", false, 2, {}, initialization, outputRate));
        context = host.join(stageId);
        simulation = context->getSimulation();
        REQUIRE(simulation->create());
    }

    ~Joined()
    {
        host.simulation->stop();
        if (simulation)
        {
            (void)simulation->close();
            simulation.reset();
        }
        context.reset();
        ovstage::closeStage(stageId);
    }

    Host host;
    int64_t stageId;
    /** @brief The joining process's context, over its own stage, which holds the simulation too. */
    std::shared_ptr<remote::RemoteContext> context;
    std::shared_ptr<runtime::Simulation> simulation;
};

/** @brief What the host saw of a run of the integrator. */
struct Integrated
{
    /** @brief Position of /Body that a 100 Hz reader after the integrator sees, per activation. */
    std::vector<double> positions;
    /** @brief The label of /Body at the end of the run. */
    std::string label;
};

/**
 * @brief Run the integrator for 50 ms after a controller at position 1, in the host's process or a joined one.
 * @param[in] joined True to run the integrator in a joined simulation.
 * @param[in] inputs The inputs the integrator declares.
 * @param[in] late True for a controller that writes /Body's command from the first activation and /Controller's only
 * from the second, so an input over both prims gains a row during the run.
 */
Integrated runIntegrator(bool joined,
                         std::vector<nativeapi::NativeInput> inputs = { { { "/Controller" }, "command" } },
                         bool late = false)
{
    Host host({ { "integrator", interfaces::RationalRate{ 100, 1 } } });
    auto& simulation = *host.simulation;
    REQUIRE(simulation.attachParticipant("controller", false, 1));
    auto integrator = std::make_shared<Integrator>();
    integrator->inputs = std::move(inputs);
    std::shared_ptr<remote::RemoteContext> otherContext;
    std::shared_ptr<runtime::Simulation> other;
    int64_t joinStage = -1;
    if (joined)
    {
        // The host attaches the integrator to serve it; the joining process runs it against its own stage.
        REQUIRE(simulation.attachParticipant("integrator", false, 2, {}, true));
        joinStage = makeStage();
        otherContext = host.join(joinStage);
        other = otherContext->getSimulation();
        REQUIRE(other->create());
        REQUIRE(other->attachParticipant("integrator", integrator, 2));
    }
    else
    {
        REQUIRE(simulation.attachParticipant("integrator", integrator, 2));
    }
    REQUIRE(simulation.attachParticipant("reader", false, 3));
    const interfaces::RationalRate rate{ 100, 1 };
    auto controller = simulation.bindView({ "controller", rate }).getValue();
    auto reader = simulation.bindView({ "reader", rate }).getValue();
    auto controlling =
        std::async(std::launch::async,
                   [&]
                   {
                       double command = 1.0;
                       while (controller->step().getValue())
                       {
                           if (late)
                           {
                               controller->write(std::string("/Body"), "command", number(0.0)).getValue();
                           }
                           if (!late || command > 1.0)
                           {
                               controller->write(std::string("/Controller"), "command", number(command)).getValue();
                           }
                           command += 1.0;
                       }
                   });
    auto reading =
        std::async(std::launch::async,
                   [&]
                   {
                       std::vector<double> positions;
                       while (reader->step().getValue())
                       {
                           positions.push_back(numberOf(reader->read(std::string("/Body"), "position").getValue()));
                       }
                       return positions;
                   });
    // Declared after the futures, so a failed check stops the run before they are waited for.
    const StopOnExit stopHost{ simulation };
    auto stepped = simulation.step(interfaces::Duration(50'000'000));
    REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
    Integrated result;
    result.label = textOf(host.read("/Body", "label").getValue());
    simulation.stop();
    controlling.get();
    result.positions = reading.get();
    if (other)
    {
        // The joining process sees the host's run end, and its participant declared its inputs once.
        CHECK(other->wait());
        CHECK(other->getState() == interfaces::SimulationState::eCompleted);
        CHECK_EQ(integrator->inputQueries.load(), 1);
        REQUIRE(other->close());
        CHECK_EQ(integrator->closes.load(), 1);
        other.reset();
        otherContext.reset();
        ovstage::closeStage(joinStage);
    }
    return result;
}

/** @brief Wait until a simulation reaches a state, up to its own deadline, and require that it did. */
void waitForState(const runtime::Simulation& simulation, interfaces::SimulationState state)
{
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (simulation.getState() != state && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(1ms);
    }
    REQUIRE_EQ(simulation.getState(), state);
}

/**
 * @brief Step the host's run a period at a time until a step fails, and return that step's result. Every step is
 * bounded by what is left of @p limit; if no step failed within it, the test fails and the run is stopped. A failure
 * that another process reports can arrive after a step ended, and fails the next one.
 */
interfaces::Result<void> stepUntilFailed(runtime::Simulation& simulation, std::chrono::seconds limit)
{
    const auto until = std::chrono::steady_clock::now() + limit;
    for (;;)
    {
        const auto left = until - std::chrono::steady_clock::now();
        if (left <= std::chrono::steady_clock::duration::zero())
        {
            FAIL_CHECK("No step of the host failed within " << limit.count() << " s");
            return {};
        }
        auto stepping =
            std::async(std::launch::async, [&simulation] { return simulation.step(interfaces::Duration(g_kPeriod)); });
        if (stepping.wait_for(left) != std::future_status::ready)
        {
            FAIL_CHECK("The host's step did not return within " << limit.count() << " s");
            simulation.stop();
        }
        auto stepped = stepping.get();
        if (!stepped)
        {
            return stepped;
        }
    }
}

/** @brief A host whose producer steps freely, and a created joined simulation that controls it. */
struct SteppedHost
{
    Host host{ {}, true };
    std::shared_ptr<runtime::SimulationView> producer;
    std::future<void> producing;
    /** @brief Destroyed before the producer's future, also when the constructor fails, so the producer ends. */
    StopOnExit stopHost{ *host.simulation };
    std::shared_ptr<runtime::Simulation> stepper;

    SteppedHost()
    {
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        producer = host.simulation
                       ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                       .getValue();
        producing = std::async(std::launch::async,
                               [this]
                               {
                                   for (auto stepped = producer->step(); stepped && stepped.getValue();
                                        stepped = producer->step())
                                   {
                                   }
                               });
        stepper = host.join()->getSimulation();
        REQUIRE(stepper->create());
    }
};

/** @brief Wait for a flag, up to a deadline. */
bool waitFor(const std::atomic<bool>& flag)
{
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!flag && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(1ms);
    }
    return flag;
}

/** @brief The rate of the recorder that a joined process runs in the stage sync tests, and the host binds it at. */
const interfaces::RationalRate g_kRecorderRate{ 30, 1 };

/** @brief The time of the k-th 30 Hz activation, as the host schedules it. */
const std::vector<interfaces::Timestamp> g_kRecorderTimes{ 0, 33'333'333, 66'666'667, 100'000'000 };

/** @brief The local transform of a lift along z, as one row of 16 numbers. */
interfaces::Values lifted(double z)
{
    return interfaces::Values(array::Array(std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, z, 1 })
                                  .reshape(array::Shape({ 1, 16 })));
}

/** @brief The lift along z of a local transform. */
double liftOf(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage()).flatten().get<std::vector<double>>()[14];
}

/**
 * @brief A new in-memory stage, as host and joining process both author it: /Body and /Marker are rigid bodies,
 * /Static a plain transform; all three hold a local transform and `position`, /Body and /Marker a `speed`, and /Body a
 * `label`. /Body declares `kind` an integer and /Marker a double.
 */
int64_t makeSyncStage()
{
    const auto stageId = ovstage::createSimulationStage();
    for (const auto* path : { "/Body", "/Marker", "/Static" })
    {
        ovstage::definePrim(stageId, path, "Xform");
        ovstage::createPrimAttribute(stageId, path, "position", "double");
    }
    ovstage::applyApi(stageId, "/Body", "PhysicsRigidBodyAPI");
    ovstage::applyApi(stageId, "/Marker", "PhysicsRigidBodyAPI");
    ovstage::createPrimAttribute(stageId, "/Body", "speed", "double");
    ovstage::createPrimAttribute(stageId, "/Marker", "speed", "double");
    ovstage::createPrimAttribute(stageId, "/Body", "label", "string");
    ovstage::createPrimAttribute(stageId, "/Body", "kind", "int");
    ovstage::createPrimAttribute(stageId, "/Marker", "kind", "double");
    std::vector<double> still;
    for (int prim = 0; prim < 3; ++prim)
    {
        still.insert(still.end(), { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 });
    }
    ovstage::setXformLocalMatrices(
        stageId, { "/Body", "/Marker", "/Static" }, array::Array(std::move(still)).reshape(array::Shape({ 3, 16 })));
    return stageId;
}

/**
 * @brief The stage input record (usd::ovstage::WorldState::recordStageInputs()) of a stage at an ordinal: {version,
 * sealed ordinal, range break, pose break, structure break}, or empty if there is none.
 */
std::vector<int64_t> stageInputRecord(const ovstage::WorldState& state, uint64_t ordinal)
{
    auto read = state.read(interfaces::Paths{ std::string(nativeapi::g_kStageInputWatermarksPrimPath) },
                           nativeapi::g_kStageInputWatermarksAttribute, ordinal);
    if (!read)
    {
        return {};
    }
    return std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<int64_t>>();
}

/** @brief Require a well-formed stage input record of a seal at @p sealed. */
void requireWellFormed(const std::vector<int64_t>& record, uint64_t sealed)
{
    REQUIRE_EQ(record.size(), 5u);
    CHECK_EQ(record[0], 1);
    CHECK_EQ(record[1], static_cast<int64_t>(sealed));
    CHECK_GE(record[2], 0);
    CHECK_LE(record[2], std::min(record[3], record[4]));
    CHECK_LE(record[3], record[1]);
    CHECK_LE(record[4], record[1]);
}

/**
 * @brief A native participant at 30 Hz that records, at each activation, the attributes it watches on /Body, /Marker
 * and /Static at its input ordinal. Like the Renderer, it can declare the local transforms of its stage's physics
 * bodies, resolved at its initialization, beside explicit inputs.
 */
class Recorder final : public interfaces::IParticipant, public nativeapi::IOrdinalParticipant
{
public:
    /** @brief What the recorder saw at one activation. */
    struct Seen
    {
        interfaces::Timestamp time = 0;
        /** @brief The activation's input ordinal. */
        uint64_t input = 0;
        /** @brief The stage input record at the input ordinal, or empty if there is none. */
        std::vector<int64_t> record;
        /** @brief By attribute, then prim: the values of the prims that hold the attribute. */
        std::map<std::string, std::map<std::string, interfaces::Values>> values;
    };

    explicit Recorder(std::vector<std::string> watched)
        : m_watched(std::move(watched)),
          m_period(isaacsim::common::interfaces::Period::create(g_kRecorderRate).getValue())
    {
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const nativeapi::NativeInitialization& initialization) override
    {
        auto state = ovstage::WorldState::create(initialization.stage.stageId);
        if (!state)
        {
            return interfaces::Unexpected(state.getError());
        }
        m_state = std::move(state.getValue());
        m_declared = inputs;
        if (declareBodies)
        {
            auto bodies = ovstage::readPhysicsBodyPaths(*m_state, initialization.inputOrdinal);
            if (!bodies)
            {
                return interfaces::Unexpected(bodies.getError());
            }
            m_declared.push_back({ std::move(bodies.getValue()), "omni:xform" });
        }
        return {};
    }

    interfaces::Result<bool> executeNative(const nativeapi::NativeActivation& activation) override
    {
        Seen seen;
        seen.time = activation.time;
        seen.input = activation.inputOrdinal;
        seen.record = stageInputRecord(*m_state, activation.inputOrdinal);
        for (const auto& attribute : m_watched)
        {
            for (const auto* path : { "/Body", "/Marker", "/Static" })
            {
                auto value = m_state->read(interfaces::Paths{ std::string(path) }, attribute, activation.inputOrdinal);
                if (value)
                {
                    seen.values[attribute].insert_or_assign(path, std::move(value.getValue()));
                }
            }
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_seen.push_back(std::move(seen));
        }
        if (!overwritten.empty())
        {
            auto written = m_state->write(
                interfaces::Paths{ std::string("/Marker") }, overwritten, number(9.0), activation.outputOrdinal);
            if (!written)
            {
                return interfaces::Unexpected(written.getError());
            }
        }
        m_next = m_period.getTimeAt(++m_index).getValue();
        return false;
    }

    std::vector<nativeapi::NativeInput> getNativeInputs() const override
    {
        return m_declared;
    }

    std::optional<std::vector<std::string>> getNativeOutputs() const override
    {
        if (overwritten.empty())
        {
            return std::nullopt;
        }
        return std::vector<std::string>{};
    }

    nativeapi::NativeOutputWrites lastOutputWrites() const noexcept override
    {
        return report;
    }

    /** @brief What the recorder saw, one entry per activation. */
    std::vector<Seen> getSeen() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_seen;
    }

    /** @brief The inputs of explicit prims the recorder declares. */
    std::vector<nativeapi::NativeInput> inputs;
    /** @brief Also declare `omni:xform` of the physics bodies of its stage, as the Renderer does. */
    bool declareBodies = false;
    /** @brief What each output reports writing. */
    nativeapi::NativeOutputWrites report = nativeapi::NativeOutputWrites::eExistingValues;
    /**
     * @brief An attribute that each activation writes to /Marker as 9 in this process only, declaring no outputs, or
     * empty for none.
     */
    std::string overwritten;

private:
    std::vector<std::string> m_watched;
    isaacsim::common::interfaces::Period m_period;
    uint64_t m_index = 0;
    interfaces::Timestamp m_next = 0;
    std::unique_ptr<ovstage::WorldState> m_state;
    std::vector<nativeapi::NativeInput> m_declared;
    mutable std::mutex m_mutex;
    std::vector<Seen> m_seen;
};

/** @brief What one activation of a Reporter does. */
struct Scripted
{
    /** @brief What the output reports writing. */
    nativeapi::NativeOutputWrites report = nativeapi::NativeOutputWrites::eExistingValues;
    /** @brief Whether the output reports writing without range history. */
    bool unrecorded = false;
    /** @brief What executeNative() returns. */
    bool returns = true;
    /** @brief Remove /Controller at the output ordinal, through the participant's world state. */
    bool removes = false;
    /** @brief Fail the activation. */
    bool fails = false;
};

/**
 * @brief A native participant at 100 Hz that writes nothing natively and reports, for each activation, what its
 * script says, and records the stage input record at each activation's input ordinal.
 * @details Each record at an input ordinal covers the previous activation's output, the ordinal before it, as the
 * participant declares no inputs. Activations past the script report existing values.
 */
class Reporter final : public interfaces::IParticipant, public nativeapi::IOrdinalParticipant
{
public:
    /** @brief One activation as the reporter saw it. */
    struct Activation
    {
        uint64_t input = 0;
        uint64_t output = 0;
        bool publishes = false;
        /** @brief The stage input record at the input ordinal. */
        std::vector<int64_t> record;
    };

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const nativeapi::NativeInitialization& initialization) override
    {
        if (failsInitialization)
        {
            return interfaces::Unexpected(
                interfaces::Status{ StatusCode::eInternalError, "scripted initialization failure", {} });
        }
        auto state = ovstage::WorldState::create(initialization.stage.stageId);
        if (!state)
        {
            return interfaces::Unexpected(state.getError());
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        m_state = std::move(state.getValue());
        return {};
    }

    interfaces::Result<bool> executeNative(const nativeapi::NativeActivation& activation) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_next = activation.time + g_kPeriod;
        m_current = m_activations.size() < script.size() ? script[m_activations.size()] : Scripted{};
        m_activations.push_back({ activation.inputOrdinal, activation.outputOrdinal, activation.publishesOutput,
                                  stageInputRecord(*m_state, activation.inputOrdinal) });
        if (m_current.fails)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, "scripted failure", {} });
        }
        if (m_current.removes)
        {
            if (auto removed = m_state->removePrims({ "/Controller" }, activation.outputOrdinal); !removed)
            {
                return interfaces::Unexpected(removed.getError());
            }
        }
        return activation.publishesOutput ? m_current.returns : claimsSkippedOutput;
    }

    std::vector<nativeapi::NativeInput> getNativeInputs() const override
    {
        return {};
    }

    bool supportsOutputRate() const noexcept override
    {
        return true;
    }

    nativeapi::NativeOutputWrites lastOutputWrites() const noexcept override
    {
        ++reports;
        return m_current.report;
    }

    bool lastOutputWroteWithoutRangeHistory() const noexcept override
    {
        ++unrecordedQueries;
        return m_current.unrecorded;
    }

    /** @brief Every activation so far. */
    std::vector<Activation> getActivations() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_activations;
    }

    /** @brief What each activation does, in order. */
    std::vector<Scripted> script;
    /** @brief Whether an activation that publishes nothing wrongly reports output. */
    bool claimsSkippedOutput = false;
    /** @brief Whether initializeNative() fails. */
    bool failsInitialization = false;
    /** @brief How often the host asked lastOutputWrites(). */
    mutable std::atomic<int> reports{ 0 };
    /** @brief How often the host asked lastOutputWroteWithoutRangeHistory(). */
    mutable std::atomic<int> unrecordedQueries{ 0 };

private:
    mutable std::mutex m_mutex;
    std::unique_ptr<ovstage::WorldState> m_state;
    interfaces::Timestamp m_next = 0;
    Scripted m_current;
    std::vector<Activation> m_activations;
};

/** @brief What the fake physics of a SyncFixture writes. */
struct PhysicsWrites
{
    /**
     * @brief Written at every step to /Body as the step, at odd steps to /Marker as the step, and at every step to
     * /Static as the step plus 0.25, so rows of different prims differ.
     */
    std::string attribute = "position";
    /** @brief Write local transforms that lift by the value, instead of the value as a number. */
    bool matrices = false;
    /** @brief Also write "step k" to /Body's label. */
    bool labels = false;
    /** @brief Also write the step plus 0.5 to /Body's speed and the step plus 0.75 to /Marker's, at every step. */
    bool speeds = false;
    /** @brief Also write 1 as an integer to /Body's kind and 1.5 to /Marker's, at every step. */
    bool kinds = false;
    /** @brief With kinds, the step from which /Marker's kind is 2.5 instead, or -1 for none. */
    int kindChangeStep = -1;
    /** @brief Also write "fixed" to /Marker's name, at every step. */
    bool names = false;
    /**
     * @brief The step at which the host removes /Marker, which held 1.5 as its tag until then, and /Static holds
     * that tag from then on, or -1 for none. /Marker's other values are no longer written once it is removed.
     */
    int tagMoveStep = -1;
};

/**
 * @brief A World State service that forwards every call to another, with its metadata, and counts the reads that
 * select every counted attribute.
 */
class CountingProxy final : public nvidia::omniverse::simulation::worldstate::v1::WorldStateService::Service
{
public:
    CountingProxy(const std::string& target, std::vector<std::string> counted)
        : m_stub(nvidia::omniverse::simulation::worldstate::v1::WorldStateService::NewStub(
              ::grpc::CreateChannel(target, ::grpc::InsecureChannelCredentials()))),
          m_counted(std::move(counted))
    {
    }

    ::grpc::Status ReadWorldState(::grpc::ServerContext* context,
                                  const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest* request,
                                  nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse* response) override
    {
        const auto& select = request->read().select();
        if (std::all_of(m_counted.begin(), m_counted.end(),
                        [&](const std::string& attribute)
                        { return std::find(select.begin(), select.end(), attribute) != select.end(); }))
        {
            ++reads;
        }
        return _forward(
            *context, [&](::grpc::ClientContext& call) { return m_stub->ReadWorldState(&call, *request, response); });
    }

    ::grpc::Status WriteWorldState(::grpc::ServerContext* context,
                                   const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest* request,
                                   nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse* response) override
    {
        return _forward(
            *context, [&](::grpc::ClientContext& call) { return m_stub->WriteWorldState(&call, *request, response); });
    }

    ::grpc::Status ReadSimulationTime(
        ::grpc::ServerContext* context,
        const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest* request,
        nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse* response) override
    {
        return _forward(*context, [&](::grpc::ClientContext& call)
                        { return m_stub->ReadSimulationTime(&call, *request, response); });
    }

    /** @brief Reads that selected every counted attribute. */
    std::atomic<int> reads{ 0 };

private:
    template <class Call>
    static ::grpc::Status _forward(::grpc::ServerContext& context, Call&& call)
    {
        const auto text = [](const ::grpc::string_ref& value) { return std::string(value.data(), value.size()); };
        const auto reserved = [](const std::string& key) { return key.rfind("grpc-", 0) == 0 || key == "user-agent"; };
        ::grpc::ClientContext forwarded;
        for (const auto& [key, value] : context.client_metadata())
        {
            if (!reserved(text(key)))
            {
                forwarded.AddMetadata(text(key), text(value));
            }
        }
        forwarded.set_deadline(context.deadline());
        const auto status = call(forwarded);
        for (const auto& [key, value] : forwarded.GetServerInitialMetadata())
        {
            if (!reserved(text(key)))
            {
                context.AddInitialMetadata(text(key), text(value));
            }
        }
        for (const auto& [key, value] : forwarded.GetServerTrailingMetadata())
        {
            if (!reserved(text(key)))
            {
                context.AddTrailingMetadata(text(key), text(value));
            }
        }
        return status;
    }

    std::unique_ptr<nvidia::omniverse::simulation::worldstate::v1::WorldStateService::Stub> m_stub;
    std::vector<std::string> m_counted;
};

/**
 * @class UnlistingEndpoint
 * @brief A host's endpoint for a participant that cannot list prims by a predicate, as a simulation without HAS
 * reads: every read other than of a path list is not supported.
 */
class UnlistingEndpoint final : public interfaces::details::IExecutionEndpoint
{
public:
    explicit UnlistingEndpoint(std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint)
        : m_endpoint(std::move(endpoint))
    {
    }

    interfaces::Result<bool> open(const interfaces::details::ExecutionCallContext& context) override
    {
        return m_endpoint->open(context);
    }

    interfaces::Result<void> stageWrite(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> time) override
    {
        return m_endpoint->stageWrite(paths, attribute, values, time);
    }

    interfaces::Result<void> stageStructure(const std::vector<std::string>& paths, const std::string& source) override
    {
        return m_endpoint->stageStructure(paths, source);
    }

    interfaces::Result<void> write(const interfaces::details::StepWrite& step,
                                   const interfaces::details::ExecutionCallContext& context) override
    {
        return m_endpoint->write(step, context);
    }

    interfaces::Result<interfaces::details::ActivationReply> waitForActivation(
        const interfaces::details::ExecutionCallContext& context) override
    {
        return m_endpoint->waitForActivation(context);
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) override
    {
        if (!interfaces::details::QueryAccess::requirePathList(paths))
        {
            return interfaces::Unexpected(
                interfaces::Status{ StatusCode::eNotSupported, "This host lists no prims by a predicate", {} });
        }
        return m_endpoint->read(paths, attribute, time);
    }

    interfaces::Timestamp getCurrentTime() const override
    {
        return m_endpoint->getCurrentTime();
    }

    interfaces::Result<interfaces::details::EndpointBinding> getBinding() const override
    {
        return m_endpoint->getBinding();
    }

    uint64_t getEpoch() const override
    {
        return m_endpoint->getEpoch();
    }

    interfaces::Result<void> participantFailed(std::string_view message) override
    {
        return m_endpoint->participantFailed(message);
    }

    void close() noexcept override
    {
        m_endpoint->close();
    }

private:
    std::shared_ptr<interfaces::details::IExecutionEndpoint> m_endpoint;
};

/** @brief How the host of a SyncFixture serves the joined process. */
struct SyncHost
{
    /** @brief The attributes that each read the proxy counts selects. */
    std::vector<std::string> counted{ "label" };
    /** @brief Whether the host can list the prims that hold an attribute. */
    bool listsHolders = true;
    /** @brief Prims, without attributes, that only the host's stage defines. */
    std::vector<std::string> hostPrims;
};

/**
 * @brief A host whose fake physics, a view at 60 Hz and position 1, writes its step count at each step, and that
 * serves the recorder at 30 Hz and position 2 to a joined process, which runs it on its own stage.
 */
struct SyncFixture
{
    SyncFixture(std::vector<nativeapi::NativeInput> synced,
                std::shared_ptr<Recorder> participant,
                PhysicsWrites writes = {},
                bool attachLater = false,
                SyncHost serving = {})
        : hostStage(makeSyncStage()), joinedStage(makeSyncStage()), recorder(std::move(participant))
    {
        for (const auto& path : serving.hostPrims)
        {
            ovstage::definePrim(hostStage, path, "Scope");
        }
        host = std::make_shared<runtime::Simulation>(hostStage, 60s, 15s);
        REQUIRE(host->create());
        REQUIRE(host->attachParticipant("recorder", false, 2, {}, true));
        REQUIRE(host->attachParticipant("physics", false, 1));
        physics = host->bindView({ "physics", interfaces::RationalRate{ 60, 1 } }).getValue();
        listener = transport::GrpcListener::create({}).getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { listener };
        config.bindParticipant = [simulation = host, listsHolders = serving.listsHolders](const std::string& participantId)
            -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
        {
            if (participantId != "recorder")
            {
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotFound, "not served", {} });
            }
            auto bound = simulation->bindEndpoint(interfaces::SimulationViewContext{ "recorder", g_kRecorderRate });
            if (!bound || listsHolders)
            {
                return bound;
            }
            return std::shared_ptr<interfaces::details::IExecutionEndpoint>(
                std::make_shared<UnlistingEndpoint>(std::move(bound.getValue())));
        };
        auto hostContext =
            isaacsim::context::local::makeLocalContext(hostStage, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE(hostContext.hasValue());
        auto started = server::SimulationServer::start(host, hostContext.getValue(), config);
        REQUIRE(started.hasValue());
        grpcServer = std::move(started.getValue());
        // The joined process reaches the host through a proxy that counts its reads.
        proxy = std::make_unique<CountingProxy>(
            "127.0.0.1:" + std::to_string(listener->getPort()), std::move(serving.counted));
        int proxyPort = 0;
        ::grpc::ServerBuilder builder;
        builder.AddListeningPort("127.0.0.1:0", ::grpc::InsecureServerCredentials(), &proxyPort);
        builder.RegisterService(proxy.get());
        proxyServer = builder.BuildAndStart();
        REQUIRE(proxyServer);
        remote::RemoteContextConfig settings;
        settings.connection = connectTo("127.0.0.1:" + std::to_string(proxyPort));
        settings.simulationId = "sim";
        settings.pollInterval = 50ms;
        settings.syncedInputs = std::move(synced);
        auto made = remote::makeRemoteContext(settings, joinedStage, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE_MESSAGE(made.hasValue(), (made ? std::string() : made.getError().message));
        context = made.getValue();
        joined = context->getSimulation();
        REQUIRE(joined->create());
        if (!attachLater)
        {
            attachRecorder();
        }
        // Started last, so a failed requirement above cannot leave the physics waiting for a run that nothing stops.
        stepping = std::async(
            std::launch::async,
            [this, writes]
            {
                const auto value = [&](double step) { return writes.matrices ? lifted(step) : number(step); };
                for (int step = 0; physics->step().getValue(); ++step)
                {
                    ++physicsSteps;
                    physics->write(std::string("/Body"), writes.attribute, value(step)).getValue();
                    physics->write(std::string("/Static"), writes.attribute, value(step + 0.25)).getValue();
                    const bool moved = writes.tagMoveStep >= 0 && step >= writes.tagMoveStep;
                    if (writes.tagMoveStep >= 0)
                    {
                        if (step == writes.tagMoveStep)
                        {
                            physics->removePrim(interfaces::Query("/Marker")).getValue();
                        }
                        physics->write(std::string(moved ? "/Static" : "/Marker"), "tag", number(1.5)).getValue();
                    }
                    if (moved)
                    {
                        continue;
                    }
                    if (step % 2 == 1)
                    {
                        physics->write(std::string("/Marker"), writes.attribute, value(step)).getValue();
                    }
                    if (writes.kinds)
                    {
                        physics
                            ->write(std::string("/Body"), "kind", interfaces::Values(array::Array(std::vector<int>{ 1 })))
                            .getValue();
                        const bool changed = writes.kindChangeStep >= 0 && step >= writes.kindChangeStep;
                        physics->write(std::string("/Marker"), "kind", number(changed ? 2.5 : 1.5)).getValue();
                    }
                    if (writes.names)
                    {
                        physics
                            ->write(std::string("/Marker"), "name",
                                    interfaces::Values(interfaces::Values::StringList{ "fixed" }))
                            .getValue();
                    }
                    if (writes.speeds)
                    {
                        physics->write(std::string("/Body"), "speed", number(step + 0.5)).getValue();
                        physics->write(std::string("/Marker"), "speed", number(step + 0.75)).getValue();
                    }
                    if (writes.labels)
                    {
                        physics
                            ->write(std::string("/Body"), "label",
                                    interfaces::Values(interfaces::Values::StringList{ "step " + std::to_string(step) }))
                            .getValue();
                    }
                }
            });
    }

    ~SyncFixture()
    {
        host->stop();
        stepping.wait();
        (void)joined->close();
        joined.reset();
        context.reset();
        proxyServer->Shutdown(std::chrono::system_clock::now() + 5s);
        proxyServer.reset();
        proxy.reset();
        grpcServer.reset();
        (void)host->close();
        physics.reset();
        host.reset();
        ovstage::closeStage(joinedStage);
        ovstage::closeStage(hostStage);
    }

    SyncFixture(const SyncFixture&) = delete;
    SyncFixture& operator=(const SyncFixture&) = delete;

    /** @brief Attach the recorder in the joined process, as the host attached it. */
    void attachRecorder()
    {
        REQUIRE(joined->attachParticipant("recorder", recorder, 2));
    }

    /** @brief Run the host to a time, stop its run, and wait until the joined process sees it end. */
    void runTo(interfaces::Timestamp time)
    {
        auto stepped = host->stepTo(time);
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        host->stop();
        CHECK(joined->wait());
    }

    int64_t hostStage;
    int64_t joinedStage;
    std::shared_ptr<Recorder> recorder;
    std::shared_ptr<runtime::Simulation> host;
    std::shared_ptr<runtime::SimulationView> physics;
    /** @brief Steps the fake physics started. */
    std::atomic<int> physicsSteps{ 0 };
    std::future<void> stepping;
    std::shared_ptr<transport::GrpcListener> listener;
    std::unique_ptr<server::SimulationServer> grpcServer;
    std::unique_ptr<CountingProxy> proxy;
    std::unique_ptr<::grpc::Server> proxyServer;
    std::shared_ptr<remote::RemoteContext> context;
    std::shared_ptr<runtime::Simulation> joined;
};

} // namespace

TEST_SUITE("isaacsim.context.remote joined simulation")
{
    TEST_CASE("A joined native participant has an exclusive run identity and refuses external local inputs")
    {
        std::vector<uint64_t> runs;
        for (int iteration = 0; iteration < 2; ++iteration)
        {
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            REQUIRE(joined.host.simulation->stepTo(20'000'000));
            const auto run = ovstage::runInputId(joined.stageId);
            CHECK_NE(run, 0u);
            const auto input = ovstage::findRunInput(joined.stageId);
            REQUIRE(input);
            CHECK_THROWS_AS(ovstage::definePrim(joined.stageId, "/External", "Xform"), std::logic_error);
            const auto refused = input->writeInput(interfaces::Query("/Body"), "position", number(99.0), std::nullopt);
            REQUIRE_FALSE(refused.hasValue());
            CHECK_EQ(refused.getError().code, StatusCode::ePreconditionFailed);
            const auto timed = input->writeInput(interfaces::Query("/Body"), "position", number(99.0), 40'000'000);
            CHECK_EQ(timed.getError().code, StatusCode::ePreconditionFailed);
            const auto batch = input->writeInputBatch(
                { interfaces::AttributeWrite{ interfaces::Query("/Body"), "position", number(99.0) } }, std::nullopt);
            CHECK_EQ(batch.getError().code, StatusCode::ePreconditionFailed);
            // Contexts serve the copy as without a simulation, so its lease reports no run.
            const auto lease = input->acquire();
            REQUIRE(lease);
            CHECK_FALSE(lease.getValue().isRunning());
            // The run is the stage's one simulation.
            const auto local = runtime::makeSimulation(joined.stageId);
            REQUIRE_FALSE(local);
            CHECK_EQ(local.getError().code, StatusCode::ePreconditionFailed);
            // The host publishes the run's data: the local copy answers only untimed reads of its structure, and
            // refuses timed reads and reads of data, pointing at the remote context.
            const auto type =
                ovstage::readPublished(joined.stageId, interfaces::Query("/Body"), "usd-prim-type", std::nullopt);
            REQUIRE_MESSAGE(type.hasValue(), (type ? std::string() : type.getError().message));
            CHECK_EQ(textOf(type.getValue()), "Xform");
            CHECK_EQ(
                ovstage::readPublished(joined.stageId, interfaces::Query("/Body"), "usd-prim-type", 0).getError().code,
                StatusCode::ePreconditionFailed);
            const auto data =
                ovstage::readPublished(joined.stageId, interfaces::Query("/Body"), "position", std::nullopt);
            REQUIRE_FALSE(data.hasValue());
            CHECK_EQ(data.getError().code, StatusCode::ePreconditionFailed);
            CHECK_NE(data.getError().message.find("RemoteContext"), std::string::npos);
            CHECK_EQ(ovstage::readPublishedAttributes(joined.stageId, interfaces::Query("/Body"), { "position" }, 0)
                         .getError()
                         .code,
                     StatusCode::ePreconditionFailed);
            // The remote context still resolves the copy's prims meanwhile.
            const auto path = joined.context->read(interfaces::Query("/Body"), "usd-path");
            REQUIRE_MESSAGE(path.hasValue(), (path ? std::string() : path.getError().message));
            CHECK_EQ(textOf(path.getValue()), "/Body");
            // Declining an external edit must neither mutate the host nor end the participant's run.
            REQUIRE(joined.host.simulation->stepTo(40'000'000));
            CHECK_EQ(ovstage::runInputId(joined.stageId), run);
            CHECK_EQ(numberOf(joined.host.read("/Body", "position").getValue()), 0.0);
            CHECK_EQ(textOf(joined.host.read("/Body", "label").getValue()), "step 5");
            joined.host.simulation->stop();
            REQUIRE(joined.simulation->wait());
            REQUIRE(joined.simulation->close());
            // The run's end releases the stage, for authoring and for a local simulation.
            CHECK_EQ(ovstage::runInputId(joined.stageId), 0u);
            CHECK_FALSE(ovstage::findRunInput(joined.stageId));
            CHECK_NOTHROW(ovstage::definePrim(joined.stageId, "/External", "Xform"));
            auto replacement = runtime::makeSimulation(joined.stageId);
            REQUIRE(replacement);
            REQUIRE(replacement.getValue()->close());
            runs.push_back(run);
        }
        CHECK_NE(runs[0], runs[1]);
    }

    TEST_CASE("A local simulation over a joined participant's stage, even one not started, fails the joined run")
    {
        Joined joined;
        auto local = runtime::makeSimulation(joined.stageId);
        REQUIRE(local);
        auto integrator = std::make_shared<Integrator>();
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
        CHECK_FALSE(joined.host.simulation->stepTo(20'000'000));
        // The joined part has failed by now; stopping the host keeps that failure, and ends a run that went on.
        joined.host.simulation->stop();
        const auto ended = joined.simulation->wait();
        REQUIRE_FALSE(ended);
        CHECK_EQ(ended.getError().code, StatusCode::ePreconditionFailed);
        CHECK_FALSE(ovstage::findRunInput(joined.stageId));
        // The local simulation keeps the stage until it is closed.
        REQUIRE(local.getValue()->close());
        CHECK(runtime::makeSimulation(joined.stageId));
    }

    TEST_CASE("Received reset-local poses create a local transform journal without forwarding it")
    {
        for (const bool reset : { false, true })
        {
            CAPTURE(reset);
            auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "omni:xform" });
            recorder->inputs = { { { "/Body" }, "omni:xform" }, { { "/Body" }, "omni:resetXformStack" } };
            PhysicsWrites writes;
            writes.attribute = "omni:xform";
            writes.matrices = true;
            SyncFixture fixture({}, recorder, writes);
            ovstage::setXformResetXformStacks(fixture.hostStage, { "/Body" }, { reset });
            fixture.runTo(100'000'000);
            const auto seen = recorder->getSeen();
            REQUIRE_FALSE(seen.empty());
            const auto& pose = seen.back().values.at("omni:xform").at("/Body");
            CHECK_EQ(liftOf(pose), 6.0);
            auto local = ovstage::WorldState::create(fixture.joinedStage).getValue();
            const auto floor = local->getWriteFloor().getValue();
            auto journal = local->read(interfaces::Query(nativeapi::g_kTransformJournalPrimPath),
                                       nativeapi::g_kTransformJournalAttribute, floor);
            if (!reset)
            {
                CHECK_FALSE(journal);
            }
            else
            {
                REQUIRE(journal);
                const auto bytes =
                    std::get<array::Array>(journal.getValue().getStorage()).flatten().get<std::vector<uint8_t>>();
                REQUIRE_EQ(
                    bytes.size(), sizeof(nativeapi::TransformJournalHeader) + sizeof(nativeapi::TransformJournalEntry));
                nativeapi::TransformJournalHeader header;
                nativeapi::TransformJournalEntry entry;
                std::memcpy(&header, bytes.data(), sizeof(header));
                std::memcpy(&entry, bytes.data() + sizeof(header), sizeof(entry));
                CHECK_EQ(header.magic, nativeapi::g_kTransformJournalMagic);
                CHECK_EQ(header.version, nativeapi::g_kTransformJournalVersion);
                CHECK_NE(header.generation, 0u);
                CHECK_EQ(header.entryCount, 1u);
                CHECK(header.ordinal <= floor);
                CHECK(header.baseOrdinal < header.ordinal);
                CHECK_NE(entry.primPath, 0u);
                const auto expected = std::get<array::Array>(pose.getStorage()).flatten().get<std::vector<double>>();
                REQUIRE_EQ(expected.size(), 16u);
                CHECK_EQ(std::memcmp(entry.worldMatrix, expected.data(), sizeof(entry.worldMatrix)), 0);
                // The unchanged reset flag was written once, so later activations publish only the moving pose.
                const auto rows =
                    local->readAttributes({ "/Body" }, { "omni:xform", "omni:resetXformStack" }, floor).getValue();
                REQUIRE_EQ(rows.size(), 2u);
                REQUIRE_EQ(rows[0].publicationOrdinals.size(), 1u);
                REQUIRE_EQ(rows[1].publicationOrdinals.size(), 1u);
                CHECK_GE(seen.size(), 3u);
                CHECK_LT(rows[1].publicationOrdinals[0], rows[0].publicationOrdinals[0]);
            }
            CHECK_FALSE(ovstage::isPrimValid(fixture.hostStage, nativeapi::g_kTransformJournalPrimPath));
        }
    }

    TEST_CASE("Received poses of prims that do not all reset their stack journal the resetting ones and break the pose")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "omni:xform" });
        recorder->inputs = { { { "/Body", "/Static" }, "omni:xform" }, { { "/Body" }, "omni:resetXformStack" } };
        recorder->report = nativeapi::NativeOutputWrites::eNone;
        PhysicsWrites writes;
        writes.attribute = "omni:xform";
        writes.matrices = true;
        SyncFixture fixture({}, recorder, writes);
        ovstage::setXformResetXformStacks(fixture.hostStage, { "/Body" }, { true });
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 4u);
        for (size_t index = 2; index < seen.size(); ++index)
        {
            CAPTURE(index);
            requireWellFormed(seen[index].record, seen[index].input);
            // /Static's received transform is in no journal, so the pose breaks where the poses were written.
            CHECK_EQ(seen[index].record[3], static_cast<int64_t>(seen[index].input));
        }
        auto local = ovstage::WorldState::create(fixture.joinedStage).getValue();
        const auto floor = local->getWriteFloor().getValue();
        auto journal = local->read(
            interfaces::Query(nativeapi::g_kTransformJournalPrimPath), nativeapi::g_kTransformJournalAttribute, floor);
        REQUIRE(journal);
        const auto bytes = std::get<array::Array>(journal.getValue().getStorage()).flatten().get<std::vector<uint8_t>>();
        REQUIRE_EQ(bytes.size(), sizeof(nativeapi::TransformJournalHeader) + sizeof(nativeapi::TransformJournalEntry));
        nativeapi::TransformJournalHeader header;
        nativeapi::TransformJournalEntry entry;
        std::memcpy(&header, bytes.data(), sizeof(header));
        std::memcpy(&entry, bytes.data() + sizeof(header), sizeof(entry));
        CHECK_EQ(header.entryCount, 1u);
        CHECK(header.ordinal <= floor);
        const auto pose = std::get<array::Array>(seen.back().values.at("omni:xform").at("/Body").getStorage()).flatten();
        const auto expected = pose.get<std::vector<double>>();
        REQUIRE_EQ(expected.size(), 16u);
        CHECK_EQ(std::memcmp(entry.worldMatrix, expected.data(), sizeof(entry.worldMatrix)), 0);
        CHECK_FALSE(ovstage::isPrimValid(fixture.hostStage, nativeapi::g_kTransformJournalPrimPath));
    }

    TEST_CASE("A native participant of a joined simulation runs as it would in the host's process")
    {
        const auto local = runIntegrator(false);
        const auto joined = runIntegrator(true);
        // The integrator reads the command of its own time, written at position 1, before the reader at position 3.
        REQUIRE(local.positions.size() >= 5u);
        CHECK_EQ(std::vector<double>(local.positions.begin(), local.positions.begin() + 5),
                 std::vector<double>{ 1, 3, 6, 10, 15 });
        // Outputs of several types reach the host.
        CHECK_EQ(joined.positions, local.positions);
        CHECK_EQ(joined.label, local.label);
    }

    TEST_CASE("A joined native worker receives every activation and publishes only at its output rate")
    {
        const interfaces::RationalRate rate{ 25, 1 };
        Joined joined(true, rate);
        auto integrator = std::make_shared<Integrator>();
        integrator->rateAware = true;
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2, rate));

        REQUIRE(joined.host.simulation->stepTo(3 * g_kPeriod));
        CHECK_EQ(textOf(joined.host.read("/Body", "label").getValue()), "step 1");
        REQUIRE(joined.host.simulation->stepTo(4 * g_kPeriod));
        CHECK_EQ(textOf(joined.host.read("/Body", "label").getValue()), "step 5");
        joined.host.simulation->stop();
        REQUIRE(joined.simulation->wait());
        REQUIRE(joined.simulation->close());
        CHECK(integrator->publishes == std::vector<bool>{ true, false, false, false, true });
    }

    TEST_CASE("A joined native worker reporting output between its output slots fails")
    {
        const interfaces::RationalRate rate{ 25, 1 };
        Joined joined(true, rate);
        auto integrator = std::make_shared<Integrator>();
        integrator->rateAware = true;
        integrator->claimsSkippedOutput = true;
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2, rate));
        const auto stepped = joined.host.simulation->stepTo(3 * g_kPeriod);
        // Stop the host so the joined run ends even if the output is wrongly accepted.
        joined.host.simulation->stop();
        CHECK_FALSE(stepped);
        auto ended = joined.simulation->wait();
        REQUIRE_FALSE(ended);
        CHECK(ended.getError().message.find("outside its output schedule") != std::string::npos);
    }

    TEST_CASE("A joined simulation rejects an unusable output rate before reserving the attachment identity")
    {
        Joined joined;
        auto integrator = std::make_shared<Integrator>();
        SUBCASE("The native participant has no sparse output support")
        {
            const auto result =
                joined.simulation->attachParticipant("integrator", integrator, 2, interfaces::RationalRate{ 25, 1 });
            REQUIRE_FALSE(result);
            CHECK_EQ(result.getError().code, StatusCode::eNotSupported);
        }
        SUBCASE("The output period is invalid")
        {
            integrator->rateAware = true;
            const auto result =
                joined.simulation->attachParticipant("integrator", integrator, 2, interfaces::RationalRate{ 0, 1 });
            REQUIRE_FALSE(result);
            CHECK_EQ(result.getError().code, StatusCode::eInvalidArgument);
        }
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
        REQUIRE(joined.host.simulation->stepTo(g_kPeriod));
        CHECK_EQ(textOf(joined.host.read("/Body", "label").getValue()), "step 2");
    }

    TEST_CASE("A declared input over several prims keeps the rows of the prims that hold the attribute")
    {
        const std::vector<nativeapi::NativeInput> inputs{ { { "/Controller", "/Body" }, "command" } };
        const auto local = runIntegrator(false, inputs);
        const auto joined = runIntegrator(true, inputs);
        REQUIRE_FALSE(local.positions.empty());
        CHECK_EQ(joined.positions, local.positions);
    }

    TEST_CASE("Declared inputs with no prims or a repeated prim run as in the host's process")
    {
        const std::vector<nativeapi::NativeInput> inputs{ { {}, "command" },
                                                          { { "/Controller", "/Controller" }, "command" } };
        const auto local = runIntegrator(false, inputs);
        const auto joined = runIntegrator(true, inputs);
        REQUIRE_FALSE(local.positions.empty());
        CHECK_EQ(joined.positions, local.positions);
    }

    TEST_CASE("A prim of a declared input that gains the attribute during the run is brought in from then on")
    {
        const std::vector<nativeapi::NativeInput> inputs{ { { "/Controller", "/Body" }, "command" } };
        const auto local = runIntegrator(false, inputs, true);
        const auto joined = runIntegrator(true, inputs, true);
        REQUIRE(local.positions.size() >= 3u);
        CHECK_EQ(local.positions[0], 0.0);
        CHECK_EQ(local.positions[1], 2.0);
        CHECK_EQ(joined.positions, local.positions);
    }

    TEST_CASE("A stage-free context rejects a native participant")
    {
        Host host({});
        auto config = host.config();
        config.stageFree = true;
        const auto context = remote::makeRemoteContext(config);
        REQUIRE(context);
        const auto simulation = context.getValue()->getSimulation();
        REQUIRE(simulation->create());
        const auto attached = simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 2);
        REQUIRE_FALSE(attached);
        CHECK_EQ(attached.getError().code, StatusCode::eNotSupported);
    }

    TEST_CASE("A native participant needs the host's initialization activation and binding")
    {
        SUBCASE("No initialization activation")
        {
            Joined joined(false);
            REQUIRE(joined.simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 2));
            // The host's run fails instead of waiting for the participant, and so does this process's part.
            auto stepped = joined.host.simulation->step(interfaces::Duration(50'000'000));
            REQUIRE_FALSE(stepped);
            CHECK(stepped.getError().message.find("initialization activation") != std::string::npos);
            auto ended = joined.simulation->wait();
            REQUIRE_FALSE(ended);
            CHECK_EQ(ended.getError().code, StatusCode::eInvalidArgument);
        }
        SUBCASE("Another position")
        {
            Joined joined;
            REQUIRE(joined.simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 5));
            CHECK_FALSE(joined.host.simulation->step(interfaces::Duration(50'000'000)));
            CHECK_EQ(joined.simulation->wait().getError().code, StatusCode::eInvalidArgument);
        }
        SUBCASE("An output rate the participant does not support")
        {
            Joined joined(true, interfaces::RationalRate{ 25, 1 });
            REQUIRE(joined.simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 2));
            CHECK_FALSE(joined.host.simulation->step(interfaces::Duration(50'000'000)));
            const auto waited = joined.simulation->wait();
            REQUIRE_FALSE(waited);
            CHECK_EQ(waited.getError().code, StatusCode::eNotSupported);
        }
        SUBCASE("Reactive")
        {
            Joined joined;
            CHECK_EQ(joined.simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 2, true, {})
                         .getError()
                         .code,
                     StatusCode::eNotSupported);
        }
    }

    TEST_CASE("A joined native participant that cannot open its part is named to the host by a running view")
    {
        const interfaces::RationalRate rate{ 100, 1 };
        Host host({ { "viewer", rate }, { "integrator", rate } });
        // The host serves the identity but has no slot for it.
        REQUIRE(host.simulation->attachParticipant("viewer", false, 1));
        const auto stageId = makeStage();
        auto context = host.join(stageId);
        auto joined = context->getSimulation();
        REQUIRE(joined->create());
        REQUIRE(joined->attachParticipant("viewer", false, 1));
        auto view = joined->bindView({ "viewer", rate }).getValue();
        auto viewing = std::async(std::launch::async,
                                  [view]
                                  {
                                      while (view->step().getValue())
                                      {
                                      }
                                  });
        // Reported only when the host does not name the participant, to tell how that run ended (flaky on CI).
        bool named = true;
        auto hostState = interfaces::SimulationState::eCreated;
        {
            const StopOnExit stop{ *host.simulation };
            REQUIRE(host.simulation->step(interfaces::Duration(30'000'000)));
            // Attached once the view takes part: its endpoint cannot open without a host slot, so it cannot report its
            // failure itself.
            REQUIRE(joined->attachParticipant("integrator", std::make_shared<Integrator>(), 2));
            // The integrator fails once its endpoint tried to open, which a step of the host may end before.
            const auto started = std::chrono::steady_clock::now();
            auto stepped = stepUntilFailed(*host.simulation, 5s);
            const auto elapsed = std::chrono::steady_clock::now() - started;
            REQUIRE_FALSE(stepped);
            // The view leaves with the failure, so the host fails at once and names the failed participant, instead
            // of timing out the view's activation after 15 s.
            const auto& message = stepped.getError().message;
            hostState = host.simulation->getState();
            named = message.find("'integrator'") != std::string::npos;
            CHECK_MESSAGE(message.find("'integrator'") != std::string::npos, message);
            CHECK_LT(elapsed, 5s);
        }
        REQUIRE(viewing.wait_for(30s) == std::future_status::ready);
        const auto ended = joined->wait();
        CHECK_FALSE(ended);
        if (!named)
        {
            // States: 1 eCreated, 2 eRunning, 3 eCompleted, 4 eFailed, 5 ePaused. A joined part ends without a report
            // when its call fails with eStopped or a status marked as the run's failure (endsRun()).
            const bool runFailed =
                !ended && ended.getError().details.count(std::string(interfaces::details::g_kRunFailedDetail)) > 0;
            MESSAGE("host state after the failed step: "
                    << static_cast<int>(hostState) << "; joined state: " << static_cast<int>(joined->getState())
                    << "; joined part ended with: "
                    << (ended ? std::string("success") :
                                "code " + std::to_string(static_cast<int>(ended.getError().code)) +
                                    (runFailed ? " (run failed) " : " ") + ended.getError().message));
        }
        (void)joined->close();
        joined.reset();
        context.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("The end of a joined process's part ends the host's run, and the host's failure ends that part")
    {
        SUBCASE("The host fails")
        {
            Joined joined;
            REQUIRE(joined.simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 2));
            REQUIRE(joined.host.simulation->stepTo(20'000'000));
            joined.host.simulation->fail(interfaces::Status{ StatusCode::eInternalError, "host broke", {} });
            auto ended = joined.simulation->wait();
            REQUIRE_FALSE(ended);
            CHECK(ended.getError().message.find("host broke") != std::string::npos);
        }
        SUBCASE("The joined process fails")
        {
            Joined joined;
            REQUIRE(joined.simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 2));
            REQUIRE(joined.host.simulation->stepTo(20'000'000));
            joined.simulation->fail(interfaces::Status{ StatusCode::eInternalError, "joined broke", {} });
            auto stepped = joined.host.simulation->stepTo(40'000'000);
            REQUIRE_FALSE(stepped);
            CHECK(stepped.getError().message.find("joined broke") != std::string::npos);
            CHECK_EQ(joined.simulation->wait().getError().message, "joined broke");
        }
        SUBCASE("The joined process stops in the middle of the run")
        {
            Joined joined;
            REQUIRE(joined.simulation->attachParticipant("integrator", std::make_shared<Integrator>(), 2));
            REQUIRE(joined.host.simulation->stepTo(20'000'000));
            joined.simulation->stop();
            // The host's run does not wait for a participant that left.
            CHECK_FALSE(joined.host.simulation->stepTo(40'000'000));
            CHECK(joined.simulation->wait());
        }
        SUBCASE("The participant releases the last reference to the joined simulation on its worker")
        {
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            integrator->owner = std::move(joined.simulation);
            joined.context.reset();
            // The simulation ends this process's part as it goes, which fails the host's run, and closes the
            // participant on its worker.
            CHECK_FALSE(joined.host.simulation->stepTo(40'000'000));
            const auto deadline = std::chrono::steady_clock::now() + 5s;
            while (integrator->closes.load() == 0 && std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(10ms);
            }
            CHECK_EQ(integrator->closes.load(), 1);
        }
    }

    TEST_CASE("A native participant runs on the stage the context made, which stays open while the participant runs")
    {
        Host host({ { "integrator", interfaces::RationalRate{ 100, 1 } } });
        REQUIRE(host.simulation->attachParticipant("integrator", false, 2, {}, true));
        const StopOnExit stopHost{ *host.simulation };
        auto context = host.join();
        REQUIRE(context->create());
        REQUIRE(context->definePrim(std::string("/Controller"), "Xform"));
        REQUIRE(context->definePrim(std::string("/Body"), "Xform"));
        REQUIRE(context->finalize());
        const auto stageId = context->getStageId();
        auto simulation = context->getSimulation();
        REQUIRE(simulation->create());
        auto integrator = std::make_shared<Integrator>();
        REQUIRE(simulation->attachParticipant("integrator", integrator, 2));

        SUBCASE("Releasing the context before the participant initializes")
        {
            context.reset();
            CHECK(ovstage::WorldState::create(stageId));
            // The participant holds the simulation, a cycle that only its release breaks.
            integrator->owner = simulation;
            const std::weak_ptr<Integrator> participant = integrator;
            const std::weak_ptr<runtime::Simulation> released = simulation;
            // The host never stepped, so the participant has not initialized, and none can once it is closed.
            REQUIRE_EQ(integrator->initializations.load(), 0);
            integrator.reset();
            // Closed through a pointer that does not own it, the simulation goes as its participant is released.
            auto* const closing = simulation.get();
            simulation.reset();
            REQUIRE(closing->close());
            // A participant that never initialized is released with its stage all the same.
            CHECK(participant.expired());
            CHECK(released.expired());
            CHECK_FALSE(ovstage::WorldState::create(stageId));
        }
        SUBCASE("Closing a context that only its participant holds")
        {
            integrator->context = context;
            const std::weak_ptr<remote::RemoteContext> released = context;
            REQUIRE_EQ(integrator->initializations.load(), 0);
            integrator.reset();
            simulation.reset();
            auto* const closing = context.get();
            context.reset();
            // The context goes as the simulation releases its participant, and its close() still closes the stage.
            REQUIRE(closing->close());
            CHECK(released.expired());
            CHECK_FALSE(ovstage::WorldState::create(stageId));
        }
        SUBCASE("Releasing the context")
        {
            REQUIRE(host.simulation->stepTo(20'000'000));
            const auto before = textOf(host.read("/Body", "label").getValue());
            context.reset();
            // The participant keeps running on the stage.
            CHECK(ovstage::WorldState::create(stageId));
            REQUIRE(host.simulation->stepTo(40'000'000));
            CHECK_NE(textOf(host.read("/Body", "label").getValue()), before);
            REQUIRE(simulation->close());
            CHECK_EQ(integrator->closes.load(), 1);
            // The closed participant released the stage, the last reference to it.
            CHECK_FALSE(ovstage::WorldState::create(stageId));
        }
        SUBCASE("Closing the context")
        {
            REQUIRE(host.simulation->stepTo(20'000'000));
            REQUIRE(context->close());
            CHECK_EQ(integrator->closes.load(), 1);
            CHECK_EQ(simulation->getState(), interfaces::SimulationState::eCompleted);
            CHECK_FALSE(context->isSimulating());
            CHECK_FALSE(ovstage::WorldState::create(stageId));
            CHECK_FALSE(host.simulation->stepTo(40'000'000));
        }
    }

    TEST_CASE("Closing a context before it simulates leaves its simulation open")
    {
        Host host({ { "integrator", interfaces::RationalRate{ 100, 1 } } });
        auto context = host.join();
        auto simulation = context->getSimulation();
        REQUIRE(simulation->create());
        // A context of views only has no stage to close.
        CHECK_EQ(context->close().getError().code, StatusCode::ePreconditionFailed);
        REQUIRE(context->create());
        REQUIRE(context->close());
        // The host accepts no control, so its run state is unknown to a process without participants.
        CHECK_EQ(simulation->getState(), interfaces::SimulationState::eUnspecified);
        REQUIRE(simulation->close());
    }

    TEST_CASE("A joined simulation without participants plays, pauses, steps and stops a host that accepts control")
    {
        Host host({}, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<void> producing;
        const StopOnExit stopHost{ *host.simulation };
        producing = std::async(std::launch::async,
                               [&]
                               {
                                   for (auto stepped = producer->step(); stepped && stepped.getValue();
                                        stepped = producer->step())
                                   {
                                   }
                               });
        // A controller: a context with no stage, whose simulation drives the host's run.
        auto context = host.join();
        auto controller = context->getSimulation();
        REQUIRE(controller->create());
        CHECK_EQ(controller->getState(), interfaces::SimulationState::ePaused);

        // A bounded step runs from where the paused run stands, and returns once it got there.
        REQUIRE(controller->step(30'000'000ns));
        CHECK_EQ(host.simulation->getCurrentTime(), 30'000'000);
        CHECK_EQ(controller->getState(), interfaces::SimulationState::ePaused);
        REQUIRE(controller->stepTo(50'000'000));
        CHECK_EQ(host.simulation->getCurrentTime(), 50'000'000);
        // As a local simulation, a joined one refuses a target at or before the pause time, which the host's control
        // route would take as a command that changes nothing.
        const auto behind = controller->stepTo(50'000'000);
        REQUIRE_FALSE(behind);
        CHECK_EQ(behind.getError().code, interfaces::StatusCode::eInvalidArgument);
        const auto earlier = controller->runUntil(40'000'000);
        REQUIRE_FALSE(earlier);
        CHECK_EQ(earlier.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(host.simulation->getCurrentTime(), 50'000'000);

        // Play runs until stopped; pause holds it at the earliest time it can stop at.
        REQUIRE(controller->play());
        CHECK_EQ(controller->getState(), interfaces::SimulationState::eRunning);
        CHECK_FALSE(controller->inspectTiming().getValue().activeTarget);
        CHECK_EQ(controller->step(1ns).getError().code, interfaces::StatusCode::ePreconditionFailed);
        // Another joined simulation waits for changes of the host's run. Its poll interval is longer than any wake the
        // test allows, so a wait that missed a change between its reads would fail; play and pause alternate.
        auto settings = host.config();
        settings.pollInterval = 5s;
        auto watcherContext = remote::makeRemoteContext(settings).getValue();
        auto watcher = watcherContext->getSimulation();
        REQUIRE(watcher->create());
        for (int cycle = 0; cycle < 10; ++cycle)
        {
            const auto before = watcher->inspectTiming().getValue();
            auto watching = std::async(std::launch::async, [&] { return watcher->waitForRunChange(before, 10s); });
            std::this_thread::sleep_for(std::chrono::milliseconds(cycle % 3));
            const auto changedAt = std::chrono::steady_clock::now();
            const bool pausing = before.state == interfaces::SimulationState::eRunning;
            REQUIRE((pausing ? controller->pause() : controller->play()));
            REQUIRE(watching.wait_for(10s) == std::future_status::ready);
            CHECK(std::chrono::steady_clock::now() - changedAt < 2s);
            const auto seen = watching.get();
            REQUIRE(seen);
            CHECK(interfaces::isRunChange(before, seen.getValue()));
            waitForState(*host.simulation,
                         pausing ? interfaces::SimulationState::ePaused : interfaces::SimulationState::eRunning);
        }
        REQUIRE_EQ(host.simulation->getState(), interfaces::SimulationState::eRunning);

        // A wait for a change of the host's run wakes once the pause takes, through the host's change-wait reads.
        const auto running = controller->inspectTiming().getValue();
        auto waiting = std::async(std::launch::async, [&] { return controller->waitForRunChange(running, 10s); });
        std::this_thread::sleep_for(20ms);
        REQUIRE(controller->pause());
        REQUIRE(waiting.wait_for(10s) == std::future_status::ready);
        const auto changed = waiting.get();
        REQUIRE(changed);
        CHECK(interfaces::isRunChange(running, changed.getValue()));
        waitForState(*controller, interfaces::SimulationState::ePaused);
        const auto heldAt = host.simulation->getCurrentTime();
        CHECK_GE(heldAt, 50'000'000);

        // Run until a time without waiting, then wait for the run to stop running.
        const auto target = heldAt + 40'000'000;
        REQUIRE_EQ(controller->runUntil(target).getValue(), std::optional<interfaces::Timestamp>(target));
        waitForState(*controller, interfaces::SimulationState::ePaused);
        CHECK_EQ(host.simulation->getCurrentTime(), target);

        // An asynchronous step completes once the host's run reached its target.
        std::promise<interfaces::Result<void>> reached;
        auto waited = reached.get_future();
        auto handle = controller->stepToAsync(
            target + 20'000'000, [&](interfaces::Result<void> outcome) { reached.set_value(std::move(outcome)); });
        REQUIRE(handle);
        REQUIRE(waited.wait_for(10s) == std::future_status::ready);
        CHECK(waited.get());
        CHECK_EQ(host.simulation->getCurrentTime(), target + 20'000'000);

        // A target before the time reached pulls the run in, raised to where the host can stop, which is returned,
        // whether the host still runs to it or has already stopped there when the controller reads it.
        REQUIRE(controller->play());
        waitForState(*host.simulation, interfaces::SimulationState::eRunning);
        const auto pulledIn = controller->runUntil(0);
        REQUIRE(pulledIn);
        REQUIRE(pulledIn.getValue().has_value());
        waitForState(*controller, interfaces::SimulationState::ePaused);
        CHECK_GE(*pulledIn.getValue(), target + 20'000'000);
        CHECK_EQ(*pulledIn.getValue(), host.simulation->getCurrentTime());

        // Stop ends the host's run normally, and the controller sees it end.
        controller->stop();
        REQUIRE_EQ(host.simulation->getState(), interfaces::SimulationState::eCompleted);
        CHECK(controller->wait());
        CHECK_EQ(controller->getState(), interfaces::SimulationState::eCompleted);
        REQUIRE(producing.wait_for(10s) == std::future_status::ready);
        producing.get();
    }

    TEST_CASE("A joined step returns once the host's run passes its target, also when another controller plays")
    {
        Host host({}, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        // Declared before the guards, so a failed check releases the producer and stops the run before the futures
        // wait for it; `stepper` and the gate outlive the futures that use them.
        std::atomic<bool> played{ false };
        std::future<void> producing;
        auto stepper = host.join()->getSimulation();
        std::future<interfaces::Result<void>> stepping;
        const StopOnExit stopHost{ *host.simulation };
        const struct ReleaseOnExit
        {
            std::atomic<bool>& gate;
            ~ReleaseOnExit()
            {
                gate = true;
            }
        } releaseProducer{ played };
        // The producer holds the run until the other controller played, so the play lands while the step waits.
        producing = std::async(std::launch::async,
                               [&]
                               {
                                   waitFor(played);
                                   for (auto stepped = producer->step(); stepped && stepped.getValue();
                                        stepped = producer->step())
                                   {
                                   }
                               });
        auto player = host.join()->getSimulation();
        REQUIRE(stepper->create());
        REQUIRE(player->create());

        // The other controller makes the bounded run continuous before it reaches the step's target.
        stepping = std::async(std::launch::async, [&] { return stepper->stepTo(2'000'000'000); });
        waitForState(*host.simulation, interfaces::SimulationState::eRunning);
        REQUIRE(stepping.wait_for(0s) == std::future_status::timeout);
        REQUIRE(player->play());
        played = true;
        REQUIRE(stepping.wait_for(10s) == std::future_status::ready);
        CHECK(stepping.get());
        CHECK_GE(host.simulation->getCurrentTime(), 2'000'000'000);

        // A cancelled asynchronous step does not complete, and closing its simulation ends its wait.
        REQUIRE(player->pause());
        waitForState(*host.simulation, interfaces::SimulationState::ePaused);
        std::atomic<bool> completed{ false };
        auto handle = stepper->stepToAsync(
            host.simulation->getCurrentTime() + 1'000'000'000'000, [&](interfaces::Result<void>) { completed = true; });
        REQUIRE(handle);
        handle.getValue()->cancel();
        REQUIRE(stepper->close());
        REQUIRE(player->pause());
        std::this_thread::sleep_for(200ms);
        CHECK_FALSE(completed.load());
        player->stop();
        REQUIRE_EQ(host.simulation->getState(), interfaces::SimulationState::eCompleted);
        REQUIRE(producing.wait_for(10s) == std::future_status::ready);
        producing.get();
    }

    TEST_CASE("A controller that failed or closed no longer drives the host's run")
    {
        Host host({}, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<void> producing;
        const StopOnExit stopHost{ *host.simulation };
        producing = std::async(std::launch::async,
                               [&]
                               {
                                   for (auto stepped = producer->step(); stepped && stepped.getValue();
                                        stepped = producer->step())
                                   {
                                   }
                               });
        auto controller = host.join()->getSimulation();
        REQUIRE(controller->create());
        REQUIRE(controller->step(10'000'000ns));

        // Its own failure is its state, which wait() returns at once, and it refuses to drive the run.
        controller->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "controller broke", {} });
        CHECK_EQ(controller->getState(), interfaces::SimulationState::eFailed);
        const auto timing = controller->inspectTiming();
        REQUIRE(timing);
        CHECK_EQ(timing.getValue().state, interfaces::SimulationState::eFailed);
        CHECK_EQ(timing.getValue().currentTime, controller->getCurrentTime());
        CHECK_GE(timing.getValue().currentTime, 10'000'000);
        const auto waited = controller->wait();
        REQUIRE_FALSE(waited);
        CHECK_EQ(waited.getError().message, "controller broke");
        CHECK_EQ(controller->step(10'000'000ns).getError().message, "controller broke");
        CHECK_EQ(controller->play().getError().message, "controller broke");
        CHECK_EQ(controller->pause().getError().message, "controller broke");
        CHECK_EQ(controller->runUntil(50'000'000).getError().message, "controller broke");
        REQUIRE(controller->close());
        // Once closed, a command is refused as retired, whatever ended the process's part before.
        CHECK(interfaces::details::isRunRetired(controller->stepTo(50'000'000).getError()));
        // The host's run is untouched, and still controllable by others.
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        CHECK_EQ(host.simulation->getCurrentTime(), 10'000'000);

        // A controller that stopped leaves the run as well, after stopping it.
        auto stopper = host.join()->getSimulation();
        REQUIRE(stopper->create());
        stopper->stop();
        REQUIRE_EQ(host.simulation->getState(), interfaces::SimulationState::eCompleted);
        CHECK_EQ(stopper->play().getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK(stopper->wait());
        REQUIRE(producing.wait_for(10s) == std::future_status::ready);
        producing.get();
    }

    TEST_CASE("A joined step waits for a host that enacts its command late, and times out on one that does not")
    {
        const auto serve = [](LateHost& host)
        {
            int port = 0;
            ::grpc::ServerBuilder builder;
            builder.AddListeningPort("127.0.0.1:0", ::grpc::InsecureServerCredentials(), &port);
            builder.RegisterService(&host);
            auto grpcServer = builder.BuildAndStart();
            REQUIRE(grpcServer);
            return std::make_pair(std::move(grpcServer), port);
        };
        const auto join = [](int port, std::chrono::milliseconds deadline)
        {
            remote::RemoteContextConfig config;
            config.connection = connectTo("127.0.0.1:" + std::to_string(port));
            config.simulationId = "sim";
            config.pollInterval = 50ms;
            config.deadline = deadline;
            auto simulation = remote::makeRemoteContext(config).getValue()->getSimulation();
            REQUIRE(simulation->create());
            return simulation;
        };

        // The host starts the run several poll intervals after the command: the step waits for the run to reach its
        // target, not for the first change-wait to pass.
        {
            LateHost host(300ms);
            auto [grpcServer, port] = serve(host);
            auto controller = join(port, 10s);
            const auto started = std::chrono::steady_clock::now();
            const auto stepped = controller->step(100'000'000ns);
            REQUIRE_MESSAGE(stepped, (stepped ? std::string() : stepped.getError().message));
            CHECK(std::chrono::steady_clock::now() - started >= 300ms);
            CHECK_EQ(host.time(), 100'000'000);
            grpcServer->Shutdown();
        }
        // A host that never starts the run within the deadline: the step times out rather than claim the target.
        {
            LateHost host(2s);
            auto [grpcServer, port] = serve(host);
            auto controller = join(port, 500ms);
            const auto stepped = controller->step(100'000'000ns);
            REQUIRE_FALSE(stepped);
            CHECK_EQ(stepped.getError().code, interfaces::StatusCode::eTimeout);
            CHECK_EQ(host.time(), 0);
            grpcServer->Shutdown();
        }
        // This process closes while an asynchronous step's waiter is inside its time read: the waiter then answers
        // with this process's outcome and starts no further change-wait read, so close() does not wait a poll
        // interval for one.
        {
            LateHost host(10s);
            auto [grpcServer, port] = serve(host);
            remote::RemoteContextConfig config;
            config.connection = connectTo("127.0.0.1:" + std::to_string(port));
            config.simulationId = "sim";
            config.pollInterval = 5s;
            config.deadline = 10s;
            auto controller = remote::makeRemoteContext(config).getValue()->getSimulation();
            std::future<interfaces::Result<void>> closing;
            // Destroyed before the close, the controller and the server, which all wait for the held read, so a failed
            // check releases it.
            const struct ReleaseOnExit
            {
                LateHost& host;
                ~ReleaseOnExit()
                {
                    host.releaseTimeRead();
                }
            } releaseRead{ host };
            REQUIRE(controller->create());
            host.holdNextTimeRead();
            std::optional<interfaces::Result<void>> outcome;
            auto pending = controller->stepToAsync(
                100'000'000, [&](interfaces::Result<void> result) { outcome = std::move(result); });
            REQUIRE(pending);
            REQUIRE(host.waitForHeldTimeRead());
            closing = std::async(std::launch::async, [&] { return controller->close(); });
            // Once this process left, its state no longer reads the host either.
            waitForState(*controller, interfaces::SimulationState::eCompleted);
            const auto waitsBefore = host.changeWaits();
            const auto released = std::chrono::steady_clock::now();
            host.releaseTimeRead();
            REQUIRE(closing.wait_for(10s) == std::future_status::ready);
            CHECK(closing.get());
            CHECK(std::chrono::steady_clock::now() - released < 2s);
            CHECK_EQ(host.changeWaits(), waitsBefore);
            REQUIRE(outcome);
            CHECK(*outcome);
            grpcServer->Shutdown();
        }
        // The host's run changes right after the read a wait judges it from: the wait sees that change at once, as it
        // waits on the version of the very read it judged, not a poll interval later.
        {
            LateHost host(10s);
            auto [grpcServer, port] = serve(host);
            remote::RemoteContextConfig config;
            config.connection = connectTo("127.0.0.1:" + std::to_string(port));
            config.simulationId = "sim";
            config.pollInterval = 5s;
            config.deadline = 10s;
            auto watcher = remote::makeRemoteContext(config).getValue()->getSimulation();
            REQUIRE(watcher->create());
            const auto paused = watcher->inspectTiming().getValue();
            REQUIRE(paused.state == interfaces::SimulationState::ePaused);
            host.runAfterNextRead();
            const auto started = std::chrono::steady_clock::now();
            const auto changed = watcher->waitForRunChange(paused, 10s);
            REQUIRE(changed);
            CHECK(std::chrono::steady_clock::now() - started < 2s);
            CHECK(changed.getValue().state == interfaces::SimulationState::eRunning);
            grpcServer->Shutdown();
        }
        // Creation wakes a wait on a joined simulation not created yet; a host that cannot be read ends a wait on
        // a paused observation at once, and a wait on that observation reads it about once a slice, without spinning.
        {
            LateHost host(10s);
            auto [grpcServer, port] = serve(host);
            remote::RemoteContextConfig config;
            config.connection = connectTo("127.0.0.1:" + std::to_string(port));
            config.simulationId = "sim";
            config.pollInterval = 5s;
            config.deadline = 10s;
            auto watcher = remote::makeRemoteContext(config).getValue()->getSimulation();
            const auto created = watcher->inspectTiming().getValue();
            REQUIRE(created.state == interfaces::SimulationState::eCreated);
            auto creating = std::async(std::launch::async, [&] { return watcher->waitForRunChange(created, 10s); });
            std::this_thread::sleep_for(20ms);
            const auto createdAt = std::chrono::steady_clock::now();
            REQUIRE(watcher->create());
            REQUIRE(creating.wait_for(10s) == std::future_status::ready);
            CHECK(std::chrono::steady_clock::now() - createdAt < 2s);
            const auto paused = creating.get();
            REQUIRE(paused);
            REQUIRE(paused.getValue().state == interfaces::SimulationState::ePaused);

            host.failRunReads();
            auto started = std::chrono::steady_clock::now();
            const auto lost = watcher->waitForRunChange(paused.getValue(), 10s);
            REQUIRE(lost);
            CHECK(std::chrono::steady_clock::now() - started < 2s);
            CHECK(lost.getValue().state == interfaces::SimulationState::eUnspecified);
            const auto readsBefore = host.failedRunReads();
            started = std::chrono::steady_clock::now();
            const auto still = watcher->waitForRunChange(lost.getValue(), 1s);
            REQUIRE(still);
            CHECK(std::chrono::steady_clock::now() - started >= 900ms);
            CHECK(still.getValue().state == interfaces::SimulationState::eUnspecified);
            CHECK(host.failedRunReads() - readsBefore <= 4);
            // Leaving the run ends such a wait at once, not at the end of its slice.
            auto leaving =
                std::async(std::launch::async, [&] { return watcher->waitForRunChange(lost.getValue(), 10s); });
            std::this_thread::sleep_for(20ms);
            const auto stoppedAt = std::chrono::steady_clock::now();
            watcher->stop();
            REQUIRE(leaving.wait_for(10s) == std::future_status::ready);
            CHECK(std::chrono::steady_clock::now() - stoppedAt < 2s);
            CHECK(leaving.get().getValue().state == interfaces::SimulationState::eCompleted);
            grpcServer->Shutdown();
        }
        // A host that answers change-wait reads at once is read about once a slice, not in a loop; one that holds
        // them only as long as its own cap, shorter than the slice, is read again at once, so a change is seen when
        // it happens rather than a slice later.
        {
            LateHost host(300ms);
            auto [grpcServer, port] = serve(host);
            remote::RemoteContextConfig config;
            config.connection = connectTo("127.0.0.1:" + std::to_string(port));
            config.simulationId = "sim";
            const auto slice = 300ms;
            const auto waited = 1500ms;
            config.pollInterval = slice;
            config.deadline = 10s;
            auto watcher = remote::makeRemoteContext(config).getValue()->getSimulation();
            REQUIRE(watcher->create());
            const auto paused = watcher->inspectTiming().getValue();

            host.capChangeWaits(0ms);
            const auto waitsBefore = host.versionedWaits();
            const auto quiet = watcher->waitForRunChange(paused, waited);
            REQUIRE(quiet);
            CHECK_FALSE(interfaces::isRunChange(paused, quiet.getValue()));
            // About once a slice, five here, while answers come back within a tenth of the slice. An answer that a
            // loaded machine delays by a tenth of the slice or more is waited on again at once, so there is at most one
            // versioned wait per tenth of a slice over the wait and its final, shorter slice; a waiter that never waits
            // makes far more.
            CHECK(host.versionedWaits() - waitsBefore <= (waited + slice) / (slice / 10));

            config.pollInterval = 1s;
            auto capped = remote::makeRemoteContext(config).getValue()->getSimulation();
            REQUIRE(capped->create());
            // A cap well above a tenth of the slice, under which the waiter takes an answer as immediate and waits out
            // the slice.
            host.capChangeWaits(250ms);
            // The command starts the run 300 ms later; the waiter sees it start then, not at its next slice.
            auto watching = std::async(std::launch::async, [&] { return capped->waitForRunChange(paused, 10s); });
            std::this_thread::sleep_for(20ms);
            const auto commanded = std::chrono::steady_clock::now();
            REQUIRE(watcher->runUntil(100'000'000));
            REQUIRE(watching.wait_for(10s) == std::future_status::ready);
            CHECK(std::chrono::steady_clock::now() - commanded < 700ms);
            // The fake's run runs 20 ms before it pauses at its target; either is a change.
            CHECK(interfaces::isRunChange(paused, watching.get().getValue()));
            grpcServer->Shutdown();
        }
        // A host whose paused run reports no time it stands at: a step has no time to run from.
        {
            LateHost host(0ms, std::numeric_limits<int64_t>::max());
            auto [grpcServer, port] = serve(host);
            auto controller = join(port, 10s);
            CHECK_EQ(controller->step(100'000'000ns).getError().code, interfaces::StatusCode::eUnavailable);
            grpcServer->Shutdown();
        }
    }

    TEST_CASE("A controller waits until the host's pause settles, which waits for an open initialization")
    {
        Host host({}, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1, {}, true));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        std::promise<void> entered;
        std::promise<void> release;
        auto released = release.get_future().share();
        bool isReleased = false;
        // Holds the initialization activation open until released, then steps until the run ends.
        auto stepping = std::async(std::launch::async,
                                   [&]
                                   {
                                       if (producer->step().getValue())
                                       {
                                           entered.set_value();
                                           static_cast<void>(released.wait_for(10s));
                                       }
                                       while (producer->step().getValue())
                                       {
                                       }
                                   });
        // Declared after the future, so a failed check releases the initialization and stops the host's run first.
        struct ReleaseOnExit
        {
            std::promise<void>& release;
            bool& isReleased;
            runtime::Simulation& simulation;
            ~ReleaseOnExit()
            {
                if (!std::exchange(isReleased, true))
                {
                    release.set_value();
                }
                simulation.stop();
            }
        } releaseOnExit{ release, isReleased, *host.simulation };
        auto controller = host.join()->getSimulation();
        REQUIRE(controller->create());
        REQUIRE(controller->play());
        REQUIRE(entered.get_future().wait_for(10s) == std::future_status::ready);
        REQUIRE(controller->pause());
        // The host reads as running until the initialization ends.
        CHECK_FALSE(controller->waitUntilPaused(300ms).getValue());
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::eRunning);
        // A bounded start needs the host paused, so it is refused until then.
        const auto refused = controller->step(10'000'000ns);
        REQUIRE_FALSE(refused);
        CHECK_EQ(refused.getError().code, interfaces::StatusCode::ePreconditionFailed);
        auto waiting = std::async(std::launch::async, [&] { return controller->waitUntilPaused(10s); });
        CHECK(waiting.wait_for(100ms) == std::future_status::timeout);
        isReleased = true;
        release.set_value();
        REQUIRE(waiting.wait_for(10s) == std::future_status::ready);
        CHECK(waiting.get().getValue());
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
    }

    TEST_CASE("A controller's step and wait end with its own failure, and a host paused where it stood ends a step")
    {
        // The host's only participant never steps, so its run cannot move: a step can only end by a pause, a stop or
        // a failure.
        Host host({}, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        // The joined simulations and their calls' futures precede the stop guard, so a failed check stops the host's
        // run, which ends the calls, before the futures wait for them.
        std::shared_ptr<runtime::Simulation> stepper;
        std::shared_ptr<runtime::Simulation> failing;
        std::shared_ptr<runtime::Simulation> waiter;
        std::future<interfaces::Result<void>> stepping;
        std::future<interfaces::Result<void>> failingStep;
        std::future<interfaces::Result<void>> waiting;
        const StopOnExit stopHost{ *host.simulation };

        // Another controller pauses the run where it stood before the step's command moved it: the host took the
        // command, so the step ends as stopped short, at once, as a local one would.
        stepper = host.join()->getSimulation();
        REQUIRE(stepper->create());
        stepping = std::async(std::launch::async, [&] { return stepper->step(10'000'000ns); });
        waitForState(*host.simulation, interfaces::SimulationState::eRunning);
        REQUIRE(host.simulation->pause());
        waitForState(*host.simulation, interfaces::SimulationState::ePaused);
        REQUIRE(stepping.wait_for(3s) == std::future_status::ready);
        CHECK(stepping.get());

        // A step in progress ends with this process's failure.
        failing = host.join()->getSimulation();
        REQUIRE(failing->create());
        failingStep = std::async(std::launch::async, [&] { return failing->step(10'000'000ns); });
        waitForState(*host.simulation, interfaces::SimulationState::eRunning);
        failing->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "stepper broke", {} });
        REQUIRE(failingStep.wait_for(3s) == std::future_status::ready);
        const auto failed = failingStep.get();
        REQUIRE_FALSE(failed);
        CHECK_EQ(failed.getError().message, "stepper broke");
        REQUIRE(host.simulation->pause());
        waitForState(*host.simulation, interfaces::SimulationState::ePaused);

        // A wait already blocked on the host's run ends with this process's failure.
        waiter = host.join()->getSimulation();
        REQUIRE(waiter->create());
        waiting = std::async(std::launch::async, [&] { return waiter->wait(); });
        std::this_thread::sleep_for(100ms);
        waiter->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "waiter broke", {} });
        REQUIRE(waiting.wait_for(3s) == std::future_status::ready);
        const auto waited = waiting.get();
        REQUIRE_FALSE(waited);
        CHECK_EQ(waited.getError().message, "waiter broke");
        // None of them stopped the host's run.
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        (void)producer;
    }

    TEST_CASE("A joined simulation controls nothing before create(), and its asynchronous step's cancel and close")
    {
        Host host({}, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<void> producing;
        const StopOnExit stopHost{ *host.simulation };
        producing = std::async(std::launch::async,
                               [&]
                               {
                                   for (auto stepped = producer->step(); stepped && stepped.getValue();
                                        stepped = producer->step())
                                   {
                                   }
                               });
        const auto joined = host.join();
        auto stepper = joined->getSimulation();

        // Not created yet, it reports so and refuses run control, as a local simulation does, and the host stays put.
        CHECK_EQ(stepper->getState(), interfaces::SimulationState::eCreated);
        CHECK_EQ(stepper->inspectTiming().getValue().state, interfaces::SimulationState::eCreated);
        CHECK_EQ(stepper->step(10'000'000ns).getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(stepper->stepTo(10'000'000).getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(stepper->stepToAsync(10'000'000, [](interfaces::Result<void>) {}).getError().code,
                 interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(stepper->runUntil(10'000'000).getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(stepper->play().getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(stepper->pause().getError().code, interfaces::StatusCode::ePreconditionFailed);
        // The host takes input meanwhile, from a stage-free context over the joined one's connection.
        auto dataConfig = joined->getConfig();
        dataConfig.stageFree = true;
        const auto data = remote::makeRemoteContext(dataConfig);
        REQUIRE(data);
        CHECK(data.getValue()->write(std::string("/Controller"), "command", number(1.0)));
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        {
            // stop() of a joined simulation never created ends only its own part.
            auto unused = host.join()->getSimulation();
            unused->stop();
            std::this_thread::sleep_for(50ms);
            CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        }
        REQUIRE(stepper->create());

        // Cancelling while the completion runs waits for it to return.
        std::atomic<bool> entered{ false };
        std::atomic<bool> done{ false };
        auto handle = stepper->stepToAsync(20'000'000,
                                           [&](interfaces::Result<void>)
                                           {
                                               entered = true;
                                               std::this_thread::sleep_for(200ms);
                                               done = true;
                                           });
        REQUIRE(handle);
        REQUIRE(waitFor(entered));
        handle.getValue()->cancel();
        CHECK(done.load());

        // Cancelling a wait whose completion has not run releases what the completion captured before it returns.
        auto captured = std::make_shared<int>(0);
        const std::weak_ptr<int> watched = captured;
        auto unstarted = stepper->stepToAsync(host.simulation->getCurrentTime() + 1'000'000'000'000,
                                              [captured = std::move(captured)](interfaces::Result<void>) {});
        REQUIRE(unstarted);
        CHECK_FALSE(watched.expired());
        unstarted.getValue()->cancel();
        CHECK(watched.expired());
        REQUIRE(host.simulation->pause());

        // Closing, without a cancel, ends a wait the host's run would not end: the completion has this process's
        // outcome before close() returns.
        waitForState(*host.simulation, interfaces::SimulationState::ePaused);
        std::optional<interfaces::Result<void>> outcome;
        auto pending = stepper->stepToAsync(host.simulation->getCurrentTime() + 1'000'000'000'000,
                                            [&](interfaces::Result<void> result) { outcome = std::move(result); });
        REQUIRE(pending);
        REQUIRE(stepper->close());
        REQUIRE(outcome);
        CHECK(*outcome);
        host.simulation->stop();
        producing.get();
    }

    TEST_CASE(
        "Completions that close their joined simulation do not wait for each other, and another closer waits for "
        "them")
    {
        SteppedHost stepped;
        auto& stepper = *stepped.stepper;
        // The first completion closes the simulation while a second waiter, whose completion closes it as well,
        // still waits; each runs on after its close().
        std::atomic<bool> firstEntered{ false };
        std::atomic<bool> secondStarted{ false };
        std::atomic<bool> firstDone{ false };
        std::atomic<bool> secondDone{ false };
        auto first = stepper.stepToAsync(20'000'000,
                                         [&](interfaces::Result<void>)
                                         {
                                             firstEntered = true;
                                             waitFor(secondStarted);
                                             CHECK(stepper.close());
                                             std::this_thread::sleep_for(200ms);
                                             firstDone = true;
                                         });
        REQUIRE(first);
        REQUIRE(waitFor(firstEntered));
        waitForState(*stepped.host.simulation, interfaces::SimulationState::ePaused);
        auto second = stepper.stepToAsync(stepped.host.simulation->getCurrentTime() + 1'000'000'000'000,
                                          [&](interfaces::Result<void>)
                                          {
                                              CHECK(stepper.close());
                                              std::this_thread::sleep_for(200ms);
                                              secondDone = true;
                                          });
        REQUIRE(second);
        secondStarted = true;
        // A closer that is not a completion returns only once both completions returned.
        std::this_thread::sleep_for(5ms);
        REQUIRE(stepper.close());
        CHECK(firstDone.load());
        CHECK(secondDone.load());
    }

    TEST_CASE("A completion that releases the handle of another completion closing the simulation does not deadlock")
    {
        SteppedHost stepped;
        auto& stepper = *stepped.stepper;
        std::atomic<bool> firstEntered{ false };
        std::atomic<bool> secondStarted{ false };
        std::atomic<bool> firstClosed{ false };
        std::atomic<bool> secondDone{ false };
        auto firstHandle = std::make_shared<std::unique_ptr<interfaces::IWaitHandle>>();
        auto first = stepper.stepToAsync(20'000'000,
                                         [&](interfaces::Result<void>)
                                         {
                                             firstEntered = true;
                                             waitFor(secondStarted);
                                             CHECK(stepper.close());
                                             firstClosed = true;
                                         });
        REQUIRE(first);
        *firstHandle = std::move(first.getValue());
        REQUIRE(waitFor(firstEntered));
        waitForState(*stepped.host.simulation, interfaces::SimulationState::ePaused);
        // The second completion cancels the first's handle, which waits for the first completion to return.
        auto second = stepper.stepToAsync(stepped.host.simulation->getCurrentTime() + 1'000'000'000'000,
                                          [&, firstHandle](interfaces::Result<void>)
                                          {
                                              firstHandle->reset();
                                              secondDone = true;
                                          });
        REQUIRE(second);
        secondStarted = true;
        CHECK(waitFor(firstClosed));
        CHECK(waitFor(secondDone));
        // A closer outside the completions waits for their threads, so none outlives the test.
        CHECK(stepper.close());
    }

    TEST_CASE("A closed joined simulation's pending step completes with its own outcome when the host goes away")
    {
        SteppedHost stepped;
        std::optional<interfaces::Result<void>> outcome;
        auto pending = stepped.stepper->stepToAsync(
            1'000'000'000'000, [&](interfaces::Result<void> result) { outcome = std::move(result); });
        REQUIRE(pending);
        std::this_thread::sleep_for(100ms);
        // This process leaves the run, then the host's server goes away while the waiter reads it.
        auto closing = std::async(std::launch::async, [&] { return stepped.stepper->close(); });
        waitForState(*stepped.stepper, interfaces::SimulationState::eCompleted);
        stepped.host.grpcServer.reset();
        REQUIRE(closing.wait_for(10s) == std::future_status::ready);
        CHECK(closing.get());
        REQUIRE(outcome);
        CHECK_MESSAGE(*outcome, (*outcome ? std::string() : outcome->getError().message));
    }

    TEST_CASE("A controller that failed waits with its own failure, even when the host's run completes meanwhile")
    {
        // The host's only participant never steps, so the step waits on the host until the host stops.
        Host host({}, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        auto failing = host.join()->getSimulation();
        std::future<interfaces::Result<void>> stepping;
        const StopOnExit stopHost{ *host.simulation };
        REQUIRE(failing->create());
        stepping = std::async(std::launch::async, [&] { return failing->step(10'000'000ns); });
        waitForState(*host.simulation, interfaces::SimulationState::eRunning);
        std::this_thread::sleep_for(50ms);
        // The process fails, then the host's run completes before the step's next poll: the step has the failure.
        failing->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "controller broke", {} });
        host.simulation->stop();
        REQUIRE(stepping.wait_for(10s) == std::future_status::ready);
        const auto stepped = stepping.get();
        REQUIRE_FALSE(stepped);
        CHECK_EQ(stepped.getError().message, "controller broke");
        (void)producer;
    }

    TEST_CASE("A joined simulation's run control is refused by a host that does not accept control")
    {
        Host host({});
        auto controller = host.join()->getSimulation();
        REQUIRE(controller->create());
        CHECK_EQ(controller->play().getError().code, interfaces::StatusCode::eNotSupported);
        CHECK_EQ(controller->pause().getError().code, interfaces::StatusCode::eNotSupported);
        CHECK_EQ(controller->stepTo(10).getError().code, interfaces::StatusCode::eNotSupported);
        CHECK_EQ(controller->wait().getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
    }

    TEST_CASE(
        "A joined simulation without participants reports a host that refuses control as unknown, with its time, "
        "and reads that time once per poll while it waits for a change")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } });
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto producer =
            host.simulation
                ->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 100, 1 } })
                .getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<void> producing;
        const StopOnExit stopHost{ *host.simulation };
        producing = std::async(std::launch::async,
                               [&]
                               {
                                   for (auto stepped = producer->step(); stepped && stepped.getValue();
                                        stepped = producer->step())
                                   {
                                   }
                               });
        REQUIRE(host.simulation->stepTo(20'000'000));
        auto settings = host.config();
        settings.pollInterval = 100ms;
        const auto counting = std::make_shared<FakeConnection>(settings.connection);
        settings.connection = counting;
        auto joined = remote::makeRemoteContext(settings).getValue()->getSimulation();
        REQUIRE(joined->create());
        CHECK_EQ(joined->getState(), interfaces::SimulationState::eUnspecified);
        const auto seen = joined->inspectTiming();
        REQUIRE(seen);
        CHECK_EQ(seen.getValue().state, interfaces::SimulationState::eUnspecified);
        CHECK_EQ(seen.getValue().currentTime, 20'000'000);
        // A quiet wait reads the host's time once per poll interval, not in a busy loop.
        const auto reads = counting->timeReads.load();
        const auto quiet = joined->waitForRunChange(seen.getValue(), 1s);
        REQUIRE(quiet);
        CHECK_EQ(quiet.getValue().currentTime, 20'000'000);
        CHECK_LE(counting->timeReads.load() - reads, 13);
        // The host's progress ends the wait, at the first time it confirms past 20 ms, which may come before the step
        // reaches 30 ms.
        std::thread stepping(
            [&]
            {
                std::this_thread::sleep_for(200ms);
                CHECK(host.simulation->stepTo(30'000'000));
            });
        const auto moved = joined->waitForRunChange(seen.getValue(), 10s);
        stepping.join();
        REQUIRE(moved);
        CHECK_EQ(moved.getValue().state, interfaces::SimulationState::eUnspecified);
        CHECK_GT(moved.getValue().currentTime, 20'000'000);
        CHECK_LE(moved.getValue().currentTime, 30'000'000);

        // A host that stops answering holds a wait no longer than its timeout, well within the join deadline.
        auto stalledSettings = host.config();
        stalledSettings.pollInterval = 100ms;
        const auto stalling = std::make_shared<StallingTimeConnection>(stalledSettings.connection);
        stalledSettings.connection = stalling;
        auto stalledJoin = remote::makeRemoteContext(stalledSettings).getValue()->getSimulation();
        REQUIRE(stalledJoin->create());
        const auto before = stalledJoin->inspectTiming();
        REQUIRE(before);
        CHECK_EQ(before.getValue().currentTime, 30'000'000);
        stalling->stalled = true;
        const auto started = std::chrono::steady_clock::now();
        const auto stalled = stalledJoin->waitForRunChange(before.getValue(), 300ms);
        const auto waited = std::chrono::steady_clock::now() - started;
        REQUIRE(stalled);
        // The time it could not read is no change.
        CHECK_EQ(stalled.getValue().currentTime, 30'000'000);
        CHECK_LT(waited, 2s);

        // A time read's own deadline ends it, well within the client's.
        remote::RemoteSimulationClientConfig dataConfig;
        dataConfig.connection = stalling;
        dataConfig.simulationId = "sim";
        dataConfig.deadline = 10s;
        const auto data = remote::RemoteSimulationData::connect(dataConfig).getValue();
        stalling->stalled = false;
        // The first read also reads the run's mapping, within the client's deadline.
        REQUIRE(data->readSimulationTime());
        stalling->stalled = true;
        const auto readStarted = std::chrono::steady_clock::now();
        const auto timedOut = data->readSimulationTime(std::chrono::system_clock::now() + 50ms);
        CHECK_LT(std::chrono::steady_clock::now() - readStarted, 2s);
        REQUIRE_FALSE(timedOut);
        CHECK_EQ(timedOut.getError().code, interfaces::StatusCode::eTimeout);
        stalling->stalled = false;
        host.simulation->stop();
        REQUIRE(producing.wait_for(10s) == std::future_status::ready);
        producing.get();

        // The host's run retiring during a wait is a change, which ends the wait at once with time 0.
        const auto last = joined->inspectTiming();
        REQUIRE(last);
        REQUIRE_GT(last.getValue().currentTime, 0);
        std::thread closing(
            [&]
            {
                std::this_thread::sleep_for(200ms);
                CHECK(host.simulation->close());
            });
        const auto waitStarted = std::chrono::steady_clock::now();
        const auto retired = joined->waitForRunChange(last.getValue(), 10s);
        closing.join();
        REQUIRE(retired);
        CHECK_EQ(retired.getValue().currentTime, 0);
        CHECK_LT(std::chrono::steady_clock::now() - waitStarted, 5s);
    }

    TEST_CASE("A prim a native participant removes stays on the host")
    {
        Joined joined;
        auto integrator = std::make_shared<Integrator>();
        integrator->inputs.clear();
        integrator->removeController = true;
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
        auto stepped = joined.host.simulation->stepTo(50'000'000);
        CHECK_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        CHECK(ovstage::isPrimValid(joined.host.stageId, "/Controller"));
        CHECK(ovstage::isPrimValid(joined.host.stageId, "/Body"));
    }

    TEST_CASE("The world matrix and transform journal a native participant writes stay in its process")
    {
        Joined joined;
        auto integrator = std::make_shared<Integrator>();
        integrator->inputs.clear();
        integrator->writeDerived = true;
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
        auto stepped = joined.host.simulation->stepTo(50'000'000);
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        // The rest of the step reached the host.
        auto label = joined.host.read("/Body", "label");
        REQUIRE(label.hasValue());
        CHECK(textOf(label.getValue()).rfind("step ", 0) == 0);
        // Neither is stored on the host.
        for (const std::string attribute : { "omni:fabric:worldMatrix", "omni:isaac:transformJournal" })
        {
            CAPTURE(attribute);
            const auto stored = joined.host.readStored("/Body", attribute);
            REQUIRE_FALSE(stored.hasValue());
            CHECK_EQ(interfaces::details::getAbsence(stored.getError()), interfaces::details::Absence::eAttribute);
        }
    }

    TEST_CASE("Only the attributes a native participant declares as its outputs reach the host")
    {
        Joined joined;
        joined.host.seed("/Controller", "command", number(1.0));
        auto integrator = std::make_shared<Integrator>();
        integrator->outputs = std::vector<std::string>{ "position", "neverWritten" };
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
        auto stepped = joined.host.simulation->stepTo(50'000'000);
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        // Each step's position reached the host.
        auto position = joined.host.read("/Body", "position");
        REQUIRE(position.hasValue());
        CHECK(numberOf(position.getValue()) > 0.0);
        // The label it writes but does not declare stays in its process: the host stores none.
        const auto label = joined.host.readStored("/Body", "label");
        REQUIRE_FALSE(label.hasValue());
        CHECK_EQ(interfaces::details::getAbsence(label.getError()), interfaces::details::Absence::eAttribute);
        CHECK(integrator->outputQueries == 1);
    }

    TEST_CASE("Each prim of an output whose prims change between steps gets its own value on the host")
    {
        for (const bool declared : { false, true })
        {
            CAPTURE(declared);
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            integrator->inputs.clear();
            integrator->writeTags = true;
            if (declared)
            {
                integrator->outputs = std::vector<std::string>{ "position", "label", "tag" };
            }
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            // Checked after every step, as a later step in the first order would hide a value given to the wrong prim.
            for (int64_t step = 1; step <= 6; ++step)
            {
                CAPTURE(step);
                auto stepped = joined.host.simulation->stepTo(step * 10'000'000);
                REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
                for (const auto& [prim, tag] : { std::make_pair("/Body", 1.0), std::make_pair("/Controller", 2.0) })
                {
                    CAPTURE(prim);
                    auto read = joined.host.read(prim, "tag");
                    REQUIRE(read.hasValue());
                    CHECK(numberOf(read.getValue()) == tag);
                }
            }
        }
    }

    TEST_CASE("A native participant that declares an invalid output fails both runs")
    {
        for (const char* attribute : { "", "pos*", "_hidden", "usd-path" })
        {
            CAPTURE(attribute);
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            integrator->inputs.clear();
            integrator->outputs = std::vector<std::string>{ "position", attribute };
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            CHECK_FALSE(joined.host.simulation->stepTo(50'000'000));
            const auto ended = joined.simulation->wait();
            REQUIRE_FALSE(ended);
            CHECK_EQ(ended.getError().code, StatusCode::eInvalidArgument);
            CHECK(ended.getError().message.find("declares an invalid output") != std::string::npos);
        }
    }

    TEST_CASE("A native participant that removes a prim it declares as an input fails both runs")
    {
        Joined joined;
        joined.host.seed("/Controller", "command", number(1.0));
        auto integrator = std::make_shared<Integrator>();
        integrator->removeController = true;
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
        auto stepped = joined.host.simulation->stepTo(50'000'000);
        REQUIRE_FALSE(stepped);
        CHECK(stepped.getError().message.find("/Controller") != std::string::npos);
        CHECK_FALSE(joined.simulation->wait());
    }

    TEST_CASE("A native participant that declares an invalid input fails both runs")
    {
        SUBCASE("It declares an input whose path is not absolute")
        {
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            integrator->inputs = { { { "Controller" }, "command" } };
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            CHECK_FALSE(joined.host.simulation->stepTo(50'000'000));
            CHECK_EQ(joined.simulation->wait().getError().code, StatusCode::eInvalidArgument);
        }
        SUBCASE("It declares an input with a hidden or pattern attribute")
        {
            for (const char* attribute : { "_hidden", "usd-path", "comm*" })
            {
                Joined joined;
                auto integrator = std::make_shared<Integrator>();
                integrator->inputs = { { { "/Controller" }, "command" }, { { "/Controller" }, attribute } };
                REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
                CHECK_FALSE(joined.host.simulation->stepTo(50'000'000));
                CHECK_EQ(joined.simulation->wait().getError().code, StatusCode::eInvalidArgument);
            }
        }
        SUBCASE("It declares an input without an attribute")
        {
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            integrator->inputs = { { { "/Controller" }, "" } };
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            CHECK_FALSE(joined.host.simulation->stepTo(50'000'000));
            CHECK_EQ(joined.simulation->wait().getError().code, StatusCode::eInvalidArgument);
        }
    }

    TEST_CASE("After a joined simulation fails, its views report the failure rather than a stop")
    {
        const interfaces::RationalRate rate{ 100, 1 };
        Host host({ { "first", rate }, { "second", rate } });
        REQUIRE(host.simulation->attachParticipant("first", false, 1));
        REQUIRE(host.simulation->attachParticipant("second", false, 2));
        const auto context = host.join();
        auto joined = context->getSimulation();
        REQUIRE(joined->create());
        REQUIRE(joined->attachParticipant("first", false, 1));
        REQUIRE(joined->attachParticipant("second", false, 2));
        // Declared before the guard, so a failed check stops the run before the futures wait for it.
        std::future<interfaces::Result<bool>> first;
        std::future<interfaces::Result<bool>> second;
        const StopOnExit stopHost{ *host.simulation };
        const auto run = [&](const std::string& identity)
        {
            auto view = joined->bindView({ identity, interfaces::RationalRate{ 100, 1 } }).getValue();
            return std::async(std::launch::async,
                              [view]
                              {
                                  auto stepped = view->step();
                                  while (stepped && stepped.getValue())
                                  {
                                      stepped = view->step();
                                  }
                                  return stepped;
                              });
        };
        first = run("first");
        second = run("second");
        REQUIRE(host.simulation->stepTo(20'000'000));
        joined->fail(interfaces::Status{ StatusCode::eInternalError, "joined broke", {} });
        for (auto* stepping : { &first, &second })
        {
            // A view sees the failure, from this process or from the host's run it failed, not a stop.
            REQUIRE(stepping->wait_for(10s) == std::future_status::ready);
            const auto ended = stepping->get();
            REQUIRE_FALSE(ended);
            CHECK(ended.getError().message.find("joined broke") != std::string::npos);
        }
        CHECK_FALSE(host.simulation->stepTo(40'000'000));
        CHECK_EQ(joined->wait().getError().message, "joined broke");
    }

    TEST_CASE("Known issue: a joined view's read of the participant route gives a fallback row another prim's type" *
              doctest::should_fail())
    {
        // B2 covers the routes a LocalContext serves; the participant route reads World State directly
        // (Simulation.hpp, SimulationView.hpp and RemoteExecutionEndpoint.hpp say so). This asserts the intended
        // result, a refusal of rows of different types, which the route does not give yet: it reads an unauthored
        // light's float fallback as an int beside /X's int. The check on this route makes the test pass. Setup that
        // fails returns with a message, so the test passes and should_fail() reports it: only the last check may fail.
        // An imported stage, whose population stores the light's declared float fallback.
        const auto stage = ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "X"
{
    int inputs:angle = 3
}
def DistantLight "L"
{
}
)usda");
        if (stage < 0)
        {
            MESSAGE("setup: the stage was not imported");
            return;
        }
        Host host({ { "reader", interfaces::RationalRate{ 100, 1 } } }, false, stage);
        if (!host.simulation->attachParticipant("reader", false, 1))
        {
            MESSAGE("setup: the host did not attach the participant");
            return;
        }
        const auto context = host.join();
        auto joined = context->getSimulation();
        if (!joined->create() || !joined->attachParticipant("reader", false, 1))
        {
            MESSAGE("setup: the joined simulation was not created or did not attach the participant");
            return;
        }
        auto bound = joined->bindView({ "reader", interfaces::RationalRate{ 100, 1 } });
        if (!bound)
        {
            MESSAGE("setup: the view was not bound");
            return;
        }
        auto view = bound.getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<std::optional<interfaces::Result<interfaces::Values>>> reading;
        const StopOnExit stopHost{ *host.simulation };
        reading = std::async(
            std::launch::async,
            [view]
            {
                std::optional<interfaces::Result<interfaces::Values>> first;
                for (auto stepped = view->step(); stepped && stepped.getValue(); stepped = view->step())
                {
                    if (!first)
                    {
                        first = view->read(interfaces::Query(std::vector<std::string>{ "/X", "/L" }), "inputs:angle");
                    }
                }
                return first;
            });
        const bool stepped = static_cast<bool>(host.simulation->stepTo(20'000'000));
        host.simulation->stop();
        if (!stepped || reading.wait_for(30s) != std::future_status::ready)
        {
            MESSAGE("setup: the host did not step, or the view did not finish");
            return;
        }
        const auto read = reading.get();
        if (!read.has_value())
        {
            MESSAGE("setup: the view stepped no time to read at");
            return;
        }
        if (!read->hasValue() && !interfaces::details::isIncompatibleRows(read->getError()))
        {
            MESSAGE("the read failed for another reason: " << read->getError().message);
            return;
        }
        // Today the read succeeds with the light's row in /X's type; the intended refusal makes this pass.
        CHECK_UNARY(!read->hasValue());
    }

    TEST_CASE("A view that first steps after its joined simulation failed gets the failure")
    {
        Host host({ { "first", interfaces::RationalRate{ 100, 1 } } });
        REQUIRE(host.simulation->attachParticipant("first", false, 1));
        const auto context = host.join();
        auto joined = context->getSimulation();
        REQUIRE(joined->create());
        REQUIRE(joined->attachParticipant("first", false, 1));
        auto view = joined->bindView({ "first", interfaces::RationalRate{ 100, 1 } }).getValue();
        joined->fail(interfaces::Status{ StatusCode::eInternalError, "joined broke", {} });
        const auto stepped = view->step();
        REQUIRE_FALSE(stepped);
        CHECK_EQ(stepped.getError().message, "joined broke");
        const auto& failureDetails = stepped.getError().details;
        const auto marker = failureDetails.find(std::string(interfaces::details::g_kRunFailedDetail));
        REQUIRE(marker != failureDetails.end());
        CHECK(marker->second == interfaces::DetailValue(true));
    }

    TEST_CASE("A failed close of a native participant is tried again only when asked")
    {
        Joined joined;
        auto integrator = std::make_shared<Integrator>();
        integrator->failClose = true;
        REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
        REQUIRE(joined.host.simulation->stepTo(20'000'000));
        joined.host.simulation->stop();
        CHECK(joined.simulation->wait());
        // Simulation::close() retries a failed close; destruction does not.
        CHECK_FALSE(joined.simulation->close());
        CHECK_FALSE(joined.simulation->close());
        CHECK_EQ(integrator->closes.load(), 2);
        joined.simulation.reset();
        joined.context.reset();
        CHECK_EQ(integrator->closes.load(), 2);
    }

    TEST_CASE("A joined simulation closes its participants once, from one closer at a time")
    {
        SUBCASE("A participant's close() closes the simulation it belongs to")
        {
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            integrator->closeOwner = joined.simulation;
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            REQUIRE(joined.host.simulation->stepTo(20'000'000));
            joined.host.simulation->stop();
            REQUIRE(joined.simulation->close());
            CHECK_EQ(integrator->closes.load(), 1);
            CHECK(integrator->nestedClose == std::optional<StatusCode>(StatusCode::ePreconditionFailed));
            CHECK(integrator->nestedMessage.find("participant's close()") != std::string::npos);
        }
        SUBCASE("Two threads close it at once")
        {
            Joined joined;
            auto integrator = std::make_shared<Integrator>();
            REQUIRE(joined.simulation->attachParticipant("integrator", integrator, 2));
            REQUIRE(joined.host.simulation->stepTo(20'000'000));
            joined.host.simulation->stop();
            auto first = std::async(std::launch::async, [&] { return joined.simulation->close(); });
            auto second = std::async(std::launch::async, [&] { return joined.simulation->close(); });
            REQUIRE(first.wait_for(10s) == std::future_status::ready);
            REQUIRE(second.wait_for(10s) == std::future_status::ready);
            CHECK(first.get());
            CHECK(second.get());
            CHECK_EQ(integrator->closes.load(), 1);
        }
    }

    TEST_CASE("A view of a joined simulation steps as the host's participant")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } });
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        const auto context = host.join();
        auto joined = context->getSimulation();
        // Attaching needs create(), as in the host's process.
        CHECK_EQ(joined->attachParticipant("producer", false, 1).getError().code, StatusCode::ePreconditionFailed);
        REQUIRE(joined->create());
        REQUIRE(joined->attachParticipant("producer", false, 1));
        auto view = joined->bindView({ "producer", interfaces::RationalRate{ 100, 1 } }).getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<std::vector<interfaces::Timestamp>> producing;
        const StopOnExit stopHost{ *host.simulation };
        producing = std::async(
            std::launch::async,
            [&]
            {
                std::vector<interfaces::Timestamp> times;
                while (view->step().getValue())
                {
                    times.push_back(view->getCurrentTime());
                    view->write(std::string("/Body"), "position", number(static_cast<double>(times.size()))).getValue();
                }
                return times;
            });
        auto stepped = host.simulation->step(interfaces::Duration(30'000'000));
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        CHECK_EQ(joined->getCurrentTime(), 30'000'000);
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        host.simulation->stop();
        const auto times = producing.get();
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 0, 10'000'000, 20'000'000, 30'000'000, 40'000'000 });
        CHECK(joined->wait());
        REQUIRE(joined->close());
    }

    TEST_CASE("A remote data client reads rows of different shapes from the host as one table")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } });
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        const auto context = host.join();
        auto joined = context->getSimulation();
        remote::RemoteSimulationClientConfig dataConfig;
        dataConfig.connection = host.config().connection;
        dataConfig.simulationId = "sim";
        const auto data = remote::RemoteSimulationData::connect(dataConfig).getValue();
        REQUIRE(joined->create());
        REQUIRE(joined->attachParticipant("producer", false, 1));
        auto view = joined->bindView({ "producer", interfaces::RationalRate{ 100, 1 } }).getValue();
        std::future<void> producing;
        const StopOnExit stopHost{ *host.simulation };
        producing = std::async(
            std::launch::async,
            [&]
            {
                int count = 0;
                while (view->step().getValue())
                {
                    ++count;
                    view->write(interfaces::Query({ "/Body" }), "samples",
                                interfaces::Values(
                                    array::Array(std::vector<int>{ count, count }).reshape(array::Shape({ 1, 2 }))))
                        .getValue();
                    view->write(
                            interfaces::Query({ "/Controller" }), "samples",
                            interfaces::Values(
                                array::Array(std::vector<int>{ count, count, count }).reshape(array::Shape({ 1, 3 }))))
                        .getValue();
                    view->write(interfaces::Query({ "/Body" }), "count",
                                interfaces::Values(array::Array(std::vector<int>{ count })))
                        .getValue();
                }
            });
        auto stepped = host.simulation->step(interfaces::Duration(30'000'000));
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        const interfaces::Query selected(std::vector<std::string>{ "/Controller", "/Body" });
        for (const auto& time :
             { std::optional<interfaces::Timestamp>(), std::optional<interfaces::Timestamp>(30'000'000) })
        {
            auto read = data->readAttributes(selected, { "samples", "count" }, time);
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            const auto& table = read.getValue();
            CHECK_EQ(table.paths, std::vector<std::string>{ "/Controller", "/Body" });
            CHECK_EQ(table.time, time.value_or(30'000'000));
            const auto* samples = table.find("samples");
            const auto* count = table.find("count");
            REQUIRE(samples);
            REQUIRE(count);
            REQUIRE(samples->rows[0]);
            REQUIRE(samples->rows[1]);
            const auto controller = samples->rows[0]->get<std::vector<int>>();
            const auto body = samples->rows[1]->get<std::vector<int>>();
            CHECK_EQ(controller.size(), 3u);
            CHECK_EQ(body.size(), 2u);
            // The latest state, at 30 ms, holds the fourth step's rows; the host keeps no older ones to read.
            CHECK_EQ(body[0], 4);
            CHECK_EQ(controller[0], body[0]);
            CHECK_FALSE(count->rows[0]);
            REQUIRE(count->rows[1]);
            CHECK_EQ(count->rows[1]->get<std::vector<int>>(), std::vector<int>{ body[0] });
        }
        host.simulation->stop();
        producing.get();
        CHECK(joined->wait());
        REQUIRE(joined->close());
    }

    TEST_CASE("A remote data client refuses a read that names a prim twice, as a local one does")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } });
        remote::RemoteSimulationClientConfig dataConfig;
        dataConfig.connection = host.config().connection;
        dataConfig.simulationId = "sim";
        const auto data = remote::RemoteSimulationData::connect(dataConfig).getValue();
        CHECK_EQ(data->readAttributes(
                         interfaces::Query(std::vector<std::string>{ "/Body", "/Body" }), { "count" }, std::nullopt)
                     .getError()
                     .code,
                 StatusCode::eInvalidArgument);
    }

    TEST_CASE("A joined context's data, control and participants' endpoints call the host over its one connection")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } }, true);
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        auto settings = host.config();
        const auto counting = std::make_shared<FakeConnection>(settings.connection);
        settings.connection = counting;
        const auto context = remote::makeRemoteContext(settings).getValue();
        CHECK_UNARY(context->getConfig().connection == settings.connection);
        auto joined = context->getSimulation();
        REQUIRE(joined->create());
        // Nothing is sent before a call reaches the host.
        CHECK_EQ(counting->prepared.load(), 0);

        // The data client reads the host's time.
        CHECK_EQ(joined->getCurrentTime(), 0);
        CHECK_EQ(counting->timeReads.load(), 1);
        CHECK_EQ(counting->reads.load() + counting->writes.load(), 0);
        // The control client sends a command; the host is paused already, so nothing changes.
        REQUIRE(joined->pause());
        const auto commands = counting->writes.load();
        CHECK_GE(commands, 1);
        CHECK_EQ(counting->timeReads.load(), 1);

        // The endpoint of a participant waits for its activations and sends its step writes.
        const auto readsBefore = counting->reads.load();
        REQUIRE(joined->attachParticipant("producer", false, 1));
        auto view = joined->bindView({ "producer", interfaces::RationalRate{ 100, 1 } }).getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<int> producing;
        const StopOnExit stopHost{ *host.simulation };
        producing = std::async(std::launch::async,
                               [&]
                               {
                                   int steps = 0;
                                   while (view->step().getValue())
                                   {
                                       ++steps;
                                   }
                                   return steps;
                               });
        REQUIRE(host.simulation->step(interfaces::Duration(20'000'000)));
        host.simulation->stop();
        CHECK_GE(producing.get(), 2);
        CHECK_GT(counting->reads.load(), readsBefore);
        CHECK_GT(counting->writes.load(), commands);
        CHECK(joined->wait());
        REQUIRE(joined->close());
        CHECK_GE(
            counting->prepared.load(), counting->reads.load() + counting->writes.load() + counting->timeReads.load());
    }

    TEST_CASE("A joined view with another binding than the host's fails, as does the host's run")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } });
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        const auto context = host.join();
        auto joined = context->getSimulation();
        REQUIRE(joined->create());
        // The host attached the producer at position 1.
        REQUIRE(joined->attachParticipant("producer", false, 7));
        auto view = joined->bindView({ "producer", interfaces::RationalRate{ 100, 1 } }).getValue();
        // Declared before the guard, so a failed check stops the run before the future waits for it.
        std::future<interfaces::Result<bool>> stepping;
        const StopOnExit stopHost{ *host.simulation };
        stepping = std::async(std::launch::async, [&] { return view->step(); });
        CHECK_FALSE(host.simulation->step(interfaces::Duration(10'000'000)));
        REQUIRE(stepping.wait_for(10s) == std::future_status::ready);
        auto viewStepped = stepping.get();
        REQUIRE_FALSE(viewStepped);
        CHECK_EQ(viewStepped.getError().code, StatusCode::eInvalidArgument);
        // This process's part ended with the mismatch, so waiting for it returns.
        CHECK_EQ(joined->wait().getError().code, StatusCode::eInvalidArgument);
        REQUIRE(joined->close());
    }

    TEST_CASE("A joined simulation leaves time to the host")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } });
        const auto context = host.join();
        auto joined = context->getSimulation();
        REQUIRE(joined->create());
        CHECK_EQ(joined->play().getError().code, StatusCode::eNotSupported);
        CHECK_EQ(joined->step(interfaces::Duration(10)).getError().code, StatusCode::eNotSupported);
        CHECK_EQ(joined->stepTo(10).getError().code, StatusCode::eNotSupported);
        CHECK_EQ(joined->stepToAsync(10, [](interfaces::Result<void>) {}).getError().code, StatusCode::eNotSupported);
        CHECK_EQ(joined->suspendParticipant("producer").getError().code, StatusCode::eNotSupported);
        CHECK_EQ(joined->resumeParticipant("producer").getError().code, StatusCode::eNotSupported);
        CHECK_EQ(joined->isParticipantSuspended("producer").getError().code, StatusCode::eNotSupported);
        // A native participant runs on the context's stage, which a context of views only has not made.
        CHECK_EQ(joined->attachParticipant("engine", std::make_shared<Integrator>(), 2).getError().code,
                 StatusCode::ePreconditionFailed);
        REQUIRE(joined->close());
    }

    TEST_CASE("Stopping a joined simulation ends its participants' part, and settings are checked")
    {
        Host host({ { "producer", interfaces::RationalRate{ 100, 1 } } });
        REQUIRE(host.simulation->attachParticipant("producer", false, 1));
        const auto context = host.join();
        auto joined = context->getSimulation();
        // Nothing takes part yet, so there is nothing to wait for.
        REQUIRE(joined->create());
        CHECK_EQ(joined->wait().getError().code, StatusCode::ePreconditionFailed);
        REQUIRE(joined->attachParticipant("producer", false, 1));
        auto view = joined->bindView({ "producer", interfaces::RationalRate{ 100, 1 } }).getValue();
        // The host never starts; stopping here ends the view's wait as a normal stop.
        // Declared before the guard, so a failed check stops the host, which ends the view's wait even if the joined
        // stop under test did not.
        std::future<interfaces::Result<bool>> stepping;
        const StopOnExit stopHost{ *host.simulation };
        stepping = std::async(std::launch::async, [&] { return view->step(); });
        CHECK(stepping.wait_for(100ms) == std::future_status::timeout);
        joined->stop();
        REQUIRE(stepping.wait_for(5s) == std::future_status::ready);
        CHECK_FALSE(stepping.get().getValue());
        CHECK(joined->wait());
        REQUIRE(joined->close());

        auto settings = host.config();
        settings.connection.reset();
        CHECK_EQ(remote::makeRemoteContext(settings).getError().code, StatusCode::eInvalidArgument);
        settings = host.config();
        settings.pollInterval = 0ms;
        CHECK_EQ(remote::makeRemoteContext(settings).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(
            remote::makeRemoteContext(host.config(), 987654, isaacsim::context::usd::Backend::eOvStage).getError().code,
            StatusCode::eNotFound);
    }
}

TEST_SUITE("isaacsim.context.remote stage sync")
{
    TEST_CASE("A 30 Hz participant's physics bodies hold, at its time, the latest local transform of 60 Hz physics")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "omni:xform" });
        recorder->declareBodies = true;
        PhysicsWrites writes;
        writes.attribute = "omni:xform";
        writes.matrices = true;
        SyncFixture fixture({}, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        REQUIRE_LE(seen.size(), g_kRecorderTimes.size());
        for (size_t index = 0; index < seen.size(); ++index)
        {
            // The k-th 30 Hz activation is at the time of physics step 2k, which it reads; /Marker holds step 2k - 1.
            const double step = 2.0 * static_cast<double>(index);
            CHECK_EQ(seen[index].time, g_kRecorderTimes[index]);
            CHECK_EQ(liftOf(seen[index].values.at("omni:xform").at("/Body")), step);
            CHECK_EQ(liftOf(seen[index].values.at("omni:xform").at("/Marker")), index == 0 ? 0.0 : step - 1.0);
            // /Static is not a physics body: the host's writes to it do not reach this stage.
            CHECK_EQ(liftOf(seen[index].values.at("omni:xform").at("/Static")), 0.0);
        }
    }

    TEST_CASE("An input the context adds is kept in sync beside the participant's")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "omni:xform" });
        recorder->declareBodies = true;
        PhysicsWrites writes;
        writes.attribute = "omni:xform";
        writes.matrices = true;
        SyncFixture fixture({ { { "/Static" }, "omni:xform" } }, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            const double step = 2.0 * static_cast<double>(index);
            CHECK_EQ(liftOf(seen[index].values.at("omni:xform").at("/Body")), step);
            CHECK_EQ(liftOf(seen[index].values.at("omni:xform").at("/Static")), step + 0.25);
        }
    }

    TEST_CASE("An unchanged input is written once, and again after the participant overwrote it in its process")
    {
        for (const bool overwrite : { false, true })
        {
            CAPTURE(overwrite);
            auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "kind" });
            recorder->inputs = { { { "/Marker" }, "kind" }, { { "/Marker" }, "position" } };
            if (overwrite)
            {
                recorder->overwritten = "kind";
            }
            PhysicsWrites writes;
            writes.kinds = true;
            SyncFixture fixture({}, recorder, writes);
            fixture.runTo(100'000'000);
            const auto seen = recorder->getSeen();
            REQUIRE_GE(seen.size(), 3u);
            // The host writes the same kind at every step; each activation must read it, never the local overwrite.
            for (const auto& activation : seen)
            {
                CHECK_EQ(numberOf(activation.values.at("kind").at("/Marker")), 1.5);
            }
            auto local = ovstage::WorldState::create(fixture.joinedStage).getValue();
            const auto floor = local->getWriteFloor().getValue();
            const auto rows = local->readAttributes({ "/Marker" }, { "kind", "position" }, floor).getValue();
            REQUIRE_EQ(rows.size(), 2u);
            REQUIRE_EQ(rows[0].publicationOrdinals.size(), 1u);
            REQUIRE_EQ(rows[1].publicationOrdinals.size(), 1u);
            if (overwrite)
            {
                // The last activation's overwrite is the latest row.
                CHECK_GT(rows[0].publicationOrdinals[0], rows[1].publicationOrdinals[0]);
                CHECK_EQ(numberOf(rows[0].values), 9.0);
            }
            else
            {
                // The position changes at every activation; the kind kept its first write.
                CHECK_LT(rows[0].publicationOrdinals[0], rows[1].publicationOrdinals[0]);
                CHECK_EQ(numberOf(rows[0].values), 1.5);
            }
        }
    }

    TEST_CASE("An input skipped while unchanged is written when the host's value changes, and text is compared too")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "kind", "name" });
        recorder->inputs = { { { "/Marker" }, "kind" }, { { "/Marker" }, "name" }, { { "/Marker" }, "position" } };
        PhysicsWrites writes;
        writes.kinds = true;
        writes.kindChangeStep = 6;
        writes.names = true;
        SyncFixture fixture({}, recorder, writes);
        fixture.runTo(200'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 5u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            CAPTURE(index);
            // Activation k reads the host at physics step 2k.
            CHECK_EQ(numberOf(seen[index].values.at("kind").at("/Marker")), 2 * index >= 6 ? 2.5 : 1.5);
            CHECK_EQ(textOf(seen[index].values.at("name").at("/Marker")), "fixed");
        }
        auto local = ovstage::WorldState::create(fixture.joinedStage).getValue();
        const auto floor = local->getWriteFloor().getValue();
        const auto rows = local->readAttributes({ "/Marker" }, { "kind", "name", "position" }, floor).getValue();
        REQUIRE_EQ(rows.size(), 3u);
        for (const auto& row : rows)
        {
            REQUIRE_EQ(row.publicationOrdinals.size(), 1u);
        }
        // The kind changed once and the name never, while the position moves at every activation.
        CHECK_LT(rows[0].publicationOrdinals[0], rows[2].publicationOrdinals[0]);
        CHECK_LT(rows[1].publicationOrdinals[0], rows[0].publicationOrdinals[0]);
    }

    TEST_CASE("An input whose value moves to another prim of its list with the same bytes is written to that prim")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "tag" });
        recorder->inputs = { { { "/Marker", "/Static" }, "tag" } };
        PhysicsWrites writes;
        writes.tagMoveStep = 4;
        SyncFixture fixture({}, recorder, writes);
        fixture.runTo(200'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 4u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            CAPTURE(index);
            // Activation k reads the host at physics step 2k; the host's answer is 1.5 for one prim either way.
            const auto& tags = seen[index].values.at("tag");
            CHECK_EQ(tags.count("/Static"), 2 * index >= 4 ? 1u : 0u);
            if (tags.count("/Static"))
            {
                CHECK_EQ(numberOf(tags.at("/Static")), 1.5);
            }
        }
    }

    TEST_CASE("Inputs of one attribute merge, each prim read once, and the rows stay right")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "position", "label" });
        // /Body's position is declared three times and /Marker's twice, once by the context.
        recorder->inputs = { { { "/Body" }, "position" },
                             { { "/Body", "/Marker" }, "position" },
                             { { "/Body" }, "label" } };
        PhysicsWrites writes;
        writes.labels = true;
        SyncFixture fixture({ { { "/Marker", "/Static", "/Body" }, "position" } }, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            const auto step = static_cast<double>(2 * index);
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Body")), step);
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Static")), step + 0.25);
            // The host holds no position of /Marker before physics step 1 writes it, so the first read skips the prim.
            if (index == 0)
            {
                CHECK_EQ(seen[index].values.at("position").count("/Marker"), 0u);
            }
            else
            {
                CHECK_EQ(numberOf(seen[index].values.at("position").at("/Marker")), step - 1.0);
            }
            CHECK_EQ(textOf(seen[index].values.at("label").at("/Body")), "step " + std::to_string(2 * index));
        }
    }

    TEST_CASE("Attributes of one prim list are read together, each into its own attribute")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "position", "label" });
        recorder->inputs = { { { "/Body" }, "position" } };
        PhysicsWrites writes;
        writes.labels = true;
        SyncFixture fixture({ { { "/Body" }, "label" } }, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Body")), static_cast<double>(2 * index));
            CHECK_EQ(textOf(seen[index].values.at("label").at("/Body")), "step " + std::to_string(2 * index));
            // Only /Body is read: this stage holds no position of /Static.
            CHECK_EQ(seen[index].values.at("position").count("/Static"), 0u);
        }
    }

    TEST_CASE("Attributes every prim of a list holds are read together, each row into its own prim")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "omni:xform", "speed" });
        // The bodies, /Body and /Marker, in one list for the local transform and the speed.
        recorder->declareBodies = true;
        PhysicsWrites writes;
        writes.attribute = "omni:xform";
        writes.matrices = true;
        writes.speeds = true;
        SyncFixture fixture({ { { "/Body", "/Marker" }, "speed" } }, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            const auto step = static_cast<double>(2 * index);
            CHECK_EQ(liftOf(seen[index].values.at("omni:xform").at("/Body")), step);
            CHECK_EQ(liftOf(seen[index].values.at("omni:xform").at("/Marker")), index == 0 ? 0.0 : step - 1.0);
            CHECK_EQ(numberOf(seen[index].values.at("speed").at("/Body")), step + 0.5);
            CHECK_EQ(numberOf(seen[index].values.at("speed").at("/Marker")), step + 0.75);
        }
    }

    TEST_CASE("A prim the host lacks, or that lacks one attribute of its list, is skipped and the others are kept")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "position", "label" });
        // One list read for position and label: /Marker holds no label, and /Missing is on neither stage.
        recorder->inputs = { { { "/Body", "/Marker", "/Missing" }, "position" } };
        PhysicsWrites writes;
        writes.labels = true;
        SyncFixture fixture({ { { "/Body", "/Marker", "/Missing" }, "label" } }, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            const auto step = static_cast<double>(2 * index);
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Body")), step);
            // The host holds no position of /Marker before physics step 1 writes it, so the first read skips the prim.
            if (index == 0)
            {
                CHECK_EQ(seen[index].values.at("position").count("/Marker"), 0u);
            }
            else
            {
                CHECK_EQ(numberOf(seen[index].values.at("position").at("/Marker")), step - 1.0);
            }
            CHECK_EQ(textOf(seen[index].values.at("label").at("/Body")), "step " + std::to_string(2 * index));
            CHECK_EQ(seen[index].values.at("label").count("/Marker"), 0u);
        }
        // One list, so one read at each activation, although prims lack its attributes.
        CHECK_EQ(fixture.proxy->reads.load(), static_cast<int>(seen.size()));
    }

    TEST_CASE("Many prims the host lacks are skipped, the prims between them are kept, with one read")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "position", "label" });
        // Many absent prims, around the prims that hold the attributes.
        std::vector<std::string> paths{ "/Body" };
        for (int index = 0; index < 12; ++index)
        {
            paths.push_back("/Missing" + std::to_string(index));
        }
        paths.emplace_back("/Static");
        recorder->inputs = { { paths, "position" } };
        PhysicsWrites writes;
        writes.labels = true;
        SyncFixture fixture({ { paths, "label" } }, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            const auto step = static_cast<double>(2 * index);
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Body")), step);
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Static")), step + 0.25);
            CHECK_EQ(textOf(seen[index].values.at("label").at("/Body")), "step " + std::to_string(2 * index));
        }
        CHECK_EQ(fixture.proxy->reads.load(), static_cast<int>(seen.size()));
    }

    TEST_CASE("Inputs of one attribute that the host holds with different types fail both runs, saying so")
    {
        // The participant's input and the context's are read together.
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "kind" });
        recorder->inputs = { { { "/Body" }, "kind" } };
        PhysicsWrites writes;
        writes.kinds = true;
        std::vector<std::string> synced{ "/Marker" };
        std::string expected;
        SUBCASE("Every prim holds the attribute, which the host answers per type")
        {
            expected = "more than one type";
        }
        SUBCASE("A prim lacks the attribute, so the host answers each type of the others apart")
        {
            synced.emplace_back("/Static");
            expected = "more than one type";
        }
        SyncFixture fixture({ { synced, "kind" } }, recorder, writes);
        CHECK_FALSE(fixture.host->stepTo(100'000'000));
        fixture.host->stop();
        const auto ended = fixture.joined->wait();
        REQUIRE_FALSE(ended);
        CHECK_EQ(ended.getError().code, StatusCode::eInvalidArgument);
        CHECK_MESSAGE(ended.getError().message.find(expected) != std::string::npos, ended.getError().message);
        CHECK_EQ(ended.getError().message.find("separately"), std::string::npos);
        // Under the per-prim limit, the message does not blame it.
        CHECK_EQ(ended.getError().message.find("above"), std::string::npos);
    }

    TEST_CASE("Attributes of one set of prims are read together, whatever the order each lists them in")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "position", "label" });
        recorder->inputs = { { { "/Body", "/Static" }, "position" } };
        PhysicsWrites writes;
        writes.labels = true;
        SyncHost serving;
        serving.counted = { "position", "label" };
        SyncFixture fixture({ { { "/Static", "/Body" }, "label" } }, recorder, writes, false, serving);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            const auto step = static_cast<double>(2 * index);
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Body")), step);
            CHECK_EQ(numberOf(seen[index].values.at("position").at("/Static")), step + 0.25);
            CHECK_EQ(textOf(seen[index].values.at("label").at("/Body")), "step " + std::to_string(2 * index));
        }
        // One read of both attributes at each activation.
        CHECK_EQ(fixture.proxy->reads.load(), static_cast<int>(seen.size()));
    }

    TEST_CASE(
        "A list of more prims than the host reads one at a time, some absent, fails on a host that cannot list "
        "holders, naming the limit")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "position" });
        std::vector<std::string> paths{ "/Body" };
        for (size_t index = 0; index < protocol::g_kMaximumPrimByPrim; ++index)
        {
            paths.push_back("/Missing" + std::to_string(index));
        }
        recorder->inputs = { { paths, "position" } };
        SyncHost serving;
        serving.listsHolders = false;
        SyncFixture fixture({}, recorder, {}, false, serving);
        CHECK_FALSE(fixture.host->stepTo(100'000'000));
        fixture.host->stop();
        const auto ended = fixture.joined->wait();
        REQUIRE_FALSE(ended);
        CHECK_EQ(ended.getError().code, StatusCode::eInvalidArgument);
        const auto& message = ended.getError().message;
        CHECK_MESSAGE(
            message.find("above " + std::to_string(protocol::g_kMaximumPrimByPrim)) != std::string::npos, message);
        CHECK_MESSAGE(message.find("'position'") != std::string::npos, message);
        CHECK_MESSAGE(message.find("(" + std::to_string(paths.size()) + " prims)") != std::string::npos, message);
    }

    TEST_CASE(
        "A list of more prims than the host reads one at a time keeps the rows of the prims that hold the attribute, "
        "beside prims the host lacks and prims that lack the attribute")
    {
        // /Body, /Marker and /Static, then prims on neither stage and prims, without the attribute, that only the
        // host defines.
        std::vector<std::string> paths{ "/Body", "/Marker", "/Static" };
        SyncHost serving;
        for (size_t index = 0; index < protocol::g_kMaximumPrimByPrim / 2 + 1; ++index)
        {
            paths.push_back("/Missing" + std::to_string(index));
            serving.hostPrims.push_back("/Plain" + std::to_string(index));
            paths.push_back(serving.hostPrims.back());
        }
        REQUIRE_GT(paths.size(), protocol::g_kMaximumPrimByPrim);
        PhysicsWrites writes;
        // A stored attribute, and the local transform, which the host's stage stores under another name.
        SUBCASE("position")
        {
        }
        SUBCASE("omni:xform")
        {
            writes.attribute = "omni:xform";
            writes.matrices = true;
        }
        CAPTURE(writes.attribute);
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ writes.attribute });
        recorder->inputs = { { paths, writes.attribute } };
        SyncFixture fixture({}, recorder, writes, false, serving);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 3u);
        const auto valueOf = [&](const interfaces::Values& values)
        { return writes.matrices ? liftOf(values) : numberOf(values); };
        for (size_t index = 0; index < seen.size(); ++index)
        {
            const auto step = static_cast<double>(2 * index);
            const auto& values = seen[index].values.at(writes.attribute);
            CHECK_EQ(valueOf(values.at("/Body")), step);
            CHECK_EQ(valueOf(values.at("/Static")), step + 0.25);
            // Before physics step 1 writes /Marker, the host holds no position of it and the identity transform.
            if (index > 0)
            {
                CHECK_EQ(valueOf(values.at("/Marker")), step - 1.0);
            }
        }
    }

    TEST_CASE("A host started before the joined participant attaches does not pass time zero without it")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "position" });
        recorder->inputs = { { { "/Body" }, "position" } };
        SyncFixture fixture({}, recorder, {}, true);
        auto running = std::async(std::launch::async, [&] { return fixture.host->stepTo(40'000'000); });
        // Time zero follows the recorder's initialization, which no process runs yet.
        std::this_thread::sleep_for(300ms);
        CHECK_EQ(fixture.physicsSteps.load(), 0);
        fixture.attachRecorder();
        auto stepped = running.get();
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        fixture.host->stop();
        CHECK(fixture.joined->wait());
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 1u);
        CHECK_EQ(seen[0].time, 0);
        CHECK_EQ(numberOf(seen[0].values.at("position").at("/Body")), 0.0);
    }

    TEST_CASE("A joined participant's stage records each output as the participant reports it")
    {
        using Writes = nativeapi::NativeOutputWrites;
        Joined joined;
        auto reporter = std::make_shared<Reporter>();
        reporter->script = {
            { Writes::eExistingValues },
            { Writes::eStructure },
            { Writes::eNone },
            { Writes::eWorldStateOnly },
            { Writes::eContinuedTransformJournal },
            // A continued journal returned false for counts as values.
            { Writes::eContinuedTransformJournal, false, false },
            { Writes::eExistingValues, true },
            // A removal through the participant's world state, then values that may recreate the removed prim.
            { Writes::eWorldStateOnly, false, true, true },
            { Writes::eExistingValues },
            { Writes::eExistingValues },
        };
        REQUIRE(joined.simulation->attachParticipant("integrator", reporter, 2));
        auto stepped = joined.host.simulation->stepTo(10 * g_kPeriod);
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        joined.host.simulation->stop();
        REQUIRE(joined.simulation->wait());
        const auto seen = reporter->getActivations();
        REQUIRE_GE(seen.size(), reporter->script.size() + 1);
        // Asked once for each activation that publishes, and only then.
        CHECK_EQ(reporter->reports.load(), static_cast<int>(seen.size()));
        CHECK_EQ(reporter->unrecordedQueries.load(), static_cast<int>(seen.size()));
        for (size_t index = 0; index < seen.size(); ++index)
        {
            CAPTURE(index);
            requireWellFormed(seen[index].record, seen[index].input);
            if (index > 0)
            {
                // Nothing else writes the stage, so each output is the ordinal before the next input.
                REQUIRE_EQ(seen[index - 1].output + 1, seen[index].input);
            }
        }
        const auto breaks = [&](size_t index)
        {
            const auto& record = seen.at(index).record;
            return std::vector<int64_t>(record.begin() + 2, record.end());
        };
        const auto at = [&](size_t index) { return static_cast<int64_t>(seen.at(index).output); };
        // The first seal of the run covers the participant's initialization and whatever came before the run.
        const int64_t initialization = static_cast<int64_t>(seen[0].input) - 1;
        CHECK_EQ(breaks(0), std::vector<int64_t>{ initialization, initialization, initialization });
        // Existing values break the pose; structure the pose and structure.
        CHECK_EQ(breaks(1), std::vector<int64_t>{ initialization, at(0), initialization });
        CHECK_EQ(breaks(2), std::vector<int64_t>{ initialization, at(1), at(1) });
        // No native write, writes only through the world state, and the journal producer's continued journal break
        // nothing.
        CHECK_EQ(breaks(3), breaks(2));
        CHECK_EQ(breaks(4), breaks(2));
        CHECK_EQ(breaks(5), breaks(2));
        CHECK_EQ(breaks(6), std::vector<int64_t>{ initialization, at(5), at(1) });
        // Writes without range history break everything.
        CHECK_EQ(breaks(7), std::vector<int64_t>{ at(6), at(6), at(6) });
        // The removal breaks structure; values written after it, in the window since the participant's previous
        // output that wrote scene input, may recreate the prim, which breaks structure again, but only once.
        CHECK_EQ(breaks(8)[2], at(7));
        CHECK_EQ(breaks(9), std::vector<int64_t>{ breaks(8)[0], at(8), at(8) });
        CHECK_EQ(breaks(10), std::vector<int64_t>{ breaks(8)[0], at(9), at(8) });
        REQUIRE(joined.simulation->close());
    }

    TEST_CASE("A joined participant's stage records activations that publish nothing as no write")
    {
        const interfaces::RationalRate rate{ 25, 1 };
        Joined joined(true, rate);
        auto reporter = std::make_shared<Reporter>();
        reporter->script.assign(5, { nativeapi::NativeOutputWrites::eStructure });
        REQUIRE(joined.simulation->attachParticipant("integrator", reporter, 2, rate));
        auto stepped = joined.host.simulation->stepTo(5 * g_kPeriod);
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        joined.host.simulation->stop();
        REQUIRE(joined.simulation->wait());
        const auto seen = reporter->getActivations();
        REQUIRE_GE(seen.size(), 6u);
        std::vector<bool> publishes;
        for (const auto& activation : seen)
        {
            publishes.push_back(activation.publishes);
        }
        CHECK_EQ(std::vector<bool>(publishes.begin(), publishes.begin() + 6),
                 std::vector<bool>{ true, false, false, false, true, false });
        // Only the publishing activations are asked, and only their outputs change the stage's structure.
        const auto publishing = static_cast<int>(std::count(publishes.begin(), publishes.end(), true));
        CHECK_EQ(reporter->reports.load(), publishing);
        CHECK_EQ(reporter->unrecordedQueries.load(), publishing);
        for (size_t index = 1; index <= 4; ++index)
        {
            CAPTURE(index);
            requireWellFormed(seen[index].record, seen[index].input);
            CHECK_EQ(seen[index].record[4], static_cast<int64_t>(seen[0].output));
            CHECK_EQ(seen[index].record[3], static_cast<int64_t>(seen[0].output));
        }
        CHECK_EQ(seen[5].record[4], static_cast<int64_t>(seen[4].output));
        REQUIRE(joined.simulation->close());
    }

    TEST_CASE("A joined participant's output may recreate what an activation that published nothing saw removed")
    {
        using Writes = nativeapi::NativeOutputWrites;
        const interfaces::RationalRate rate{ 25, 1 };
        Joined joined(true, rate);
        auto reporter = std::make_shared<Reporter>();
        reporter->script = {
            { Writes::eExistingValues },
            // An activation that publishes nothing, after which a removal through the stage lies in its input window.
            { Writes::eNone, false, true, true },
            {},
            {},
            // Values written to prims that may no longer exist.
            { Writes::eExistingValues },
        };
        REQUIRE(joined.simulation->attachParticipant("integrator", reporter, 2, rate));
        auto stepped = joined.host.simulation->stepTo(5 * g_kPeriod);
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        joined.host.simulation->stop();
        REQUIRE(joined.simulation->wait());
        const auto seen = reporter->getActivations();
        REQUIRE_GE(seen.size(), 6u);
        std::vector<bool> publishes;
        for (size_t index = 0; index < 6; ++index)
        {
            publishes.push_back(seen[index].publishes);
            CAPTURE(index);
            requireWellFormed(seen[index].record, seen[index].input);
        }
        REQUIRE_EQ(publishes, std::vector<bool>{ true, false, false, false, true, false });
        const auto at = [&](size_t index) { return static_cast<int64_t>(seen.at(index).output); };
        // The first output's existing values change no structure, and its window closes with it.
        CHECK_LT(seen[1].record[4], at(0));
        CHECK_EQ(seen[1].record[3], at(0));
        // The removal changes structure.
        CHECK_EQ(seen[2].record[4], at(1));
        // The next window opened at the input of the activation that published nothing, so the existing values written
        // after the removal may create the removed prim again, which changes structure.
        CHECK_EQ(seen[5].record[4], at(4));
        CHECK_EQ(seen[5].record[3], at(4));
        REQUIRE(joined.simulation->close());
    }

    TEST_CASE("A joined participant's failed activation counts as one that may have written anything")
    {
        const interfaces::RationalRate rate{ 25, 1 };
        std::optional<Joined> joined;
        auto reporter = std::make_shared<Reporter>();
        // The ordinal of a value written through a world state before the run, when the participant's initialization
        // fails.
        std::optional<uint64_t> probe;
        SUBCASE("The initialization fails")
        {
            joined.emplace();
            reporter->failsInitialization = true;
            auto writer = ovstage::WorldState::create(joined->stageId).getValue();
            probe = writer->getWriteFloor().getValue() + 1;
            REQUIRE(writer->write(interfaces::Paths{ "/Body" }, "probe", number(1.0), *probe));
            REQUIRE(writer->advanceWriteFloor(*probe, ovstage::SealedWrites::eWorldStateOnly));
            REQUIRE(joined->simulation->attachParticipant("integrator", reporter, 2));
        }
        SUBCASE("The activation fails")
        {
            joined.emplace();
            reporter->script = { {}, {}, { nativeapi::NativeOutputWrites::eNone, false, true, false, true } };
            REQUIRE(joined->simulation->attachParticipant("integrator", reporter, 2));
        }
        SUBCASE("The activation reports output between its output slots")
        {
            joined.emplace(true, rate);
            reporter->claimsSkippedOutput = true;
            reporter->script.assign(3, { nativeapi::NativeOutputWrites::eNone });
            REQUIRE(joined->simulation->attachParticipant("integrator", reporter, 2, rate));
        }
        CHECK_FALSE(joined->host.simulation->stepTo(5 * g_kPeriod));
        joined->host.simulation->stop();
        CHECK_FALSE(joined->simulation->wait());
        const auto seen = reporter->getActivations();
        // The run sealed the failed output's input but not the output; a seal of it now shows how the output was
        // recorded.
        auto local = ovstage::WorldState::create(joined->stageId).getValue();
        const auto floor = local->getWriteFloor().getValue();
        if (probe)
        {
            // The initialization's output, the first ordinal of the run.
            CHECK(seen.empty());
            REQUIRE_EQ(floor, *probe);
        }
        else
        {
            REQUIRE_GE(seen.size(), 2u);
            REQUIRE_EQ(seen.back().input, floor);
            REQUIRE_EQ(seen.back().output, floor + 1);
        }
        const auto output = floor + 1;
        if (probe)
        {
            // A change of the probe's column at the output, so reads can bound the probe's ordinal by it.
            REQUIRE(local->write(interfaces::Paths{ "/Controller" }, "probe", number(2.0), output));
        }
        local->recordStageInputs();
        REQUIRE(local->advanceWriteFloor(output, ovstage::SealedWrites::eWorldStateOnly));
        const auto record = stageInputRecord(*local, output);
        requireWellFormed(record, output);
        const auto at = static_cast<int64_t>(output);
        CHECK_EQ(std::vector<int64_t>(record.begin() + 2, record.end()), std::vector<int64_t>{ at, at, at });
        if (probe)
        {
            // The first seal of the run breaks everything at the output anyway, as beginExclusiveUse() leaves the
            // writes before the run unknown, so the record above cannot tell whether the host recorded the
            // initialization's output. Its writes without range history can: they bound the publication ordinal of
            // every value of a column that changed since.
            std::vector<uint64_t> ordinals;
            REQUIRE(local->read(interfaces::Query(interfaces::Paths{ "/Body" }), "probe", output, &ordinals));
            CHECK_EQ(ordinals, std::vector<uint64_t>{ output });
        }
    }

    TEST_CASE("A joined participant's stage certifies ranges between its reads while the host's transforms move")
    {
        auto recorder = std::make_shared<Recorder>(std::vector<std::string>{ "omni:xform" });
        recorder->inputs = { { { "/Body" }, "omni:xform" } };
        // The participant writes nothing natively, so only the host's transforms it receives change the stage.
        recorder->report = nativeapi::NativeOutputWrites::eNone;
        PhysicsWrites writes;
        writes.attribute = "omni:xform";
        writes.matrices = true;
        SyncFixture fixture({}, recorder, writes);
        fixture.runTo(100'000'000);
        const auto seen = recorder->getSeen();
        REQUIRE_GE(seen.size(), 4u);
        for (size_t index = 0; index < seen.size(); ++index)
        {
            CAPTURE(index);
            requireWellFormed(seen[index].record, seen[index].input);
            if (index < 2)
            {
                continue;
            }
            // A renderer that read at the previous activation's input reads the received transforms' changes from
            // range history, and nothing changed the stage's structure meanwhile; the transforms break the pose at the
            // ordinal they were written at.
            const auto previous = static_cast<int64_t>(seen[index - 1].input);
            CHECK_LE(seen[index].record[2], previous);
            CHECK_LE(seen[index].record[4], previous);
            CHECK_EQ(seen[index].record[3], static_cast<int64_t>(seen[index].input));
        }
    }
}
