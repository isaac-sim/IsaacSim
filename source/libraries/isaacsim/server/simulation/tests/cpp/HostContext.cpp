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

/**
 * @file
 * @brief The opted-in rows read of a SimulationServer started with a host context, against fake providers: the start
 * association, the opt-in, its acknowledgment and refusals, the reply's layout, the call scope and the release order.
 */

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>

#include <FakeServerCall.hpp>
#include <FakeSimulation.hpp>
#include <KeylessTrailerCheck.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace calls = isaacsim::common::exceptions::details;
namespace interfaces = isaacsim::common::interfaces;
namespace ovsim = isaacsim::protocol::ovsim;
namespace progression = interfaces::details::progression;
namespace server = isaacsim::server::simulation;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::StatusCode;
using isaacsim::testing::FakeServerCall;
using isaacsim::testing::FakeSimulation;

/** @brief The stage the fakes' run serves. */
constexpr int64_t g_kStage = 7;

/** @brief What the fakes were destroyed in, in order. */
using Log = std::shared_ptr<std::vector<std::string>>;

/** @brief A run, and the stage it serves, that a fake reports, which a test can change. */
class RunBound : public interfaces::details::IRunBoundData
{
public:
    std::shared_ptr<const void> servedRun() const override
    {
        if (onServedRun)
        {
            onServedRun();
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run;
    }

    int64_t servedStageId() const override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_stage;
    }

    void serve(std::shared_ptr<const void> run, int64_t stage = g_kStage)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_run = std::move(run);
        m_stage = stage;
    }

    /** @brief Called when servedRun() is asked, before it answers; set before the calls it watches. */
    std::function<void()> onServedRun;

private:
    mutable std::mutex m_mutex;
    std::shared_ptr<const void> m_run;
    int64_t m_stage = g_kStage;
};

/**
 * @brief A FakeSimulation bound to a run, which serves the server its lifecycle only; the server serves data through
 * the context alone.
 */
class BoundSimulation final : public interfaces::ISimulation, public RunBound
{
public:
    BoundSimulation(std::shared_ptr<FakeSimulation> fake, Log log) : m_fake(std::move(fake)), m_log(std::move(log))
    {
    }

    ~BoundSimulation() override
    {
        if (onDestroy)
        {
            onDestroy();
        }
        m_log->push_back("simulation");
    }

    interfaces::Result<void> create() override
    {
        return m_fake->create();
    }
    interfaces::Result<void> play() override
    {
        return m_fake->play();
    }
    interfaces::Result<void> step(interfaces::Duration duration) override
    {
        return m_fake->step(duration);
    }
    void stop() override
    {
        m_fake->stop();
    }
    void fail(interfaces::Status error) override
    {
        m_fake->fail(std::move(error));
    }
    interfaces::Result<void> close() override
    {
        return m_fake->close();
    }
    interfaces::SimulationState getState() const override
    {
        return m_fake->getState();
    }
    interfaces::Timestamp getCurrentTime() const override
    {
        const auto time = m_fake->getCurrentTime();
        if (onCurrentTime)
        {
            onCurrentTime();
        }
        return time;
    }

    /** @brief Called after each read of the current time, which it returns as read; set it while no call runs. */
    std::function<void()> onCurrentTime;
    /** @brief Called when destroyed, before it is logged. */
    std::function<void()> onDestroy;

private:
    std::shared_ptr<FakeSimulation> m_fake;
    Log m_log;
};

/** @brief Data that serves no run (no interfaces::details::IRunBoundData), as a host's context must. */
class UnboundData final : public interfaces::IData
{
public:
    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*query*/,
                                                std::string_view /*attribute*/,
                                                std::optional<interfaces::Timestamp> /*time*/) const override
    {
        return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "unbound", {} });
    }

    interfaces::Result<void> write(const interfaces::Query& /*query*/,
                                   std::string_view /*attribute*/,
                                   interfaces::Values /*values*/,
                                   std::optional<interfaces::Timestamp> /*time*/) override
    {
        return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "unbound", {} });
    }
};

/** @brief The kinds of the server's reads of a context, which a test counts and stops apart. */
enum class ReadKind
{
    ePayload, ///< A read of the request's prims and attributes.
    eMapping, ///< A read of the run's time-to-ordinal mapping on `/__sp`, without a time.
    eProbe, ///< A read of no prims at a time, with which the server probes whether a time is readable.
};

/** @brief The kind of a read of a context by the server. */
ReadKind kindOf(const interfaces::Query& query, std::optional<interfaces::Timestamp> time)
{
    const auto* listed = interfaces::details::QueryAccess::pathList(query);
    if (listed && listed->empty())
    {
        return ReadKind::eProbe;
    }
    if (!time && listed && listed->size() == 1 && listed->front() == progression::g_kRootPrimPath)
    {
        return ReadKind::eMapping;
    }
    return ReadKind::ePayload;
}

/** @brief The attributes of a write() or writeBatch() call, and its time. */
using WriteCall = std::pair<std::vector<std::string>, std::optional<interfaces::Timestamp>>;

/**
 * @brief A context bound to a run, whose table read a test gives, and whose other reads read data a test gives; records
 * each call and the scope it ran under. The server's payload reads, mapping reads and readability probes are counted,
 * scoped and stopped apart (ReadKind), so a test stops the call it means to.
 */
class FakeContext final : public interfaces::IData, public RunBound
{
public:
    explicit FakeContext(Log log) : m_log(std::move(log))
    {
    }

    ~FakeContext() override
    {
        m_log->push_back("context");
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) const override
    {
        if (auto refused = _noteRead(query, attribute, time))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        if (kindOf(query, time) == ReadKind::ePayload)
        {
            if (auto given = give ? give(query, attribute) : std::nullopt)
            {
                return std::move(*given);
            }
        }
        if (!data)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "fake context", {} });
        }
        return data->read(query, attribute, time);
    }

    interfaces::Result<interfaces::TimestampedValues> readWithTimestamps(
        const interfaces::Query& query, std::string_view attribute, std::optional<interfaces::Timestamp> time) const override
    {
        if (auto refused = _noteRead(query, attribute, time))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        if (!data)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "fake context", {} });
        }
        auto read = data->readWithTimestamps(query, attribute, time);
        if (read && stamp)
        {
            read.getValue().timestamps.assign(read.getValue().timestamps.size(), *stamp);
        }
        return read;
    }

    interfaces::Result<void> write(const interfaces::Query& /*query*/,
                                   std::string_view attribute,
                                   interfaces::Values /*values*/,
                                   std::optional<interfaces::Timestamp> time) override
    {
        return _noteWrite({ std::string(attribute) }, time);
    }

    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                        std::optional<interfaces::Timestamp> time) override
    {
        std::vector<std::string> attributes;
        for (const auto& write : writes)
        {
            attributes.emplace_back(write.attribute);
        }
        return _noteWrite(std::move(attributes), time);
    }

    interfaces::Result<std::vector<interfaces::Values>> readBatch(const interfaces::Query& /*query*/,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> /*time*/) const override
    {
        probes.push_back(attributes);
        return std::vector<interfaces::Values>(
            attributes.size(), interfaces::Values(array::Array(std::vector<float>{ 1.0f })));
    }

    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& query,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) const override
    {
        ++calls;
        lastQuery = query;
        lastAttributes = attributes;
        lastTime = time;
        const auto* current = calls::currentCallScope();
        scope = current ? std::optional<calls::CallScopeState>(*current) : std::nullopt;
        cancelledInCall = current && current->cancelled ? std::optional<bool>(current->cancelled()) : std::nullopt;
        return answer ? answer() : interfaces::Result<interfaces::AttributeTable>(table);
    }

    /** @brief The data that read() and readWithTimestamps() read; null to refuse them. */
    std::shared_ptr<interfaces::IData> data;
    /** @brief Fails a payload read() or readWithTimestamps() in place of reading data, when it returns a failure. */
    std::function<std::optional<interfaces::Status>(const interfaces::Query&, std::string_view)> refuse;
    /** @brief Fails a mapping read in place of reading data, when it returns a failure. */
    std::function<std::optional<interfaces::Status>()> refuseMapping;
    /** @brief Fails a probe at its time in place of reading data, when it returns a failure. */
    std::function<std::optional<interfaces::Status>(interfaces::Timestamp)> refuseProbe;
    /** @brief Gives a payload read()'s values in place of reading data, when it returns values and refuse() did not. */
    std::function<std::optional<interfaces::Values>(const interfaces::Query&, std::string_view)> give;
    /** @brief The publication time readWithTimestamps() stamps every value with, when set. */
    std::optional<interfaces::Timestamp> stamp;
    /** @brief Payload calls of read() and readWithTimestamps(). */
    mutable std::atomic<int> reads{ 0 };
    /** @brief Mapping reads. */
    mutable std::atomic<int> mappingReads{ 0 };
    /** @brief Probes. */
    mutable std::atomic<int> probeReads{ 0 };
    /** @brief The time of each payload read, or no value for one without a time. */
    mutable std::vector<std::optional<interfaces::Timestamp>> readTimes;
    /** @brief The call scope of the last payload read, a copy; no value without one. */
    mutable std::optional<calls::CallScopeState> readScope;
    /** @brief The call scope of the last mapping read, a copy; no value without one. */
    mutable std::optional<calls::CallScopeState> mappingScope;
    /** @brief The call scope of the last probe, a copy; no value without one. */
    mutable std::optional<calls::CallScopeState> probeScope;
    /** @brief The table every read returns, unless answer is set. */
    interfaces::AttributeTable table;
    /** @brief Answers reads in place of table, when set. */
    std::function<interfaces::Result<interfaces::AttributeTable>()> answer;
    mutable int calls = 0;
    mutable interfaces::Query lastQuery;
    mutable std::vector<std::string> lastAttributes;
    mutable std::optional<interfaces::Timestamp> lastTime;
    /** @brief The call scope of the last read, a copy; no value without one. */
    mutable std::optional<calls::CallScopeState> scope;
    /** @brief What the last read's scope reported for its cancellation, when it had one. */
    mutable std::optional<bool> cancelledInCall;
    /** @brief Answers write() and writeBatch() with the attributes written, when set; they succeed otherwise. */
    std::function<interfaces::Result<void>(const std::vector<std::string>&)> writeAnswer;
    /** @brief Each write() or writeBatch() call. */
    std::vector<WriteCall> writes;
    /** @brief The call scope of the last write() or writeBatch(), a copy; no value without one. */
    std::optional<calls::CallScopeState> writeScope;
    /** @brief The attributes of each readBatch() call. */
    mutable std::vector<std::vector<std::string>> probes;

private:
    interfaces::Result<void> _noteWrite(std::vector<std::string> attributes, std::optional<interfaces::Timestamp> time)
    {
        const auto* current = calls::currentCallScope();
        writes.emplace_back(attributes, time);
        writeScope = current ? std::optional<calls::CallScopeState>(*current) : std::nullopt;
        return writeAnswer ? writeAnswer(attributes) : interfaces::Result<void>();
    }

    /** @brief Count and scope a read by its kind; the failure its kind's hook gives in place of reading, if any. */
    std::optional<interfaces::Status> _noteRead(const interfaces::Query& query,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) const
    {
        const auto* current = calls::currentCallScope();
        auto copy = current ? std::optional<calls::CallScopeState>(*current) : std::nullopt;
        switch (kindOf(query, time))
        {
        case ReadKind::eProbe:
            ++probeReads;
            probeScope = std::move(copy);
            return refuseProbe ? refuseProbe(time.value_or(-1)) : std::nullopt;
        case ReadKind::eMapping:
            ++mappingReads;
            mappingScope = std::move(copy);
            return refuseMapping ? refuseMapping() : std::nullopt;
        case ReadKind::ePayload:
            break;
        }
        ++reads;
        readScope = std::move(copy);
        readTimes.push_back(time);
        return refuse ? refuse(query, attribute) : std::nullopt;
    }

    Log m_log;
};

/** @brief A participant's endpoint whose run barrier opens at once, and whose binding a test can intercept. */
class OpenEndpoint final : public interfaces::details::IExecutionEndpoint
{
public:
    interfaces::Result<bool> open(const interfaces::details::ExecutionCallContext& /*context*/) override
    {
        return true;
    }
    interfaces::Result<void> stageWrite(const interfaces::Query& /*paths*/,
                                        std::string_view /*attribute*/,
                                        const interfaces::Values& /*values*/,
                                        std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }
    interfaces::Result<void> stageStructure(const std::vector<std::string>& /*paths*/,
                                            const std::string& /*source*/) override
    {
        return {};
    }
    interfaces::Result<void> write(const interfaces::details::StepWrite& /*step*/,
                                   const interfaces::details::ExecutionCallContext& /*context*/) override
    {
        return {};
    }
    interfaces::Result<interfaces::details::ActivationReply> waitForActivation(
        const interfaces::details::ExecutionCallContext& /*context*/) override
    {
        return interfaces::details::ActivationReply{};
    }
    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*paths*/,
                                                std::string_view /*attribute*/,
                                                std::optional<interfaces::Timestamp> /*time*/) override
    {
        return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "fake endpoint", {} });
    }
    interfaces::Timestamp getCurrentTime() const override
    {
        return 0;
    }
    interfaces::Result<interfaces::details::EndpointBinding> getBinding() const override
    {
        if (onBinding)
        {
            onBinding();
        }
        interfaces::details::EndpointBinding binding;
        binding.identity = "physics";
        binding.position = 3;
        return binding;
    }
    uint64_t getEpoch() const override
    {
        return 0;
    }
    interfaces::Result<void> participantFailed(std::string_view /*message*/) override
    {
        return {};
    }
    void close() noexcept override
    {
    }

    /** @brief Called when the barrier asks for the binding, after it read the mapping. */
    std::function<void()> onBinding;
};

/** @brief A listener that hands the server's handler to the test, which calls it directly. */
class HandlerListener final : public ovsim::IWorldStateListener
{
public:
    ovsim::Capabilities getCapabilities() const noexcept override
    {
        return capabilities;
    }

    interfaces::Result<void> start(ovsim::IWorldStateHandler& started) override
    {
        ++starts;
        handler = &started;
        return {};
    }

    void shutdown() override
    {
        handler = nullptr;
    }

    ovsim::Capabilities capabilities{ true, true, true, true, true };
    ovsim::IWorldStateHandler* handler = nullptr;
    int starts = 0;
};

server::SimulationServerConfig configWith(std::shared_ptr<ovsim::IWorldStateListener> listener)
{
    server::SimulationServerConfig config;
    config.simulationId = "sim";
    config.listeners = { std::move(listener) };
    return config;
}

/** @brief A read of the latest values of attributes of explicit prims. */
wire::ReadWorldStateRequest latestOf(const std::vector<std::string>& select, const std::vector<std::string>& paths)
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id("sim");
    auto* read = request.mutable_read();
    for (const auto& name : select)
    {
        read->add_select(name);
    }
    auto* path = read->mutable_filter()->add_predicates();
    path->set_attribute("usd-path");
    path->set_op(wire::IN);
    REQUIRE(ovsim::encodeValues(interfaces::Values::StringList(paths.begin(), paths.end()), *path->mutable_values()));
    return request;
}

/** @brief A write of one float row per prim for each attribute, at an ordinal or without a time. */
wire::WriteWorldStateRequest writeOf(const std::vector<std::string>& attributes,
                                     const std::vector<std::string>& paths,
                                     std::optional<int64_t> ordinal = std::nullopt)
{
    wire::WriteWorldStateRequest request;
    request.set_simulation_id("sim");
    auto* update = request.add_write()->mutable_update();
    if (ordinal)
    {
        update->set_simulation_time_ns(*ordinal);
    }
    update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
    REQUIRE(ovsim::encodeValues(
        interfaces::Values::StringList(paths.begin(), paths.end()), *update->mutable_keys()->mutable_values()));
    for (const auto& attribute : attributes)
    {
        auto* column = update->add_values();
        column->mutable_attribute()->set_attribute_name(attribute);
        REQUIRE(ovsim::encodeValues(
            interfaces::Values(array::Array(std::vector<float>(paths.size(), 1.0f))), *column->mutable_values()));
    }
    return request;
}

/** @brief Opt a call in to the rows read. */
void optIn(FakeServerCall& call)
{
    call.addRequestMetadata(std::string(ovsim::g_kHostContextMetadata), "1");
    call.addRequestMetadata(std::string(ovsim::g_kReadRowsMetadata), "1");
}

interfaces::Values floats(std::vector<float> values)
{
    return interfaces::Values(array::Array(std::move(values)));
}

/** @brief The rows of a decoded value column. */
std::vector<array::Array> rowsOf(const wire::ValueColumn& column)
{
    auto rows = ovsim::decodeRows(column);
    REQUIRE(rows.hasValue());
    return rows.getValue();
}

/** @brief The prim paths of a value column. */
std::vector<std::string> pathsOf(const wire::ValueColumn& column)
{
    auto values = ovsim::decodeValues(column);
    REQUIRE(values.hasValue());
    const auto* paths = std::get_if<interfaces::Values::StringList>(&values.getValue().getStorage());
    REQUIRE(paths != nullptr);
    return *paths;
}

/** @brief The paths /P0 to /P<count - 1>. */
std::vector<std::string> primPaths(size_t count)
{
    std::vector<std::string> paths;
    for (size_t index = 0; index < count; ++index)
    {
        paths.push_back("/P" + std::to_string(index));
    }
    return paths;
}

/** @brief The prims of a reply's rows of an attribute, set by set, read with its paths. */
std::vector<std::string> rowsOf(const wire::ReadWorldStateResponse& response, const std::string& attribute)
{
    std::vector<std::string> paths;
    for (const auto& set : response.result_sets())
    {
        if (set.attributes_size() == 2 && set.attributes(1) == attribute)
        {
            const auto listed = pathsOf(set.columns(0));
            paths.insert(paths.end(), listed.begin(), listed.end());
        }
    }
    return paths;
}

/** @brief A reply in one line: its watermarks, and each result set's time, attributes and values. */
std::string describe(const wire::ReadWorldStateResponse& response)
{
    std::string text = "read " + std::to_string(response.read_watermark_ns()) + " available " +
                       std::to_string(response.available_watermark_ns());
    for (const auto& set : response.result_sets())
    {
        text += " {";
        if (set.has_simulation_time_ns())
        {
            text += "at " + std::to_string(set.simulation_time_ns()) + " ";
        }
        for (int column = 0; column < set.attributes_size(); ++column)
        {
            text += set.attributes(column) + "=";
            if (set.attributes(column) == "usd-path")
            {
                for (const auto& path : pathsOf(set.columns(column)))
                {
                    text += path + ",";
                }
            }
            else
            {
                for (const auto& row : rowsOf(set.columns(column)))
                {
                    for (const double value : row.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>())
                    {
                        text += std::to_string(value) + ",";
                    }
                }
            }
            text += " ";
        }
        text += "}";
    }
    return text;
}

/** @brief A fake simulation and a fake context that serve one run, and a server started with both. */
struct Served
{
    explicit Served(std::string token = {}, server::ParticipantBinder bind = {})
    {
        REQUIRE(fake->write(interfaces::Query(std::string("/A")), "f", floats({ 1.0f }), 0));
        // The context reads the simulation's data, as the host's context reads its stage.
        context->data = fake;
        simulation->serve(run);
        context->serve(run);
        auto config = configWith(listener);
        config.accessToken = std::move(token);
        config.bindParticipant = std::move(bind);
        auto started = server::SimulationServer::start(simulation, context, config);
        REQUIRE(started.hasValue());
        server = std::move(started.getValue());
        REQUIRE(listener->handler != nullptr);
    }

    ~Served()
    {
        if (server)
        {
            server->shutdown();
        }
    }

    /** @brief Serve a read through the handler, with the call's metadata. */
    ovsim::CallStatus read(FakeServerCall& call,
                           const wire::ReadWorldStateRequest& request,
                           wire::ReadWorldStateResponse& response) const
    {
        return listener->handler->readWorldState(call, request, response);
    }

    /** @brief Serve a write through the handler, with the call's metadata. */
    ovsim::CallStatus write(FakeServerCall& call, const wire::WriteWorldStateRequest& request) const
    {
        wire::WriteWorldStateResponse response;
        return listener->handler->writeWorldState(call, request, response);
    }

    Log log = std::make_shared<std::vector<std::string>>();
    std::shared_ptr<FakeSimulation> fake = std::make_shared<FakeSimulation>();
    std::shared_ptr<const void> run = std::make_shared<int>(1);
    std::shared_ptr<BoundSimulation> simulation = std::make_shared<BoundSimulation>(fake, log);
    std::shared_ptr<FakeContext> context = std::make_shared<FakeContext>(log);
    std::shared_ptr<HandlerListener> listener = std::make_shared<HandlerListener>();
    std::unique_ptr<server::SimulationServer> server;
};

/** @brief Whether a call carries the rows acknowledgment. */
bool acknowledged(const FakeServerCall& call)
{
    return call.getTrailer(ovsim::g_kHostContextMetadata) == std::optional<std::string>("rows");
}

/** @brief Whether a call carries any trailer that only an opted-in reply may carry. */
bool carriesOptInTrailers(const FakeServerCall& call)
{
    return call.getTrailer(ovsim::g_kHostContextMetadata) || call.getTrailer(ovsim::g_kTableTimeMetadata) ||
           call.getTrailer(ovsim::g_kStatusDetailsMetadata);
}

/** @brief Check a call refused because its run retired: not running, read-only, `run_retired`, acknowledged. */
void checkRetired(const FakeServerCall& call, const ovsim::CallStatus& status)
{
    CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
    CHECK_EQ(status.details, ovsim::encodeTermination(ovsim::MutationApplication::eNotApplicable));
    CHECK_EQ(call.getTrailer(ovsim::g_kStatusCodeMetadata), std::to_string(static_cast<int>(StatusCode::eStopped)));
    CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("run_retired"));
    CHECK(acknowledged(call));
    CHECK_FALSE(call.getTrailer(ovsim::g_kTableTimeMetadata));
}

/** @brief Check a call without the opt-in refused because its run retired: not running, `run_retired`. */
void checkKeylessRetired(const FakeServerCall& call, const ovsim::CallStatus& status)
{
    CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
    CHECK_EQ(status.details, ovsim::encodeTermination(ovsim::MutationApplication::eNotApplicable));
    CHECK_EQ(call.getTrailer(ovsim::g_kStatusCodeMetadata), std::to_string(static_cast<int>(StatusCode::eStopped)));
    CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("run_retired"));
    CHECK_FALSE(acknowledged(call));
}

/** @brief The simulation time a server reports, with the call's status. */
std::pair<ovsim::CallStatus, int64_t> simulationTimeOf(const Served& served, FakeServerCall& call)
{
    wire::ReadSimulationTimeRequest request;
    request.set_simulation_id("sim");
    wire::ReadSimulationTimeResponse response;
    const auto status = served.listener->handler->readSimulationTime(call, request, response);
    return { status, response.simulation_time_ns() };
}

/** @brief A participant's run barrier read of the run's time-zero ordinal. */
wire::ReadWorldStateRequest barrierOf()
{
    return latestOf({ "__sp:timeZeroOrdinal" }, { "/__sp" });
}

} // namespace

TEST_SUITE("isaacsim.server.simulation.HostContext")
{
    TEST_CASE("A server takes a context only when it serves the simulation's run over the same stage")
    {
        const auto log = std::make_shared<std::vector<std::string>>();
        const auto run = std::make_shared<int>(1);
        const auto other = std::make_shared<int>(2);
        auto listener = std::make_shared<HandlerListener>();
        const auto bound = [&](std::shared_ptr<const void> served, int64_t stage)
        {
            auto simulation = std::make_shared<BoundSimulation>(std::make_shared<FakeSimulation>(), log);
            simulation->serve(std::move(served), stage);
            return simulation;
        };
        const auto boundContext = [&](std::shared_ptr<const void> served, int64_t stage)
        {
            auto context = std::make_shared<FakeContext>(log);
            context->serve(std::move(served), stage);
            return context;
        };
        const auto refused =
            [&](std::shared_ptr<interfaces::ISimulation> simulation, std::shared_ptr<interfaces::IData> context)
        {
            const auto started =
                server::SimulationServer::start(std::move(simulation), std::move(context), configWith(listener));
            REQUIRE_FALSE(started.hasValue());
            return started.getError().code;
        };
        SUBCASE("a null context, or one or a simulation that names no run")
        {
            const auto nullContext = server::SimulationServer::start(bound(run, g_kStage), nullptr, configWith(listener));
            REQUIRE_FALSE(nullContext.hasValue());
            CHECK_EQ(nullContext.getError().code, StatusCode::eInvalidArgument);
            CHECK_EQ(nullContext.getError().message, "The context is null");
            CHECK_EQ(refused(bound(run, g_kStage), std::make_shared<UnboundData>()), StatusCode::eInvalidArgument);
            CHECK_EQ(refused(bound(nullptr, g_kStage), boundContext(nullptr, g_kStage)), StatusCode::eInvalidArgument);
            // A fake simulation is the context of its own run, which is another run.
            CHECK_EQ(refused(bound(run, g_kStage), std::make_shared<FakeSimulation>()), StatusCode::eInvalidArgument);
            CHECK_EQ(
                refused(std::make_shared<FakeSimulation>(), boundContext(run, g_kStage)), StatusCode::eInvalidArgument);
        }
        SUBCASE("another run, or the same run over another stage or no stage")
        {
            CHECK_EQ(refused(bound(run, g_kStage), boundContext(other, g_kStage)), StatusCode::eInvalidArgument);
            CHECK_EQ(refused(bound(run, g_kStage), boundContext(run, g_kStage + 1)), StatusCode::eInvalidArgument);
            CHECK_EQ(refused(bound(run, g_kStage + 1), boundContext(run, g_kStage)), StatusCode::eInvalidArgument);
            CHECK_EQ(refused(bound(run, -1), boundContext(run, -1)), StatusCode::eInvalidArgument);
        }
        SUBCASE("the settings are checked first")
        {
            listener->capabilities.trailingMetadata = false;
            CHECK_EQ(refused(bound(run, g_kStage), nullptr), StatusCode::eNotSupported);
            listener->capabilities.trailingMetadata = true;
            CHECK_EQ(refused(nullptr, boundContext(run, g_kStage)), StatusCode::eInvalidArgument);
        }
        CHECK_EQ(listener->starts, 0);
        // The same run over the same stage is served.
        auto started =
            server::SimulationServer::start(bound(run, g_kStage), boundContext(run, g_kStage), configWith(listener));
        REQUIRE(started.hasValue());
        CHECK_EQ(listener->starts, 1);
    }

    TEST_CASE("An opted-in rows read is one context table, acknowledged, with its prims and the table's time")
    {
        Served served;
        served.fake->current = 4;
        auto& table = served.context->table;
        table.paths = { "/A", "/B", "/C" };
        table.time = 42;
        // A typed column with a prim that lacks it, a ragged one, and one of values of two types.
        table.columns.push_back(
            { "f",
              { array::Array(std::vector<float>{ 1.0f }), std::nullopt, array::Array(std::vector<float>{ 3.0f }) },
              std::string("float") });
        table.columns.push_back(
            { "r",
              { array::Array(std::vector<float>{ 1.0f, 2.0f, 3.0f }), array::Array(std::vector<float>{ 4.0f }),
                array::Array(std::vector<float>{ 5.0f, 6.0f }) },
              std::nullopt });
        table.columns.push_back(
            { "m",
              { array::Array(std::vector<int32_t>{ 1 }), array::Array(std::vector<float>{ 2.0f }), std::nullopt },
              std::nullopt });
        table.columns.push_back({ "c",
                                  { std::nullopt, std::nullopt, array::Array(std::vector<float>{ 0.5f, 0.25f, 1.0f }) },
                                  std::string("color3f") });
        FakeServerCall call;
        optIn(call);
        wire::ReadWorldStateResponse response;
        const auto request = latestOf({ "usd-path", "f", "r", "m", "c" }, { "/A", "/B", "/C" });
        REQUIRE(served.read(call, request, response).ok());
        CHECK(acknowledged(call));
        CHECK_EQ(call.getTrailer(ovsim::g_kTableTimeMetadata), std::optional<std::string>("42"));
        CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
        // One call of the context, with the request's selection and attributes, without `usd-path`.
        CHECK_EQ(served.context->calls, 1);
        CHECK_EQ(served.context->lastAttributes, std::vector<std::string>{ "f", "r", "m", "c" });
        CHECK_FALSE(served.context->lastTime.has_value());
        const auto* paths = interfaces::details::QueryAccess::pathList(served.context->lastQuery);
        REQUIRE(paths != nullptr);
        CHECK_EQ(*paths, std::vector<std::string>{ "/A", "/B", "/C" });

        REQUIRE_EQ(response.result_sets_size(), 6);
        const auto& prims = response.result_sets(0);
        REQUIRE_EQ(prims.attributes_size(), 1);
        CHECK_EQ(prims.attributes(0), "usd-path");
        CHECK_EQ(pathsOf(prims.columns(0)), std::vector<std::string>{ "/A", "/B", "/C" });
        const auto setOf = [&](int index, const std::string& attribute, std::vector<std::string> expected)
        {
            const auto& set = response.result_sets(index);
            REQUIRE_EQ(set.attributes_size(), 2);
            CHECK_EQ(set.attributes(0), "usd-path");
            CHECK_EQ(set.attributes(1), attribute);
            CHECK_EQ(pathsOf(set.columns(0)), expected);
            return rowsOf(set.columns(1));
        };
        // A declared type travels in the column's type name, so a client lays out the rows as the context does.
        const auto f = setOf(1, "f", { "/A", "/C" });
        CHECK_EQ(response.result_sets(1).columns(1).type_name(), "float");
        REQUIRE_EQ(f.size(), 2);
        CHECK_EQ(f[1].get<std::vector<float>>(), std::vector<float>{ 3.0f });
        const auto r = setOf(2, "r", { "/A", "/B", "/C" });
        REQUIRE_EQ(r.size(), 3);
        CHECK_EQ(r[0].get<std::vector<float>>(), std::vector<float>{ 1.0f, 2.0f, 3.0f });
        CHECK_EQ(r[1].get<std::vector<float>>(), std::vector<float>{ 4.0f });
        CHECK_EQ(r[2].get<std::vector<float>>(), std::vector<float>{ 5.0f, 6.0f });
        // Values of two types travel in sets of their own, in the order of their first prim.
        CHECK_EQ(setOf(3, "m", { "/A" }).front().get<std::vector<int32_t>>(), std::vector<int32_t>{ 1 });
        CHECK_EQ(setOf(4, "m", { "/B" }).front().get<std::vector<float>>(), std::vector<float>{ 2.0f });
        // A declared semantic type travels in the column's type name.
        CHECK_EQ(setOf(5, "c", { "/C" }).front().get<std::vector<float>>(), std::vector<float>{ 0.5f, 0.25f, 1.0f });
        CHECK_EQ(response.result_sets(5).columns(1).type_name(), "color3f");

        // The watermarks are the plain route's, from the simulation: a keyless read reports the same.
        FakeServerCall keyless;
        wire::ReadWorldStateResponse plain;
        REQUIRE(served.read(keyless, latestOf({ "f" }, { "/A" }), plain).ok());
        CHECK_EQ(response.read_watermark_ns(), plain.read_watermark_ns());
        CHECK_EQ(response.available_watermark_ns(), plain.available_watermark_ns());
        CHECK_EQ(response.read_watermark_ns(), 6);
    }

    TEST_CASE("Rows of a column without a type name travel in their own shapes, in a set for each encoding")
    {
        Served served;
        auto& table = served.context->table;
        table.paths = { "/A", "/B", "/C", "/D" };
        const auto shaped = [](auto values, std::vector<int64_t> shape)
        { return array::Array(std::move(values)).reshape(array::Shape(std::move(shape))); };
        // Tuple arrays of two element types, an array with a unit axis, a matrix and an array of matrices.
        const std::vector<std::optional<array::Array>> tuples{ shaped(std::vector<float>{ 1, 2, 3, 4, 5, 6 }, { 2, 3 }),
                                                               shaped(std::vector<double>{ 7, 8, 9 }, { 1, 3 }),
                                                               shaped(std::vector<float>{ 10, 11, 12 }, { 1, 3 }),
                                                               shaped(std::vector<int32_t>{ 1, 2, 3, 4 }, { 2, 2 }) };
        const std::vector<std::optional<array::Array>> units{ shaped(std::vector<int32_t>{ 1, 2 }, { 2, 1 }),
                                                              shaped(std::vector<float>{ 3 }, { 1, 1 }), std::nullopt,
                                                              array::Array(std::vector<double>{ 4 }) };
        // Matrices as a stage reads them: their entries in one axis.
        std::vector<double> identity(16, 0.0);
        for (size_t index = 0; index < 4; ++index)
        {
            identity[index * 5] = 1.0;
        }
        std::vector<double> twice = identity;
        twice.insert(twice.end(), identity.begin(), identity.end());
        const std::vector<std::optional<array::Array>> matrices{ array::Array(identity), std::nullopt,
                                                                 shaped(twice, { 2, 16 }), std::nullopt };
        table.columns.push_back({ "t", tuples, std::nullopt });
        table.columns.push_back({ "u", units, std::nullopt });
        table.columns.push_back({ "m", matrices, std::nullopt });
        FakeServerCall call;
        optIn(call);
        wire::ReadWorldStateResponse response;
        const auto status = served.read(call, latestOf({ "t", "u", "m" }, { "/A", "/B", "/C", "/D" }), response);
        REQUIRE_MESSAGE(status.ok(), status.message);
        CHECK(acknowledged(call));
        // Every row comes back with its prim, element type, shape and numbers.
        std::map<std::pair<std::string, std::string>, array::Array> received;
        for (int index = 1; index < response.result_sets_size(); ++index)
        {
            const auto& set = response.result_sets(index);
            REQUIRE_EQ(set.attributes_size(), 2);
            const auto paths = pathsOf(set.columns(0));
            const auto rows = rowsOf(set.columns(1));
            REQUIRE_EQ(rows.size(), paths.size());
            for (size_t row = 0; row < rows.size(); ++row)
            {
                CHECK(received.emplace(std::make_pair(set.attributes(1), paths[row]), rows[row]).second);
            }
        }
        size_t expected = 0;
        for (const auto& column : table.columns)
        {
            for (size_t row = 0; row < table.paths.size(); ++row)
            {
                CAPTURE(column.attribute);
                CAPTURE(row);
                const auto found = received.find({ column.attribute, table.paths[row] });
                REQUIRE_EQ(found != received.end(), column.rows[row].has_value());
                if (!column.rows[row])
                {
                    continue;
                }
                ++expected;
                const auto& sent = *column.rows[row];
                CHECK_EQ(found->second.dtype(), sent.dtype());
                // An array of one-component values travels without its unit axis.
                const bool unitAxis = sent.ndim() == 2 && sent.shape().shape().back() == 1;
                if (!unitAxis)
                {
                    CHECK_EQ(found->second.shape().shape(), sent.shape().shape());
                }
                CHECK_EQ(found->second.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>(),
                         sent.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>());
            }
        }
        CHECK_EQ(received.size(), expected);
    }

    TEST_CASE("A predicate selection reaches the context whole, which lists the prims in the same call")
    {
        Served served;
        served.context->table.paths = { "/B", "/A" };
        served.context->table.columns.push_back(
            { "f", { std::nullopt, array::Array(std::vector<float>{ 1.0f }) }, std::nullopt });
        wire::ReadWorldStateRequest request;
        request.set_simulation_id("sim");
        request.mutable_read()->add_select("f");
        auto* has = request.mutable_read()->mutable_filter()->add_predicates();
        has->set_attribute("f");
        has->set_op(wire::HAS);
        FakeServerCall call;
        optIn(call);
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(call, request, response).ok());
        CHECK_EQ(served.context->calls, 1);
        CHECK_FALSE(interfaces::details::QueryAccess::pathList(served.context->lastQuery));
        wire::Filter forwarded;
        REQUIRE(ovsim::encodeQuery(served.context->lastQuery, forwarded));
        CHECK_EQ(forwarded.SerializeAsString(), request.read().filter().SerializeAsString());
        REQUIRE_EQ(response.result_sets_size(), 2);
        CHECK_EQ(pathsOf(response.result_sets(0).columns(0)), std::vector<std::string>{ "/B", "/A" });
        CHECK_EQ(pathsOf(response.result_sets(1).columns(0)), std::vector<std::string>{ "/A" });
    }

    TEST_CASE("An explicit end reads the table at the end of that step once the simulation can read it")
    {
        Served served;
        served.fake->current = 10;
        auto request = latestOf({ "f" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(5);
        FakeServerCall call;
        optIn(call);
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(call, request, response).ok());
        CHECK(acknowledged(call));
        CHECK_EQ(served.context->lastTime, progression::TimeMapping{ 2, 1 }.getTimeEndingAt(5));
        CHECK_EQ(response.read_watermark_ns(), 5);

        SUBCASE("an end beyond the simulation's progress, without a wait, is refused as on the plain route")
        {
            FakeServerCall beyond;
            optIn(beyond);
            request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(50);
            wire::ReadWorldStateResponse refused;
            const auto status = served.read(beyond, request, refused);
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK(acknowledged(beyond));
            CHECK_EQ(served.context->calls, 1);
        }
    }

    TEST_CASE("An end at the initial world reads the latest table until time zero is readable, checked again after")
    {
        Served served;
        auto request = latestOf({ "f" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(1);
        SUBCASE("before time zero is readable, the latest table")
        {
            served.fake->current = -1;
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, request, response).ok());
            CHECK_EQ(served.context->calls, 1);
            CHECK_FALSE(served.context->lastTime.has_value());
            CHECK_EQ(response.read_watermark_ns(), 1);
        }
        SUBCASE("time zero readable before the read: refused before the context's call")
        {
            served.fake->current = 0;
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            CHECK_EQ(status.code, ovsim::CallCode::eOutOfRange);
            CHECK(acknowledged(call));
            CHECK_EQ(served.context->calls, 0);
        }
        SUBCASE("time zero readable during the read: refused after it")
        {
            served.fake->current = -1;
            served.context->answer = [&served]
            {
                served.fake->current = 0;
                return interfaces::Result<interfaces::AttributeTable>(served.context->table);
            };
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            CHECK_EQ(status.code, ovsim::CallCode::eOutOfRange);
            CHECK(acknowledged(call));
            CHECK_EQ(served.context->calls, 1);
            CHECK_FALSE(call.getTrailer(ovsim::g_kTableTimeMetadata));
        }
    }

    TEST_CASE("A rows read of publication times, a start, the full history or `*` is refused, acknowledged")
    {
        Served served;
        std::vector<std::pair<std::string, wire::ReadWorldStateRequest>> forms;
        auto timestamped = latestOf({ "f" }, { "/A" });
        timestamped.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
        forms.emplace_back("LATEST_TIMESTAMPED", timestamped);
        auto full = latestOf({ "f" }, { "/A" });
        full.mutable_read()->set_history(wire::FULL);
        forms.emplace_back("FULL", full);
        auto started = latestOf({ "f" }, { "/A" });
        started.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(3);
        forms.emplace_back("start ordinal", started);
        forms.emplace_back("select *", latestOf({ "*" }, { "/A" }));
        forms.emplace_back("select a*", latestOf({ "f", "a*" }, { "/A" }));
        forms.emplace_back("empty name", latestOf({ "" }, { "/A" }));
        wire::ReadWorldStateRequest continuation;
        continuation.set_simulation_id("sim");
        continuation.set_iterator("next");
        forms.emplace_back("continuation", continuation);
        for (const auto& [name, request] : forms)
        {
            CAPTURE(name);
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            CHECK_EQ(status.code, ovsim::CallCode::eInvalidArgument);
            CHECK(acknowledged(call));
            CHECK_FALSE(call.getTrailer(ovsim::g_kTableTimeMetadata));
            CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
        }
        CHECK_EQ(served.context->calls, 0);
    }

    TEST_CASE("A request that does not opt in exactly answers as without the keys")
    {
        Served served;
        const auto request = latestOf({ "usd-path", "f" }, { "/A" });
        const auto keyless = [&]
        {
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            return std::make_tuple(status.code, response.SerializeAsString(), call.getTrailers());
        }();
        REQUIRE_EQ(std::get<0>(keyless), ovsim::CallCode::eOk);
        const std::vector<std::vector<std::pair<std::string, std::string>>> variants{
            { { "isaacsim-host-context", "1" } },
            { { "isaacsim-read-rows", "1" } },
            { { "isaacsim-host-context", "2" }, { "isaacsim-read-rows", "1" } },
            { { "isaacsim-host-context", "1" }, { "isaacsim-read-rows", "0" } },
            { { "isaacsim-host-context", "1" }, { "isaacsim-host-context", "1" }, { "isaacsim-read-rows", "1" } },
            { { "isaacsim-host-context", "1" }, { "isaacsim-read-rows", "1" }, { "isaacsim-read-rows", "1" } },
        };
        for (const auto& metadata : variants)
        {
            CAPTURE(metadata.size());
            CAPTURE(metadata.front().second);
            FakeServerCall call;
            for (const auto& [key, value] : metadata)
            {
                call.addRequestMetadata(key, value);
            }
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            CHECK_EQ(std::make_tuple(status.code, response.SerializeAsString(), call.getTrailers()), keyless);
        }
        CHECK_EQ(served.context->calls, 0);
        // The reply without the keys, which a server without a context gave alike before every server served through
        // its context: /A's path and value, at the end of time zero, and no trailer.
        wire::ReadWorldStateResponse reply;
        REQUIRE(reply.ParseFromString(std::get<1>(keyless)));
        CHECK_EQ(reply.read_watermark_ns(), 2);
        CHECK_EQ(reply.available_watermark_ns(), 2);
        REQUIRE_EQ(reply.result_sets_size(), 1);
        const auto& set = reply.result_sets(0);
        CHECK_FALSE(set.has_simulation_time_ns());
        REQUIRE_EQ(set.attributes_size(), 2);
        CHECK_EQ(set.attributes(0), "usd-path");
        CHECK_EQ(set.attributes(1), "f");
        CHECK_EQ(pathsOf(set.columns(0)), std::vector<std::string>{ "/A" });
        const auto rows = rowsOf(set.columns(1));
        REQUIRE_EQ(rows.size(), 1u);
        CHECK_EQ(rows.front().get<std::vector<float>>(), std::vector<float>{ 1.0f });
        CHECK(std::get<2>(keyless).empty());
    }

    TEST_CASE("Other calls that carry the opt-in answer as without it")
    {
        Served served;
        FakeServerCall timeCall;
        optIn(timeCall);
        wire::ReadSimulationTimeRequest timeRequest;
        timeRequest.set_simulation_id("sim");
        wire::ReadSimulationTimeResponse timeResponse;
        CHECK(served.listener->handler->readSimulationTime(timeCall, timeRequest, timeResponse).ok());
        CHECK_FALSE(carriesOptInTrailers(timeCall));
        FakeServerCall writeCall;
        optIn(writeCall);
        wire::WriteWorldStateRequest writeRequest;
        writeRequest.set_simulation_id("sim");
        wire::WriteWorldStateResponse writeResponse;
        CHECK_EQ(served.listener->handler->writeWorldState(writeCall, writeRequest, writeResponse).code,
                 ovsim::CallCode::eInvalidArgument);
        CHECK_FALSE(carriesOptInTrailers(writeCall));
        // A participant-route read with the keys is the participant route's.
        FakeServerCall participantCall;
        optIn(participantCall);
        participantCall.addRequestMetadata(std::string(ovsim::g_kParticipantIdMetadata), "remote");
        wire::ReadWorldStateResponse participantResponse;
        CHECK_EQ(served.read(participantCall, latestOf({ "f" }, { "/A" }), participantResponse).code,
                 ovsim::CallCode::eUnimplemented);
        CHECK_FALSE(carriesOptInTrailers(participantCall));
        CHECK_EQ(served.context->calls, 0);
    }

    TEST_CASE("The acknowledgment follows the access token check, and goes on every failure after it")
    {
        const std::string token(32, 't');
        Served served(token);
        const auto request = latestOf({ "f" }, { "/A" });
        {
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            CHECK_EQ(served.read(call, request, response).code, ovsim::CallCode::eUnauthenticated);
            CHECK(call.getTrailers().empty());
        }
        {
            FakeServerCall call;
            optIn(call);
            call.addRequestMetadata(std::string(ovsim::g_kAccessTokenMetadata), token);
            auto other = request;
            other.set_simulation_id("other");
            wire::ReadWorldStateResponse response;
            CHECK_EQ(served.read(call, other, response).code, ovsim::CallCode::eNotFound);
            CHECK(acknowledged(call));
            CHECK_EQ(
                call.getTrailer(ovsim::g_kStatusCodeMetadata), std::to_string(static_cast<int>(StatusCode::eNotFound)));
        }
        {
            FakeServerCall call;
            optIn(call);
            call.addRequestMetadata(std::string(ovsim::g_kAccessTokenMetadata), token);
            wire::ReadWorldStateResponse response;
            CHECK(served.read(call, request, response).ok());
            CHECK(acknowledged(call));
        }
    }

    TEST_CASE("A context's refusal carries its status details, which a keyless failure never does")
    {
        Served served;
        const auto request = latestOf({ "f" }, { "/A" });
        SUBCASE("simulation_running")
        {
            served.context->answer = []
            {
                return interfaces::Result<interfaces::AttributeTable>(
                    interfaces::Unexpected(interfaces::details::makeSimulationRunning("f")));
            };
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK(status.details.empty());
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("simulation_running"));
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusCodeMetadata),
                     std::to_string(static_cast<int>(StatusCode::ePreconditionFailed)));
            CHECK(acknowledged(call));
        }
        SUBCASE("several details, and others that do not travel")
        {
            served.context->answer = []
            {
                interfaces::Status refused{ StatusCode::eInvalidArgument, "refused", {} };
                refused.details["unpublished"] = true;
                refused.details["scalar_fallback"] = true;
                refused.details["physics_precondition"] = std::string("no physics");
                return interfaces::Result<interfaces::AttributeTable>(interfaces::Unexpected(refused));
            };
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            CHECK_EQ(served.read(call, request, response).code, ovsim::CallCode::eInvalidArgument);
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata),
                     std::optional<std::string>("unpublished,scalar_fallback"));
        }
        SUBCASE("a keyless read whose attribute the context refuses as unpublished leaves it out, and says why")
        {
            served.fake->failNext = interfaces::details::makeSimulationRunning("f");
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            CHECK(served.read(call, request, response).ok());
            CHECK_EQ(response.result_sets_size(), 0);
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("simulation_running"));
            CHECK_FALSE(acknowledged(call));
            CHECK_FALSE(call.getTrailer(ovsim::g_kTableTimeMetadata));
        }
    }

    TEST_CASE("An opted-in read is refused not running once the run of the start no longer serves both")
    {
        Served served;
        const auto request = latestOf({ "f" }, { "/A" });
        const auto refusedBeforeContext = [&]
        {
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            checkRetired(call, served.read(call, request, response));
            CHECK_EQ(served.context->calls, 0);
        };
        SUBCASE("the simulation's close() began")
        {
            served.simulation->serve(nullptr);
            refusedBeforeContext();
        }
        SUBCASE("another run serves the simulation, or the context")
        {
            served.simulation->serve(std::make_shared<int>(2));
            refusedBeforeContext();
            served.simulation->serve(served.run);
            served.context->serve(std::make_shared<int>(3));
            refusedBeforeContext();
            served.context->serve(nullptr);
            refusedBeforeContext();
        }
        SUBCASE("the context's route found the run retired")
        {
            served.context->answer = []
            {
                return interfaces::Result<interfaces::AttributeTable>(
                    interfaces::Unexpected(interfaces::details::makeRunRetired("it was closed or replaced")));
            };
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            checkRetired(call, served.read(call, request, response));
            CHECK_EQ(served.context->calls, 1);
        }
        // A keyless read is refused too, without the acknowledgment, before the context reads.
        served.simulation->serve(nullptr);
        const int reads = served.context->reads;
        FakeServerCall keyless;
        wire::ReadWorldStateResponse response;
        const auto status = served.read(keyless, request, response);
        CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
        CHECK_EQ(status.details, ovsim::encodeTermination(ovsim::MutationApplication::eNotApplicable));
        CHECK_EQ(keyless.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("run_retired"));
        CHECK_FALSE(acknowledged(keyless));
        CHECK_EQ(served.context->reads, reads);
    }

    TEST_CASE("The context's calls run under the call's budget, cancellation and expected run")
    {
        Served served;
        served.fake->current = 3;
        auto request = latestOf({ "f" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(4);
        SUBCASE("a call with a deadline, cancelled during the context's call")
        {
            FakeServerCall call;
            optIn(call);
            const auto before = std::chrono::steady_clock::now();
            call.setDeadline(std::chrono::system_clock::now() + std::chrono::seconds(30));
            served.context->answer = [&]
            {
                // The scope reads the call's cancellation when asked.
                CHECK_FALSE(calls::currentCallScope()->cancelled());
                call.cancel();
                CHECK(calls::currentCallScope()->cancelled());
                return interfaces::Result<interfaces::AttributeTable>(served.context->table);
            };
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, request, response).ok());
            const auto& scope = served.context->scope;
            REQUIRE(scope.has_value());
            REQUIRE(scope->deadline.has_value());
            CHECK(*scope->deadline > before + std::chrono::seconds(29));
            CHECK(*scope->deadline < std::chrono::steady_clock::now() + std::chrono::seconds(31));
            REQUIRE(scope->target.has_value());
            CHECK_EQ(scope->target->stageId, g_kStage);
            CHECK_EQ(scope->target->expectedRun, served.run.get());
            // Issued to the context, which alone checks the target.
            CHECK_EQ(
                scope->target->provider,
                static_cast<const void*>(static_cast<const interfaces::details::IRunBoundData*>(served.context.get())));
        }
        SUBCASE("a call without a deadline")
        {
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, request, response).ok());
            REQUIRE(served.context->scope.has_value());
            CHECK_FALSE(served.context->scope->deadline.has_value());
            CHECK_EQ(served.context->cancelledInCall, std::optional<bool>(false));
        }
        SUBCASE("the context's cancellation is the call's own")
        {
            served.context->answer = []
            {
                return interfaces::Result<interfaces::AttributeTable>(
                    interfaces::Unexpected(interfaces::Status{ StatusCode::eCancelled, "the caller gave up", {} }));
            };
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            CHECK_EQ(served.read(call, request, response).code, ovsim::CallCode::eCancelled);
            CHECK(acknowledged(call));
        }
        SUBCASE("a server that shuts down cancels the context's waits, and answers not running")
        {
            served.context->answer = [&]
            {
                CHECK_FALSE(calls::currentCallScope()->cancelled());
                served.server->shutdown();
                CHECK(calls::currentCallScope()->cancelled());
                return interfaces::Result<interfaces::AttributeTable>(
                    interfaces::Unexpected(interfaces::Status{ StatusCode::eCancelled, "the server stopped", {} }));
            };
            FakeServerCall call;
            optIn(call);
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(status.details, ovsim::encodeTermination(ovsim::MutationApplication::eNotApplicable));
            CHECK(acknowledged(call));
            CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
        }
        // The progression's reads, the mapping, are the context's too, under the same scope; the simulation's data is
        // never read, and the scope ends with the call.
        REQUIRE(served.context->mappingScope.has_value());
        REQUIRE(served.context->mappingScope->target.has_value());
        CHECK_EQ(served.context->mappingScope->target->expectedRun, served.run.get());
        CHECK_FALSE(calls::currentCallScope());
    }

    TEST_CASE("A keyless read is served by the context under the call's scope, which asks for snapshots and types")
    {
        Served served;
        const auto* provider = static_cast<const interfaces::details::IRunBoundData*>(served.context.get());
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(call, latestOf({ "f" }, { "/A" }), response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(response.result_sets(0).attributes(0), "f");
        CHECK_GE(served.context->reads.load(), 1);
        CHECK_EQ(served.context->calls, 0);
        REQUIRE(served.context->readScope);
        const auto immediate = *served.context->readScope;
        CHECK(immediate.reads.snapshot);
        CHECK(immediate.reads.nameStoredTypes);
        REQUIRE(immediate.target);
        CHECK_EQ(immediate.target->stageId, g_kStage);
        CHECK_EQ(immediate.target->expectedRun, served.run.get());
        CHECK_EQ(immediate.target->provider, static_cast<const void*>(provider));
        // A read's context calls wait within the call's deadline only, which this call has none of.
        CHECK_FALSE(immediate.deadline);
        CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));

        // A long-poll read's wait budget bounds only its wait for an end, not its context calls.
        auto longPoll = latestOf({ "f" }, { "/A" });
        longPoll.set_max_wait_ms(500);
        FakeServerCall polled;
        REQUIRE(served.read(polled, longPoll, response).ok());
        REQUIRE(served.context->readScope);
        CHECK_FALSE(served.context->readScope->deadline);
        // The call's own deadline bounds them.
        FakeServerCall timed;
        const auto before = std::chrono::steady_clock::now();
        timed.setDeadline(std::chrono::system_clock::now() + std::chrono::milliseconds(5000));
        REQUIRE(served.read(timed, longPoll, response).ok());
        const auto after = std::chrono::steady_clock::now();
        REQUIRE(served.context->readScope->deadline);
        CHECK(*served.context->readScope->deadline >= before + std::chrono::milliseconds(4900));
        CHECK(*served.context->readScope->deadline <= after + std::chrono::milliseconds(5000));
    }

    TEST_CASE("A path list that names a reserved prim reads one sealed state through the context")
    {
        Served served;
        const std::vector<std::vector<std::string>> lists{
            { "/__sp" }, { "/A", "/__sp" }, { "/__sp/__cp" }, { "/__sp", "/__sp" }, { "/A", "/__sp/__oip", "/A" }
        };
        const std::vector<std::vector<std::string>> selects{
            { "__sp:timeZeroOrdinal" }, { "f" }, { "usd-path" }, { "usd-path", "__sp:roleCount", "f" }
        };
        const auto answer = [&](const std::vector<std::string>& select, const std::vector<std::string>& paths)
        {
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, latestOf(select, paths), response);
            std::string trailers;
            for (const auto& [key, value] : call.getTrailers())
            {
                trailers += key + "=" + value + ";";
            }
            return std::to_string(static_cast<int>(status.code)) + " " + status.message + " | " + describe(response) +
                   " | " + trailers;
        };
        SUBCASE("the replies a server gave from the simulation, frozen")
        {
            // The context answers each list at the latest time the simulation can read, time zero here, as the
            // simulation answered it while nothing ran past it. The fake serves its mapping on /__sp alone, and
            // holds no reserved prim otherwise, so no list names /__sp's path.
            const std::vector<std::string> spAlone{
                "0  | read 2 available 2 {__sp:timeZeroOrdinal=2.000000, } | ",
                "0  | read 2 available 2 | ",
                "0  | read 2 available 2 {usd-path= } | ",
                "0  | read 2 available 2 {usd-path=/__sp, __sp:roleCount=1.000000, } | ",
            };
            // A list with /A and /__sp keeps the rows of both that each attribute has.
            const std::vector<std::string> withA{
                "0  | read 2 available 2 {__sp:timeZeroOrdinal=2.000000, } | ",
                "0  | read 2 available 2 {f=1.000000, } | ",
                "0  | read 2 available 2 {usd-path=/A, } | ",
                "0  | read 2 available 2 {usd-path=/__sp, __sp:roleCount=1.000000, } {usd-path=/A, f=1.000000, } | ",
            };
            // /__sp/__oip is no prim, so a list with it keeps only /A.
            const std::vector<std::string> belowWithA{
                "0  | read 2 available 2 | ",
                "0  | read 2 available 2 {f=1.000000, } | ",
                "0  | read 2 available 2 {usd-path=/A, } | ",
                "0  | read 2 available 2 {usd-path=/A, f=1.000000, } | ",
            };
            const std::vector<std::string> below{
                "0  | read 2 available 2 | ",
                "0  | read 2 available 2 | ",
                "0  | read 2 available 2 {usd-path= } | ",
                "0  | read 2 available 2 | ",
            };
            const std::vector<std::vector<std::string>> expected{ spAlone, withA, below, spAlone, belowWithA };
            for (size_t list = 0; list < lists.size(); ++list)
            {
                for (size_t select = 0; select < selects.size(); ++select)
                {
                    CAPTURE(list);
                    CAPTURE(select);
                    const int reads = served.context->reads;
                    CHECK_EQ(answer(selects[select], lists[list]), expected[list][select]);
                    CHECK_GT(served.context->reads.load(), reads);
                }
            }
        }
        SUBCASE("at the latest time the simulation can read, or the read's end, as one sealed state")
        {
            // /A's "f" is 2 at 4 and 3 at 6; the run confirmed 4.
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "f", floats({ 2.0f }), 4));
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "f", floats({ 3.0f }), 6));
            served.fake->current = 4;
            served.context->readTimes.clear();
            const auto latest = answer({ "usd-path", "__sp:roleCount", "f" }, { "/A", "/__sp" });
            // /A's value at 4, confirmed, not a later one.
            CHECK_EQ(
                latest,
                "0  | read 6 available 6 {usd-path=/__sp, __sp:roleCount=1.000000, } {usd-path=/A, f=2.000000, } | ");
            CHECK_FALSE(served.context->readTimes.empty());
            for (const auto& time : served.context->readTimes)
            {
                CHECK_EQ(time, std::optional<interfaces::Timestamp>(4));
            }
            // A read with an end reads there.
            served.context->readTimes.clear();
            auto ended = latestOf({ "f" }, { "/A", "/__sp" });
            ended.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(2);
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, ended, response).ok());
            CHECK_EQ(describe(response), "read 2 available 6 {f=1.000000, }");
            for (const auto& time : served.context->readTimes)
            {
                CHECK_EQ(time, std::optional<interfaces::Timestamp>(0));
            }
            // A near prefix is no reserved prim: it reads the latest values without a time.
            served.context->readTimes.clear();
            FakeServerCall nearPrefix;
            REQUIRE(served.read(nearPrefix, latestOf({ "f" }, { "/A", "/__spx" }), response).ok());
            REQUIRE_FALSE(served.context->readTimes.empty());
            CHECK_FALSE(served.context->readTimes.front().has_value());
        }
        SUBCASE("time zero: read at 0 once the run sealed it, at the current time once past it, without a probe")
        {
            // /A's "f" is 1 at 0, and 2 at 4.
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "f", floats({ 2.0f }), 4));
            const auto select = std::vector<std::string>{ "usd-path", "__sp:roleCount", "f" };
            SUBCASE("only time zero sealed: read at 0")
            {
                served.fake->current = 0;
                served.fake->sealedThrough = 0;
                CHECK_EQ(
                    answer(select, { "/A", "/__sp" }),
                    "0  | read 2 available 2 {usd-path=/__sp, __sp:roleCount=1.000000, } {usd-path=/A, f=1.000000, } | ");
                CHECK_GT(served.context->probeReads.load(), 0);
            }
            SUBCASE("past time zero: read at the current time, which the run confirmed only once it sealed it")
            {
                served.fake->current = 4;
                const int probes = served.context->probeReads;
                CHECK_EQ(
                    answer(select, { "/A", "/__sp" }),
                    "0  | read 6 available 6 {usd-path=/__sp, __sp:roleCount=1.000000, } {usd-path=/A, f=2.000000, } | ");
                REQUIRE_FALSE(served.context->readTimes.empty());
                for (const auto& time : served.context->readTimes)
                {
                    CHECK_EQ(time, std::optional<interfaces::Timestamp>(4));
                }
                CHECK_EQ(served.context->probeReads.load(), probes);
            }
        }
        SUBCASE("a run that replaces the served one during a progression read: refused as retired, not its value")
        {
            // A context can read progression values without checking the run the call expects, as LocalContext does,
            // so a run that replaced the served one after the server's check gives its own.
            served.context->give = [&](const interfaces::Query& query,
                                       std::string_view attribute) -> std::optional<interfaces::Values>
            {
                if (attribute != "__sp:roleCount")
                {
                    return std::nullopt;
                }
                served.simulation->serve(nullptr);
                served.context->serve(std::make_shared<int>(2));
                const auto prims = interfaces::details::QueryAccess::pathList(query)->size();
                return interfaces::Values(array::Array(std::vector<int64_t>(prims, 3)));
            };
            for (const auto& paths : { std::vector<std::string>{ "/__sp" }, std::vector<std::string>{ "/A", "/__sp" } })
            {
                CAPTURE(paths.size());
                served.simulation->serve(served.run);
                served.context->serve(served.run);
                FakeServerCall call;
                wire::ReadWorldStateResponse response;
                checkKeylessRetired(call, served.read(call, latestOf({ "__sp:roleCount" }, paths), response));
            }
        }
        SUBCASE("a latest read out of range at the time kept reads again, once, at a newer readable time")
        {
            // /A's "f" is 2 at 4 and 3 at 6. The run confirmed 4.
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "f", floats({ 2.0f }), 4));
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "f", floats({ 3.0f }), 6));
            // "g" reads before "f", so a read again must not keep its first result set.
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "g", floats({ 5.0f }), 0));
            served.fake->current = 4;
            served.context->readTimes.clear();
            // The context no longer holds /A's "f" at 4, as a store that kept only its value at 6; how far the run
            // confirmed by then, and whether the newer step is out of range too, is the subcase's.
            interfaces::Timestamp sealsMeanwhile = 6;
            bool newerOutOfRange = false;
            std::vector<std::optional<interfaces::Timestamp>> fReads;
            served.context->refuse = [&](const interfaces::Query& /*query*/,
                                         std::string_view attribute) -> std::optional<interfaces::Status>
            {
                if (attribute != "f")
                {
                    return std::nullopt;
                }
                const auto time = served.context->readTimes.back();
                fReads.push_back(time);
                if (time == std::optional<interfaces::Timestamp>(4))
                {
                    served.fake->current = sealsMeanwhile;
                    return interfaces::Status{ StatusCode::eOutOfRange, "not retained", {} };
                }
                if (newerOutOfRange)
                {
                    return interfaces::Status{ StatusCode::eOutOfRange, "not retained either", {} };
                }
                return std::nullopt;
            };
            const auto select = std::vector<std::string>{ "usd-path", "__sp:roleCount", "g", "f" };
            SUBCASE("the run confirmed 6 meanwhile: the whole read again at 6")
            {
                CHECK_EQ(
                    answer(select, { "/A", "/__sp" }),
                    "0  | read 8 available 8 {usd-path=/__sp, __sp:roleCount=1.000000, } {usd-path=/A, g=5.000000, } {usd-path=/A, f=3.000000, } | ");
                // One refused read of "f" at 4; the reads again, whole then by halves, at 6.
                REQUIRE_GE(fReads.size(), 2u);
                CHECK_EQ(fReads.front(), std::optional<interfaces::Timestamp>(4));
                CHECK(std::all_of(fReads.begin() + 1, fReads.end(),
                                  [](const auto& time) { return time == std::optional<interfaces::Timestamp>(6); }));
                // The reads up to the refusal were at 4, and every one after it at 6.
                const auto& times = served.context->readTimes;
                const auto refused = std::find(times.begin(), times.end(), std::optional<interfaces::Timestamp>(6));
                CHECK(std::all_of(times.begin(), refused,
                                  [](const auto& time) { return time == std::optional<interfaces::Timestamp>(4); }));
                CHECK(std::all_of(refused, times.end(),
                                  [](const auto& time) { return time == std::optional<interfaces::Timestamp>(6); }));
            }
            SUBCASE("the run confirmed only 5 meanwhile, 6 still open: the whole read again at 5")
            {
                sealsMeanwhile = 5;
                CHECK_EQ(
                    answer(select, { "/A", "/__sp" }),
                    "0  | read 7 available 7 {usd-path=/__sp, __sp:roleCount=1.000000, } {usd-path=/A, g=5.000000, } {usd-path=/A, f=2.000000, } | ");
                REQUIRE_GE(fReads.size(), 2u);
                CHECK_EQ(fReads.front(), std::optional<interfaces::Timestamp>(4));
                CHECK(std::all_of(fReads.begin() + 1, fReads.end(),
                                  [](const auto& time) { return time == std::optional<interfaces::Timestamp>(5); }));
            }
            SUBCASE("nothing newer is readable: the refusal")
            {
                sealsMeanwhile = 4;
                const auto reply = answer(select, { "/A", "/__sp" });
                CHECK_EQ(
                    reply.rfind(std::to_string(static_cast<int>(ovsim::CallCode::eOutOfRange)) + " not retained |", 0),
                    0u);
                CHECK_EQ(fReads, std::vector<std::optional<interfaces::Timestamp>>{ 4 });
            }
            SUBCASE("the newer time is out of range too: its refusal, without a third read")
            {
                newerOutOfRange = true;
                const auto reply = answer(select, { "/A", "/__sp" });
                CHECK_EQ(
                    reply.rfind(
                        std::to_string(static_cast<int>(ovsim::CallCode::eOutOfRange)) + " not retained either |", 0),
                    0u);
                CHECK_EQ(fReads, std::vector<std::optional<interfaces::Timestamp>>{ 4, 6 });
            }
        }
        SUBCASE("a read of the initial world while the run seals time zero: the whole read again at the newest step")
        {
            // /A's "g" is 5 and "f" 1 at 0; both change in the step through 4. No time is readable yet and the run has
            // not progressed past time zero, so the read starts on the initial world, without a time.
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "g", floats({ 5.0f }), 0));
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "g", floats({ 6.0f }), 4));
            REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "f", floats({ 2.0f }), 4));
            served.fake->sealedThrough = -1;
            bool stepped = false;
            served.context->refuse = [&](const interfaces::Query& /*query*/,
                                         std::string_view attribute) -> std::optional<interfaces::Status>
            {
                // The run seals time zero and steps through 4 between the reads of "g" and "f".
                if (attribute == "f" && !stepped)
                {
                    stepped = true;
                    served.fake->current = 4;
                    served.fake->sealedThrough = 4;
                }
                return std::nullopt;
            };
            // Both values from the step through 4, not the old "g" with the new "f".
            CHECK_EQ(
                answer({ "usd-path", "__sp:roleCount", "g", "f" }, { "/A", "/__sp" }),
                "0  | read 6 available 6 {usd-path=/__sp, __sp:roleCount=1.000000, } {usd-path=/A, g=6.000000, } {usd-path=/A, f=2.000000, } | ");
            CHECK(stepped);
            // The reads before the run stepped had no time; the reads again were all at 4.
            const auto& times = served.context->readTimes;
            const auto pinned = std::find(times.begin(), times.end(), std::optional<interfaces::Timestamp>(4));
            CHECK(pinned != times.begin());
            CHECK(std::all_of(times.begin(), pinned, [](const auto& time) { return !time.has_value(); }));
            CHECK(std::all_of(
                pinned, times.end(), [](const auto& time) { return time == std::optional<interfaces::Timestamp>(4); }));
        }
        SUBCASE("before the first start: refused before any read of the prims")
        {
            served.fake->mapping.reset();
            for (const auto& paths : lists)
            {
                CAPTURE(paths.size());
                FakeServerCall call;
                wire::ReadWorldStateResponse response;
                const auto status = served.read(call, latestOf({ "usd-path", "f" }, paths), response);
                CHECK_EQ(status.code, ovsim::CallCode::eOutOfRange);
                CHECK_EQ(status.message, "The simulation fixes its time-to-ordinal mapping at its first start");
            }
            CHECK_EQ(served.context->reads.load(), 0);
        }
    }

    TEST_CASE("An attribute the context refuses as unpublished is left out per prim, at any prim count")
    {
        Served served;
        interfaces::Status refusal = interfaces::details::makeSimulationRunning("f");
        SUBCASE("simulation_running")
        {
        }
        SUBCASE("unpublished")
        {
            refusal = interfaces::Status{ StatusCode::eNotSupported, "unpublished", { { "unpublished", true } } };
        }
        const std::string reason =
            interfaces::details::isSimulationRunning(refusal) ? "simulation_running" : "unpublished";
        // Only /P0 publishes "f", on its own; every other read of "f" is refused. "g" is published for every prim.
        int reads = 0;
        served.context->refuse = [&](const interfaces::Query& query,
                                     std::string_view attribute) -> std::optional<interfaces::Status>
        {
            const auto* listed = interfaces::details::QueryAccess::pathList(query);
            if (attribute != "f")
            {
                return std::nullopt;
            }
            ++reads;
            if (listed && listed->size() == 1 && listed->front() == "/P0")
            {
                return std::nullopt;
            }
            return refusal;
        };
        const auto all = primPaths(1025);
        REQUIRE(served.fake->write(interfaces::Query(all), "f", floats(std::vector<float>(all.size(), 2.0f)), 0));
        REQUIRE(served.fake->write(interfaces::Query(all), "g", floats(std::vector<float>(all.size(), 3.0f)), 0));
        for (const size_t count : { size_t{ 1 }, size_t{ 2 }, size_t{ 1024 }, size_t{ 1025 } })
        {
            CAPTURE(count);
            // "/P1" stands for a prim that does not publish: with one prim, it is the one read.
            const auto paths = count == 1 ? std::vector<std::string>{ "/P1" } : primPaths(count);
            reads = 0;
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, latestOf({ "usd-path", "f", "g" }, paths), response).ok());
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>(reason));
            // The other attribute keeps every prim's row, and /P0 keeps its own.
            CHECK_EQ(rowsOf(response, "g"), paths);
            CHECK_EQ(rowsOf(response, "f"), count == 1 ? std::vector<std::string>{} : std::vector<std::string>{ "/P0" });
            // Every part with a refused prim is split, down to each prim: a whole binary tree of reads.
            CHECK_LE(reads, static_cast<int>(2 * count - 1));
        }
    }

    TEST_CASE("A read refused for a few prims splits by halves, keeping every other row in a bounded number of reads")
    {
        Served served;
        const auto all = primPaths(1025);
        REQUIRE(served.fake->write(interfaces::Query(all), "f", floats(std::vector<float>(all.size(), 2.0f)), 0));
        // A read of "f" fails when it names a bad prim, as a refusal of its data or, for values of different types,
        // as invalid.
        std::set<std::string> bad;
        interfaces::Status failure = interfaces::details::makeSimulationRunning("f");
        int reads = 0;
        served.context->refuse = [&](const interfaces::Query& query,
                                     std::string_view attribute) -> std::optional<interfaces::Status>
        {
            const auto* listed = interfaces::details::QueryAccess::pathList(query);
            if (attribute != "f" || !listed)
            {
                return std::nullopt;
            }
            ++reads;
            const bool names = std::any_of(
                listed->begin(), listed->end(), [&](const std::string& path) { return bad.count(path) > 0; });
            // Values of different types fail only a read of several prims.
            const bool invalid = failure.code == StatusCode::eInvalidArgument;
            return names && (!invalid || listed->size() > 1) ? std::optional<interfaces::Status>(failure) : std::nullopt;
        };
        bool timestamped = false;
        const auto check = [&](size_t count, std::set<std::string> refused)
        {
            CAPTURE(count);
            CAPTURE(refused.size());
            CAPTURE(timestamped);
            bad = std::move(refused);
            const auto paths = primPaths(count);
            reads = 0;
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            auto request = latestOf({ "usd-path", "f" }, paths);
            if (timestamped)
            {
                request.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
            }
            REQUIRE(served.read(call, request, response).ok());
            std::vector<std::string> expected;
            for (const auto& path : paths)
            {
                if (failure.code == StatusCode::eInvalidArgument || !bad.count(path))
                {
                    expected.push_back(path);
                }
            }
            // The rows of the parts read keep the list's order, and their publication times, in one set.
            if (!timestamped)
            {
                CHECK_EQ(rowsOf(response, "f"), expected);
            }
            else
            {
                // The odd prims published at 4 and the even ones at 0: a set for each time, each in the list's order.
                std::map<int64_t, std::vector<std::string>> byTime;
                for (const auto& set : response.result_sets())
                {
                    REQUIRE(set.has_simulation_time_ns());
                    const auto listed = pathsOf(set.columns(0));
                    auto& rows = byTime[set.simulation_time_ns()];
                    rows.insert(rows.end(), listed.begin(), listed.end());
                }
                std::vector<std::string> evens;
                std::vector<std::string> odds;
                for (const auto& path : expected)
                {
                    (std::stoi(path.substr(2)) % 2 ? odds : evens).push_back(path);
                }
                REQUIRE_EQ(byTime.size(), 2u);
                CHECK_EQ(byTime.begin()->second, evens);
                CHECK_EQ(byTime.rbegin()->second, odds);
            }
            // At most two reads per bad prim at each level below the whole read.
            int depth = 0;
            while ((size_t{ 1 } << depth) < count)
            {
                ++depth;
            }
            CHECK_LE(reads, 1 + 2 * static_cast<int>(bad.size()) * depth);
        };
        SUBCASE("refused as unpublished")
        {
            check(1025, { "/P700" });
            timestamped = true;
            const auto odd = [&]
            {
                std::vector<std::string> paths;
                for (size_t index = 1; index < all.size(); index += 2)
                {
                    paths.push_back(all[index]);
                }
                return paths;
            }();
            REQUIRE(served.fake->write(interfaces::Query(odd), "f", floats(std::vector<float>(odd.size(), 3.0f)), 4));
            served.fake->current = 4;
            served.fake->sealedThrough = 4;
            check(1025, { "/P3", "/P512", "/P1024" });
            timestamped = false;
            check(1024, { "/P0" });
            check(1025, { "/P3", "/P512", "/P1024" });
            // Up to 1024 prims, every other prim keeps its row however many are refused: here every 50th, 20 of them.
            std::set<std::string> scattered;
            for (size_t index = 25; index < 1024; index += 50)
            {
                scattered.insert(all[index]);
            }
            REQUIRE_EQ(scattered.size(), 20u);
            check(1024, scattered);
        }
        SUBCASE("values of different types")
        {
            failure = interfaces::Status{ StatusCode::eInvalidArgument, "Value columns of different types", {} };
            check(1025, { "/P700" });
            check(1025, { "/P3", "/P512", "/P1024" });
        }
    }

    TEST_CASE("A read refused for many prims without a HAS hint takes reads logarithmic in the prim count")
    {
        // As at a past end, where the context refuses a HAS listing: "f" of a list naming a bad prim is refused.
        Served served;
        const auto all = primPaths(4097);
        REQUIRE(served.fake->write(interfaces::Query(all), "f", floats(std::vector<float>(all.size(), 2.0f)), 0));
        std::set<std::string> bad;
        int reads = 0;
        served.context->refuse = [&](const interfaces::Query& query,
                                     std::string_view attribute) -> std::optional<interfaces::Status>
        {
            const auto* listed = interfaces::details::QueryAccess::pathList(query);
            if (!listed)
            {
                return interfaces::Status{ StatusCode::eOutOfRange, "not retained", {} };
            }
            if (attribute != "f")
            {
                return std::nullopt;
            }
            ++reads;
            const bool names = std::any_of(
                listed->begin(), listed->end(), [&](const std::string& path) { return bad.count(path) > 0; });
            return names ? std::optional<interfaces::Status>(interfaces::Status{
                               StatusCode::eNotSupported, "unpublished", { { "unpublished", true } } }) :
                           std::nullopt;
        };
        const auto read = [&](size_t count)
        {
            const std::vector<std::string> paths(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(count));
            reads = 0;
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, latestOf({ "usd-path", "f" }, paths), response).ok());
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("unpublished"));
            return rowsOf(response, "f");
        };
        int depth = 0;
        while ((size_t{ 1 } << depth) < all.size())
        {
            ++depth;
        }
        // Every prim refused: the whole read, a read of no prims, and at most 2 * 8 parts a level.
        bad.insert(all.begin(), all.end());
        CHECK(read(all.size()).empty());
        CHECK_LE(reads, 2 + 2 * 8 * depth);
        // One prim refused among the others: every other row, in at most two reads a level.
        bad = { "/P2500" };
        auto expected = all;
        expected.erase(std::find(expected.begin(), expected.end(), "/P2500"));
        CHECK_EQ(read(all.size()), expected);
        CHECK_LE(reads, 2 + 2 * depth);
    }

    TEST_CASE("A refusal of the whole read whose prims each give a value on their own leaves nothing out")
    {
        Served served;
        REQUIRE(served.fake->write(interfaces::Query(std::string("/B")), "f", floats({ 2.0f }), 0));
        // A read of both prims is refused, as when the run paused between it and the reads of each prim.
        served.context->refuse = [](const interfaces::Query& query,
                                    std::string_view attribute) -> std::optional<interfaces::Status>
        {
            const auto* listed = interfaces::details::QueryAccess::pathList(query);
            if (attribute == "f" && listed && listed->size() > 1)
            {
                return interfaces::details::makeSimulationRunning("f");
            }
            return std::nullopt;
        };
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(call, latestOf({ "usd-path", "f" }, { "/A", "/B" }), response).ok());
        CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
        std::vector<std::string> holding;
        for (const auto& set : response.result_sets())
        {
            if (set.attributes_size() == 2 && set.attributes(1) == "f")
            {
                const auto paths = pathsOf(set.columns(0));
                holding.insert(holding.end(), paths.begin(), paths.end());
            }
        }
        CHECK_EQ(holding, std::vector<std::string>{ "/A", "/B" });
    }

    TEST_CASE("A selection refused whole whose parts give values from the running engine stays refused, unless one did")
    {
        Served served;
        // The data holds "f" on every prim, so HAS lists them all.
        for (const auto* prim : { "/B", "/C" })
        {
            REQUIRE(served.fake->write(interfaces::Query(std::string(prim)), "f", floats({ 1.0f }), 0));
        }
        // The context refuses a read of several prims, and reads the live prims from the running engine, one state per
        // read.
        served.context->refuse = [](const interfaces::Query& query,
                                    std::string_view attribute) -> std::optional<interfaces::Status>
        {
            const auto* listed = interfaces::details::QueryAccess::pathList(query);
            if (attribute == "f" && listed && listed->size() > 1)
            {
                return interfaces::details::makeSimulationRunning("f");
            }
            return std::nullopt;
        };
        std::set<std::string> live;
        served.context->give = [&](const interfaces::Query& query,
                                   std::string_view attribute) -> std::optional<interfaces::Values>
        {
            const auto* listed = interfaces::details::QueryAccess::pathList(query);
            if (attribute != "f" || !listed || listed->size() != 1 || !live.count(listed->front()))
            {
                return std::nullopt;
            }
            calls::currentCallScope()->reads.servedLive = true;
            return floats({ 2.0f });
        };
        const std::vector<std::string> paths{ "/A", "/B", "/C" };
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        SUBCASE("every prim read from the running engine on its own: refused")
        {
            live = { "/A", "/B", "/C" };
            const auto status = served.read(call, latestOf({ "usd-path", "f" }, paths), response);
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("simulation_running"));
        }
        SUBCASE("one part read from the running engine, the others from the stage: every row, nothing left out")
        {
            live = { "/C" };
            REQUIRE(served.read(call, latestOf({ "usd-path", "f" }, paths), response).ok());
            CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
            CHECK_EQ(rowsOf(response, "f"), paths);
        }
    }

    TEST_CASE("Values from the running engine that the protocol cannot carry are refused, never left out as absent")
    {
        Served served;
        served.context->give = [](const interfaces::Query& query,
                                  std::string_view attribute) -> std::optional<interfaces::Values>
        {
            if (attribute != "f" || !interfaces::details::QueryAccess::pathList(query))
            {
                return std::nullopt;
            }
            calls::currentCallScope()->reads.servedLive = true;
            // Rank three without a declared type, such as joint limits, which no structural type of the protocol
            // carries.
            return interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3, 4 }).reshape(array::Shape({ 1, 2, 2 })));
        };
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        const auto status = served.read(call, latestOf({ "usd-path", "f" }, { "/A" }), response);
        CHECK_EQ(status.code, ovsim::CallCode::eUnimplemented);
        CHECK_NE(status.message.find("running engine"), std::string::npos);
        CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
    }

    TEST_CASE("A plain read names the host's type where its values keep a unit component axis, only when opted in")
    {
        Served served;
        const auto shaped = [](auto values, std::vector<int64_t> shape, std::optional<std::string> type)
        {
            interfaces::Values result(array::Array(std::move(values)).reshape(array::Shape(std::move(shape))));
            result.setTypeName(std::move(type));
            return result;
        };
        // Name, the host's value, and whether an opted-in reply names its type.
        const std::vector<std::tuple<std::string, interfaces::Values, bool>> cases{
            // A declared scalar and a declared scalar array as a stage lays them out.
            { "scalar", shaped(std::vector<double>{ 1.5 }, { 1, 1 }, "double"), true },
            { "array", shaped(std::vector<float>{ 1, 2, 3 }, { 1, 3, 1 }, "float_array"), true },
            // The dictionary ids of a `string[]`, which a stage gives untyped with a unit axis per element.
            { "ids", shaped(std::vector<uint64_t>{ 7, 8 }, { 1, 2, 1 }, std::nullopt), true },
            // Values that keep no such axis: a value per prim, an engine's typed array, and untyped numbers.
            { "flat", shaped(std::vector<double>{ 1.5 }, { 1 }, "double"), false },
            { "engine", shaped(std::vector<float>{ 1, 2 }, { 1, 2 }, "float_array"), false },
            { "untyped", shaped(std::vector<float>{ 1.5F }, { 1, 1 }, std::nullopt), false },
        };
        served.context->give = [&](const interfaces::Query&,
                                   std::string_view attribute) -> std::optional<interfaces::Values>
        {
            for (const auto& [name, values, named] : cases)
            {
                if (name == attribute)
                {
                    return values;
                }
            }
            return std::nullopt;
        };
        const std::vector<std::pair<std::vector<std::pair<std::string, std::string>>, bool>> variants{
            { {}, false },
            { { { "isaacsim-host-context", "1" } }, true },
            { { { "isaacsim-host-context", "1" }, { "isaacsim-read-rows", "0" } }, true },
            { { { "isaacsim-host-context", "2" } }, false },
            { { { "isaacsim-host-context", "1" }, { "isaacsim-host-context", "1" } }, false },
            { { { "isaacsim-read-rows", "1" } }, false },
        };
        for (const auto& [name, values, named] : cases)
        {
            std::optional<std::vector<int64_t>> keylessShape;
            for (const auto& [metadata, optedIn] : variants)
            {
                CAPTURE(name);
                CAPTURE(metadata.size());
                FakeServerCall call;
                for (const auto& [key, value] : metadata)
                {
                    call.addRequestMetadata(key, value);
                }
                wire::ReadWorldStateResponse response;
                REQUIRE(served.read(call, latestOf({ "usd-path", name }, { "/A" }), response).ok());
                // No acknowledgment: the plain route serves the call.
                CHECK_FALSE(acknowledged(call));
                REQUIRE_EQ(response.result_sets_size(), 1);
                const auto& column = response.result_sets(0).columns(1);
                CHECK_EQ(column.has_type_name(), named && optedIn);
                if (column.has_type_name())
                {
                    CHECK_EQ(column.type_name(), values.getTypeName().value_or("uint64_array"));
                }
                // The packed numbers are the same whether or not the type travels.
                auto decoded = ovsim::decodeValues(column);
                REQUIRE(decoded.hasValue());
                const auto shape = std::get<array::Array>(decoded.getValue().getStorage()).shape().shape();
                if (!keylessShape)
                {
                    keylessShape = shape;
                }
                CHECK_EQ(shape, *keylessShape);
            }
        }
    }

    TEST_CASE("Untyped rank-three numbers travel as the tuple array of their shape to an opted-in read, paused or live")
    {
        Served served;
        bool live = false;
        const auto shaped = [](auto values, std::vector<int64_t> shape)
        { return interfaces::Values(array::Array(std::move(values)).reshape(array::Shape(std::move(shape)))); };
        // Name, the context's untyped value, and whether an opted-in read carries it.
        const std::vector<std::tuple<std::string, interfaces::Values, bool>> cases{
            { "limits", shaped(std::vector<float>{ 1, 2, 3, 4 }, { 1, 2, 2 }), true },
            { "inertias", shaped(std::vector<double>(18, 1.0), { 1, 2, 9 }), true },
            { "none", shaped(std::vector<float>{}, { 1, 0, 3 }), true },
            { "links", shaped(std::vector<float>(14, 1.0F), { 1, 2, 7 }), false },
            { "units", shaped(std::vector<float>{ 1, 2 }, { 1, 2, 1 }), false },
            { "rank four", shaped(std::vector<float>(8, 1.0F), { 1, 2, 2, 2 }), false },
            { "buffers",
              interfaces::Values(interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1, 2 }),
                                                                array::Array(std::vector<int32_t>{ 3 }) }),
              false },
        };
        served.context->give = [&](const interfaces::Query& query,
                                   std::string_view attribute) -> std::optional<interfaces::Values>
        {
            if (!interfaces::details::QueryAccess::pathList(query))
            {
                return std::nullopt;
            }
            for (const auto& [name, values, carried] : cases)
            {
                if (name == attribute)
                {
                    calls::currentCallScope()->reads.servedLive = live;
                    return values;
                }
            }
            return std::nullopt;
        };
        for (const bool running : { false, true })
        {
            live = running;
            for (const auto& [name, values, carried] : cases)
            {
                for (const bool optedIn : { false, true })
                {
                    CAPTURE(running);
                    CAPTURE(name);
                    CAPTURE(optedIn);
                    FakeServerCall call;
                    if (optedIn)
                    {
                        call.addRequestMetadata(std::string(ovsim::g_kHostContextMetadata), "1");
                    }
                    wire::ReadWorldStateResponse response;
                    const auto status = served.read(call, latestOf({ "usd-path", name }, { "/A" }), response);
                    if (carried && optedIn)
                    {
                        REQUIRE_MESSAGE(status.ok(), status.message);
                        REQUIRE_EQ(response.result_sets_size(), 1);
                        REQUIRE_EQ(response.result_sets(0).attributes_size(), 2);
                        auto decoded = ovsim::decodeValues(response.result_sets(0).columns(1));
                        REQUIRE(decoded.hasValue());
                        const auto& sent = std::get<array::Array>(values.getStorage());
                        const auto& received = std::get<array::Array>(decoded.getValue().getStorage());
                        CHECK_EQ(received.dtype(), sent.dtype());
                        CHECK_EQ(received.shape().shape(), sent.shape().shape());
                        CHECK_EQ(received.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>(),
                                 sent.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>());
                    }
                    else if (running)
                    {
                        // Refused, never left out as absent.
                        CHECK_EQ(status.code, ovsim::CallCode::eUnimplemented);
                    }
                    else
                    {
                        // Left out as absent, keeping the prim's path.
                        REQUIRE_MESSAGE(status.ok(), status.message);
                        REQUIRE_EQ(response.result_sets_size(), 1);
                        CHECK_EQ(response.result_sets(0).attributes_size(), 1);
                    }
                }
            }
        }
    }

    TEST_CASE("A table column names its declared type, except for rows in World State's layout and rows named to travel")
    {
        Served served;
        auto& table = served.context->table;
        table.paths = { "/A", "/B" };
        const auto shaped = [](auto values, std::vector<int64_t> shape)
        { return array::Array(std::move(values)).reshape(array::Shape(std::move(shape))); };
        // Authored rows as a stage lays them out, a fallback row in World State's layout, an untyped `uint64` column,
        // and untyped rows of rank two, which travel only as the tuple type they are named with.
        table.columns.push_back({ "authored",
                                  { shaped(std::vector<double>{ 1.5 }, { 1 }), shaped(std::vector<double>{ 2.5 }, { 1 }) },
                                  std::string("double") });
        table.columns.push_back(
            { "fallback",
              { array::Array(std::vector<double>{ 3.5 }).reshape(array::Shape(std::vector<int64_t>{})), std::nullopt },
              std::string("double") });
        table.columns.push_back(
            { "ids", { shaped(std::vector<uint64_t>{ 7, 8 }, { 2, 1 }), std::nullopt }, std::string("uint64_array") });
        table.columns.push_back({ "frames", { array::Array(std::vector<uint64_t>{ 9 }), std::nullopt }, std::nullopt });
        table.columns.push_back(
            { "limits", { shaped(std::vector<float>{ 1, 2, 3, 4 }, { 2, 2 }), std::nullopt }, std::nullopt });
        FakeServerCall call;
        optIn(call);
        wire::ReadWorldStateResponse response;
        const auto status =
            served.read(call, latestOf({ "authored", "fallback", "ids", "frames", "limits" }, { "/A", "/B" }), response);
        REQUIRE_MESSAGE(status.ok(), status.message);
        CHECK(acknowledged(call));
        std::map<std::string, std::optional<std::string>> typeNames;
        for (int index = 1; index < response.result_sets_size(); ++index)
        {
            const auto& set = response.result_sets(index);
            REQUIRE_EQ(set.attributes_size(), 2);
            const auto& column = set.columns(1);
            typeNames[set.attributes(1)] =
                column.has_type_name() ? std::optional<std::string>(column.type_name()) : std::nullopt;
        }
        CHECK_EQ(typeNames.at("authored"), std::optional<std::string>("double"));
        CHECK_EQ(typeNames.at("fallback"), std::nullopt);
        CHECK_EQ(typeNames.at("ids"), std::optional<std::string>("uint64_array"));
        CHECK_EQ(typeNames.at("frames"), std::nullopt);
        CHECK_EQ(typeNames.at("limits"), std::nullopt);
    }

    TEST_CASE(
        "A read that names its end, or a path list that names /__sp, asks the context for published state; no other "
        "read does")
    {
        Served served;
        // The initial world, which the server reads without a time until time zero is readable.
        served.fake->current = -1;
        auto request = latestOf({ "f" }, { "/A" });
        FakeServerCall plain;
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(plain, request, response).ok());
        REQUIRE(served.context->readScope);
        CHECK_FALSE(served.context->readScope->reads.published);
        // A path list that names /__sp reads one sealed state, which before time zero is the initial world, so its
        // prims' reads without a time ask for published state too, while running or paused alike.
        auto sealed = latestOf({ "f" }, { "/__sp", "/A" });
        FakeServerCall progression;
        REQUIRE(served.read(progression, sealed, response).ok());
        REQUIRE(served.context->readScope);
        CHECK(served.context->readScope->reads.published);
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(1);
        FakeServerCall ended;
        REQUIRE(served.read(ended, request, response).ok());
        CHECK_FALSE(served.context->readTimes.back().has_value());
        REQUIRE(served.context->readScope);
        CHECK(served.context->readScope->reads.published);
        FakeServerCall table;
        optIn(table);
        REQUIRE(served.read(table, request, response).ok());
        CHECK_FALSE(served.context->lastTime.has_value());
        REQUIRE(served.context->scope);
        CHECK(served.context->scope->reads.published);
    }

    TEST_CASE(
        "A context's absence leaves the prim out, also where its prim listing contradicts it or the protocol cannot "
        "carry the value")
    {
        Served served;
        // The context lists /A as holding "f" (the data holds it), but its read of "f" gives no value it can serve.
        std::optional<interfaces::Values> uncarried;
        served.context->refuse = [&](const interfaces::Query& query,
                                     std::string_view attribute) -> std::optional<interfaces::Status>
        {
            if (attribute != "f" || uncarried || !interfaces::details::QueryAccess::pathList(query))
            {
                return std::nullopt;
            }
            return interfaces::details::makeAbsent("/A", interfaces::details::Absence::eAttribute, "No value at /A");
        };
        served.context->give = [&](const interfaces::Query& query,
                                   std::string_view attribute) -> std::optional<interfaces::Values>
        {
            if (attribute != "f" || !interfaces::details::QueryAccess::pathList(query))
            {
                return std::nullopt;
            }
            return uncarried;
        };
        SUBCASE("an absence of the context's own leaves the prim out, as any absence does")
        {
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, latestOf({ "usd-path", "f" }, { "/A" }), response);
            REQUIRE_MESSAGE(status.ok(), status.message);
            CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
            CHECK(rowsOf(response, "f").empty());
        }
        SUBCASE("a value the protocol cannot carry is left out as absent, keeping the other columns")
        {
            // Rank three without a declared type, which no structural type of the protocol carries, and several
            // arrays for one value, as a multi-buffer engine getter gives, which the protocol has no encoding for.
            const auto rankThree =
                interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3, 4 }).reshape(array::Shape({ 1, 2, 2 })));
            const auto buffers = interfaces::Values(interfaces::Values::ArrayList{
                array::Array(std::vector<float>{ 1, 2 }), array::Array(std::vector<int32_t>{ 3 }) });
            for (const auto& [name, value] : { std::pair<std::string, interfaces::Values>{ "rank three", rankThree },
                                               { "several arrays", buffers } })
            {
                CAPTURE(name);
                uncarried = value;
                FakeServerCall call;
                wire::ReadWorldStateResponse response;
                const auto status = served.read(call, latestOf({ "usd-path", "f" }, { "/A" }), response);
                REQUIRE_MESSAGE(status.ok(), status.message);
                CHECK_FALSE(call.getTrailer(ovsim::g_kStatusDetailsMetadata));
                REQUIRE_EQ(response.result_sets_size(), 1);
                const auto& set = response.result_sets(0);
                REQUIRE_EQ(set.attributes_size(), 1);
                CHECK_EQ(set.attributes(0), "usd-path");
                CHECK_EQ(pathsOf(set.columns(0)), std::vector<std::string>{ "/A" });
            }
        }
    }

    TEST_CASE("A keyless reply carries one status details trailer: the left-out reasons, or a failure's own details")
    {
        Served served;
        REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "a", floats({ 1.0f }), 0));
        REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "b", floats({ 2.0f }), 0));
        REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "c", floats({ 3.0f }), 0));
        interfaces::Status failed{ StatusCode::eInternalError, "the run failed", { { "runFailed", true } } };
        served.context->refuse = [&](const interfaces::Query&,
                                     std::string_view attribute) -> std::optional<interfaces::Status>
        {
            if (attribute == "a")
            {
                return interfaces::details::makeSimulationRunning("a");
            }
            if (attribute == "b")
            {
                return interfaces::Status{ StatusCode::eNotSupported, "unpublished", { { "unpublished", true } } };
            }
            if (attribute == "c")
            {
                return failed;
            }
            return std::nullopt;
        };
        const auto detailTrailers = [](const FakeServerCall& call)
        {
            int count = 0;
            for (const auto& [key, value] : call.getTrailers())
            {
                count += key == ovsim::g_kStatusDetailsMetadata ? 1 : 0;
            }
            return count;
        };
        FakeServerCall merged;
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(merged, latestOf({ "a", "b", "f" }, { "/A" }), response).ok());
        CHECK_EQ(detailTrailers(merged), 1);
        CHECK_EQ(merged.getTrailer(ovsim::g_kStatusDetailsMetadata),
                 std::optional<std::string>("simulation_running,unpublished"));
        // A failure after a left-out attribute carries only its own details.
        FakeServerCall failing;
        const auto status = served.read(failing, latestOf({ "a", "c" }, { "/A" }), response);
        CHECK_EQ(status.code, ovsim::CallCode::eInternal);
        CHECK_EQ(detailTrailers(failing), 1);
        CHECK_EQ(failing.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("runFailed"));
        // A failure without details that travel carries none.
        failed.details.clear();
        FakeServerCall plain;
        CHECK_EQ(served.read(plain, latestOf({ "a", "c" }, { "/A" }), response).code, ovsim::CallCode::eInternal);
        CHECK_EQ(detailTrailers(plain), 0);
    }

    TEST_CASE("A keyless timestamped read reports a value stamped after the state it read at that state, start included")
    {
        Served served;
        served.fake->current = 4;
        // The context stamps the value later than the state the read reports, as a schema fallback is stamped zero
        // before time zero is readable.
        served.context->stamp = 1000;
        for (const bool explicitEnd : { false, true })
        {
            CAPTURE(explicitEnd);
            auto request = latestOf({ "f" }, { "/A" });
            request.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
            if (explicitEnd)
            {
                request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(4);
            }
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, request, response).ok());
            REQUIRE_EQ(response.result_sets_size(), 1);
            CHECK(response.result_sets(0).has_simulation_time_ns());
            CHECK_EQ(response.result_sets(0).simulation_time_ns(), response.read_watermark_ns());
            if (explicitEnd)
            {
                CHECK_EQ(response.read_watermark_ns(), 4);
            }
        }
        // A start after the read watermark: the value, reported at that watermark, changed before the start.
        auto request = latestOf({ "f" }, { "/A" });
        request.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
        request.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(7);
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(call, request, response).ok());
        CHECK_EQ(response.read_watermark_ns(), 6);
        CHECK_EQ(response.result_sets_size(), 0);
    }

    TEST_CASE(
        "A keyless read without publication times probes whether the simulation can read a time only before its "
        "reads")
    {
        Served served;
        std::optional<int> atRead;
        served.context->give = [&](const interfaces::Query&, std::string_view) -> std::optional<interfaces::Values>
        {
            atRead = served.context->probeReads.load();
            return std::nullopt;
        };
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        REQUIRE(served.read(call, latestOf({ "f" }, { "/A" }), response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        REQUIRE(atRead);
        CHECK_EQ(served.context->probeReads.load(), *atRead);
    }

    TEST_CASE("A keyless read fails not running once the run retires between its context calls, or in one it swallows")
    {
        Served served;
        REQUIRE(served.fake->write(interfaces::Query(std::string("/A")), "g", floats({ 1.0f }), 0));
        REQUIRE(served.fake->write(interfaces::Query(std::string("/B")), "g", floats({ 1.0f }), 0));
        SUBCASE("between two calls: the second is refused before it reaches the context")
        {
            served.context->refuse = [&](const interfaces::Query&,
                                         std::string_view attribute) -> std::optional<interfaces::Status>
            {
                if (attribute == "f")
                {
                    served.context->serve(std::make_shared<int>(2));
                }
                return std::nullopt;
            };
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            checkKeylessRetired(call, served.read(call, latestOf({ "f", "g" }, { "/A" }), response));
            CHECK_EQ(served.context->reads.load(), 1);
        }
        SUBCASE("in a call whose refusal a helper swallows")
        {
            // /B lacks "f", so the read lists the prims without it last, which leaves the list out when it fails.
            // The listing after the read of /A alone, the prim that holds "f", is refused.
            bool readF = false;
            served.context->refuse = [&](const interfaces::Query& query,
                                         std::string_view attribute) -> std::optional<interfaces::Status>
            {
                const auto* listed = interfaces::details::QueryAccess::pathList(query);
                if (attribute == "f" && listed && listed->size() == 1)
                {
                    readF = true;
                }
                else if (attribute == "usd-path" && readF)
                {
                    return interfaces::details::makeRunRetired("it was closed or replaced");
                }
                return std::nullopt;
            };
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            checkKeylessRetired(call, served.read(call, latestOf({ "usd-path", "f" }, { "/A", "/B" }), response));
            CHECK(readF);
        }
    }

    TEST_CASE(
        "A keyless write goes to the context as the context takes it, before the first start too, and one with a time "
        "is refused")
    {
        Served served;
        served.fake->state = interfaces::SimulationState::ePaused;
        using Calls = std::vector<WriteCall>;
        const auto write = [&](const wire::WriteWorldStateRequest& request)
        {
            FakeServerCall call;
            const auto status = served.write(call, request);
            return std::make_pair(status, call.getTrailer(ovsim::g_kStatusDetailsMetadata));
        };
        SUBCASE("one column without a time: the context, with no scope for its reads")
        {
            CHECK_EQ(write(writeOf({ "f" }, { "/A" })).first.code, ovsim::CallCode::eOk);
            CHECK_EQ(served.context->writes, Calls{ { { "f" }, std::nullopt } });
            REQUIRE(served.context->writeScope);
            CHECK_FALSE(served.context->writeScope->reads.snapshot);
            CHECK_FALSE(served.context->writeScope->reads.nameStoredTypes);
            REQUIRE(served.context->writeScope->target);
            CHECK_EQ(served.context->writeScope->target->expectedRun, served.run.get());
        }
        SUBCASE("several columns without a time: the context's batch")
        {
            CHECK_EQ(write(writeOf({ "f", "g" }, { "/A" })).first.code, ovsim::CallCode::eOk);
            CHECK_EQ(served.context->writes, Calls{ { { "f", "g" }, std::nullopt } });
            CHECK(served.context->probes.empty());
        }
        SUBCASE("at an ordinal: refused, without a call of the context, also before the first start")
        {
            CHECK_EQ(write(writeOf({ "f" }, { "/A" }, 5)).first.code, ovsim::CallCode::eInvalidArgument);
            CHECK_EQ(write(writeOf({ "f", "g" }, { "/A" }, 6)).first.code, ovsim::CallCode::eInvalidArgument);
            served.fake->mapping.reset();
            CHECK_EQ(write(writeOf({ "f" }, { "/A" }, 5)).first.code, ovsim::CallCode::eInvalidArgument);
            CHECK(served.context->writes.empty());
        }
        SUBCASE("before the first start: the context's untimed write and batch, under the scope")
        {
            served.fake->mapping.reset();
            CHECK_EQ(write(writeOf({ "f" }, { "/A" })).first.code, ovsim::CallCode::eOk);
            CHECK_EQ(write(writeOf({ "f", "g" }, { "/A" })).first.code, ovsim::CallCode::eOk);
            CHECK_EQ(served.context->writes, Calls{ { { "f" }, std::nullopt }, { { "f", "g" }, std::nullopt } });
            REQUIRE(served.context->writeScope);
            REQUIRE(served.context->writeScope->target);
            CHECK_EQ(served.context->writeScope->target->expectedRun, served.run.get());
            // The context's refusal is the request's, untouched: the server neither retries nor maps it.
            served.context->writeAnswer = [](const std::vector<std::string>&) -> interfaces::Result<void> {
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eWriteConflict, "written", {} });
            };
            CHECK_EQ(write(writeOf({ "f" }, { "/A" })).first.code, ovsim::CallCode::eAborted);
            CHECK_EQ(served.context->writes.size(), 3u);
        }
        SUBCASE("a batch the context refuses as one: its refusal, read nothing")
        {
            served.context->writeAnswer = [](const std::vector<std::string>&) -> interfaces::Result<void>
            {
                return interfaces::Unexpected(interfaces::details::allowScalarFallback(
                    interfaces::Status{ StatusCode::eNotSupported, "Physics does not serve 'f'", {} }));
            };
            for (const auto state : { interfaces::SimulationState::ePaused, interfaces::SimulationState::eRunning })
            {
                served.fake->state = state;
                const auto [status, details] = write(writeOf({ "f", "g" }, { "/A" }));
                CHECK_EQ(status.code, ovsim::CallCode::eUnimplemented);
                CHECK_EQ(status.message, "Physics does not serve 'f'");
                CHECK_EQ(details, std::optional<std::string>("scalar_fallback"));
            }
            CHECK(served.context->probes.empty());
            CHECK_EQ(served.context->writes, Calls{ { { "f", "g" }, std::nullopt }, { { "f", "g" }, std::nullopt } });
        }
        SUBCASE("a batch the context refuses otherwise: its refusal, with its details")
        {
            served.context->writeAnswer = [](const std::vector<std::string>& attributes) -> interfaces::Result<void>
            { return interfaces::Unexpected(interfaces::details::makeSimulationRunning(attributes.back())); };
            const auto [status, details] = write(writeOf({ "f", "g" }, { "/A" }));
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(details, std::optional<std::string>("simulation_running"));
            CHECK(served.context->probes.empty());
            CHECK_EQ(write(writeOf({ "f" }, { "/A" })).second, std::optional<std::string>("simulation_running"));
        }
    }

    TEST_CASE("A keyless write on a context host is validated, then progression, then the reserved names, then the run")
    {
        Served served;
        const auto refused = [&](const wire::WriteWorldStateRequest& request)
        {
            FakeServerCall call;
            const auto status = served.write(call, request);
            CHECK(served.context->writes.empty());
            return std::make_pair(status, call.getTrailer(ovsim::g_kStatusCodeMetadata));
        };
        const auto reserved =
            std::make_pair(ovsim::CallStatus{ ovsim::CallCode::eInvalidArgument,
                                              "'/__sp' and '__sp:' are reserved for simulation progression",
                                              {},
                                              false },
                           std::optional<std::string>(std::to_string(static_cast<int>(StatusCode::eInvalidArgument))));
        const auto sameAs = [](const std::pair<ovsim::CallStatus, std::optional<std::string>>& left,
                               const std::pair<ovsim::CallStatus, std::optional<std::string>>& right)
        {
            CHECK_EQ(left.first.code, right.first.code);
            CHECK_EQ(left.first.message, right.first.message);
            CHECK_EQ(left.second, right.second);
        };
        SUBCASE("reserved prims and names, alone or among other columns and prims")
        {
            sameAs(refused(writeOf({ "f" }, { "/__sp" })), reserved);
            sameAs(refused(writeOf({ "f" }, { "/A", "/__sp/clock" })), reserved);
            sameAs(refused(writeOf({ "f", "__sp:timeZeroOrdinal" }, { "/A" })), reserved);
            served.fake->mapping.reset();
            sameAs(refused(writeOf({ "f" }, { "/__sp" })), reserved);
        }
        SUBCASE("names reserved for simulation input, alone or among other columns")
        {
            for (const auto& columns :
                 { std::vector<std::string>{ "isaacsim:input:x" }, std::vector<std::string>{ "f", "isaacsim:input:x" } })
            {
                const auto [status, code] = refused(writeOf(columns, { "/A" }));
                CHECK_EQ(status.code, ovsim::CallCode::eInvalidArgument);
                CHECK_EQ(
                    status.message, "Attribute 'isaacsim:input:x' is reserved for simulation input (isaacsim:input:)");
                CHECK_EQ(code, reserved.second);
            }
        }
        SUBCASE("a time first, then malformed and unsupported requests, as without a context")
        {
            // A time refuses the request before anything else, also one that writes a reserved name or nothing.
            auto timed = writeOf({ "f" }, { "/__sp" });
            timed.clear_write();
            timed.set_simulation_time_ns(5);
            CHECK_EQ(refused(timed).first.code, ovsim::CallCode::eInvalidArgument);
            CHECK_EQ(refused(writeOf({ "__sp:x" }, { "/A" }, 5)).first.code, ovsim::CallCode::eInvalidArgument);
            CHECK_NE(refused(writeOf({ "__sp:x" }, { "/A" }, 5)).first.message, reserved.first.message);
            auto empty = writeOf({ "f" }, { "/__sp" });
            empty.clear_write();
            CHECK_EQ(refused(empty).first.code, ovsim::CallCode::eInvalidArgument);
            CHECK_EQ(refused(empty).first.message, "The write request has no operations");
            auto insert = writeOf({ "f" }, { "/__sp" });
            insert.mutable_write(0)->mutable_update()->set_write_mode(wire::INSERT);
            CHECK_EQ(refused(insert).first.code, ovsim::CallCode::eUnimplemented);
            auto keyed = writeOf({ "f" }, { "/__sp" });
            keyed.mutable_write(0)->mutable_update()->mutable_keys()->mutable_attribute()->set_attribute_name("f");
            CHECK_EQ(refused(keyed).first.message, "Update keys must be the 'usd-path' column");
        }
        SUBCASE("a write of nothing succeeds without a call, even for a retired run")
        {
            served.simulation->serve(nullptr);
            auto none = writeOf({}, { "/A" });
            FakeServerCall call;
            CHECK_EQ(served.write(call, none).code, ovsim::CallCode::eOk);
            CHECK(served.context->writes.empty());
        }
    }

    TEST_CASE("A keyless write or read through the context names one prim per key, without a provider's pattern syntax")
    {
        Served served;
        served.fake->state = interfaces::SimulationState::ePaused;
        // What the simulation's stage refuses, then what it lets through but a physics provider reads as a pattern.
        for (const std::string path : { "/R/.*", "R/A", "/R/A[0]", "/R/A.f", "/R//A", "/R/", "/R/A?", "/R/{A}", "/R/A$",
                                        "/R/^A", "/R/(A)", "/R/A+", "/R/A\\b", "/R/A:b", "/R/A B" })
        {
            CAPTURE(path);
            const auto message = "Invalid absolute prim path '" + path + "'";
            FakeServerCall writing;
            const auto written = served.write(writing, writeOf({ "f" }, { path }));
            CHECK_EQ(written.code, ovsim::CallCode::eInvalidArgument);
            CHECK_EQ(written.message, message);
            FakeServerCall batching;
            CHECK_EQ(served.write(batching, writeOf({ "f", "g" }, { "/A", path })).message, message);
            FakeServerCall reading;
            wire::ReadWorldStateResponse response;
            const auto read = served.read(reading, latestOf({ "f" }, { "/A", path }), response);
            CHECK_EQ(read.code, ovsim::CallCode::eInvalidArgument);
            CHECK_EQ(read.message, message);
        }
        CHECK(served.context->writes.empty());
        CHECK_EQ(served.context->reads.load(), 0);
    }

    TEST_CASE("A keyless write refused because the run retired applies nothing, wherever it goes")
    {
        Served served;
        served.fake->state = interfaces::SimulationState::ePaused;
        const auto checkRefused = [&](const wire::WriteWorldStateRequest& request)
        {
            FakeServerCall call;
            const auto status = served.write(call, request);
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(status.details, ovsim::encodeTermination(ovsim::MutationApplication::eDefinitelyNotApplied));
            CHECK_EQ(
                call.getTrailer(ovsim::g_kStatusCodeMetadata), std::to_string(static_cast<int>(StatusCode::eStopped)));
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("run_retired"));
        };
        SUBCASE("before the call: an untimed write, a batch and one before the first start; a time is refused first")
        {
            served.context->serve(std::make_shared<int>(2));
            checkRefused(writeOf({ "f" }, { "/A" }));
            checkRefused(writeOf({ "f", "g" }, { "/A" }));
            FakeServerCall timed;
            CHECK_EQ(served.write(timed, writeOf({ "f", "g" }, { "/A" }, 5)).code, ovsim::CallCode::eInvalidArgument);
            served.fake->mapping.reset();
            checkRefused(writeOf({ "f" }, { "/A" }));
            CHECK(served.context->writes.empty());
        }
        SUBCASE("in the context's route")
        {
            served.context->writeAnswer = [](const std::vector<std::string>&) -> interfaces::Result<void>
            { return interfaces::Unexpected(interfaces::details::makeRunRetired("it was closed or replaced")); };
            checkRefused(writeOf({ "f" }, { "/A" }));
            checkRefused(writeOf({ "f", "g" }, { "/A" }));
        }
        SUBCASE("the server's shutdown during the context's wait")
        {
            served.context->writeAnswer = [&](const std::vector<std::string>&) -> interfaces::Result<void>
            {
                served.server->shutdown();
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eCancelled, "cancelled", {} });
            };
            FakeServerCall call;
            const auto status = served.write(call, writeOf({ "f" }, { "/A" }));
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(status.details, ovsim::encodeTermination(ovsim::MutationApplication::eDefinitelyNotApplied));
        }
    }

    TEST_CASE("The mapping is read through the context before the first start, then kept for the served run")
    {
        Served served;
        served.fake->mapping.reset();
        const auto simulationTime = [&]
        {
            FakeServerCall call;
            const auto [status, time] = simulationTimeOf(served, call);
            REQUIRE(status.ok());
            return time;
        };
        // Before the first start the context finds no mapping, and every call reads it again.
        CHECK_EQ(simulationTime(), -1);
        const int missed = served.context->mappingReads;
        CHECK_GE(missed, 1);
        CHECK_EQ(simulationTime(), -1);
        CHECK_GT(served.context->mappingReads.load(), missed);
        // A timed read needs it.
        auto timed = latestOf({ "f" }, { "/A" });
        timed.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(2);
        FakeServerCall early;
        wire::ReadWorldStateResponse response;
        CHECK_EQ(served.read(early, timed, response).code, ovsim::CallCode::eFailedPrecondition);
        // Once the run fixed it, the context's mapping is served and kept: a later read of /__sp, as more participants
        // join, is not made.
        served.fake->mapping = progression::TimeMapping{ 2, 1 };
        CHECK_EQ(simulationTime(), 2);
        const int found = served.context->mappingReads;
        served.fake->mapping = progression::TimeMapping{ 5, 3 };
        CHECK_EQ(simulationTime(), 2);
        FakeServerCall later;
        REQUIRE(served.read(later, timed, response).ok());
        CHECK_EQ(response.read_watermark_ns(), 2);
        CHECK_EQ(served.context->mappingReads.load(), found);
    }

    TEST_CASE("The kept mapping's run is checked outside the server's locks, so other requests proceed meanwhile")
    {
        Served served;
        FakeServerCall first;
        REQUIRE(simulationTimeOf(served, first).first.ok());
        // While a read checks that the kept mapping's run still serves the context, another read that needs the mapping
        // is served.
        std::atomic<bool> fired{ false };
        std::promise<bool> served2;
        auto other = served2.get_future();
        std::thread inner;
        bool otherServed = false;
        served.context->onServedRun = [&]
        {
            if (fired.exchange(true))
            {
                return;
            }
            inner = std::thread(
                [&]
                {
                    FakeServerCall call;
                    wire::ReadWorldStateResponse response;
                    served2.set_value(served.read(call, latestOf({ "f" }, { "/A" }), response).ok());
                });
            otherServed = other.wait_for(std::chrono::seconds(5)) == std::future_status::ready && other.get();
        };
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        const auto status = served.read(call, latestOf({ "f" }, { "/A" }), response);
        REQUIRE(inner.joinable());
        inner.join();
        served.context->onServedRun = nullptr;
        CHECK(status.ok());
        CHECK(otherServed);
    }

    TEST_CASE("A run that replaces the served one during the mapping read, not started yet, is refused as retired")
    {
        // The replacement has no mapping before its first start, so the context's read of /__sp is out of range, as
        // the served run's would be before its own; a timed request is refused as retired, not asked to retry.
        Served served;
        served.context->refuseMapping = [&]() -> std::optional<interfaces::Status>
        {
            served.simulation->serve(nullptr);
            served.context->serve(std::make_shared<int>(2));
            return interfaces::Status{ StatusCode::eOutOfRange, "no mapping before the first start", {} };
        };
        auto timed = latestOf({ "f" }, { "/A" });
        timed.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(2);
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        checkKeylessRetired(call, served.read(call, timed, response));
        CHECK_EQ(served.context->mappingReads.load(), 1);
        CHECK_EQ(served.context->reads.load(), 0);
    }

    TEST_CASE("A run replaced after the server keeps its mapping is refused with run_retired, the barrier included")
    {
        auto endpoint = std::make_shared<OpenEndpoint>();
        Served served({}, [endpoint](const std::string&) { return endpoint; });
        const auto barrier = [&](FakeServerCall& call)
        {
            call.addRequestMetadata(std::string(ovsim::g_kParticipantIdMetadata), "physics");
            call.addRequestMetadata(std::string(ovsim::g_kRunBarrierMetadata), "1");
            wire::ReadWorldStateResponse response;
            return std::make_pair(served.read(call, barrierOf(), response), response);
        };
        // The barrier answers the mapping it read through the context, and keeps it.
        {
            FakeServerCall call;
            const auto [status, response] = barrier(call);
            REQUIRE_MESSAGE(status.ok(), status.message);
            REQUIRE_EQ(response.result_sets_size(), 1);
            CHECK_EQ(rowsOf(response.result_sets(0).columns(1)).front().item<int64_t>(), 2);
        }
        const int mappingReads = served.context->mappingReads;
        SUBCASE("replaced before the call")
        {
            served.context->serve(std::make_shared<int>(2));
            FakeServerCall call;
            const auto status = barrier(call).first;
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("run_retired"));
            // The plain route refuses alike, before any call to the context.
            const int probes = served.context->probeReads;
            FakeServerCall timeCall;
            checkKeylessRetired(timeCall, simulationTimeOf(served, timeCall).first);
            CHECK_EQ(served.context->probeReads.load(), probes);
        }
        SUBCASE("replaced once the participant's endpoint opened, before the barrier replied")
        {
            endpoint->onBinding = [&] { served.context->serve(std::make_shared<int>(2)); };
            FakeServerCall call;
            const auto status = barrier(call).first;
            CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(call.getTrailer(ovsim::g_kStatusDetailsMetadata), std::optional<std::string>("run_retired"));
        }
        // The kept mapping is checked against the served run, not read again.
        CHECK_EQ(served.context->mappingReads.load(), mappingReads);
    }

    TEST_CASE("The keyless trailer check lets a participant's run barrier read name its refusal, and no other call")
    {
        // A server whose participant reads each answer with as many status details trailers as a test gives.
        class Answering final : public ovsim::IWorldStateHandler
        {
        public:
            ovsim::CallStatus readWorldState(ovsim::IServerCall& call,
                                             const wire::ReadWorldStateRequest& /*request*/,
                                             wire::ReadWorldStateResponse& /*response*/) override
            {
                for (int trailer = 0; trailer < details; ++trailer)
                {
                    call.addTrailer(ovsim::g_kStatusDetailsMetadata, "run_retired");
                }
                return ovsim::CallStatus{};
            }
            ovsim::CallStatus writeWorldState(ovsim::IServerCall& /*call*/,
                                              const wire::WriteWorldStateRequest& /*request*/,
                                              wire::WriteWorldStateResponse& /*response*/) override
            {
                return ovsim::CallStatus{};
            }
            ovsim::CallStatus readSimulationTime(ovsim::IServerCall& /*call*/,
                                                 const wire::ReadSimulationTimeRequest& /*request*/,
                                                 wire::ReadSimulationTimeResponse& /*response*/) override
            {
                return ovsim::CallStatus{};
            }

            int details = 1;
        };
        const auto violation = [](const std::vector<std::pair<std::string, std::string>>& metadata, int details)
        {
            auto listener = std::make_shared<HandlerListener>();
            isaacsim::testing::KeylessTrailerCheck check(listener);
            Answering answering;
            answering.details = details;
            REQUIRE(check.start(answering));
            FakeServerCall call;
            for (const auto& [key, value] : metadata)
            {
                call.addRequestMetadata(key, value);
            }
            wire::ReadWorldStateResponse response;
            listener->handler->readWorldState(call, barrierOf(), response);
            return check.violations();
        };
        const std::pair<std::string, std::string> participant{ std::string(ovsim::g_kParticipantIdMetadata), "physics" };
        const std::pair<std::string, std::string> barrier{ std::string(ovsim::g_kRunBarrierMetadata), "1" };
        const std::pair<std::string, std::string> activation{ std::string(ovsim::g_kActivationReadMetadata), "1" };
        // A barrier read may name why it failed, once.
        CHECK_EQ(violation({ participant, barrier }, 1), "");
        CHECK_NE(violation({ participant, barrier }, 2), "");
        // Other participant reads, and a barrier entry that does not open one, never.
        CHECK_NE(violation({ participant }, 1), "");
        CHECK_NE(violation({ participant, activation }, 1), "");
        CHECK_NE(violation({ participant, { barrier.first, "0" } }, 1), "");
        CHECK_NE(violation({ participant, barrier, barrier }, 1), "");
        // The plain route keeps its one.
        CHECK_EQ(violation({}, 1), "");
        CHECK_NE(violation({}, 2), "");
    }

    TEST_CASE(
        "ReadSimulationTime probes time zero through the context under the call's scope, and is refused once the "
        "run retired")
    {
        Served served;
        // At time zero, whether the run sealed it is the context's probe to tell.
        served.fake->current = 0;
        // Another run serves the context before any request.
        served.context->serve(std::make_shared<int>(2));
        FakeServerCall unkept;
        checkKeylessRetired(unkept, simulationTimeOf(served, unkept).first);
        served.context->serve(served.run);
        FakeServerCall call;
        call.setDeadline(std::chrono::system_clock::now() + std::chrono::seconds(30));
        const auto [status, time] = simulationTimeOf(served, call);
        REQUIRE(status.ok());
        CHECK_EQ(time, 2);
        REQUIRE(served.context->probeScope.has_value());
        REQUIRE(served.context->probeScope->target.has_value());
        CHECK_EQ(served.context->probeScope->target->expectedRun, served.run.get());
        CHECK(served.context->probeScope->deadline.has_value());
        // The context's route found the run retired, while the simulation and the context still name it.
        served.context->refuseProbe = [](interfaces::Timestamp) -> std::optional<interfaces::Status>
        { return interfaces::details::makeRunRetired("it was closed or replaced"); };
        FakeServerCall refused;
        checkKeylessRetired(refused, simulationTimeOf(served, refused).first);
        // Once the run no longer serves them, the request is refused although an earlier one found the mapping and a
        // readable time, without a call to the context's data.
        served.context->refuseProbe = nullptr;
        served.fake->current = 8;
        const int probes = served.context->probeReads;
        const int mappingReads = served.context->mappingReads;
        // Another run serves the context.
        served.context->serve(std::make_shared<int>(2));
        FakeServerCall replaced;
        checkKeylessRetired(replaced, simulationTimeOf(served, replaced).first);
        // The simulation's close() began, which retires its run.
        served.context->serve(served.run);
        served.simulation->serve(nullptr);
        FakeServerCall closed;
        checkKeylessRetired(closed, simulationTimeOf(served, closed).first);
        CHECK_EQ(served.context->probeReads.load(), probes);
        CHECK_EQ(served.context->mappingReads.load(), mappingReads);
    }

    TEST_CASE(
        "ReadSimulationTime past time zero is the current time, without a probe, refused if the run retires as it is "
        "sampled")
    {
        Served served;
        served.fake->current = 8;
        FakeServerCall first;
        const auto [status, time] = simulationTimeOf(served, first);
        REQUIRE(status.ok());
        CHECK_EQ(time, 10);
        CHECK_EQ(served.context->probeReads.load(), 0);
        // Another run serves the context once the time is sampled, after the server checked the run for its mapping.
        bool replaced = false;
        served.simulation->onCurrentTime = [&]
        {
            if (!replaced)
            {
                replaced = true;
                served.context->serve(std::make_shared<int>(2));
            }
        };
        FakeServerCall raced;
        checkKeylessRetired(raced, simulationTimeOf(served, raced).first);
        CHECK(replaced);
        served.simulation->onCurrentTime = nullptr;
    }

    TEST_CASE("ReadSimulationTime of a retired run is refused, however the run ended and whatever earlier requests read")
    {
        Served served;
        served.fake->current = 4;
        // An earlier request found the mapping and time 4 (ordinal 6) readable; the run then stepped on.
        FakeServerCall found;
        REQUIRE(simulationTimeOf(served, found).first.ok());
        served.fake->current = 8;
        const auto checkRefused = [&]
        {
            for (int request = 0; request < 2; ++request)
            {
                FakeServerCall retired;
                checkKeylessRetired(retired, simulationTimeOf(served, retired).first);
            }
        };
        SUBCASE("the run completed, then the simulation's close() began")
        {
            served.fake->stop();
            served.simulation->serve(nullptr);
            checkRefused();
        }
        SUBCASE("the run failed, then the simulation's close() began")
        {
            served.fake->fail(interfaces::Status{ StatusCode::eInternalError, "failed", {} });
            served.simulation->serve(nullptr);
            checkRefused();
        }
        SUBCASE("the close() began before the run stopped")
        {
            served.simulation->serve(nullptr);
            checkRefused();
        }
        SUBCASE("the completed simulation still serves the run, but another run serves the context")
        {
            served.fake->stop();
            served.context->serve(std::make_shared<int>(2));
            checkRefused();
        }
        // Without an earlier request, a completed run's close is refused alike.
        Served unread;
        unread.fake->current = 4;
        unread.fake->stop();
        unread.simulation->serve(nullptr);
        FakeServerCall refused;
        checkKeylessRetired(refused, simulationTimeOf(unread, refused).first);
    }

    TEST_CASE("ReadSimulationTime of a run that retires during its probe is refused with run_retired, as after the close")
    {
        Served served;
        // Time zero, which the context's probe tells sealed or not.
        served.fake->current = 0;
        // The run completes, and the simulation's close() begins, while the context probes; its route then refuses.
        const auto closeDuringProbe = [&](interfaces::Timestamp) -> std::optional<interfaces::Status>
        {
            served.fake->current = 8;
            served.fake->stop();
            served.simulation->serve(nullptr);
            return interfaces::details::makeRunRetired("it was closed");
        };
        SUBCASE("an earlier request found a readable time")
        {
            FakeServerCall found;
            const auto [foundStatus, foundTime] = simulationTimeOf(served, found);
            REQUIRE(foundStatus.ok());
            CHECK_EQ(foundTime, 2);
        }
        SUBCASE("no earlier request found a readable time")
        {
            // The mapping is found, but no probe found a time readable.
            served.context->refuseProbe = [](interfaces::Timestamp) -> std::optional<interfaces::Status> {
                return interfaces::Status{ StatusCode::eOutOfRange, "not sealed yet", {} };
            };
            FakeServerCall early;
            REQUIRE(simulationTimeOf(served, early).first.ok());
        }
        served.context->refuseProbe = closeDuringProbe;
        FakeServerCall raced;
        checkKeylessRetired(raced, simulationTimeOf(served, raced).first);
        served.context->refuseProbe = nullptr;
        FakeServerCall after;
        checkKeylessRetired(after, simulationTimeOf(served, after).first);
    }

    TEST_CASE(
        "A read's readability is the run's current time, past zero, and the context's probe of time zero, which "
        "fails the read when its wait ends")
    {
        Served served;
        served.fake->current = 4;
        // The end of time step 4 is ordinal 6.
        auto request = latestOf({ "f" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(6);
        // At time zero, the end of time step 0, ordinal 2, is readable as the context's probe finds it.
        auto atZero = latestOf({ "f" }, { "/A" });
        atZero.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(2);
        SUBCASE("readable data reads at once, even without a wait budget, and without a probe past time zero")
        {
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, request, response).ok());
            CHECK_EQ(response.read_watermark_ns(), 6);
            CHECK_EQ(served.context->probeReads.load(), 0);
        }
        SUBCASE("time zero readable reads at once, even without a wait budget")
        {
            served.fake->current = 0;
            request = atZero;
            FakeServerCall call;
            call.setDeadline(std::chrono::system_clock::now() + std::chrono::seconds(30));
            const auto before = std::chrono::steady_clock::now();
            wire::ReadWorldStateResponse response;
            REQUIRE(served.read(call, request, response).ok());
            CHECK_LT(std::chrono::steady_clock::now() - before, std::chrono::seconds(5));
            CHECK_EQ(response.read_watermark_ns(), 2);
            REQUIRE(served.context->probeScope.has_value());
            // The probe waits until the call's deadline, not the read's spent budget.
            REQUIRE(served.context->probeScope->deadline.has_value());
            CHECK(*served.context->probeScope->deadline > before + std::chrono::seconds(29));
        }
        SUBCASE("a long poll reads once the run progressed through its end")
        {
            served.fake->current = 2;
            request.set_max_wait_ms(5000);
            // Measured from before the progress starts, so its sleep cannot begin earlier.
            const auto before = std::chrono::steady_clock::now();
            std::thread progress(
                [&]
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    served.fake->current = 4;
                });
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            progress.join();
            REQUIRE(status.ok());
            CHECK_GE(std::chrono::steady_clock::now() - before, std::chrono::milliseconds(100));
            CHECK_EQ(response.read_watermark_ns(), 6);
        }
        SUBCASE("a long poll past the current time is refused as retired once the context leaves the run")
        {
            // The probe never reaches the context while the run is short of the end, so the wait checks the run itself.
            served.fake->current = 2;
            request.set_max_wait_ms(5000);
            std::thread retire(
                [&]
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    served.context->serve(std::make_shared<int>(2));
                });
            FakeServerCall call;
            const auto before = std::chrono::steady_clock::now();
            wire::ReadWorldStateResponse response;
            const auto status = served.read(call, request, response);
            retire.join();
            checkKeylessRetired(call, status);
            CHECK_LT(std::chrono::steady_clock::now() - before, std::chrono::milliseconds(2500));
            CHECK_EQ(served.context->reads.load(), 0);
        }
        SUBCASE("a probe behind a held lease or a pending start ends at the call's deadline, never readable")
        {
            served.fake->current = 0;
            request = atZero;
            // The context waits for the lease until the call's deadline, as a LocalContext does.
            served.context->refuseProbe = [](interfaces::Timestamp) -> std::optional<interfaces::Status>
            {
                const auto* scope = calls::currentCallScope();
                REQUIRE(scope);
                REQUIRE(scope->deadline);
                std::this_thread::sleep_until(*scope->deadline);
                return interfaces::Status{ StatusCode::eTimeout, "The lease was not granted in time", {} };
            };
            for (const bool timed : { true, false })
            {
                CAPTURE(timed);
                FakeServerCall call;
                call.setDeadline(std::chrono::system_clock::now() + std::chrono::milliseconds(200));
                wire::ReadWorldStateResponse response;
                const auto status = served.read(call, timed ? request : latestOf({ "f" }, { "/A" }), response);
                CHECK_EQ(status.code, ovsim::CallCode::eDeadlineExceeded);
            }
            CHECK_EQ(served.context->reads.load(), 0);
        }
        SUBCASE("a cancelled probe cancels the read")
        {
            served.fake->current = 0;
            request = atZero;
            FakeServerCall call;
            served.context->refuseProbe = [&](interfaces::Timestamp) -> std::optional<interfaces::Status>
            {
                call.cancel();
                return interfaces::Status{ StatusCode::eCancelled, "the caller gave up", {} };
            };
            wire::ReadWorldStateResponse response;
            CHECK_EQ(served.read(call, request, response).code, ovsim::CallCode::eCancelled);
            CHECK_EQ(served.context->reads.load(), 0);
        }
        SUBCASE("a probe the run's retirement refuses fails the read not running")
        {
            served.fake->current = 0;
            request = atZero;
            served.context->refuseProbe = [](interfaces::Timestamp) -> std::optional<interfaces::Status>
            { return interfaces::details::makeRunRetired("it was closed or replaced"); };
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            checkKeylessRetired(call, served.read(call, request, response));
            CHECK_EQ(served.context->reads.load(), 0);
        }
        SUBCASE("time zero not sealed yet is not readable; other refusals count as readable, as before")
        {
            served.fake->current = 0;
            request = atZero;
            served.context->refuseProbe = [](interfaces::Timestamp) -> std::optional<interfaces::Status> {
                return interfaces::Status{ StatusCode::eOutOfRange, "not sealed", {} };
            };
            FakeServerCall call;
            wire::ReadWorldStateResponse response;
            CHECK_EQ(served.read(call, request, response).code, ovsim::CallCode::eFailedPrecondition);
            CHECK_EQ(served.context->reads.load(), 0);
            served.context->refuseProbe = [](interfaces::Timestamp) -> std::optional<interfaces::Status> {
                return interfaces::Status{ StatusCode::eInternalError, "broken", {} };
            };
            FakeServerCall other;
            REQUIRE(served.read(other, request, response).ok());
            CHECK_EQ(response.read_watermark_ns(), 2);
        }
    }

    TEST_CASE("Shutting down releases the simulation, then the context, outside the server's locks")
    {
        auto served = std::make_unique<Served>();
        const auto log = served->log;
        auto* handler = served->listener->handler;
        // The simulation's destruction calls the server, which must not hold its locks then.
        std::optional<ovsim::CallCode> duringRelease;
        served->simulation->onDestroy = [&]
        {
            FakeServerCall call;
            wire::ReadSimulationTimeRequest request;
            request.set_simulation_id("sim");
            wire::ReadSimulationTimeResponse response;
            duringRelease = handler->readSimulationTime(call, request, response).code;
        };
        // The server holds the last references.
        auto server = std::move(served->server);
        served->simulation.reset();
        served->context.reset();
        served.reset();
        CHECK(log->empty());
        server->shutdown();
        CHECK_EQ(*log, std::vector<std::string>{ "simulation", "context" });
        CHECK_EQ(duringRelease, std::optional<ovsim::CallCode>(ovsim::CallCode::eFailedPrecondition));
    }
}
