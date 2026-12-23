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
 * @brief Golden replies of a SimulationServer started with the host's LocalContext to frozen requests that do not opt
 * in to the context's semantics, as an omniverse peer sends them.
 * @details Each scenario hosts a real isaacsim::simulation::Simulation over an OVStage stage made from a fixed USD
 * string, serves it with a LocalContext of the stage over a GrpcListener, sends a frozen list of raw requests without
 * any Isaac Sim opt-in metadata, and renders every exchange as text: the request and its metadata, the gRPC status
 * code, message and binary details, the sorted trailing metadata, the response in protobuf text format, and the
 * simulation's state and current time after it. The text must equal the scenario's committed fixture in
 * keyless_goldens/context/ of this module's test resources, byte for byte, so changes to the server keep its replies.
 * Each scenario runs alone and with opted-in rows calls (acknowledged, refused and cancelled) sent before every frozen
 * request, as other clients of the same server may, which must not change its replies. A KeylessTrailerCheck listener
 * also checks that no reply to the frozen requests carries a trailer that only an opted-in reply may carry, and that a
 * plain-route reply carries at most one status details trailer.
 *
 * The other cases freeze the replies of such a server that develop's tests compared with a server started without a
 * context, in keyless_goldens/context/frozen/, one fixture per case: they were recorded from develop's server, so they
 * keep its replies where the comparison held them equal, and keep the documented differences where it did not. Two
 * things vary there between runs, so those fixtures normalize them: the path-dictionary ids that text attributes read
 * as (idsMasked()), and the order of the prims a HAS predicate lists (rowsSortedReplyOf()).
 *
 * Set ISAACSIM_RECORD_CONTEXT_GOLDENS to a directory to write the fixtures there instead; copy them into the test
 * resources to commit them.
 *
 * Bytes outside printable ASCII in metadata, messages and details are written as `\xHH`, and no line ends in
 * whitespace. No value of a scenario is normalized, as none varies between runs: the only time a request carries is a
 * 60 s call deadline, which no call reaches; no reply names the listener's address; every long-poll either answers at
 * once or idles out within a budget that nothing can satisfy; and the simulation's state is recorded while the run is
 * paused or ended, or while it waits for the remote participant's activation, which only the test thread advances.
 *
 * The goldens freeze the replies as they are, defects included: an authored `string` attribute reads as the stage's
 * path-dictionary id (`packed_uint64`), whose value depends on how the stage is populated, and Cube `purpose` reads
 * `geometry` where UsdGeomImageable's fallback is `default`. A change to the stage string or to OVStage's population
 * can change them without any server change.
 */

#include <doctest/doctest.h>
#include <google/protobuf/message.h>
#include <google/protobuf/text_format.h>
#include <grpcpp/client_context.h>
#include <grpcpp/create_channel.h>
#include <grpcpp/security/credentials.h>
#include <grpcpp/support/status.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.pb.h>

#include <IsaacSimTest.hpp>
#include <KeylessTrailerCheck.hpp>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <ios>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace
{

using namespace std::chrono_literals;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace manager = isaacsim::physics::manager;
namespace progression = interfaces::details::progression;
namespace protocol = isaacsim::protocol::ovsim;
namespace registration = isaacsim::physics::registration;
namespace remote = isaacsim::context::remote;
namespace runtime = isaacsim::simulation;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace ovstage = isaacsim::usd::ovstage;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

/** @brief Request metadata of one call, in order. */
using Metadata = std::vector<std::pair<std::string, std::string>>;

/**
 * @brief The served stage: scalar, tuple, array, token and text attributes, an Xform pose, attributes left to their
 * schema fallbacks (Cube `size`, Xform `visibility`), array rows of different lengths, and one attribute of two types.
 */
constexpr const char* g_kStage = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "World"
{
    def Xform "Box"
    {
        float mass = 2.5
        float3 velocity = (0.5, 0, -1)
        int[] ids = [1, 2, 3]
        token mode = "idle"
        string label = "box"
        double value = 1.5
        double3 xformOp:translate = (1, 2, 3)
        quatd xformOp:orient = (1, 0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
    }

    def Xform "Crate"
    {
        float mass = 4
        float3 velocity = (0, 0, 0)
        int[] ids = [4]
        int value = 7
    }

    def Cube "Cube"
    {
    }

    def Xform "Clock"
    {
    }
}
)usda";

/** @brief Activation period of the host's clock participants, 10 ms. */
constexpr interfaces::Timestamp g_kClockPeriod = 10'000'000;

/** @brief Rate of the remote participant, 30 Hz, so its second activation is after every bounded step here. */
const interfaces::RationalRate g_kRemoteRate{ 30, 1 };

/** @brief The change-wait version that answers at once: a client that has seen none sends it. */
constexpr int64_t g_kAnyChangeVersion = std::numeric_limits<int64_t>::max();

/** @brief Access token of the scenario that checks access. */
const std::string g_kToken(32, 'k');

/** @brief Wait budget of a long-poll that must idle out: the state it waits for never comes. */
constexpr int32_t g_kIdleWaitMs = 50;

/** @brief Wait budget of a long-poll that must answer: the state it waits for comes, or is there. */
constexpr int32_t g_kAnswerWaitMs = 5000;

/**
 * @brief Native participant that counts its activations into `ticks` on its prim, every g_kClockPeriod.
 * @details Its close fails as many times as it is told to, as a native participant whose resources cannot be released
 * yet.
 */
class Clock final : public interfaces::IViewParticipant
{
public:
    Clock(std::string path, int closeFailures) : m_path(std::move(path)), m_closeFailures(closeFailures)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        return m_data->write(interfaces::Query(m_path), "ticks", _ticks(0));
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + g_kClockPeriod;
        auto written = m_data->write(interfaces::Query(m_path), "ticks", _ticks(++m_ticks));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        if (m_closeFailures > 0)
        {
            --m_closeFailures;
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError, "the clock cannot close yet", {} });
        }
        m_data.reset();
        return {};
    }

private:
    static interfaces::Values _ticks(int64_t count)
    {
        return interfaces::Values(array::Array(std::vector<int64_t>{ count }));
    }

    std::string m_path;
    int m_closeFailures;
    std::shared_ptr<interfaces::IData> m_data;
    interfaces::Timestamp m_next = 0;
    int64_t m_ticks = 0;
};

/** @brief One way to send a scenario's requests, whose replies must equal the goldens. */
struct ServerStart
{
    std::string name;
    /** @brief Send opted-in rows calls before every frozen request (optInCalls()). */
    bool optInTraffic = false;
};

/**
 * @brief The ways each scenario runs, which share their goldens. The first records them.
 * @details The server serves requests that do not opt in as it does alone, also while other clients make opted-in
 * calls.
 */
const std::vector<ServerStart>& serverStarts()
{
    static const std::vector<ServerStart> s_kStarts{
        { "start(sim, context, cfg)" },
        { "start(sim, context, cfg) with opted-in calls between", true },
    };
    return s_kStarts;
}

/** @brief What a scenario's host serves. */
struct HostOptions
{
    /** @brief Attach application participant `remote`, served on the participant route; the scenario then drives it. */
    bool remoteParticipant = false;
    /** @brief Serve participants on the participant route. */
    bool serveParticipants = true;
    /** @brief Accept control commands on `__cp`. */
    bool acceptControl = true;
    /** @brief Access token of the server, or empty for none. */
    std::string accessToken;
    /** @brief How many times the clock's close fails. */
    int clockCloseFailures = 0;
    /** @brief The served stage. */
    const char* stage = g_kStage;
};

// The time-to-ordinal mappings of the scenarios' runs, `/__sp`'s `__sp:timeZeroOrdinal` and `__sp:roleCount`, frozen
// from the simulation's scheduler as a read of `/__sp` gave them after each scenario's first start.
/** @brief A run that starts with the clock as its only participant. */
constexpr progression::TimeMapping g_kClockMapping{ 4, 3 };
/** @brief The clock's run of a stage that a write authored before the first start, one ordinal later. */
constexpr progression::TimeMapping g_kClockMappingAfterSetup{ 5, 3 };
/** @brief A run that starts with the clock and the remote participant. */
constexpr progression::TimeMapping g_kTwoParticipantMapping{ 4, 4 };
/** @brief The engine scenario's run: the clock, its rigid-body engine and a gate at position 2. */
constexpr progression::TimeMapping g_kEngineMapping{ 5, 4 };

/** @brief A simulation of the fixed stage with a clock at position 1, served with a LocalContext of the stage over a
 * loopback listener. */
struct Host
{
    explicit Host(const ServerStart& start, HostOptions options = {})
        : optInTraffic(start.optInTraffic), accessToken(options.accessToken)
    {
        const int64_t stageId = ovstage::importStageFromString(options.stage);
        REQUIRE(stageId >= 0);
        simulation = std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId, 60s, 15s),
                                                          [stageId](runtime::Simulation* owned)
                                                          {
                                                              delete owned;
                                                              ovstage::closeStage(stageId);
                                                          });
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant(
            "clock", std::make_shared<Clock>("/World/Clock", options.clockCloseFailures), 1));
        if (options.remoteParticipant)
        {
            REQUIRE(simulation->attachParticipant("remote", false, 2));
        }
        listener = transport::GrpcListener::create({}).getValue();
        check = std::make_shared<isaacsim::testing::KeylessTrailerCheck>(listener);
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { check };
        config.accessToken = options.accessToken;
        config.acceptControl = options.acceptControl;
        if (options.serveParticipants)
        {
            config.bindParticipant = [served = simulation](const std::string& participantId)
                -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
            {
                if (participantId != "remote")
                {
                    return interfaces::Unexpected(
                        interfaces::Status{ interfaces::StatusCode::eNotFound, "not served", {} });
                }
                return served->bindEndpoint(interfaces::SimulationViewContext{ participantId, g_kRemoteRate });
            };
        }
        auto made = isaacsim::context::local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE(made.hasValue());
        context = made.getValue();
        auto started = server::SimulationServer::start(simulation, context, std::move(config));
        REQUIRE(started.hasValue());
        grpcServer = std::move(started.getValue());
        stub = wire::WorldStateService::NewStub(::grpc::CreateChannel(
            "127.0.0.1:" + std::to_string(listener->getPort()), ::grpc::InsecureChannelCredentials()));
    }

    ~Host()
    {
        // The server goes first, so no request reaches a simulation that is being destroyed.
        if (grpcServer)
        {
            grpcServer->shutdown();
        }
        simulation->stop();
        CHECK_MESSAGE(check->violations().empty(), check->violations());
        CHECK(check->checkedCalls() > 0);
    }

    /**
     * @brief The run's time-to-ordinal mapping, fixed at its first start, as frozen from the simulation's scheduler for
     * this run: the server maps requests through the mapping it publishes, so that is no oracle for them. Checks that
     * the host's context serves the frozen mapping.
     */
    progression::TimeMapping mapping(const progression::TimeMapping& frozen) const
    {
        const auto served = progression::readTimeMapping(*context);
        REQUIRE(served.hasValue());
        CHECK_EQ(served.getValue().timeZeroOrdinal, frozen.timeZeroOrdinal);
        CHECK_EQ(served.getValue().roleCount, frozen.roleCount);
        return frozen;
    }

    /** @brief Whether opted-in rows calls go before every frozen request. */
    bool optInTraffic;
    std::string accessToken;
    std::shared_ptr<runtime::Simulation> simulation;
    /** @brief The host's context over the stage, through which the server serves the run. */
    std::shared_ptr<isaacsim::context::local::LocalContext> context;
    std::shared_ptr<transport::GrpcListener> listener;
    /** @brief Wraps the listener; checks every reply to a request that does not opt in. */
    std::shared_ptr<isaacsim::testing::KeylessTrailerCheck> check;
    std::unique_ptr<server::SimulationServer> grpcServer;
    std::unique_ptr<wire::WorldStateService::Stub> stub;
};

// ---------------------------------------------------------------------------
// Requests
// ---------------------------------------------------------------------------

interfaces::Values floats(std::vector<float> values)
{
    return interfaces::Values(array::Array(std::move(values)));
}

interfaces::Values float3s(std::vector<float> values)
{
    const auto count = static_cast<int64_t>(values.size()) / 3;
    interfaces::Values typed(array::Array(std::move(values)).reshape(array::Shape({ count, 3 })));
    typed.setTypeName(std::string("float3"));
    return typed;
}

interfaces::Values int64s(std::vector<int64_t> values)
{
    return interfaces::Values(array::Array(std::move(values)));
}

interfaces::Values tokens(interfaces::Values::StringList values)
{
    interfaces::Values typed(std::move(values));
    typed.setTypeName(std::string("token"));
    return typed;
}

/** @brief A latest read of attributes of the prims a query selects, without a time range. */
wire::ReadWorldStateRequest readRequest(std::vector<std::string> select,
                                        std::optional<interfaces::Query> selection,
                                        int32_t maxWaitMs = 0)
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id("sim");
    request.set_max_wait_ms(maxWaitMs);
    auto* read = request.mutable_read();
    for (auto& name : select)
    {
        read->add_select(std::move(name));
    }
    if (selection)
    {
        REQUIRE(protocol::encodeQuery(*selection, *read->mutable_filter()).hasValue());
    }
    return request;
}

/** @brief A latest read of attributes of a path list. */
wire::ReadWorldStateRequest readPaths(std::vector<std::string> select, std::vector<std::string> paths)
{
    return readRequest(std::move(select), interfaces::Query(std::move(paths)));
}

/** @brief The request with an end ordinal. */
wire::ReadWorldStateRequest endingAt(wire::ReadWorldStateRequest request, int64_t ordinal, int32_t maxWaitMs = 0)
{
    request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(ordinal);
    request.set_max_wait_ms(maxWaitMs);
    return request;
}

/** @brief The request with a start ordinal. */
wire::ReadWorldStateRequest startingAt(wire::ReadWorldStateRequest request, int64_t ordinal)
{
    request.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(ordinal);
    return request;
}

/** @brief The request with a history. */
wire::ReadWorldStateRequest withHistory(wire::ReadWorldStateRequest request, wire::History history)
{
    request.mutable_read()->set_history(history);
    return request;
}

/** @brief One attribute column of an update. */
struct ColumnValues
{
    std::string attribute;
    interfaces::Values values;
};

/** @brief Key an update by prim paths. */
void keyUpdate(wire::Update& update, std::vector<std::string> paths)
{
    update.mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
    REQUIRE(
        protocol::encodeValues(interfaces::Values(std::move(paths)), *update.mutable_keys()->mutable_values()).hasValue());
}

/** @brief Add columns to an update. */
void addColumns(wire::Update& update, std::vector<ColumnValues> columns)
{
    for (auto& column : columns)
    {
        auto* added = update.add_values();
        added->mutable_attribute()->set_attribute_name(column.attribute);
        REQUIRE(protocol::encodeValues(column.values, *added->mutable_values()).hasValue());
    }
}

/** @brief A write of one update keyed by paths, at an ordinal or, without one, at the earliest input position. */
wire::WriteWorldStateRequest writeRequest(std::vector<std::string> paths,
                                          std::vector<ColumnValues> columns,
                                          std::optional<int64_t> ordinal = std::nullopt)
{
    wire::WriteWorldStateRequest request;
    request.set_simulation_id("sim");
    auto* update = request.add_write()->mutable_update();
    keyUpdate(*update, std::move(paths));
    if (ordinal)
    {
        update->set_simulation_time_ns(*ordinal);
    }
    addColumns(*update, std::move(columns));
    return request;
}

/** @brief A control command: a requested state, a run-until time, or both. */
wire::WriteWorldStateRequest commandRequest(std::optional<std::string> state, std::optional<int64_t> runUntil)
{
    std::vector<ColumnValues> columns;
    if (state)
    {
        columns.push_back({ "__sp:requestedState", tokens({ *state }) });
    }
    if (runUntil)
    {
        columns.push_back({ "__sp:requestedRunUntilNs", int64s({ *runUntil }) });
    }
    return writeRequest({ "/__sp" }, std::move(columns));
}

/** @brief A change-wait read of the control route, with the default selection. */
wire::ReadWorldStateRequest changeWaitRequest(int32_t maxWaitMs)
{
    return readRequest({}, std::nullopt, maxWaitMs);
}

/** @brief Metadata of a change-wait read that saw a version. */
Metadata changeWait(int64_t seen)
{
    return { { "participant_id", "__cp" }, { "isaac-component-change-wait", std::to_string(seen) } };
}

/**
 * @brief A step write of `remote`: an optional payload update, then the update that ends the activation at time and
 * requests the next one by its deadline.
 */
wire::WriteWorldStateRequest stepWriteRequest(int64_t time, int64_t deadline, std::optional<int64_t> command)
{
    wire::WriteWorldStateRequest request;
    request.set_simulation_id("sim");
    if (command)
    {
        auto* payload = request.add_write()->mutable_update();
        keyUpdate(*payload, { "/World/Box" });
        payload->set_simulation_time_ns(time);
        addColumns(*payload, { { "command", int64s({ *command }) } });
    }
    auto* ending = request.add_write()->mutable_update();
    keyUpdate(*ending, { "/__sp/remote" });
    ending->set_simulation_time_ns(time);
    addColumns(*ending, { { "__sp:deadlineNs", int64s({ deadline }) } });
    return request;
}

/** @brief The run barrier's read: the mapping on `/__sp` and the binding of `remote`. */
wire::ReadWorldStateRequest runBarrierRequest(int32_t maxWaitMs)
{
    auto request =
        readPaths({ "usd-path", "__sp:timeZeroOrdinal", "__sp:roleCount", "__sp:position", "__sp:reactive",
                    "__sp:latencyMinNs", "__sp:latencyMinDivisor", "__sp:initOrdinal", "__sp:rateNumerator",
                    "__sp:rateDenominator", "__sp:outputRateNumerator", "__sp:outputRateDenominator", "__sp:inputs" },
                  { "/__sp", "/__sp/remote" });
    request.set_max_wait_ms(maxWaitMs);
    return request;
}

const Metadata g_kRemote{ { "participant_id", "remote" } };
const Metadata g_kRunBarrier{ { "participant_id", "remote" }, { "isaac-component-run-barrier", "1" } };
const Metadata g_kActivationRead{ { "participant_id", "remote" }, { "isaac-component-activation-read", "1" } };

Metadata stepAttempt(int attempt)
{
    return { { "participant_id", "remote" }, { "participant-step-attempt", std::to_string(attempt) } };
}

// ---------------------------------------------------------------------------
// Recording
// ---------------------------------------------------------------------------

/** @brief Bytes as text: printable ASCII as is, `\` and every other byte escaped. */
std::string escaped(std::string_view bytes)
{
    std::string text;
    for (const char character : bytes)
    {
        const auto byte = static_cast<unsigned char>(character);
        if (character == '\\')
        {
            text += "\\\\";
        }
        else if (byte >= 0x20 && byte < 0x7f)
        {
            text += character;
        }
        else
        {
            char hex[5];
            std::snprintf(hex, sizeof(hex), "\\x%02x", byte);
            text += hex;
        }
    }
    return text;
}

/** @brief A message in protobuf text format, indented by two spaces. */
std::string textOf(const google::protobuf::Message& message)
{
    google::protobuf::TextFormat::Printer printer;
    printer.SetInitialIndentLevel(1);
    printer.SetUseShortRepeatedPrimitives(true);
    std::string text;
    REQUIRE(printer.PrintToString(message, &text));
    return text;
}

const char* stateName(interfaces::SimulationState state)
{
    switch (state)
    {
    case interfaces::SimulationState::eCreated:
        return "created";
    case interfaces::SimulationState::eRunning:
        return "running";
    case interfaces::SimulationState::eCompleted:
        return "completed";
    case interfaces::SimulationState::eFailed:
        return "failed";
    case interfaces::SimulationState::ePaused:
        return "paused";
    case interfaces::SimulationState::eUnspecified:
        break;
    }
    return "unspecified";
}

/** @brief A `name: value` line, without trailing whitespace for an empty value, which editors would trim. */
std::string field(std::string_view name, std::string_view value)
{
    std::string line(name);
    line += ':';
    if (!value.empty())
    {
        line += ' ';
        line += escaped(value);
    }
    return line + "\n";
}

/** @brief A finished call, as text. */
struct Exchange
{
    /** @brief The request and its metadata, status, sorted trailers and response, as text. */
    std::string text;
};

/** @brief The sorted trailing metadata of a finished call. */
std::vector<std::pair<std::string, std::string>> trailersOf(const ::grpc::ClientContext& context)
{
    std::vector<std::pair<std::string, std::string>> trailers;
    for (const auto& [key, value] : context.GetServerTrailingMetadata())
    {
        trailers.emplace_back(std::string(key.data(), key.size()), std::string(value.data(), value.size()));
    }
    std::sort(trailers.begin(), trailers.end());
    return trailers;
}

/** @brief Render a finished call: its request and metadata, status, sorted trailers and response. */
Exchange render(std::string_view rpc,
                const google::protobuf::Message& request,
                const Metadata& metadata,
                const ::grpc::ClientContext& context,
                const ::grpc::Status& status,
                const google::protobuf::Message& response)
{
    std::ostringstream text;
    text << "rpc: " << rpc << "\n";
    text << "request metadata:\n";
    for (const auto& [key, value] : metadata)
    {
        text << "  " << field(key, value);
    }
    text << "request:\n" << textOf(request);
    text << "status: " << static_cast<int>(status.error_code()) << "\n";
    text << field("message", status.error_message());
    text << field("details", status.error_details());
    text << "trailers:\n";
    for (const auto& [key, value] : trailersOf(context))
    {
        text << "  " << field(key, value);
    }
    text << "response:\n" << textOf(response);
    return { text.str() };
}

/** @brief A client context with the metadata, and a deadline that only bounds a hung test. */
std::unique_ptr<::grpc::ClientContext> contextOf(const Metadata& metadata)
{
    auto context = std::make_unique<::grpc::ClientContext>();
    context->set_deadline(std::chrono::system_clock::now() + 60s);
    for (const auto& [key, value] : metadata)
    {
        context->AddMetadata(key, value);
    }
    return context;
}

Exchange callRead(const Host& host, const wire::ReadWorldStateRequest& request, const Metadata& metadata)
{
    auto context = contextOf(metadata);
    wire::ReadWorldStateResponse response;
    const auto status = host.stub->ReadWorldState(context.get(), request, &response);
    return render("ReadWorldState", request, metadata, *context, status, response);
}

Exchange callWrite(const Host& host, const wire::WriteWorldStateRequest& request, const Metadata& metadata)
{
    auto context = contextOf(metadata);
    wire::WriteWorldStateResponse response;
    const auto status = host.stub->WriteWorldState(context.get(), request, &response);
    return render("WriteWorldState", request, metadata, *context, status, response);
}

Exchange callTime(const Host& host, const wire::ReadSimulationTimeRequest& request, const Metadata& metadata)
{
    auto context = contextOf(metadata);
    wire::ReadSimulationTimeResponse response;
    const auto status = host.stub->ReadSimulationTime(context.get(), request, &response);
    return render("ReadSimulationTime", request, metadata, *context, status, response);
}

/**
 * @brief Send the opted-in rows calls that another client of the server may make: a read the server serves, one it
 * refuses, and one whose client gives up at once. Each reply the server sends carries the acknowledgment.
 */
void optInCalls(const Host& host)
{
    Metadata keys{ { std::string(protocol::g_kHostContextMetadata), "1" },
                   { std::string(protocol::g_kReadRowsMetadata), "1" } };
    if (!host.accessToken.empty())
    {
        keys.emplace_back("isaac-world-state-access-token-bin", host.accessToken);
    }
    const auto rows = readPaths({ "mass", "ids" }, { "/World/Box", "/World/Crate" });
    const std::vector<std::tuple<wire::ReadWorldStateRequest, std::chrono::milliseconds, bool>> calls{
        { rows, 1000ms, false },
        { withHistory(rows, wire::LATEST_TIMESTAMPED), 1000ms, true },
        { rows, 1ms, false },
    };
    for (const auto& [request, budget, refused] : calls)
    {
        ::grpc::ClientContext context;
        context.set_deadline(std::chrono::system_clock::now() + budget);
        for (const auto& [key, value] : keys)
        {
            context.AddMetadata(key, value);
        }
        wire::ReadWorldStateResponse response;
        const auto status = host.stub->ReadWorldState(&context, request, &response);
        // A call that ran out of time may end before the server answers it.
        if (status.error_code() == ::grpc::StatusCode::DEADLINE_EXCEEDED)
        {
            continue;
        }
        std::optional<std::string> acknowledgment;
        for (const auto& [key, value] : context.GetServerTrailingMetadata())
        {
            if (std::string_view(key.data(), key.size()) == protocol::g_kHostContextMetadata)
            {
                acknowledgment = std::string(value.data(), value.size());
            }
        }
        CHECK_EQ(acknowledgment, std::optional<std::string>("rows"));
        // Once the simulation's close() has begun, its run no longer serves the context, whatever the form.
        if (!host.simulation->servedRun())
        {
            CHECK_EQ(status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        }
        else if (refused)
        {
            CHECK_EQ(status.error_code(), ::grpc::StatusCode::INVALID_ARGUMENT);
        }
    }
}

/** @brief The directory to record fixtures in, when ISAACSIM_RECORD_CONTEXT_GOLDENS names one. */
std::optional<std::filesystem::path> recordDirectory()
{
    const char* directory = std::getenv("ISAACSIM_RECORD_CONTEXT_GOLDENS");
    if (!directory || !*directory)
    {
        return std::nullopt;
    }
    return std::filesystem::path(directory);
}

std::vector<std::string> linesOf(const std::string& text)
{
    std::vector<std::string> lines;
    std::istringstream stream(text);
    for (std::string line; std::getline(stream, line);)
    {
        lines.push_back(std::move(line));
    }
    return lines;
}

/** @brief The first difference of two texts, with three lines of context on each side. */
std::string firstDifference(const std::string& expected, const std::string& actual)
{
    const auto expectedLines = linesOf(expected);
    const auto actualLines = linesOf(actual);
    size_t first = 0;
    while (first < expectedLines.size() && first < actualLines.size() && expectedLines[first] == actualLines[first])
    {
        ++first;
    }
    const size_t from = first > 3 ? first - 3 : 0;
    std::ostringstream text;
    // The exchange the line belongs to: the last step header at or before it.
    std::string step = "before the first step";
    for (size_t line = 0; line <= first && line < actualLines.size(); ++line)
    {
        if (actualLines[line].rfind("### ", 0) == 0)
        {
            step = actualLines[line];
        }
    }
    text << "first difference at line " << first + 1 << ", in " << step << "\n";
    const auto excerpt = [&](const char* label, const std::vector<std::string>& lines)
    {
        text << label << ":\n";
        for (size_t line = from; line < std::min(lines.size(), first + 4); ++line)
        {
            text << (line == first ? "> " : "  ") << lines[line] << "\n";
        }
    };
    excerpt("golden", expectedLines);
    excerpt("actual", actualLines);
    return text.str();
}

/**
 * @brief Attributes of g_kDifferentialStage that store text, which reads as path-dictionary ids (`uint64`) whose values
 * depend on what the process populated before, not on the server.
 */
const std::set<std::string> g_kStringAttributes{ "s", "ss", "sse" };

/**
 * @brief A reply's text with the numbers of every `uint64` column of a g_kStringAttributes attribute masked, each on
 * its own, so that the number of ids a row holds stays in the text.
 */
std::string idsMasked(const std::string& reply)
{
    std::istringstream lines(reply);
    std::string masked;
    bool strings = false;
    std::optional<size_t> idBlock;
    for (std::string line; std::getline(lines, line);)
    {
        const auto indent = std::min(line.find_first_not_of(' '), line.size());
        const auto text = line.substr(indent);
        if (text == "result_sets {")
        {
            strings = false;
        }
        else if (text.rfind("attributes: \"", 0) == 0)
        {
            strings = strings || g_kStringAttributes.count(text.substr(13, text.size() - 14)) != 0;
        }
        else if (strings && (text == "packed_uint64 {" || text == "packed_uint64_array {"))
        {
            idBlock = indent;
        }
        else if (idBlock && text == "}" && indent == *idBlock)
        {
            idBlock.reset();
        }
        else if (idBlock && text.rfind("values: [", 0) == 0)
        {
            // One `<id>` per comma-separated number of `values: [a, b, ...]`.
            const auto numbers = std::string_view(text).substr(9, text.size() - 10);
            std::string ids;
            if (!numbers.empty())
            {
                ids = "<id>";
                for (const auto character : numbers)
                {
                    if (character == ',')
                    {
                        ids += ", <id>";
                    }
                }
            }
            line = line.substr(0, indent) + "values: [" + ids + "]";
        }
        masked += line + "\n";
    }
    return masked;
}

/**
 * @brief The golden text of one scenario or case: records its exchanges and replies, then compares them with the
 * fixture, or writes it.
 */
class Golden
{
public:
    /**
     * @param[in] name The scenario's or case's name, which names its fixture.
     * @param[in] group The fixture's directory in keyless_goldens/context/, or empty for that directory itself.
     */
    explicit Golden(std::string name, std::string group = {})
        : m_name(std::move(name)), m_records(recordDirectory().has_value()), m_group(std::move(group))
    {
    }

    /** @brief Record a host action and the simulation's state after it. */
    void note(const Host& host, std::string_view action)
    {
        _header(std::string("host: ") + std::string(action));
        _state(host);
    }

    /** @brief Send a read and record it. */
    void read(const Host& host,
              std::string_view step,
              const wire::ReadWorldStateRequest& request,
              const Metadata& metadata = {})
    {
        _optInCalls(host);
        record(host, step, callRead(host, request, metadata));
    }

    /** @brief Send a write and record it; `settle` runs before the state is recorded, to wait for what it started. */
    void write(const Host& host,
               std::string_view step,
               const wire::WriteWorldStateRequest& request,
               const Metadata& metadata = {},
               const std::function<void()>& settle = {})
    {
        _optInCalls(host);
        auto exchange = callWrite(host, request, metadata);
        if (settle)
        {
            settle();
        }
        record(host, step, std::move(exchange));
    }

    /** @brief Send a ReadSimulationTime and record it. */
    void time(const Host& host, std::string_view step, const Metadata& metadata = {})
    {
        wire::ReadSimulationTimeRequest request;
        request.set_simulation_id("sim");
        _optInCalls(host);
        record(host, step, callTime(host, request, metadata));
    }

    /** @brief Record a call that finished already, from callRead(), callWrite() or callTime(). */
    void record(const Host& host, std::string_view step, Exchange exchange)
    {
        _header(step);
        m_text += exchange.text;
        _state(host);
    }

    /**
     * @brief Record a reply, or other text, that the case renders itself, such as replyOf()'s, with the
     * path-dictionary ids of g_kStringAttributes masked (idsMasked()).
     */
    void reply(std::string_view step, const std::string& text)
    {
        _header(step);
        m_text += idsMasked(text);
        if (!text.empty() && text.back() != '\n')
        {
            m_text += '\n';
        }
    }

    /** @brief Write the fixture, or compare with it. */
    void finish() const
    {
        const auto fileName = (m_group.empty() ? "" : m_group + "/") + m_name + ".txt";
        if (m_records)
        {
            const auto directory = *recordDirectory() / m_group;
            std::filesystem::create_directories(directory);
            std::ofstream file(directory / (m_name + ".txt"), std::ios::binary);
            file << m_text;
            file.close();
            REQUIRE_MESSAGE(!file.fail(), "cannot write " << (directory / fileName).string());
            MESSAGE("recorded " << (directory / fileName).string());
            return;
        }
        const auto path = isaacsim::common::test::resolveResourcePath(
            "isaacsim.context.remote", "keyless_goldens/context/" + fileName);
        std::ifstream file(path, std::ios::binary);
        std::string golden((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        // A checkout may convert the fixture's line ends.
        golden.erase(std::remove(golden.begin(), golden.end(), '\r'), golden.end());
        if (golden != m_text)
        {
            FAIL_CHECK("replies differ from " << path << "\n" << firstDifference(golden, m_text));
        }
    }

    /** @brief Whether this run records the fixture instead of comparing with it. */
    bool records() const
    {
        return m_records;
    }

private:
    static void _optInCalls(const Host& host)
    {
        if (host.optInTraffic)
        {
            optInCalls(host);
        }
    }

    void _header(std::string_view step)
    {
        m_text += "\n### " + std::to_string(++m_steps) + " " + std::string(step) + "\n";
    }

    void _state(const Host& host)
    {
        m_text += "simulation: " + std::string(stateName(host.simulation->getState())) + " at " +
                  std::to_string(host.simulation->getCurrentTime()) + "\n";
    }

    std::string m_name;
    bool m_records;
    /** @brief The fixture's directory in keyless_goldens/context/. */
    std::string m_group;
    std::string m_text;
    int m_steps = 0;
};

/** @brief The golden of a case that freezes replies develop's tests compared with a host without a context. */
Golden frozen(std::string name)
{
    return Golden(std::move(name), "frozen");
}

/** @brief Run a scenario with every server start, recording with the first when asked to. */
void runScenario(const std::string& scenario, const std::function<void(const ServerStart&, Golden&)>& body)
{
    for (const auto& start : serverStarts())
    {
        CAPTURE(start.name);
        Golden golden(scenario);
        body(start, golden);
        golden.finish();
        // The first start records the fixture.
        if (golden.records())
        {
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// Scenarios
// ---------------------------------------------------------------------------

const std::vector<std::string> g_kAll{ "mass", "velocity", "ids", "mode", "label", "xformOp:translate", "xformOp:orient" };

void plainRoute(const ServerStart& start, Golden& golden)
{
    Host host(start);
    // Before the first start: the initial world, with no time-to-ordinal mapping yet.
    golden.note(host, "created, before the first start");
    golden.time(host, "simulation time before the first start");
    golden.read(host, "untimed multi-attribute read before the first start", readPaths(g_kAll, { "/World/Box" }));
    golden.read(
        host, "mapping before the first start", readPaths({ "__sp:timeZeroOrdinal", "__sp:roleCount" }, { "/__sp" }));
    golden.read(
        host, "read at an explicit end before the first start", endingAt(readPaths({ "mass" }, { "/World/Box" }), 2));
    golden.write(host, "untimed write before the first start",
                 writeRequest({ "/World/Crate" }, { { "mass", floats({ 5.0f }) } }));

    REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
    golden.note(host, "step 25 ms");
    const auto mapping = host.mapping(g_kClockMappingAfterSetup);
    const int64_t initialWorld = mapping.timeZeroOrdinal - 1;
    const int64_t end20 = *mapping.getStepEnd(20'000'000);

    golden.time(host, "simulation time");
    golden.time(host, "simulation time with metadata of a participant that is not attached", g_kRemote);
    {
        wire::ReadSimulationTimeRequest request;
        request.set_simulation_id("sim");
        request.add_attributes("ticks");
        golden.record(host, "simulation time of an attribute", callTime(host, request, {}));
    }
    golden.read(host, "mapping", readPaths({ "__sp:timeZeroOrdinal", "__sp:roleCount" }, { "/__sp" }));
    golden.read(host, "untimed multi-attribute read", readPaths(g_kAll, { "/World/Box", "/World/Crate" }));
    golden.read(host, "untimed read of the clock", readPaths({ "usd-path", "ticks" }, { "/World/Clock" }));
    golden.read(host, "read at an explicit end", endingAt(readPaths({ "ticks", "mass" }, { "/World/Clock" }), end20));
    golden.read(host, "read at an explicit end of the latest step",
                endingAt(readPaths({ "ticks" }, { "/World/Clock" }), *mapping.getStepEnd(25'000'000)));
    golden.read(host, "read at the initial world after time zero",
                endingAt(readPaths({ "mass" }, { "/World/Box" }), initialWorld));
    golden.read(host, "read beyond progress without a wait",
                endingAt(readPaths({ "ticks" }, { "/World/Clock" }), *mapping.getStepEnd(90'000'000)));
    golden.read(host, "read beyond progress that idles out",
                endingAt(readPaths({ "ticks" }, { "/World/Clock" }), *mapping.getStepEnd(90'000'000), g_kIdleWaitMs));
    golden.read(host, "latest timestamped read",
                withHistory(readPaths({ "ticks", "mass" }, { "/World/Clock", "/World/Box", "/World/Crate" }),
                            wire::LATEST_TIMESTAMPED));
    golden.read(
        host, "latest timestamped read with paths",
        withHistory(readPaths({ "usd-path", "mass" }, { "/World/Box", "/World/Crate" }), wire::LATEST_TIMESTAMPED));
    golden.read(host, "read from a start ordinal without a history",
                startingAt(readPaths({ "ticks" }, { "/World/Clock" }), *mapping.getOrdinal(10'000'000, 0)));
    golden.read(host, "read from a start ordinal",
                withHistory(startingAt(readPaths({ "usd-path", "ticks", "mass" }, { "/World/Clock", "/World/Crate" }),
                                       *mapping.getOrdinal(10'000'000, 0)),
                            wire::LATEST_TIMESTAMPED));
    golden.read(
        host, "read from a start ordinal to an end",
        withHistory(startingAt(endingAt(readPaths({ "ticks" }, { "/World/Clock" }), end20), *mapping.getOrdinal(0, 0)),
                    wire::LATEST_TIMESTAMPED));
    golden.read(
        host, "predicate selection with paths", readRequest({ "usd-path", "mass" }, interfaces::Query().has("mass")));
    golden.read(host, "predicate selection without paths", readRequest({ "velocity" }, interfaces::Query().has("ids")));
    golden.read(host, "usd-path listing of a predicate", readRequest({ "usd-path" }, interfaces::Query().has("mode")));
    golden.read(host, "usd-path listing of a path list with a missing path",
                readPaths({ "usd-path" }, { "/World/Box", "/World/Missing", "/World/Cube" }));
    golden.read(host, "missing path", readPaths({ "mass" }, { "/World/Missing" }));
    golden.read(
        host, "path list with a missing path", readPaths({ "usd-path", "mass" }, { "/World/Box", "/World/Missing" }));
    golden.read(host, "prims without the attribute listed by path",
                readPaths({ "usd-path", "mode" }, { "/World/Box", "/World/Crate", "/World/Cube" }));
    golden.read(host, "duplicate paths", readPaths({ "mass", "mass" }, { "/World/Box", "/World/Box", "/World/Crate" }));
    golden.read(host, "ragged rows", readPaths({ "usd-path", "ids" }, { "/World/Box", "/World/Crate" }));
    golden.read(host, "values of two types", readPaths({ "usd-path", "value" }, { "/World/Box", "/World/Crate" }));
    golden.read(host, "schema fallbacks of unauthored attributes",
                readPaths({ "usd-path", "size", "visibility", "purpose" }, { "/World/Cube" }));
    golden.read(host, "schema fallback on an Xform", readPaths({ "visibility" }, { "/World/Box", "/World/Crate" }));
    golden.read(host, "unknown attribute", readPaths({ "noSuchAttribute" }, { "/World/Box" }));
    golden.read(host, "selecting every attribute", readPaths({ "*" }, { "/World/Box" }));
    golden.read(host, "invalid attribute name", readPaths({ "ma*ss" }, { "/World/Box" }));
    golden.read(host, "full history", withHistory(readPaths({ "mass" }, { "/World/Box" }), wire::FULL));
    golden.read(host, "start after end", startingAt(endingAt(readPaths({ "mass" }, { "/World/Box" }), end20), end20 + 1));
    golden.read(host, "negative ordinal", endingAt(readPaths({ "mass" }, { "/World/Box" }), -5));
    {
        wire::ReadWorldStateRequest continuation;
        continuation.set_simulation_id("sim");
        continuation.set_iterator("next");
        golden.read(host, "continuation", continuation);
    }
    {
        auto other = readPaths({ "mass" }, { "/World/Box" });
        other.set_simulation_id("other");
        golden.read(host, "another simulation", other);
    }

    // Writes, then a step that applies them.
    const int64_t input30 = *mapping.getOrdinal(30'000'000, 0);
    golden.write(host, "untimed multi-column write",
                 writeRequest({ "/World/Box", "/World/Crate" },
                              { { "mass", floats({ 6.0f, 7.0f }) }, { "velocity", float3s({ 1, 2, 3, 4, 5, 6 }) } }));
    golden.write(
        host, "untimed single-column write",
        writeRequest({ "/World/Cube" }, { { "size", interfaces::Values(array::Array(std::vector<double>{ 3.0 })) } }));
    golden.write(host, "untimed write of a prim written at the same input position",
                 writeRequest({ "/World/Box" }, { { "mass", floats({ 3.0f }) } }));
    golden.write(host, "write at a time",
                 writeRequest({ "/World/Crate" },
                              { { "label", interfaces::Values(interfaces::Values::StringList{ "crate" }) } }, input30));
    {
        auto request = writeRequest(
            { "/World/Box" }, { { "value", interfaces::Values(array::Array(std::vector<double>{ 2.5 })) } });
        request.set_simulation_time_ns(input30);
        golden.write(host, "write at a request time", request);
    }
    golden.write(host, "write at a past time",
                 writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } }, *mapping.getOrdinal(10'000'000, 0)));
    golden.write(host, "write at the initial world",
                 writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } }, initialWorld));
    golden.write(host, "write at an ordinal past position zero",
                 writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } }, end20 + mapping.roleCount));
    golden.write(host, "write with too few rows",
                 writeRequest({ "/World/Box", "/World/Crate" }, { { "mass", floats({ 1.0f }) } }));
    golden.write(
        host, "write keyed by another column",
        [&]
        {
            auto request = writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } });
            request.mutable_write(0)->mutable_update()->mutable_keys()->mutable_attribute()->set_attribute_name("name");
            return request;
        }());
    golden.write(host, "write without operations",
                 []
                 {
                     wire::WriteWorldStateRequest request;
                     request.set_simulation_id("sim");
                     return request;
                 }());
    golden.write(host, "write with mixed times",
                 [&]
                 {
                     auto request = writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } }, input30);
                     auto* second = request.add_write()->mutable_update();
                     keyUpdate(*second, { "/World/Crate" });
                     addColumns(*second, { { "mass", floats({ 1.0f }) } });
                     return request;
                 }());
    golden.write(host, "insert write",
                 [&]
                 {
                     auto request = writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } });
                     request.mutable_write(0)->mutable_update()->set_write_mode(wire::INSERT);
                     return request;
                 }());
    golden.write(host, "delete",
                 [&]
                 {
                     wire::WriteWorldStateRequest request;
                     request.set_simulation_id("sim");
                     request.add_write()->mutable_delete_()->add_delete_("mass");
                     return request;
                 }());
    golden.write(host, "advancing the time",
                 [&]
                 {
                     wire::WriteWorldStateRequest request;
                     request.set_simulation_id("sim");
                     request.add_write()->mutable_update_simulation_time_ns()->set_simulation_time_ns(end20);
                     return request;
                 }());
    golden.write(
        host, "write of the reserved root prim", writeRequest({ "/__sp" }, { { "__sp:roleCount", int64s({ 9 }) } }));
    golden.write(host, "write of a missing prim", writeRequest({ "/World/Missing" }, { { "mass", floats({ 1.0f }) } }));
    golden.write(host, "write of a mismatched type", writeRequest({ "/World/Box" }, { { "mode", floats({ 1.0f }) } }));

    REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
    golden.note(host, "step 10 ms");
    golden.read(host, "written values",
                withHistory(readPaths({ "usd-path", "mass", "velocity", "mode", "label", "value" },
                                      { "/World/Box", "/World/Crate" }),
                            wire::LATEST_TIMESTAMPED));
    golden.read(
        host, "written values from the write's ordinal",
        withHistory(startingAt(readPaths({ "usd-path", "label", "value" }, { "/World/Box", "/World/Crate" }), input30),
                    wire::LATEST_TIMESTAMPED));
}

/** @brief Stops a simulation when it goes out of scope, so a failed check cannot leave a step waiting. */
struct StopOnExit
{
    runtime::Simulation& simulation;
    ~StopOnExit()
    {
        simulation.stop();
    }
};

void participantRoute(const ServerStart& start, Golden& golden)
{
    HostOptions options;
    options.remoteParticipant = true;
    Host host(start, options);
    golden.note(host, "created, before the first start");
    golden.read(host, "run barrier before the first start", runBarrierRequest(g_kIdleWaitMs), g_kRunBarrier);
    golden.read(host, "unknown participant", runBarrierRequest(g_kIdleWaitMs),
                { { "participant_id", "ghost" }, { "isaac-component-run-barrier", "1" } });
    golden.read(host, "two participants", runBarrierRequest(g_kIdleWaitMs),
                { { "participant_id", "remote" }, { "participant_id", "ghost" } });

    // The step waits for the remote participant's activation at time zero, which this thread serves.
    auto stepping =
        std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(25'000'000)); });
    // A failed check stops the run, so the step returns and its future can be destroyed.
    const StopOnExit stopOnExit{ *host.simulation };
    const auto joinStep = [&]
    {
        const auto stepped = stepping.get();
        REQUIRE_MESSAGE(stepped, (stepped ? std::string() : stepped.getError().message));
    };
    // The remote participant's 30 Hz cadence: its view requests time zero, then 1/30 s.
    constexpr int64_t secondActivation = 33'333'333;
    golden.read(host, "run barrier", runBarrierRequest(g_kAnswerWaitMs), g_kRunBarrier);
    golden.read(host, "activation read before any step write", readRequest({}, std::nullopt, g_kAnswerWaitMs),
                g_kActivationRead);
    golden.read(host, "input read before the first activation", endingAt(readPaths({ "mass" }, { "/World/Box" }), -1),
                g_kRemote);
    golden.write(host, "step write at a future time", stepWriteRequest(g_kClockPeriod, 0, 9), stepAttempt(1));
    golden.write(host, "step write before the first activation", stepWriteRequest(-1, 0, std::nullopt), stepAttempt(1));
    golden.read(host, "activation read", readRequest({}, std::nullopt, g_kAnswerWaitMs), g_kActivationRead);
    golden.read(
        host, "input read", endingAt(readPaths({ "ticks", "mass" }, { "/World/Clock", "/World/Box" }), 0), g_kRemote);
    golden.read(
        host, "input read of a missing prim", endingAt(readPaths({ "mass" }, { "/World/Missing" }), 0), g_kRemote);
    golden.read(host, "input read without a time", readPaths({ "mass" }, { "/World/Box" }), g_kRemote);
    // These plain reads are made during the remote participant's activation, yet a host served with its context
    // answers them as outside calls. Its golden's ### 14-16 (context/participant_route.txt) are the
    // contract test of that limit, which RemoteContext.hpp, RemoteSimulationData.hpp and SimulationServer.hpp state.
    // Time zero is not readable while the remote participant's activation there is open: the initial world reads
    // the latest state, until the step write rolls it over.
    const auto mapping = host.mapping(g_kTwoParticipantMapping);
    const auto initialWorld =
        endingAt(readPaths({ "ticks", "mass" }, { "/World/Clock", "/World/Box" }), mapping.timeZeroOrdinal - 1);
    golden.read(host, "plain read at the initial world during the first activation", initialWorld);
    golden.read(host, "plain read at time zero during the first activation",
                endingAt(readPaths({ "ticks" }, { "/World/Clock" }), *mapping.getStepEnd(0)));
    golden.read(host, "untimed plain read during the first activation", readPaths({ "ticks" }, { "/World/Clock" }));
    golden.time(host, "simulation time during the first activation");
    golden.time(host, "simulation time with the bound participant's metadata during its activation", g_kRemote);
    golden.write(host, "step write", stepWriteRequest(0, secondActivation, 7), stepAttempt(1), joinStep);
    golden.read(host, "plain read at the initial world after the first activation", initialWorld);
    golden.write(host, "resend of the accepted step write", stepWriteRequest(0, secondActivation, 7), stepAttempt(1));
    golden.write(
        host, "another attempt after the accepted one", stepWriteRequest(0, secondActivation, 8), stepAttempt(2));
    golden.read(host, "activation read while paused", readRequest({}, std::nullopt, g_kIdleWaitMs), g_kActivationRead);
    golden.read(host, "plain read of the step write's output", readPaths({ "command" }, { "/World/Box" }));
    golden.time(host, "simulation time");

    host.simulation->stop();
    golden.note(host, "stop");
    golden.read(
        host, "activation read after the stop", readRequest({}, std::nullopt, g_kAnswerWaitMs), g_kActivationRead);
    golden.write(host, "step write after the stop", stepWriteRequest(0, secondActivation, 9), stepAttempt(3));
    golden.read(host, "plain read after the stop", readPaths({ "command" }, { "/World/Box" }));
    golden.time(host, "simulation time after the stop");
}

void controlRoute(const ServerStart& start, Golden& golden)
{
    Host host(start);
    const auto settle = [&] { REQUIRE(host.simulation->waitUntilPaused(interfaces::Duration(30s)).getValue()); };
    golden.note(host, "created, before the first start");
    golden.read(host, "change-wait read of any version", changeWaitRequest(0), changeWait(g_kAnyChangeVersion));
    golden.read(host, "change-wait read of the seen version", changeWaitRequest(0), changeWait(1));
    golden.read(host, "change-wait read that idles out", changeWaitRequest(g_kIdleWaitMs), changeWait(1));
    golden.read(host, "read without a change-wait version", changeWaitRequest(0), { { "participant_id", "__cp" } });
    golden.read(host, "change-wait version that is not a number", changeWaitRequest(0),
                { { "participant_id", "__cp" }, { "isaac-component-change-wait", "one" } });
    golden.read(
        host, "change-wait read with a time range", endingAt(changeWaitRequest(0), 5), changeWait(g_kAnyChangeVersion));
    golden.write(host, "pause while paused", commandRequest("paused", std::nullopt), { { "participant_id", "__cp" } });
    golden.write(
        host, "run until 25 ms", commandRequest("running", 25'000'000), { { "participant_id", "__cp" } }, settle);
    golden.read(host, "change-wait read after the run", changeWaitRequest(0), changeWait(g_kAnyChangeVersion));
    golden.write(host, "run-until time without a state", commandRequest(std::nullopt, 45'000'000),
                 { { "participant_id", "__cp" } }, settle);
    golden.write(host, "pause and run until 55 ms", commandRequest("paused", 55'000'000),
                 { { "participant_id", "__cp" } }, settle);
    golden.write(host, "run-until time already reached", commandRequest(std::nullopt, 10'000'000),
                 { { "participant_id", "__cp" } });
    golden.write(host, "no run-until time after a pause", commandRequest(std::nullopt, progression::g_kNoRunUntilNs),
                 { { "participant_id", "__cp" } });
    golden.write(host, "unknown state", commandRequest("sleeping", std::nullopt), { { "participant_id", "__cp" } });
    golden.write(host, "empty command", commandRequest(std::nullopt, std::nullopt), { { "participant_id", "__cp" } });
    golden.write(host, "command of another prim",
                 writeRequest({ "/World/Box" }, { { "__sp:requestedState", tokens({ "paused" }) } }),
                 { { "participant_id", "__cp" } });
    golden.write(host, "state given twice",
                 [&]
                 {
                     auto request = commandRequest("paused", std::nullopt);
                     addColumns(*request.mutable_write(0)->mutable_update(),
                                { { "__sp:requestedState", tokens({ "running" }) } });
                     return request;
                 }(),
                 { { "participant_id", "__cp" } });
    golden.read(host, "change-wait read before the stop", changeWaitRequest(0), changeWait(g_kAnyChangeVersion));
    golden.write(host, "stop", commandRequest("stopped", std::nullopt), { { "participant_id", "__cp" } });
    golden.write(
        host, "command after the stop", commandRequest("running", std::nullopt), { { "participant_id", "__cp" } });
    golden.read(host, "change-wait read after the stop", changeWaitRequest(0), changeWait(g_kAnyChangeVersion));
    golden.time(host, "simulation time after the stop");
    golden.read(host, "plain read after the stop", readPaths({ "ticks" }, { "/World/Clock" }));
}

void mappingGrowth(const ServerStart& start, Golden& golden)
{
    Host host(start);
    REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
    golden.note(host, "step 25 ms");
    const auto mapping = host.mapping(g_kClockMapping);
    golden.read(host, "mapping", readPaths({ "__sp:timeZeroOrdinal", "__sp:roleCount" }, { "/__sp" }));
    golden.time(host, "simulation time");

    REQUIRE(host.simulation->attachParticipant("late", std::make_shared<Clock>("/World/Crate", 0), 17));
    golden.note(host, "attach clock `late` at position 17, writing /World/Crate");
    REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
    golden.note(host, "step 25 ms");
    golden.read(
        host, "mapping after the attachment", readPaths({ "__sp:timeZeroOrdinal", "__sp:roleCount" }, { "/__sp" }));
    golden.time(host, "simulation time after the attachment");
    golden.read(
        host, "timestamped read of both clocks",
        withHistory(readPaths({ "usd-path", "ticks" }, { "/World/Clock", "/World/Crate" }), wire::LATEST_TIMESTAMPED));
    // Box and Crate keep their mass and velocity, so past ends stay readable for them.
    const std::vector<std::string> unchanged{ "usd-path", "mass", "velocity" };
    golden.read(host, "read at an end before the attachment",
                endingAt(readPaths(unchanged, { "/World/Box", "/World/Crate" }), *mapping.getStepEnd(20'000'000)));
    golden.read(host, "read at an end after the attachment",
                endingAt(readPaths(unchanged, { "/World/Box", "/World/Crate" }), *mapping.getStepEnd(40'000'000)));
    golden.read(host, "read of an attribute rewritten since a past end",
                endingAt(readPaths({ "ticks" }, { "/World/Clock" }), *mapping.getStepEnd(20'000'000)));
    golden.read(host, "read at the latest end after the attachment",
                endingAt(readPaths({ "usd-path", "ticks" }, { "/World/Clock", "/World/Crate" }),
                         *mapping.getStepEnd(50'000'000)));
    golden.read(host, "read from a start ordinal after the attachment",
                withHistory(startingAt(readPaths({ "usd-path", "ticks" }, { "/World/Clock", "/World/Crate" }),
                                       *mapping.getOrdinal(30'000'000, 0)),
                            wire::LATEST_TIMESTAMPED));
    golden.write(host, "write at a time after the attachment",
                 writeRequest({ "/World/Box" }, { { "mass", floats({ 8.0f }) } }, *mapping.getOrdinal(60'000'000, 0)));
    REQUIRE(host.simulation->step(interfaces::Duration(15'000'000)));
    golden.note(host, "step 15 ms");
    golden.read(
        host, "the write's value", withHistory(readPaths({ "mass" }, { "/World/Box" }), wire::LATEST_TIMESTAMPED));
}

void pausedLiveState(const ServerStart& start, Golden& golden)
{
    Host host(start);
    REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
    golden.note(host, "step 25 ms");
    const auto mapping = host.mapping(g_kClockMapping);
    const int64_t latest = *mapping.getStepEnd(25'000'000);
    golden.read(host, "sealed value", readPaths({ "mass", "mode" }, { "/World/Box" }));

    // Input authored while paused, after the last seal, is live on the stage before a step seals it.
    REQUIRE(host.context->write(interfaces::Query("/World/Box"), "mass", floats({ 9.0f })));
    golden.note(host, "write /World/Box mass 9 in-process, untimed");
    golden.write(host, "untimed write while paused", writeRequest({ "/World/Box" }, { { "mode", tokens({ "moved" }) } }));
    golden.read(host, "untimed read while paused", readPaths({ "mass", "mode" }, { "/World/Box" }));
    golden.read(
        host, "read at the latest end while paused", endingAt(readPaths({ "mass", "mode" }, { "/World/Box" }), latest));
    golden.read(host, "timestamped read while paused",
                withHistory(readPaths({ "mass", "mode" }, { "/World/Box" }), wire::LATEST_TIMESTAMPED));
    golden.read(
        host, "read from a start ordinal while paused",
        withHistory(startingAt(readPaths({ "mass", "mode" }, { "/World/Box" }), *mapping.getOrdinal(20'000'000, 0)),
                    wire::LATEST_TIMESTAMPED));
    golden.time(host, "simulation time while paused");

    REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
    golden.note(host, "step 10 ms");
    golden.read(host, "timestamped read after the step",
                withHistory(readPaths({ "mass", "mode" }, { "/World/Box" }), wire::LATEST_TIMESTAMPED));
}

/** @brief Calls made once the served simulation is closed, while the server still serves it. */
void afterClose(const Host& host, Golden& golden, int64_t end)
{
    golden.time(host, "simulation time after the close");
    golden.read(host, "untimed read after the close", readPaths({ "mass", "ticks" }, { "/World/Box", "/World/Clock" }));
    golden.read(host, "read at an end after the close", endingAt(readPaths({ "ticks" }, { "/World/Clock" }), end));
    golden.read(host, "timestamped read after the close",
                withHistory(readPaths({ "ticks" }, { "/World/Clock" }), wire::LATEST_TIMESTAMPED));
    golden.write(host, "untimed write after the close", writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } }));
    golden.read(host, "change-wait read after the close", changeWaitRequest(0), changeWait(g_kAnyChangeVersion));
    golden.write(
        host, "command after the close", commandRequest("running", std::nullopt), { { "participant_id", "__cp" } });
    golden.read(host, "run barrier after the close", runBarrierRequest(g_kIdleWaitMs), g_kRunBarrier);
}

void successfulClose(const ServerStart& start, Golden& golden)
{
    Host host(start);
    REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
    golden.note(host, "step 25 ms");
    const int64_t end = *host.mapping(g_kClockMapping).getStepEnd(20'000'000);
    REQUIRE(host.simulation->close());
    golden.note(host, "close, with the server still serving");
    afterClose(host, golden, end);
}

void failedClose(const ServerStart& start, Golden& golden)
{
    HostOptions options;
    options.clockCloseFailures = 1;
    Host host(start, options);
    REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
    golden.note(host, "step 25 ms");
    const int64_t end = *host.mapping(g_kClockMapping).getStepEnd(20'000'000);
    const auto closed = host.simulation->close();
    REQUIRE_FALSE(closed);
    golden.note(host, "close fails: " + closed.getError().message);
    afterClose(host, golden, end);
    REQUIRE(host.simulation->close());
    golden.note(host, "close again");
    golden.time(host, "simulation time after the second close");
}

void accessAndRoutes(const ServerStart& start, Golden& golden)
{
    HostOptions options;
    options.serveParticipants = false;
    options.acceptControl = false;
    options.accessToken = g_kToken;
    Host host(start, options);
    const Metadata token{ { "isaac-world-state-access-token-bin", g_kToken } };
    REQUIRE(host.simulation->step(interfaces::Duration(5'000'000)));
    golden.note(host, "step 5 ms");
    golden.read(host, "read without the token", readPaths({ "mass" }, { "/World/Box" }));
    golden.read(host, "read with another token", readPaths({ "mass" }, { "/World/Box" }),
                { { "isaac-world-state-access-token-bin", std::string(32, 'x') } });
    golden.read(
        host, "read with the token twice", readPaths({ "mass" }, { "/World/Box" }), { token.front(), token.front() });
    golden.read(host, "read with the token", readPaths({ "mass" }, { "/World/Box" }), token);
    golden.write(host, "write without the token", writeRequest({ "/World/Box" }, { { "mass", floats({ 1.0f }) } }));
    golden.time(host, "simulation time without the token");
    golden.time(host, "simulation time with the token", token);
    golden.read(host, "participant route without the token", runBarrierRequest(g_kIdleWaitMs), g_kRunBarrier);
    Metadata participant = g_kRunBarrier;
    participant.push_back(token.front());
    golden.read(host, "participant route of a server that serves none", runBarrierRequest(g_kIdleWaitMs), participant);
    golden.read(host, "control route of a server that accepts none", changeWaitRequest(0),
                { { "participant_id", "__cp" }, { "isaac-component-change-wait", "0" }, token.front() });
    golden.read(host, "empty participant", readPaths({ "mass" }, { "/World/Box" }),
                { { "participant_id", "" }, token.front() });
    golden.read(
        host, "participant route of another simulation",
        []
        {
            auto request = runBarrierRequest(g_kIdleWaitMs);
            request.set_simulation_id("other");
            return request;
        }(),
        participant);
}

void shutdownEndsWaitingRead(const ServerStart& start, Golden& golden)
{
    Host host(start);
    REQUIRE(host.simulation->step(interfaces::Duration(5'000'000)));
    golden.note(host, "step 5 ms");
    const auto request = endingAt(readPaths({ "ticks" }, { "/World/Clock" }),
                                  *host.mapping(g_kClockMapping).getStepEnd(90'000'000), g_kAnswerWaitMs);
    // A first call connects the channel, so the waiting read only has to reach the server.
    golden.time(host, "simulation time before the shutdown");
    const auto arrived = host.check->checkedCalls();
    auto waiting = std::async(std::launch::async, [&] { return callRead(host, request, {}); });
    // The read must be in the server when it shuts down: the listener hands it on once counted, and the shutdown waits
    // for a call in progress, which then ends its wait for progress.
    const auto deadline = std::chrono::steady_clock::now() + 30s;
    while (host.check->checkedCalls() == arrived && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(1ms);
    }
    REQUIRE_GT(host.check->checkedCalls(), arrived);
    host.grpcServer->shutdown();
    golden.record(host, "read waiting for progress when the server shuts down", waiting.get());
}

// ---------------------------------------------------------------------------
// Develop's differential of a server with and without its context, frozen as the context host's replies
// ---------------------------------------------------------------------------

/**
 * @brief The differential's stage: two prims that hold one attribute of each value class, with other values and
 * array lengths on `/D/B` (but for `sse`, whose lengths are equal), an attribute stored with two types (`mix`), and a
 * Cube whose `size` is its schema fallback.
 */
constexpr const char* g_kDifferentialStage = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "D"
{
    def Xform "A"
    {
        bool b = 1
        int i = -3
        int64 l = 9000000000
        uint u = 7
        uchar c = 200
        half h = 0.5
        float f = 1.25
        double d = 2.5
        int2 i2 = (1, 2)
        int3 i3 = (1, 2, 3)
        float3 f3 = (0.5, 0, -1)
        double3 d3 = (1, 2, 3)
        quatf q = (1, 0, 0, 0)
        matrix4d m = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (1, 2, 3, 1))
        token t = "idle"
        asset a = @./a.usd@
        string s = "text"
        string[] ss = ["x", "y"]
        string[] sse = ["x", "y"]
        token[] ts = ["p", "q"]
        bool[] ba = [1, 0]
        float[] fa = [1, 2, 3]
        float[] one = [4]
        int[] ia = [1, 2, 3]
        color3f[] col = [(1, 0, 0), (0, 1, 0)]
        point3f[] pts = [(0, 0, 0), (1, 1, 1), (2, 2, 2)]
        uint64 big = 18000000000000000000
        double mix = 1.5
    }

    def Xform "B"
    {
        bool b = 0
        int i = 4
        int64 l = -5
        uint u = 8
        uchar c = 1
        half h = 1.5
        float f = -1
        double d = 0.25
        int2 i2 = (3, 4)
        int3 i3 = (4, 5, 6)
        float3 f3 = (1, 1, 1)
        double3 d3 = (4, 5, 6)
        quatf q = (0, 1, 0, 0)
        matrix4d m = ((2, 0, 0, 0), (0, 2, 0, 0), (0, 0, 2, 0), (0, 0, 0, 1))
        token t = "busy"
        asset a = @./b.usd@
        string s = "other"
        string[] ss = ["z"]
        string[] sse = ["z", "w"]
        token[] ts = ["r"]
        bool[] ba = [0]
        float[] fa = [4, 5, 6]
        float[] one = [5]
        int[] ia = [4, 5, 6]
        color3f[] col = [(0, 0, 1), (1, 1, 1)]
        point3f[] pts = [(3, 3, 3)]
        uint64 big = 1
        int mix = 2
    }

    def Cube "C"
    {
    }
}

def Xform "World"
{
    def Xform "Clock"
    {
    }
}
)usda";

/** @brief The differential's value classes, as attribute names of g_kDifferentialStage. */
const std::vector<std::string> g_kDifferentialAttributes{ "b",  "i",   "l",  "u",   "c",   "h",   "f",
                                                          "d",  "i2",  "i3", "f3",  "d3",  "q",   "m",
                                                          "t",  "a",   "s",  "ss",  "sse", "ts",  "ba",
                                                          "fa", "one", "ia", "col", "pts", "big", "mix" };

/**
 * @brief Attributes stored as `uint64` whose untimed replies differ by encoding, as the plan's §4 names them: a
 * populated `string` reads as a path-dictionary id, and `uint64` as its numbers. The live read gives them per-prim
 * `packed_uint64_array` rows where the sealed state gives one `packed_uint64` column (the MR3a `uint64` id follow-up;
 * nameStoredTypes leaves them unnamed).
 */
const std::set<std::string> g_kIdAttributes{ "s", "big" };

/** @brief A reply as text, without the request. */
std::string replyOf(const Host& host, const wire::ReadWorldStateRequest& request, const Metadata& metadata = {})
{
    auto exchange = callRead(host, request, metadata).text;
    return exchange.substr(exchange.find("status:"));
}

/**
 * @brief A reply as replyOf() gives it, for a HAS predicate, whose prims a reply lists in no fixed order: the rows of
 * each result set sorted by `usd-path`, every column in that order, then the result sets by their first path.
 */
std::string rowsSortedReplyOf(const Host& host, const wire::ReadWorldStateRequest& request)
{
    auto context = contextOf({});
    wire::ReadWorldStateResponse response;
    const auto status = host.stub->ReadWorldState(context.get(), request, &response);
    // The first path of each result set, or none for a set without `usd-path`.
    std::vector<std::pair<std::string, wire::ResultSet>> sets;
    for (const auto& set : response.result_sets())
    {
        const auto& names = set.attributes();
        const auto column = std::find(names.begin(), names.end(), std::string(protocol::g_kPathAttribute));
        if (column == names.end())
        {
            sets.emplace_back(std::string(), set);
            continue;
        }
        const auto decoded = protocol::decodeValues(set.columns(static_cast<int>(column - names.begin())));
        REQUIRE(decoded.hasValue());
        const auto* paths = std::get_if<interfaces::Values::StringList>(&decoded.getValue().getStorage());
        REQUIRE(paths != nullptr);
        if (paths->empty())
        {
            sets.emplace_back(std::string(), set);
            continue;
        }
        std::vector<int> order(paths->size());
        for (size_t row = 0; row < order.size(); ++row)
        {
            order[row] = static_cast<int>(row);
        }
        std::stable_sort(order.begin(), order.end(),
                         [&](int left, int right)
                         { return (*paths)[static_cast<size_t>(left)] < (*paths)[static_cast<size_t>(right)]; });
        wire::ResultSet sorted = set;
        for (int index = 0; index < set.columns_size(); ++index)
        {
            auto* target = sorted.mutable_columns(index);
            target->Clear();
            // The order names each path's row, so a column with other rows would lose them unseen.
            REQUIRE_EQ(protocol::rowCount(set.columns(index)), static_cast<int>(paths->size()));
            REQUIRE(protocol::appendRows(set.columns(index), order, *target).hasValue());
        }
        sets.emplace_back((*paths)[static_cast<size_t>(order.front())], std::move(sorted));
    }
    std::stable_sort(
        sets.begin(), sets.end(), [](const auto& left, const auto& right) { return left.first < right.first; });
    response.clear_result_sets();
    for (auto& [first, set] : sets)
    {
        *response.add_result_sets() = std::move(set);
    }
    auto exchange = render("ReadWorldState", request, {}, *context, status, response).text;
    return exchange.substr(exchange.find("status:"));
}

/** @brief The read watermark a server reports: the latest ordinal its reads deliver. */
int64_t watermarkOf(const Host& host)
{
    wire::ReadSimulationTimeRequest request;
    request.set_simulation_id("sim");
    wire::ReadSimulationTimeResponse response;
    auto context = contextOf({});
    REQUIRE(host.stub->ReadSimulationTime(context.get(), request, &response).ok());
    return response.simulation_time_ns();
}

/** @brief Check that no result set of a reply reports an ordinal later than @p latest. */
void checkNoLaterSet(const Host& host, const wire::ReadWorldStateRequest& request, int64_t latest)
{
    auto context = contextOf({});
    wire::ReadWorldStateResponse response;
    const auto status = host.stub->ReadWorldState(context.get(), request, &response);
    REQUIRE_MESSAGE(status.ok(), status.error_message());
    for (const auto& set : response.result_sets())
    {
        CAPTURE(set.attributes(0));
        CHECK_LE(set.simulation_time_ns(), latest);
    }
}

/** @brief A host's options with the stage @p stage. */
HostOptions stageOptions(const char* stage)
{
    HostOptions options;
    options.stage = stage;
    return options;
}

/** @brief Numbers as text, for a golden. */
std::string numbersText(const std::vector<float>& numbers)
{
    std::ostringstream text;
    text << "[";
    for (size_t index = 0; index < numbers.size(); ++index)
    {
        text << (index ? ", " : "") << numbers[index];
    }
    text << "]";
    return text.str();
}

/** @brief The numbers of one column a context read, as float32. */
std::vector<float> numbersOf(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage()).toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
}

/**
 * @brief The engine differential's stage: two rigid bodies with an authored linear velocity (`vector3f`, a semantic
 * alias of `float3`) that the mock engine serves other values for, a `normal3f` alias only the stage holds, and
 * authored translations.
 */
constexpr const char* g_kEngineStage = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "R"
{
    def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        vector3f physics:velocity = (1, 2, 3)
        normal3f n = (0, 0, 1)
        double3 xformOp:translate = (1, 2, 3)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }

    def Xform "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        vector3f physics:velocity = (4, 5, 6)
        normal3f n = (1, 0, 0)
        double3 xformOp:translate = (4, 5, 6)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}

def Xform "World"
{
    def Xform "Clock"
    {
    }
}
)usda";

/** @brief g_kEngineStage with an articulation of one prismatic joint, which no engine here simulates. */
const std::string g_kArticulatedEngineStage = std::string(g_kEngineStage) + R"usda(
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    def PhysicsPrismaticJoint "Slide"
    {
    }
}
)usda";

/** @brief The linear velocity the mock engine serves for each body, not the one g_kEngineStage authors. */
const std::map<std::string, std::vector<float>> g_kEngineVelocities{ { "/R/A", { 11, 12, 13 } },
                                                                     { "/R/B", { 14, 15, 16 } } };

/** @brief The pose the mock engine holds for a body until it is written: (7, 8, 9) with the identity rotation. */
const std::vector<float> g_kEngineTransform{ 7, 8, 9, 0, 0, 0, 1 };

/** @brief The poses and forces written to the mock engine, by body, which RigidEngine forgets when it starts. */
struct EngineTransforms
{
    std::mutex mutex;
    std::map<std::string, std::vector<float>> written;
    /** @brief The forces written, which the engine takes but does not serve. */
    std::map<std::string, std::vector<float>> forces;
};

/** @brief The poses written to the mock engine, which every view of it shares. */
EngineTransforms& engineTransforms()
{
    static EngineTransforms s_transforms;
    return s_transforms;
}

/**
 * @brief Rigid-body view of RigidEngine: `velocities` (g_kEngineVelocities, angular zero), `transforms`, which it
 * also sets (g_kEngineTransform until written), and `forces`, which it only sets.
 */
class RigidView final : public manager::EntityView
{
public:
    explicit RigidView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        const auto& bodies = getPrimPathPatterns();
        const auto count = static_cast<int64_t>(bodies.size());
        setEntityCount(count);
        std::vector<float> velocities;
        for (const auto& body : bodies)
        {
            const auto served = g_kEngineVelocities.find(body);
            const auto linear = served == g_kEngineVelocities.end() ? std::vector<float>(3, 0.f) : served->second;
            velocities.insert(velocities.end(), linear.begin(), linear.end());
            velocities.insert(velocities.end(), { 0.f, 0.f, 0.f });
        }
        const auto specificationOf = [count](int64_t width)
        {
            registration::TensorSpecification specification;
            specification.dtype = array::Dtype::Float32();
            specification.shapeHint = { count, width };
            specification.supports = true;
            return specification;
        };
        registerImplementation("velocities",
                               manager::GetImplementationFunction(
                                   [velocities = std::move(velocities), count](const auto&, const auto&) {
                                       return array::Array(velocities).reshape(array::Shape({ count, 6 }));
                                   }),
                               specificationOf(6));
        registerImplementation("transforms",
                               manager::GetImplementationFunction(
                                   [bodies, count](const auto&, const auto&)
                                   {
                                       auto& engine = engineTransforms();
                                       const std::lock_guard<std::mutex> lock(engine.mutex);
                                       std::vector<float> transforms;
                                       for (const auto& body : bodies)
                                       {
                                           const auto written = engine.written.find(body);
                                           const auto& pose =
                                               written == engine.written.end() ? g_kEngineTransform : written->second;
                                           transforms.insert(transforms.end(), pose.begin(), pose.end());
                                       }
                                       return array::Array(transforms).reshape(array::Shape({ count, 7 }));
                                   }),
                               specificationOf(7));
        registerImplementation("transforms",
                               manager::SetImplementationFunction(
                                   [bodies](const array::Array& data, const auto&)
                                   {
                                       const auto poses =
                                           data.toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
                                       auto& engine = engineTransforms();
                                       const std::lock_guard<std::mutex> lock(engine.mutex);
                                       auto pose = poses.begin();
                                       for (const auto& body : bodies)
                                       {
                                           engine.written[body].assign(pose, pose + 7);
                                           pose += 7;
                                       }
                                   }),
                               specificationOf(7));
        registerImplementation("forces",
                               manager::SetImplementationFunction(
                                   [bodies](const array::Array& data, const auto&)
                                   {
                                       const auto forces =
                                           data.toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
                                       auto& engine = engineTransforms();
                                       const std::lock_guard<std::mutex> lock(engine.mutex);
                                       auto force = forces.begin();
                                       for (const auto& body : bodies)
                                       {
                                           engine.forces[body].assign(force, force + 3);
                                           force += 3;
                                       }
                                   }),
                               specificationOf(3));
    }
};

/**
 * @brief The active physics engine for the duration of a test, attached to no stage, so every context serves it: the
 * prims below `/R` are rigid bodies of RigidView, whose names the catalog lists as engine data.
 */
struct RigidEngine
{
    RigidEngine()
    {
        {
            auto& engine = engineTransforms();
            const std::lock_guard<std::mutex> lock(engine.mutex);
            engine.written.clear();
            engine.forces.clear();
        }
        registration::SimulationBackend backend;
        backend.simulationFunctions.initialize = [](void*, const char*) { return true; };
        backend.simulationFunctions.close = [] { return true; };
        backend.simulationFunctions.hasAttachedStage = [] { return false; };
        backend.simulationFunctions.getAttachedStage = []() -> int64_t { return 0; };
        id = registration::registerSimulation(backend, s_kName);
        REQUIRE(manager::PhysicsManager::getInstance().switchPhysicsEngine(s_kName));
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            s_kName, "rigid-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<RigidView>(paths); },
            std::unordered_set<std::string>{ "velocities", "transforms", "forces" });
        registry.registerEntityTypeResolver(
            s_kName,
            [](const std::vector<std::string>& paths)
            {
                const bool bodies =
                    !paths.empty() && std::all_of(paths.begin(), paths.end(),
                                                  [](const std::string& path) { return path.rfind("/R/", 0) == 0; });
                return bodies ? std::vector<std::string>{ "rigid-body" } : std::vector<std::string>{};
            });
    }

    ~RigidEngine()
    {
        auto& registry = registration::TensorRegistry::getInstance();
        registry.unregisterEntityTypeResolver(s_kName);
        registry.unregisterEntity(s_kName, "rigid-body");
        registration::unregisterSimulation(id);
    }

    RigidEngine(const RigidEngine&) = delete;
    RigidEngine& operator=(const RigidEngine&) = delete;

    static constexpr const char* s_kName = "context-goldens-engine";
    registration::SimulationId id;
};

/**
 * @brief Native participant that, once armed, holds its next activation open until released, so the run is in progress
 * at a sealed boundary meanwhile.
 */
class Gate final : public interfaces::IViewParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
    {
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + g_kClockPeriod;
        std::unique_lock<std::mutex> lock(m_mutex);
        if (m_armed)
        {
            m_entered = true;
            m_changed.notify_all();
            m_changed.wait(lock, [this] { return !m_armed; });
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    /** @brief Hold the next activation open. */
    void arm()
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        m_armed = true;
        m_entered = false;
    }

    /** @brief Wait until an armed activation is open; false if none opened in time. */
    bool waitEntered()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        return m_changed.wait_for(lock, 30s, [this] { return m_entered; });
    }

    /** @brief Let the open activation, and every later one, complete. */
    void release()
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        m_armed = false;
        m_changed.notify_all();
    }

private:
    interfaces::Timestamp m_next = 0;
    std::mutex m_mutex;
    std::condition_variable m_changed;
    bool m_armed = false;
    bool m_entered = false;
};

/**
 * @brief Releases gates when it leaves its scope, so a fatal assertion while a step is held open in one does not leave
 * the step's future waiting on it. Declare it after the futures, so that it releases the gates first.
 */
class GateRelease
{
public:
    explicit GateRelease(std::vector<std::shared_ptr<Gate>> gates) : m_gates(std::move(gates))
    {
    }

    ~GateRelease()
    {
        for (const auto& gate : m_gates)
        {
            gate->release();
        }
    }

    GateRelease(const GateRelease&) = delete;
    GateRelease& operator=(const GateRelease&) = delete;

private:
    std::vector<std::shared_ptr<Gate>> m_gates;
};

/** @brief A stage-free RemoteContext joined to the simulation @p host serves. */
std::shared_ptr<remote::RemoteContext> joinedOf(const Host& host)
{
    remote::RemoteContextConfig config;
    config.connection =
        transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(host.listener->getPort()) }).getValue();
    config.simulationId = "sim";
    config.stageFree = true;
    auto made = remote::makeRemoteContext(config);
    REQUIRE(made.hasValue());
    return made.getValue();
}

// ---------------------------------------------------------------------------
// Plain writes
// ---------------------------------------------------------------------------

/** @brief A write reply as text, without the request. */
std::string writeReplyOf(const Host& host, const wire::WriteWorldStateRequest& request)
{
    auto exchange = callWrite(host, request, {}).text;
    return exchange.substr(exchange.find("status:"));
}

/** @brief A write of one value column, given as protobuf text as a peer builds it, keyed by @p paths. */
wire::WriteWorldStateRequest rawWrite(const std::string& attribute,
                                      const std::string& column,
                                      std::vector<std::string> paths = { "/D/A", "/D/B" })
{
    wire::WriteWorldStateRequest request;
    request.set_simulation_id("sim");
    auto* update = request.add_write()->mutable_update();
    keyUpdate(*update, std::move(paths));
    auto* added = update->add_values();
    added->mutable_attribute()->set_attribute_name(attribute);
    REQUIRE(google::protobuf::TextFormat::ParseFromString(column, added->mutable_values()));
    return request;
}

/** @brief Values of one array, named with @p typeName when given. */
interfaces::Values named(array::Array values, std::optional<std::string> typeName)
{
    interfaces::Values named(std::move(values));
    named.setTypeName(std::move(typeName));
    return named;
}

/** @brief A stage whose prims store an attribute with types no single write can take: one lacks it. */
constexpr const char* g_kPartialStage = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "D"
{
    def Xform "A"
    {
    }

    def Xform "B"
    {
        int x = 2
    }
}

def Xform "World"
{
    def Xform "Clock"
    {
    }
}
)usda";


// ---------------------------------------------------------------------------
// The shapes omniverse-simulation peers send
// ---------------------------------------------------------------------------

/**
 * @brief The interop replay's stage: two rigid bodies with authored `float3` translations, as the ovphysx bridge writes
 * them, one with authored velocities and one without, a body whose translation is `double3`, an Xform the factory
 * sample drives as an articulation root, and a lamp of stage attributes.
 */
constexpr const char* g_kInteropStage = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "World"
{
    def Xform "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        float3 xformOp:translate = (1, 2, 3)
        quatf xformOp:orient = (1, 0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
        vector3f physics:velocity = (0.5, 0, 0)
        vector3f physics:angularVelocity = (0, 0.5, 0)
        bool physics:rigidBodyEnabled = 1
    }

    def Xform "Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        float3 xformOp:translate = (4, 5, 6)
        quatf xformOp:orient = (1, 0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
    }

    def Xform "Cart" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (7, 8, 9)
        quatf xformOp:orient = (1, 0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
    }

    def Xform "Arm"
    {
    }

    def Xform "Lamp"
    {
        float intensity = 1
        token visibility = "inherited"
    }

    def Xform "Clock"
    {
    }
}
)usda";

/** @brief A write request given as protobuf text, as a peer builds it, with the request's time set to @p ordinal. */
wire::WriteWorldStateRequest peerWrite(int64_t ordinal, const std::string& text)
{
    wire::WriteWorldStateRequest request;
    REQUIRE_MESSAGE(google::protobuf::TextFormat::ParseFromString(text, &request), text);
    request.set_simulation_id("sim");
    request.set_simulation_time_ns(ordinal);
    return request;
}

/** @brief An update of two prims, keyed by path, with the columns given as protobuf text. */
std::string bodyUpdate(const std::string& columns,
                       const std::string& first = "/World/Body",
                       const std::string& second = "/World/Other")
{
    return "write { update { keys { attribute { attribute_name: \"usd-path\" } values { packed_string { values: \"" +
           first + "\" values: \"" + second + "\" } } } " + columns + " } }";
}

/**
 * @brief The ovphysx bridge's pose packet (ovphysx_bridge_client.cpp:1246-1285) for the bodies, or for @p first and
 * @p second, with its reset column or not.
 */
std::string posePacket(bool reset, const std::string& first = "/World/Body", const std::string& second = "/World/Other")
{
    return bodyUpdate(
        std::string("values { attribute { attribute_name: \"xformOp:translate\" } values { packed_float3 { values { x: 7 "
                    "y: 8 z: 9 } values { x: 10 y: 11 z: 12 } } } } values { attribute { attribute_name: "
                    "\"xformOp:orient\" } values { packed_quatf { values { i: 0 j: 0 k: 1 r: 0 } values { i: 0 j: 1 k: 0 "
                    "r: 0 } } } }") +
            (reset ? " values { attribute { attribute_name: \"physics:reset\" } values { packed_bool { values: [true, "
                     "true] } } }" :
                     ""),
        first, second);
}

/** @brief The ovphysx bridge's velocity packet (ovphysx_bridge_client.cpp:1398-1433), with its reset column or not. */
std::string velocityPacket(bool reset)
{
    return bodyUpdate(
        std::string("values { attribute { attribute_name: \"physics:velocity\" } values { packed_float3 { values { x: 1 "
                    "y: 0 z: 0 } values { x: 2 y: 0 z: 0 } } } } values { attribute { attribute_name: "
                    "\"physics:angularVelocity\" } values { packed_float3 { values { x: 0 y: 0 z: 3 } values { x: 0 y: "
                    "0 z: 4 } } } }") +
        (reset ? " values { attribute { attribute_name: \"physics:reset\" } values { packed_bool { values: [true, "
                 "true] } } }" :
                 ""));
}

} // namespace

TEST_SUITE("isaacsim.context.remote.plain_reads")
{
    TEST_CASE("A context host's plain reads of every form and value class keep develop's replies")
    {
        Host host(serverStarts()[0], stageOptions(g_kDifferentialStage));
        const std::vector<std::string> both{ "/D/A", "/D/B" };
        const auto forms = [&](const std::string& attribute, std::optional<progression::TimeMapping> mapping)
        {
            std::vector<std::pair<std::string, wire::ReadWorldStateRequest>> requests{
                { "untimed", readPaths({ "usd-path", attribute }, both) },
                { "one prim", readPaths({ attribute }, { "/D/B" }) },
                { "predicate", readRequest({ "usd-path", attribute }, interfaces::Query().has(attribute)) },
                { "latest timestamped",
                  withHistory(readPaths({ "usd-path", attribute }, both), wire::LATEST_TIMESTAMPED) },
            };
            const int64_t end = mapping ? *mapping->getStepEnd(20'000'000) : 2;
            const int64_t initialWorld = mapping ? mapping->timeZeroOrdinal - 1 : 1;
            const int64_t start = mapping ? *mapping->getOrdinal(0, 0) : 1;
            requests.emplace_back("end ordinal", endingAt(readPaths({ "usd-path", attribute }, both), end));
            requests.emplace_back("initial world", endingAt(readPaths({ attribute }, both), initialWorld));
            requests.emplace_back(
                "start ordinal",
                withHistory(startingAt(readPaths({ "usd-path", attribute }, both), start), wire::LATEST_TIMESTAMPED));
            requests.emplace_back("timestamped to an end",
                                  withHistory(endingAt(readPaths({ attribute }, both), end), wire::LATEST_TIMESTAMPED));
            return requests;
        };
        const auto check = [&](Golden& golden, std::optional<progression::TimeMapping> mapping)
        {
            for (const auto& attribute : g_kDifferentialAttributes)
            {
                CAPTURE(attribute);
                for (const auto& [form, request] : forms(attribute, mapping))
                {
                    CAPTURE(form);
                    const auto reply = form == "predicate" ? rowsSortedReplyOf(host, request) : replyOf(host, request);
                    // Only the dense read without a time is live; a timestamped one reads the published values.
                    const bool untimed = !request.read().has_simulation_time_range() &&
                                         request.read().history() != wire::LATEST_TIMESTAMPED;
                    if (untimed && g_kIdAttributes.count(attribute) != 0)
                    {
                        CHECK_NE(reply.find("attributes: \"" + attribute + "\""), std::string::npos);
                        CHECK_NE(reply.find("packed_uint64_array"), std::string::npos);
                    }
                    golden.reply(attribute + ", " + form, reply);
                }
            }
            // Schema fallbacks that the sealed state holds too.
            for (const auto& [attribute, prim] :
                 { std::pair<std::string, std::string>{ "size", "/D/C" }, { "visibility", "/D/A" } })
            {
                CAPTURE(attribute);
                const auto reply = replyOf(host, readPaths({ attribute }, { prim }));
                CHECK_NE(reply.find("result_sets"), std::string::npos);
                golden.reply(attribute + " of " + prim, reply);
            }
        };
        SUBCASE("before the first start")
        {
            auto golden = frozen("plain_reads_before_the_first_start");
            check(golden, std::nullopt);
            golden.finish();
        }
        SUBCASE("paused after a step, nothing written since its seal")
        {
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            auto golden = frozen("plain_reads_paused");
            check(golden, host.mapping(g_kClockMapping));
            golden.finish();
            // No result set of an unbounded timestamped read reports an ordinal past the read watermark, schema
            // fallbacks included.
            for (const auto& attribute : { "size", "visibility" })
            {
                CAPTURE(attribute);
                checkNoLaterSet(
                    host, withHistory(readPaths({ "usd-path", attribute }, { "/D/C", "/D/A" }), wire::LATEST_TIMESTAMPED),
                    watermarkOf(host));
            }
        }
    }

    TEST_CASE("A context host reads the string names Isaac's schemas declare as text in every read form")
    {
        Host host(serverStarts()[0], stageOptions(ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "D"
{
    def Xform "A" (
        prepend apiSchemas = ["IsaacRobotAPI"]
    )
    {
        string isaac:description = "alpha"
        string isaac:version = "1"
        string[] isaac:changelog = ["a", "bb"]
    }
    def Xform "B" (
        prepend apiSchemas = ["IsaacRobotAPI"]
    )
    {
        string isaac:description = "beta"
        string[] isaac:changelog = []
    }
    def Xform "N"
    {
        float isaac:version = 1.5
    }
}

def Xform "World"
{
    def Xform "Clock"
    {
    }
}
)usda"));
        const std::vector<std::string> both{ "/D/A", "/D/B" };
        const auto check = [&](std::optional<progression::TimeMapping> mapping)
        {
            const int64_t end = mapping ? *mapping->getStepEnd(20'000'000) : 2;
            const int64_t initialWorld = mapping ? mapping->timeZeroOrdinal - 1 : 1;
            const int64_t start = mapping ? *mapping->getOrdinal(0, 0) : 1;
            for (const auto& [attribute, arm, text] :
                 { std::tuple<std::string, std::string, std::string>{ "isaac:description", "packed_string {", "beta" },
                   { "isaac:changelog", "packed_string_array {", "bb" } })
            {
                const std::vector<std::pair<std::string, wire::ReadWorldStateRequest>> forms{
                    { "untimed", readPaths({ "usd-path", attribute }, both) },
                    { "one prim", readPaths({ attribute }, { "/D/A" }) },
                    { "predicate", readRequest({ "usd-path", attribute }, interfaces::Query().has(attribute)) },
                    { "latest timestamped",
                      withHistory(readPaths({ "usd-path", attribute }, both), wire::LATEST_TIMESTAMPED) },
                    { "end ordinal", endingAt(readPaths({ "usd-path", attribute }, both), end) },
                    { "initial world", endingAt(readPaths({ attribute }, both), initialWorld) },
                    { "start ordinal", withHistory(startingAt(readPaths({ "usd-path", attribute }, both), start),
                                                   wire::LATEST_TIMESTAMPED) },
                    { "timestamped to an end",
                      withHistory(endingAt(readPaths({ attribute }, both), end), wire::LATEST_TIMESTAMPED) },
                };
                for (const auto& [form, request] : forms)
                {
                    // Before the first start, the simulation has no time-to-ordinal mapping for a time range.
                    if (!mapping && request.read().has_simulation_time_range())
                    {
                        continue;
                    }
                    CAPTURE(attribute);
                    CAPTURE(form);
                    const auto reply = form == "predicate" ? rowsSortedReplyOf(host, request) : replyOf(host, request);
                    CAPTURE(reply);
                    // Once time zero is readable, the initial world is refused for every attribute, as develop does.
                    if (form == "initial world" &&
                        reply.find("The initial world is not readable once the simulation can read time zero") !=
                            std::string::npos)
                    {
                        continue;
                    }
                    CHECK_NE(reply.find(arm), std::string::npos);
                    // One prim reads /D/A's values; the others include /D/B's.
                    const auto expected = form != "one prim"             ? std::vector<std::string>{ text } :
                                          attribute == "isaac:changelog" ? std::vector<std::string>{ "a", "bb" } :
                                                                           std::vector<std::string>{ "alpha" };
                    for (const auto& value : expected)
                    {
                        CHECK_NE(reply.find("\"" + value + "\""), std::string::npos);
                    }
                    CHECK_EQ(reply.find("packed_uint64"), std::string::npos);
                }
            }
            // A declared string beside a float: the server answers each type in its own result set.
            const auto mixed = replyOf(host, readPaths({ "isaac:version" }, { "/D/A", "/D/N" }));
            CAPTURE(mixed);
            CHECK_NE(mixed.find("packed_string {"), std::string::npos);
            CHECK_NE(mixed.find("packed_float {"), std::string::npos);
        };
        SUBCASE("before the first start")
        {
            check(std::nullopt);
        }
        SUBCASE("paused after a step")
        {
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            check(host.mapping(g_kClockMapping));
        }
    }

    TEST_CASE("A context host's engine data, poses and semantic aliases keep develop's replies")
    {
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kEngineStage));
        const auto gate = std::make_shared<Gate>();
        REQUIRE(host.simulation->attachParticipant("gate", gate, 2));
        const std::vector<std::string> both{ "/R/A", "/R/B" };
        const auto forms = [&](const std::string& attribute)
        {
            const auto mapping = host.mapping(g_kEngineMapping);
            const int64_t end = *mapping.getStepEnd(20'000'000);
            return std::vector<std::pair<std::string, wire::ReadWorldStateRequest>>{
                { "untimed", readPaths({ "usd-path", attribute }, both) },
                { "one prim", readPaths({ attribute }, { "/R/B" }) },
                { "predicate", readRequest({ "usd-path", attribute }, interfaces::Query().has(attribute)) },
                { "latest timestamped",
                  withHistory(readPaths({ "usd-path", attribute }, both), wire::LATEST_TIMESTAMPED) },
                { "end ordinal", endingAt(readPaths({ "usd-path", attribute }, both), end) },
                { "start ordinal",
                  withHistory(startingAt(readPaths({ "usd-path", attribute }, both), *mapping.getOrdinal(0, 0)),
                              wire::LATEST_TIMESTAMPED) },
                { "timestamped to an end",
                  withHistory(endingAt(readPaths({ attribute }, both), end), wire::LATEST_TIMESTAMPED) },
            };
        };
        // What each reply holds, by name, beside its frozen text.
        enum class Expected
        {
            // The values the sealed state holds.
            eSealed,
            // B1, engine data while paused: the engine's values, in the arm and type the stage declares.
            eEngineValues,
            // B3, engine data during a run or at a time: left out with the context's reason.
            eLeftOut,
            // B1, derived values: world poses, and rigid-body poses where the simulation derives none (at a time, or of
            // every prim a HAS predicate lists).
            eDerived,
            // Derived world poses at a time or during a run: absent, and the context says why.
            eUnpublishedDerived,
            // A HAS predicate on an attribute the stage generates, during a run: refused as one the published state
            // cannot select.
            eRefusedPredicate,
        };
        const auto expected = [](bool running, const std::string& attribute, const std::string& form)
        {
            const bool dense = form == "untimed" || form == "one prim";
            const bool timestamped = form != "end ordinal" && form != "predicate" && !dense;
            if (attribute == "n")
            {
                return Expected::eSealed;
            }
            if (attribute == "physics:velocity")
            {
                return !running && (dense || form == "predicate") ? Expected::eEngineValues : Expected::eLeftOut;
            }
            if (running && form == "predicate")
            {
                return Expected::eRefusedPredicate;
            }
            if (attribute == "rigid-body:transforms")
            {
                if (form == "predicate" || timestamped)
                {
                    return Expected::eDerived;
                }
                return !running && dense ? Expected::eEngineValues : Expected::eSealed;
            }
            return !running && (dense || form == "predicate") ? Expected::eDerived : Expected::eUnpublishedDerived;
        };
        // During a run a read without an end refuses engine data as running; with one, as unpublished.
        const auto reasonOf = [](bool running, const std::string& form)
        {
            return running && form != "end ordinal" && form != "timestamped to an end" ?
                       std::string("isaacsim-status-details: simulation_running") :
                       std::string("isaacsim-status-details: unpublished");
        };
        const auto check = [&](Golden& golden, bool running)
        {
            for (const auto& attribute :
                 { std::string("physics:velocity"), std::string("rigid-body:transforms"),
                   std::string("xform:world:position"), std::string("xform:world:orientation"), std::string("n") })
            {
                CAPTURE(attribute);
                const auto selected = "attributes: \"" + attribute + "\"";
                for (const auto& [form, request] : forms(attribute))
                {
                    CAPTURE(form);
                    const auto reply = form == "predicate" ? rowsSortedReplyOf(host, request) : replyOf(host, request);
                    golden.reply(attribute + ", " + form, reply);
                    switch (expected(running, attribute, form))
                    {
                    case Expected::eSealed:
                    case Expected::eEngineValues:
                        break;
                    case Expected::eLeftOut:
                        CHECK_NE(reply.find(reasonOf(running, form)), std::string::npos);
                        CHECK_EQ(reply.find(selected), std::string::npos);
                        break;
                    case Expected::eDerived:
                        CHECK_NE(reply.find(selected), std::string::npos);
                        break;
                    case Expected::eUnpublishedDerived:
                        CHECK_NE(reply.find("  isaacsim-status-details: unpublished\n"), std::string::npos);
                        CHECK_EQ(reply.find(selected), std::string::npos);
                        break;
                    case Expected::eRefusedPredicate:
                        CHECK_EQ(reply.rfind("status: 12\n", 0), 0);
                        CHECK_NE(reply.find("which the stage resolves itself"), std::string::npos);
                        break;
                    }
                }
            }
        };
        const auto untimed = [&](const std::string& attribute) {
            return replyOf(host, readPaths({ "usd-path", attribute }, both));
        };

        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        SUBCASE("paused after a step")
        {
            auto golden = frozen("engine_reads_paused");
            check(golden, false);
            golden.finish();
            // The engine's values, named with the alias the stage declares; the stage's alias keeps its name.
            const auto velocity = untimed("physics:velocity");
            CHECK_NE(velocity.find("x: 14"), std::string::npos);
            CHECK_NE(velocity.find("type_name: \"vector3f\""), std::string::npos);
            CHECK_NE(untimed("rigid-body:transforms").find("[7, 8, 9, 0, 0, 0, 1]"), std::string::npos);
            CHECK_NE(untimed("n").find("type_name: \"normal3f\""), std::string::npos);
        }
        SUBCASE("running, at a sealed boundary")
        {
            gate->arm();
            auto stepping =
                std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(10'000'000)); });
            const GateRelease releasing({ gate });
            const auto release = [&]
            {
                gate->release();
                CHECK(stepping.get());
            };
            if (!gate->waitEntered())
            {
                release();
                FAIL("a step did not open the gate's activation");
            }
            auto golden = frozen("engine_reads_running");
            check(golden, true);
            CHECK_NE(untimed("n").find("type_name: \"normal3f\""), std::string::npos);
            release();
            golden.finish();
        }
    }

    TEST_CASE("A joined context's batch of poses during a run reads develop's poses from a context host")
    {
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kEngineStage));
        const auto gate = std::make_shared<Gate>();
        REQUIRE(host.simulation->attachParticipant("gate", gate, 2));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto joined = joinedOf(host);
        gate->arm();
        auto stepping =
            std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(10'000'000)); });
        const auto release = [&]
        {
            gate->release();
            CHECK(stepping.get());
        };
        if (!gate->waitEntered())
        {
            release();
            FAIL("a step did not open the gate's activation");
        }
        // The context's table refuses poses derived from what the run published; the batch reads the sealed state.
        const interfaces::Query bodies(std::vector<std::string>{ "/R/A", "/R/B" });
        const auto poses = joined->readBatch(bodies, { "rigid-body:transforms" });
        release();
        REQUIRE_MESSAGE(poses.hasValue(), (poses ? std::string() : poses.getError().message));
        REQUIRE_EQ(poses.getValue().size(), 1);
        auto golden = frozen("joined_poses_running");
        golden.reply("rigid-body:transforms", numbersText(numbersOf(poses.getValue()[0])));
        golden.finish();
        CHECK(joined->close());
    }

    TEST_CASE("A context host reads a path list that names the reserved prim through the context, at one sealed state")
    {
        const std::vector<std::string> mapping{ "__sp:timeZeroOrdinal", "__sp:roleCount" };
        SUBCASE("the reserved prim, its attributes and its descendants")
        {
            Host host(serverStarts()[0], stageOptions(g_kDifferentialStage));
            auto golden = frozen("reserved_prim_reads");
            // Before the first start the run has no time-to-ordinal mapping, so no state to read at.
            golden.reply("before the first start: the reserved prim", replyOf(host, readPaths(mapping, { "/__sp" })));
            golden.reply("before the first start: mixed with an ordinary prim",
                         replyOf(host, readPaths({ "usd-path", "__sp:timeZeroOrdinal", "f" }, { "/D/A", "/__sp" })));
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            // A derived pose only the live state holds: a read without the reserved prim serves it.
            const std::string live = "xform:local:translation";
            CHECK_NE(replyOf(host, readPaths({ "usd-path", live }, { "/D/A" })).find("attributes: \"" + live + "\""),
                     std::string::npos);
            const std::vector<std::pair<std::string, wire::ReadWorldStateRequest>> requests{
                { "the reserved prim", readPaths(mapping, { "/__sp" }) },
                { "mixed with an ordinary prim",
                  readPaths({ "usd-path", "__sp:timeZeroOrdinal", "f", live }, { "/D/A", "/__sp" }) },
                { "a descendant", readPaths({ "usd-path", "__sp:position", live }, { "/__sp/clock", "/D/A" }) },
                { "repeated", readPaths(mapping, { "/__sp", "/__sp" }) },
                { "an ordinary attribute of the reserved prim", readPaths({ "f" }, { "/__sp" }) },
                { "a reserved name on an ordinary prim", readPaths({ "__sp:timeZeroOrdinal" }, { "/D/A" }) },
                { "a near-prefix prim", readPaths({ "usd-path", "f" }, { "/__spx", "/D/A" }) },
                { "a predicate on a reserved name",
                  readRequest({ "usd-path" }, interfaces::Query().has("__sp:roleCount")) },
                { "paths only", readPaths({ "usd-path" }, { "/__sp", "/D/A", "/__sp/clock" }) },
                { "paths and a live-only attribute", readPaths({ "usd-path", live }, { "/__sp", "/D/A", "/__sp/clock" }) },
                { "timestamped", withHistory(readPaths(mapping, { "/__sp" }), wire::LATEST_TIMESTAMPED) },
                { "a schema fallback", readPaths({ "usd-path", "size" }, { "/__sp", "/D/C" }) },
                { "at an end", endingAt(readPaths({ "usd-path", "__sp:roleCount", "f" }, { "/__sp", "/D/A" }),
                                        *host.mapping(g_kClockMapping).getStepEnd(20'000'000)) },
            };
            for (const auto& [name, request] : requests)
            {
                CAPTURE(name);
                golden.reply(name, replyOf(host, request));
            }
            golden.finish();
        }
        SUBCASE("a rigid body's derived pose and authored engine field")
        {
            Host host(serverStarts()[0], stageOptions(g_kEngineStage));
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            auto golden = frozen("reserved_prim_reads_of_a_body");
            for (const auto& attribute : { "rigid-body:transforms", "physics:velocity", "visibility" })
            {
                CAPTURE(attribute);
                golden.reply(attribute,
                             replyOf(host, readPaths({ "usd-path", "__sp:roleCount", attribute }, { "/__sp", "/R/A" })));
            }
            golden.finish();
        }
    }

    TEST_CASE("A context host's timestamped reads during the first activation report no set past their end")
    {
        HostOptions options;
        options.remoteParticipant = true;
        Host host(serverStarts()[0], options);
        // The step waits for the remote participant's activation at time zero, which this thread serves.
        auto stepping =
            std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(25'000'000)); });
        const StopOnExit stopOnExit{ *host.simulation };
        auto barrier = contextOf(g_kRunBarrier);
        wire::ReadWorldStateResponse bound;
        REQUIRE(host.stub->ReadWorldState(barrier.get(), runBarrierRequest(g_kAnswerWaitMs), &bound).ok());
        // The write before the first activation asks for it; the activation read then waits for it.
        auto asking = contextOf(stepAttempt(1));
        wire::WriteWorldStateResponse asked;
        REQUIRE(host.stub->WriteWorldState(asking.get(), stepWriteRequest(-1, 0, std::nullopt), &asked).ok());
        auto activation = contextOf(g_kActivationRead);
        wire::ReadWorldStateResponse activated;
        REQUIRE(
            host.stub->ReadWorldState(activation.get(), readRequest({}, std::nullopt, g_kAnswerWaitMs), &activated).ok());
        const auto mapping = host.mapping(g_kTwoParticipantMapping);
        const int64_t initialWorld = mapping.timeZeroOrdinal - 1;
        // `size` is the Cube's schema fallback, which the context stamps with time zero; `/World/Box` has none.
        // `mass` mixes authored prims with one that lacks it.
        for (const auto& [attribute, prims] :
             { std::pair<std::string, std::vector<std::string>>{ "size", { "/World/Cube", "/World/Box" } },
               { "visibility", { "/World/Box", "/World/Cube" } },
               { "mass", { "/World/Box", "/World/Cube", "/World/Crate" } } })
        {
            CAPTURE(attribute);
            const auto read = readPaths({ "usd-path", attribute }, prims);
            checkNoLaterSet(host, withHistory(endingAt(read, initialWorld), wire::LATEST_TIMESTAMPED), initialWorld);
            checkNoLaterSet(host, withHistory(read, wire::LATEST_TIMESTAMPED), watermarkOf(host));
        }
        auto ending = contextOf(stepAttempt(1));
        wire::WriteWorldStateResponse written;
        REQUIRE(host.stub->WriteWorldState(ending.get(), stepWriteRequest(0, 33'333'333, 7), &written).ok());
        const auto stepped = stepping.get();
        REQUIRE_MESSAGE(stepped, (stepped ? std::string() : stepped.getError().message));
    }

    TEST_CASE(
        "A joined context's batch of authored velocities from a paused context host without an active engine allows "
        "the scalar fallback, and each column reads develop's values")
    {
        Host host(serverStarts()[0], stageOptions(g_kEngineStage));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto joined = joinedOf(host);
        const interfaces::Query bodies(std::vector<std::string>{ "/R/A", "/R/B" });
        const std::vector<std::string> fields{ "physics:velocity", "physics:angularVelocity" };
        // The context declines the table to the scalar fallback without an engine, as host code's batch, so the
        // caller reads each column on its own.
        const auto batch = joined->readBatch(bodies, fields);
        REQUIRE_FALSE(batch.hasValue());
        CHECK_UNARY(interfaces::details::allowsScalarFallback(batch.getError()));
        auto golden = frozen("joined_authored_velocities");
        for (size_t column = 0; column < fields.size(); ++column)
        {
            const auto single = joined->read(bodies, fields[column]);
            REQUIRE_MESSAGE(single.hasValue(), (single ? std::string() : single.getError().message));
            if (column == 0)
            {
                CHECK_EQ(numbersOf(single.getValue()), std::vector<float>{ 1, 2, 3, 4, 5, 6 });
            }
            golden.reply(fields[column], numbersText(numbersOf(single.getValue())));
        }
        golden.finish();
        CHECK(joined->close());
    }

    TEST_CASE(
        "A joined context's batch of a stage attribute and live engine velocities from a paused context host allows "
        "the scalar fallback, and each column reads develop's values")
    {
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kEngineStage));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto joined = joinedOf(host);
        const interfaces::Query bodies(std::vector<std::string>{ "/R/A", "/R/B" });
        // Physics serves the velocities but not `n`, so the context declines the table to the scalar fallback, as
        // host code's batch; the engine's velocities are live values, which no published state holds.
        const std::vector<std::string> fields{ "n", "physics:velocity" };
        const auto batch = joined->readBatch(bodies, fields);
        REQUIRE_FALSE(batch.hasValue());
        CHECK_UNARY(interfaces::details::allowsScalarFallback(batch.getError()));
        const auto stage = joined->read(bodies, fields[0]);
        REQUIRE_MESSAGE(stage.hasValue(), (stage ? std::string() : stage.getError().message));
        const auto velocities = joined->read(bodies, fields[1]);
        REQUIRE_MESSAGE(velocities.hasValue(), (velocities ? std::string() : velocities.getError().message));
        CHECK_EQ(numbersOf(velocities.getValue()), std::vector<float>{ 11, 12, 13, 14, 15, 16 });
        // The stage attribute reads develop's sealed value.
        auto golden = frozen("joined_stage_and_engine_columns");
        golden.reply("n", numbersText(numbersOf(stage.getValue())));
        golden.finish();
        CHECK(joined->close());
    }
}

TEST_SUITE("isaacsim.context.remote.plain_writes")
{
    TEST_CASE("A context host decodes a write as develop did, and stores develop's values after the next step")
    {
        struct Case
        {
            std::string attribute;
            std::string raw;
            std::optional<interfaces::Values> built;
        };
        const std::string pair3 = "values { x: 1 y: 2 z: 3 } values { x: 4 y: 5 z: 6 }";
        const std::vector<Case> cases{
            // Each arm as a peer sends it, without a name and with one.
            { "f", "packed_float { values: [9, 8] }", std::nullopt },
            { "f", "packed_float { values: [9, 8] } type_name: \"float\"", std::nullopt },
            { "d", "packed_double { values: [9, 8] } type_name: \"double\"", std::nullopt },
            { "i", "packed_int { values: [7, 8] }", std::nullopt },
            { "l", "packed_int64 { values: [7, 8] }", std::nullopt },
            { "b", "packed_bool { values: [false, true] }", std::nullopt },
            { "t", "packed_token { values: [\"a\", \"b\"] }", std::nullopt },
            { "t", "packed_string { values: [\"a\", \"b\"] }", std::nullopt },
            { "s", "packed_string { values: [\"a\", \"b\"] }", std::nullopt },
            { "d3", "packed_double3 { " + pair3 + " }", std::nullopt },
            // Stored with another width, or as an alias of the arm's type.
            { "d", "packed_float { values: [9, 8] }", std::nullopt },
            { "f", "packed_double { values: [9, 8] }", std::nullopt },
            { "i", "packed_int64 { values: [7, 8] }", std::nullopt },
            { "f3", "packed_double3 { " + pair3 + " }", std::nullopt },
            { "d3", "packed_float3 { " + pair3 + " }", std::nullopt },
            { "f3", "packed_float3 { " + pair3 + " } type_name: \"vector3f\"", std::nullopt },
            { "f3", "packed_float3 { " + pair3 + " } type_name: \"color3f\"", std::nullopt },
            // An incompatible alias, an unknown semantic name, an attribute the prims lack.
            { "f", "packed_float { values: [9, 8] } type_name: \"token\"", std::nullopt },
            { "f3", "packed_float3 { " + pair3 + " } type_name: \"foo3f\"", std::nullopt },
            { "fresh", "packed_float3 { " + pair3 + " } type_name: \"color3f\"", std::nullopt },
            { "fresh2", "packed_float { values: [9, 8] }", std::nullopt },
            // No arm, and too few rows.
            { "f", "type_name: \"float\"", std::nullopt },
            { "f", "packed_float { values: [9] }", std::nullopt },
            // Values a local client encodes.
            { "f3", "",
              named(array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }).reshape(array::Shape({ 2, 3 })), "float3") },
            { "d3", "",
              named(array::Array(std::vector<double>{ 1, 2, 3, 4, 5, 6 }).reshape(array::Shape({ 2, 3 })), std::nullopt) },
            { "fa", "",
              named(array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }).reshape(array::Shape({ 2, 3 })), std::nullopt) },
            { "col", "",
              named(array::Array(std::vector<float>{ 1, 0, 0, 0, 1, 0 }).reshape(array::Shape({ 2, 1, 3 })), "color3f[]") },
            { "q", "",
              named(array::Array(std::vector<float>{ 0, 0, 0, 1, 0, 1, 0, 0 }).reshape(array::Shape({ 2, 4 })), "quatf") },
            {
                "t",
                "",
                interfaces::Values(interfaces::Values::StringList{ "a", "b" }),
            },
        };
        // An untyped string or row of numbers is written untyped, as host code writes it, so the token and double3
        // attributes take the untyped strings and the float64 rows that develop refused for the arm's type.
        Host host(serverStarts()[0], stageOptions(g_kDifferentialStage));
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        auto golden = frozen("decoded_writes");
        for (const auto& written : cases)
        {
            CAPTURE(written.attribute);
            CAPTURE(written.raw);
            const auto request = written.built ?
                                     writeRequest({ "/D/A", "/D/B" }, { { written.attribute, *written.built } }) :
                                     rawWrite(written.attribute, written.raw);
            const auto name = written.attribute + " " + (written.built ? std::string("built") : written.raw);
            // The context takes the write while paused, for the next step.
            golden.reply("write " + name, writeReplyOf(host, request));
            REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
            const auto stored = readPaths({ written.attribute }, { "/D/A", "/D/B" });
            golden.reply("stored " + name, replyOf(host, endingAt(stored, watermarkOf(host))));
        }
        golden.finish();
    }

    TEST_CASE("A context host refuses a column written twice at one input position once the run started")
    {
        Host host(serverStarts()[0], stageOptions(g_kDifferentialStage));
        const auto batch = [](const std::string& first, const std::string& second) {
            return writeRequest({ "/D/A", "/D/B" }, { { first, floats({ 1, 2 }) }, { second, floats({ 3, 4 }) } });
        };
        const auto single = [](const std::string& attribute) {
            return writeRequest({ "/D/A" }, { { attribute, floats({ 5 }) } });
        };
        auto golden = frozen("written_twice");
        bool started = false;
        const auto status = [](const std::string& reply) { return reply.substr(0, reply.find('\n')); };
        // Before the first start, each request's status: a single write of an attribute the prim holds authors the
        // stage, and a later one replaces it; one of an attribute it lacks is the run's input at time zero, as is a
        // batch of plain stage attributes, which a second write of a column at that position conflicts with
        // (ABORTED).
        const auto sequence = [&](const std::string& name, const std::vector<wire::WriteWorldStateRequest>& requests,
                                  const std::vector<std::string>& beforeStart)
        {
            std::vector<std::string> replies;
            for (const auto& request : requests)
            {
                replies.push_back(writeReplyOf(host, request));
                golden.reply(name + " " + std::to_string(replies.size()), replies.back());
                if (!started)
                {
                    CHECK_EQ(status(replies.back()), beforeStart.at(replies.size() - 1));
                }
            }
            if (started)
            {
                CHECK_EQ(status(replies.front()), "status: 0");
                CHECK_EQ(status(replies.back()), "status: 10");
            }
        };
        for (const bool afterStart : { false, true })
        {
            started = afterStart;
            CAPTURE(started);
            const std::string when = started ? "paused: " : "before the first start: ";
            // Before the first start the context takes them as host code's untimed writes, at time zero where the stage
            // lacks the attribute; afterwards at the run's next input position, in the same input queue.
            sequence(when + "batch then single", { batch("o1", "o2"), single("o1") }, { "status: 0", "status: 10" });
            sequence(when + "single then batch", { single("o3"), batch("o3", "o4") }, { "status: 0", "status: 10" });
            sequence(when + "single twice", { single("o5"), single("o5") }, { "status: 0", "status: 10" });
            sequence(when + "authored single twice", { single("f"), single("f") }, { "status: 0", "status: 0" });
            REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        }
        golden.finish();
    }

    TEST_CASE("A joined context's write before the first start takes host code's untimed write")
    {
        // Two copies of a scene: the client writes /R through the server, and host code /H. Before the first start the
        // server's write is host code's, which authors the stage, so both copies read alike after the step. These tests
        // do not link PhysX, so the host has no engine.
        const auto copy = [](const std::string& name)
        {
            const auto body = [](const std::string& prim, const std::string& schemas, const std::string& at)
            {
                return "    def Xform \"" + prim + "\"" +
                       (schemas.empty() ? std::string() : " (prepend apiSchemas = [" + schemas + "])") +
                       "\n    {\n        double3 xformOp:translate = " + at +
                       "\n        uniform token[] xformOpOrder = [\"xformOp:translate\"]\n    }\n";
            };
            const auto link = [](const std::string& link)
            {
                return "        def Xform \"" + link +
                       "\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"PhysicsMassAPI\"])\n        {\n"
                       "            float physics:mass = 1\n        }\n";
            };
            const auto joint = [&](const std::string& joint, const std::string& parent, const std::string& child)
            {
                return "        def PhysicsRevoluteJoint \"" + joint +
                       "\" (prepend apiSchemas = [\"PhysicsDriveAPI:angular\"])\n        {\n"
                       "            rel physics:body0 = </" +
                       name + "/Robot/" + parent + ">\n            rel physics:body1 = </" + name + "/Robot/" + child +
                       ">\n            uniform token physics:axis = \"Z\"\n        }\n";
            };
            return "def Xform \"" + name + "\"\n{\n" +
                   body("Body", "\"PhysicsRigidBodyAPI\", \"PhysicsMassAPI\"", "(0, 3, 0)") +
                   body("Other", "\"PhysicsRigidBodyAPI\"", "(0, 4, 0)") + body("Plain", "", "(0, 5, 0)") +
                   "    def Xform \"Robot\" (prepend apiSchemas = [\"PhysicsArticulationRootAPI\"])\n    {\n" +
                   link("base") + link("link1") + link("link2") + joint("joint1", "base", "link1") +
                   joint("joint2", "link1", "link2") + "    }\n" +
                   "    def Points \"Cloud\"\n    {\n        point3f[] points = [(0, 0, 0)]\n    }\n}\n";
        };
        static const std::string s_kStage = std::string(ISAACSIM_TEST_STAGE_HEADER) + copy("R") + copy("H") +
                                            "def Xform \"World\"\n{\n    def Xform \"Clock\"\n    {\n    }\n}\n";
        Host host(serverStarts()[0], stageOptions(s_kStage.c_str()));
        const auto numbers = [](std::vector<float> values, std::vector<int64_t> shape)
        { return interfaces::Values(array::Array(std::move(values)).reshape(array::Shape(std::move(shape)))); };
        struct Family
        {
            std::string name;
            std::vector<interfaces::AttributeWrite> writes; // paths relative to the copy
            std::string storedPrim;
            std::string storedAttribute;
        };
        const auto one = [](const std::string& prim, const std::string& attribute, interfaces::Values values) {
            return std::vector<interfaces::AttributeWrite>{ { interfaces::Query(prim), attribute, std::move(values) } };
        };
        const std::vector<Family> families{
            { "whole pose", one("Body", "rigid-body:transforms", numbers({ 1, 2, 3, 0, 0, 0, 1 }, { 1, 7 })), "Body",
              "omni:xform" },
            { "partial pose", one("Plain", "rigid-body:transforms", numbers({ 7, 8, 9 }, { 1, 3 })), "Plain",
              "omni:xform" },
            { "body partial pose", one("Other", "rigid-body:transforms", numbers({ 4, 5, 6 }, { 1, 3 })), "Other",
              "omni:xform" },
            { "root pose", one("Robot", "articulation:root-transforms", numbers({ 0, 0, 1, 0, 0, 0, 1 }, { 1, 7 })),
              "Robot", "omni:xform" },
            { "densities", one("Other", "rigid-body:densities", numbers({ 3 }, { 1, 1 })), "Other", "physics:density" },
            { "int64 property",
              one("Robot", "articulation:dof-max-forces",
                  interfaces::Values(array::Array(std::vector<int64_t>{ 2, 3 }).reshape(array::Shape({ 1, 2 })))),
              "Robot/joint1", "drive:angular:physics:maxForce" },
            { "masked engine positions",
              one("Robot", "articulation:dof-positions:masked", numbers({ 0.1F, 1, 0, 0 }, { 1, 2, 2 })), "", "" },
            { "link inverse masses", one("Robot", "articulation:inv-masses", numbers({ 1, 1, 1 }, { 1, 3 })),
              "Robot/link1", "physics:mass" },
            { "masses", one("Body", "rigid-body:masses", numbers({ 2 }, { 1, 1 })), "Body", "physics:mass" },
            { "inverse masses", one("Body", "rigid-body:inv-masses", numbers({ 0.5F }, { 1, 1 })), "Body",
              "physics:mass" },
            { "whole property", one("Robot", "articulation:dof-max-velocities", numbers({ 5, 6 }, { 1, 2 })),
              "Robot/joint1", "newton:velocityLimit" },
            { "masked property", one("Robot", "articulation:dof-dampings:masked", numbers({ 0, 0, 7, 1 }, { 1, 2, 2 })),
              "Robot/joint2", "drive:angular:physics:damping" },
            { "two-column property", one("Robot", "articulation:dof-limits", numbers({ -1, 1, -2, 2 }, { 1, 2, 2 })),
              "Robot/joint2", "physics:upperLimit" },
            { "engine targets", one("Robot", "articulation:dof-position-targets", numbers({ 0.3F, -0.2F }, { 1, 2 })),
              "Robot/joint1", "drive:angular:physics:targetPosition" },
            { "generated transform", one("Plain", "xform:local:translation", numbers({ 1, 2, 3 }, { 1, 3 })), "Plain",
              "xformOp:translate" },
            // An unscoped catalog name on points, which declare it: a stage attribute, whatever its wire type.
            { "unscoped catalog name on points", one("Cloud", "velocities", numbers({ 1, 2, 3 }, { 1, 1, 3 })), "Cloud",
              "velocities" },
            { "batch of a property and a mass",
              { { interfaces::Query("Robot"), "articulation:dof-stiffnesses", numbers({ 40, 60 }, { 1, 2 }) },
                { interfaces::Query("Body"), "rigid-body:densities", numbers({ 3 }, { 1, 1 }) } },
              "Robot/joint1",
              "drive:angular:physics:stiffness" },
        };
        const auto in = [](const std::string& copy, const std::vector<interfaces::AttributeWrite>& writes)
        {
            std::vector<interfaces::AttributeWrite> placed;
            for (const auto& write : writes)
            {
                const auto& relative = *interfaces::details::QueryAccess::pathList(write.paths);
                placed.push_back(
                    { interfaces::Query("/" + copy + "/" + relative.front()), write.attribute, write.values });
            }
            return placed;
        };
        const auto outcome = [](const interfaces::Result<void>& result)
        {
            if (result)
            {
                return std::string("ok");
            }
            std::string text = std::to_string(static_cast<int>(result.getError().code));
            for (const auto* flag : { "simulation_running", "unpublished", "scalar_fallback", "incompatible_rows",
                                      "run_failed", "run_retired" })
            {
                if (result.getError().details.count(flag) != 0)
                {
                    text += std::string(" ") + flag;
                }
            }
            return text;
        };
        const auto write = [](interfaces::IData& data, const std::vector<interfaces::AttributeWrite>& writes)
        {
            return writes.size() == 1 ?
                       data.write(writes.front().paths, writes.front().attribute, writes.front().values) :
                       data.writeBatch(writes);
        };

        // A companion stage of the scene, which the joined context borrows; closed after the context.
        std::shared_ptr<void> companionStage;
        std::shared_ptr<remote::RemoteContext> joined;
        SUBCASE("stage-free")
        {
            joined = joinedOf(host);
        }
        SUBCASE("companion")
        {
            const int64_t stageId = ovstage::importStageFromString(s_kStage);
            REQUIRE(stageId >= 0);
            companionStage = std::shared_ptr<void>(nullptr, [stageId](void*) { ovstage::closeStage(stageId); });
            remote::RemoteContextConfig config;
            config.connection =
                transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(host.listener->getPort()) }).getValue();
            config.simulationId = "sim";
            auto made = remote::makeRemoteContext(config, stageId, isaacsim::context::usd::Backend::eOvStage);
            REQUIRE(made.hasValue());
            joined = made.getValue();
            REQUIRE(joined->isSimulating());
        }
        for (const auto& family : families)
        {
            CAPTURE(family.name);
            const auto remote = write(*joined, in("R", family.writes));
            const auto local = write(*host.context, in("H", family.writes));
            CHECK_EQ(outcome(remote), outcome(local));
        }

        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        for (const auto& family : families)
        {
            CAPTURE(family.name);
            // A masked engine field is write-only, so only its outcome is checked.
            if (family.storedPrim.empty())
            {
                continue;
            }
            const auto read = [&](const std::string& copy)
            {
                const auto values = host.context->readWithTimestamps(
                    interfaces::Query("/" + copy + "/" + family.storedPrim), family.storedAttribute);
                REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
                return std::make_pair(std::get<array::Array>(values.getValue().values.getStorage())
                                          .toDtype(array::Dtype::Float64())
                                          .flatten()
                                          .get<std::vector<double>>(),
                                      values.getValue().timestamps);
            };
            CHECK_EQ(read("R"), read("H"));
        }
        CHECK(joined->close());
        joined.reset();
    }

    TEST_CASE("A typed write that one prim's stored type refuses changes nothing before the first start")
    {
        Host host(serverStarts()[0], stageOptions(g_kPartialStage));
        // /D/A lacks `x`, which /D/B stores as `int`: a selection that only some prims have the attribute on is refused
        // whole, as host code refuses a missing attribute, before anything is authored.
        const auto request = rawWrite("x",
                                      "packed_float3 { values { x: 1 y: 0 z: 0 } values { x: 0 y: 1 z: 0 } } "
                                      "type_name: \"color3f\"");
        auto golden = frozen("typed_write_refused");
        const auto reply = writeReplyOf(host, request);
        golden.reply("write", reply);
        CHECK_NE(reply.substr(0, reply.find('\n')), "status: 0");
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        const auto stored = readPaths({ "x" }, { "/D/A", "/D/B" });
        golden.reply("stored", replyOf(host, stored));
        golden.reply("stored at the watermark", replyOf(host, endingAt(stored, watermarkOf(host))));
        golden.finish();
        const auto b = readPaths({ "x" }, { "/D/B" });
        CHECK_NE(replyOf(host, b).find("values: [2]"), std::string::npos);
    }

    TEST_CASE("A joined context's partial pose without a time applies to a paused context host's engine at once")
    {
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kEngineStage));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto joined = joinedOf(host);
        const std::string attribute = "rigid-body:transforms";
        const auto poses = array::Array(std::vector<float>{ 20, 21, 22, 0, 0, 0, 1, 23, 24, 25, 0, 0, 0, 1 })
                               .reshape(array::Shape({ 2, 7 }));
        REQUIRE(joined->write(
            interfaces::Query(std::vector<std::string>{ "/R/A", "/R/B" }), attribute, interfaces::Values(poses)));
        // The client sends the positions as given, for the bodies in reverse order; the host's context merges them
        // into the engine's poses, as for host code, before any step.
        const auto positions = array::Array(std::vector<float>{ 5, 5, 5, 6, 6, 6 }).reshape(array::Shape({ 2, 3 }));
        const auto edited = joined->write(
            interfaces::Query(std::vector<std::string>{ "/R/B", "/R/A" }), attribute, interfaces::Values(positions));
        REQUIRE_MESSAGE(edited.hasValue(), (edited ? std::string() : edited.getError().message));
        const auto reply = replyOf(host, readPaths({ attribute }, { "/R/A", "/R/B" }));
        CHECK_NE(reply.find("values: [6, 6, 6, 0, 0, 0, 1]"), std::string::npos);
        CHECK_NE(reply.find("values: [5, 5, 5, 0, 0, 0, 1]"), std::string::npos);
        CHECK(joined->close());
    }

    TEST_CASE("A stage-free context's geometry batch is one input on a context host, paused and during a run")
    {
        // An active engine that does not simulate the Cube, as on a host that simulates other prims.
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kDifferentialStage));
        const auto gate = std::make_shared<Gate>();
        REQUIRE(host.simulation->attachParticipant("gate", gate, 2));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto joined = joinedOf(host);
        // A Cube's size with its bounds, as client prims batch them for a stage-free context: the size in the type the
        // Cube stores (double), or converted from float.
        const auto batchOf = [](double size, bool converted)
        {
            const interfaces::Query cube(std::vector<std::string>{ "/D/C" });
            const auto half = static_cast<float>(size / 2);
            return std::vector<interfaces::AttributeWrite>{
                { cube, "size",
                  interfaces::Values(converted ? array::Array(std::vector<float>{ static_cast<float>(size) }) :
                                                 array::Array(std::vector<double>{ size })) },
                { cube, "extent",
                  interfaces::Values(array::Array(std::vector<float>{ -half, -half, -half, half, half, half })
                                         .reshape(array::Shape({ 1, 2, 3 }))) },
            };
        };
        const auto write = [&](double size, bool converted)
        {
            const auto written = joined->writeBatch(batchOf(size, converted));
            CHECK_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
        };
        const auto live = readPaths({ "size" }, { "/D/C" });
        const auto stamped = withHistory(readPaths({ "size", "extent" }, { "/D/C" }), wire::LATEST_TIMESTAMPED);
        auto golden = frozen("geometry_batch");
        // Both columns changed at one input: the reply is develop's, its sets report one time, and the size is the one
        // written.
        const auto checkOneInput = [&](const std::string& name, double size)
        {
            const auto reply = replyOf(host, stamped);
            golden.reply(name, reply);
            std::istringstream lines(reply);
            std::set<std::string> times;
            for (std::string line; std::getline(lines, line);)
            {
                if (line.find("simulation_time_ns: ") != std::string::npos)
                {
                    times.insert(line);
                }
            }
            CHECK_EQ(times.size(), 1);
            const auto values = "values: [" + std::to_string(static_cast<int>(size)) + "]";
            CHECK_NE(reply.find(values), std::string::npos);
        };
        for (const bool converted : { false, true })
        {
            CAPTURE(converted);
            const std::string kind = converted ? "converted" : "stored type";
            const double paused = converted ? 3 : 4;
            write(paused, converted);
            // Stage attributes are queued for the next step, so the live size is still the earlier one.
            CHECK_EQ(replyOf(host, live).find("values: [" + std::to_string(static_cast<int>(paused)) + "]"),
                     std::string::npos);
            REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
            checkOneInput("paused, " + kind, paused);

            const double running = converted ? 5 : 6;
            gate->arm();
            auto stepping =
                std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(10'000'000)); });
            const bool entered = gate->waitEntered();
            if (entered)
            {
                write(running, converted);
            }
            gate->release();
            CHECK(stepping.get());
            REQUIRE_MESSAGE(entered, "a step did not open the gate's activation");
            REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
            checkOneInput("running, " + kind, running);
        }
        golden.finish();
        CHECK(joined->close());
    }

    TEST_CASE(
        "A paused context host refuses a batch its context refuses as one when a column is engine data, and its "
        "client writes the columns one by one")
    {
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kEngineStage));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const std::vector<std::string> bodies{ "/R/A", "/R/B" };
        const auto translations = named(
            array::Array(std::vector<double>{ 30, 31, 32, 33, 34, 35 }).reshape(array::Shape({ 2, 3 })), "double3");
        const auto poses =
            interfaces::Values(array::Array(std::vector<float>{ 20, 21, 22, 0, 0, 0, 1, 23, 24, 25, 0, 0, 0, 1 })
                                   .reshape(array::Shape({ 2, 7 })));
        const auto forces =
            interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }).reshape(array::Shape({ 2, 3 })));
        const auto statusOf = [](const std::string& reply) { return reply.substr(0, reply.find('\n')); };
        const auto forcesTaken = []
        {
            auto& state = engineTransforms();
            const std::lock_guard<std::mutex> lock(state.mutex);
            return state.forces;
        };
        // Engine data the engine serves, and engine data it takes but does not serve, beside a stage attribute that
        // physics does not serve: the server answers its context's refusal, which permits single writes, and applies
        // nothing.
        for (const auto& [attribute, values] : std::vector<std::pair<std::string, interfaces::Values>>{
                 { "rigid-body:transforms", poses }, { "rigid-body:forces", forces } })
        {
            CAPTURE(attribute);
            const auto request = writeRequest(bodies, { { "xformOp:translate", translations }, { attribute, values } });
            const auto refused = writeReplyOf(host, request);
            CHECK_EQ(statusOf(refused), "status: 12");
            CHECK_NE(refused.find("isaacsim-status-details: scalar_fallback"), std::string::npos);
            REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        }
        const auto translated = readPaths({ "xformOp:translate" }, bodies);
        CHECK_EQ(replyOf(host, translated).find("x: 30"), std::string::npos);
        CHECK_NE(replyOf(host, readPaths({ "rigid-body:transforms" }, bodies)).find("values: [7, 8, 9, 0, 0, 0, 1]"),
                 std::string::npos);
        CHECK(forcesTaken().empty());

        // The client keeps the refusal's details, so it writes the columns one by one: the engine takes the forces at
        // once, and the stage the translations at the next step.
        const auto joined = joinedOf(host);
        const interfaces::Query selection(bodies);
        const std::vector<interfaces::AttributeWrite> batch{ { selection, "xformOp:translate", translations },
                                                             { selection, "rigid-body:forces", forces } };
        const auto declined = joined->writeBatch(batch);
        REQUIRE_FALSE(declined.hasValue());
        CHECK_MESSAGE(interfaces::details::allowsScalarFallback(declined.getError()), declined.getError().message);
        for (const auto& write : batch)
        {
            const auto written = joined->write(write.paths, write.attribute, write.values);
            CHECK_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
        }
        const auto taken = forcesTaken();
        CHECK_EQ(taken, std::map<std::string, std::vector<float>>{ { "/R/A", { 1, 2, 3 } }, { "/R/B", { 4, 5, 6 } } });
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        CHECK_NE(replyOf(host, translated).find("x: 30"), std::string::npos);
        CHECK(joined->close());
    }

    TEST_CASE(
        "During a run, a context host takes a batch of stage attributes as one input, an articulation property "
        "converted, and refuses one with engine data")
    {
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kArticulatedEngineStage.c_str()));
        const auto gate = std::make_shared<Gate>();
        REQUIRE(host.simulation->attachParticipant("gate", gate, 2));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const std::vector<std::string> robot{ "/Robot" };
        const std::vector<std::string> bodies{ "/R/A", "/R/B" };
        // An articulation property, which the run takes as the joint attribute it converts to, and stage attributes the
        // prim lacks.
        const auto stiffness = interfaces::Values(array::Array(std::vector<float>{ 7 }).reshape(array::Shape({ 1, 1 })));
        const auto normal =
            named(array::Array(std::vector<float>{ 0, 1, 0 }).reshape(array::Shape({ 1, 3 })), "normal3f");
        const auto stageOnly = writeRequest(
            robot, { { "articulation:dof-stiffnesses", stiffness }, { "n", normal }, { "r", floats({ 1 }) } });
        // A stage attribute, then engine data.
        const auto normals =
            named(array::Array(std::vector<float>{ 0, 1, 0, 0, 1, 0 }).reshape(array::Shape({ 2, 3 })), "normal3f");
        const auto withEngine =
            writeRequest(bodies, { { "n", normals }, { "physics:velocity", float3s({ 7, 8, 9, 10, 11, 12 }) } });
        gate->arm();
        auto stepping =
            std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(10'000'000)); });
        const GateRelease releasing({ gate });
        REQUIRE_MESSAGE(gate->waitEntered(), "a step did not open the gate's activation");
        const auto stage = writeReplyOf(host, stageOnly);
        const auto withEngineReply = writeReplyOf(host, withEngine);
        gate->release();
        CHECK(stepping.get());
        const auto statusOf = [](const std::string& reply) { return reply.substr(0, reply.find('\n')); };
        CHECK_MESSAGE(statusOf(stage) == "status: 0", stage);
        CHECK_MESSAGE(statusOf(withEngineReply) == "status: 9", withEngineReply);
        CHECK_NE(withEngineReply.find("isaacsim-status-details: simulation_running"), std::string::npos);
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        auto golden = frozen("running_stage_batch");
        golden.reply("stage columns", stage);
        golden.reply("with engine data", withEngineReply);
        golden.reply("stored", replyOf(host, endingAt(readPaths({ "n", "r" }, robot), watermarkOf(host))));
        golden.reply(
            "converted", replyOf(host, endingAt(readPaths({ "drive:linear:physics:stiffness" }, { "/Robot/Slide" }),
                                                watermarkOf(host))));
        golden.reply("bodies unchanged", replyOf(host, endingAt(readPaths({ "n" }, bodies), watermarkOf(host))));
        golden.finish();
    }

    TEST_CASE("A context host refuses a write or read key that names no single prim")
    {
        const RigidEngine engine;
        Host host(serverStarts()[0], stageOptions(g_kEngineStage));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto pose = interfaces::Values(
            array::Array(std::vector<float>{ 40, 41, 42, 0, 0, 0, 1 }).reshape(array::Shape({ 1, 7 })));
        const auto statusOf = [](const std::string& reply) { return reply.substr(0, reply.find('\n')); };
        const std::vector<std::string> attributes{ "rigid-body:transforms", "physics:velocity" };
        auto golden = frozen("keys_without_a_prim");
        // Keys the simulation's stage refuses: refused with develop's replies.
        for (const std::string key : { "/R/.*", "/R/A.*", "/R/[AB]" })
        {
            CAPTURE(key);
            const auto written = writeReplyOf(host, writeRequest({ key }, { { "rigid-body:transforms", pose } }));
            golden.reply("write " + key, written);
            CHECK_NE(written.find("Invalid absolute prim path"), std::string::npos);
            for (const auto& attribute : attributes)
            {
                CAPTURE(attribute);
                const auto reply = replyOf(host, readPaths({ attribute }, { key }));
                golden.reply("read " + attribute + " of " + key, reply);
                CHECK_NE(reply.find("Invalid absolute prim path"), std::string::npos);
            }
        }
        golden.finish();
        // Keys the stage lets through, but a physics provider reads as a pattern: refused the same way, where develop's
        // server without a context failed to resolve them (INTERNAL).
        for (const std::string key : { "/R/A$", "/R/(A)", "/R/A+", "/R/^A", "/R/A\\b", "/R/A:b", "/R/A B" })
        {
            CAPTURE(key);
            const auto written = writeReplyOf(host, writeRequest({ key }, { { "rigid-body:transforms", pose } }));
            CHECK_EQ(statusOf(written), "status: 3");
            CHECK_NE(written.find("Invalid absolute prim path"), std::string::npos);
            for (const auto& attribute : attributes)
            {
                CAPTURE(attribute);
                const auto reply = replyOf(host, readPaths({ attribute }, { key }));
                CHECK_EQ(statusOf(reply), "status: 3");
                CHECK_NE(reply.find("Invalid absolute prim path"), std::string::npos);
            }
        }
        // The root names one prim, the pseudo-root, whose children a client reads to walk the stage.
        const auto root = replyOf(host, readPaths({ "usd-children" }, { "/" }));
        CHECK_MESSAGE(statusOf(root) == "status: 0", root);
        CHECK_NE(root.find("\"/R\""), std::string::npos);
        auto& state = engineTransforms();
        const std::lock_guard<std::mutex> lock(state.mutex);
        CHECK(state.written.empty());
    }
}

TEST_SUITE("isaacsim.context.remote.context_goldens")
{
    TEST_CASE("Plain-route replies equal the goldens")
    {
        runScenario("plain_route", plainRoute);
    }

    TEST_CASE("Participant-route replies equal the goldens")
    {
        runScenario("participant_route", participantRoute);
    }

    TEST_CASE("Control-route replies equal the goldens")
    {
        runScenario("control_route", controlRoute);
    }

    TEST_CASE("Replies across mapping growth equal the goldens")
    {
        runScenario("mapping_growth", mappingGrowth);
    }

    TEST_CASE("Replies while input is live ahead of the sealed state equal the goldens")
    {
        runScenario("paused_live_state", pausedLiveState);
    }

    TEST_CASE("Replies after a successful close with the listener alive equal the goldens")
    {
        runScenario("successful_close", successfulClose);
    }

    TEST_CASE("Replies after a failed close equal the goldens")
    {
        runScenario("failed_close", failedClose);
    }

    TEST_CASE("Access and route refusals equal the goldens")
    {
        runScenario("access_and_routes", accessAndRoutes);
    }

    TEST_CASE("A read waiting when the server shuts down answers the golden termination")
    {
        runScenario("shutdown", shutdownEndsWaitingRead);
    }
}

TEST_SUITE("isaacsim.context.remote.peer_interop")
{
    TEST_CASE(
        "The writes omniverse-simulation peers send are refused whole at a time, as upstream's outside-in route "
        "refuses them, and taken without one")
    {
        Host host(serverStarts()[0], stageOptions(g_kInteropStage));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto mapping = host.mapping(g_kClockMapping);
        const auto statusOf = [](const std::string& reply) { return reply.substr(0, reply.find('\n')); };
        const auto bodies = readPaths({ "usd-path", "xformOp:translate", "xformOp:orient", "physics:velocity",
                                        "physics:angularVelocity", "physics:reset", "physics:rigidBodyEnabled" },
                                      { "/World/Body", "/World/Other", "/World/Cart" });
        const auto lamp = readPaths({ "intensity", "visibility" }, { "/World/Lamp" });
        const auto arm = readPaths({ "articulation:dof:0:position", "articulation:dof:1:position" }, { "/World/Arm" });
        auto golden = frozen("peer_interop");
        // Each shape is sent first as a peer that follows the run sends it, at the position-zero ordinal of the run's
        // next input. The plain route carries no participant identity, so that time is refused with INVALID_ARGUMENT
        // before anything is taken, as omniverse-simulation's outside_in_write refuses it. The same shape without its
        // times, on the request and on each update, is then decoded and taken as the run's next input, with the status
        // given; the step that takes it publishes what it stored, read at the end of that step.
        const auto replay =
            [&](const std::string& name,
                const std::vector<std::pair<std::function<wire::WriteWorldStateRequest(int64_t)>, std::string>>& requests,
                const std::vector<wire::ReadWorldStateRequest>& readBack)
        {
            CAPTURE(name);
            const auto timing = host.simulation->inspectTiming();
            REQUIRE(timing.hasValue());
            REQUIRE(timing.getValue().nextInputTime.has_value());
            const auto ordinal = *mapping.getOrdinal(*timing.getValue().nextInputTime, 0);
            for (const auto& [request, status] : requests)
            {
                const auto timed = writeReplyOf(host, request(ordinal));
                golden.reply(name + ": write at a time", timed);
                CHECK_EQ(statusOf(timed), "status: 3");
                auto untimed = request(ordinal);
                untimed.clear_simulation_time_ns();
                for (auto& operation : *untimed.mutable_write())
                {
                    if (operation.has_update())
                    {
                        operation.mutable_update()->clear_simulation_time_ns();
                    }
                }
                const auto reply = writeReplyOf(host, untimed);
                golden.reply(name + ": write", reply);
                CHECK_EQ(statusOf(reply), status);
            }
            REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
            for (const auto& read : readBack)
            {
                golden.reply(name + ": read back", replyOf(host, endingAt(read, watermarkOf(host))));
            }
        };
        const auto packet = [](std::string text)
        { return [text = std::move(text)](int64_t ordinal) { return peerWrite(ordinal, text); }; };
        // ovphysx bridge: the pose and the velocity packet without a reset, then each with one.
        replay("pose and velocity packets",
               { { packet(posePacket(false)), "status: 0" }, { packet(velocityPacket(false)), "status: 0" } },
               { bodies });
        replay("pose packet with a reset", { { packet(posePacket(true)), "status: 0" } }, { bodies });
        replay("velocity packet with a reset", { { packet(velocityPacket(true)), "status: 0" } }, { bodies });
        // Both packets with a reset of the same bodies at one input: the second writes `physics:reset` again there, a
        // conflict, and none of its columns is taken.
        replay("both packets with a reset",
               { { packet(posePacket(true)), "status: 0" }, { packet(velocityPacket(true)), "status: 10" } }, { bodies });
        // A pose packet for a body that stores its translation as `double3`: refused whole, as on develop.
        replay("pose packet for a double3 translation",
               { { packet(posePacket(false, "/World/Body", "/World/Cart")), "status: 3" } }, { bodies });
        // ov-shared-stage bridge: a typed write of any name (ov_shared_stage_bridge_client.cpp:581-655).
        replay("shared-stage typed write",
               { { packet("write { update { keys { attribute { attribute_name: \"usd-path\" } values { packed_string { "
                          "values: \"/World/Other\" } } } values { attribute { attribute_name: "
                          "\"physics:rigidBodyEnabled\" } values { packed_bool { values: [false] } } } } }"),
                   "status: 0" } },
               { bodies });
        // ovrtx bridge: the generic multi-update, one update per attribute group (ovrtx_bridge_client.cpp:2270-2287).
        replay("ovrtx generic multi-update",
               { { packet("write { update { keys { attribute { attribute_name: \"usd-path\" } values { packed_string { "
                          "values: \"/World/Lamp\" } } } values { attribute { attribute_name: \"intensity\" } values { "
                          "packed_float { values: [5] } } } } } write { update { keys { attribute { attribute_name: "
                          "\"usd-path\" } values { packed_string { values: \"/World/Lamp\" } } } values { attribute { "
                          "attribute_name: \"visibility\" } values { packed_token { values: [\"invisible\"] } } } } } "
                          "write { update { keys { attribute { attribute_name: \"usd-path\" } values { packed_string { "
                          "values: \"/World/Cart\" } } } values { attribute { attribute_name: \"xformOp:translate\" } "
                          "values { packed_double3 { values { x: 20 y: 21 z: 22 } } } } } }"),
                   "status: 0" } },
               { lamp, bodies });
        // A factory sample's joint targets: one update per degree of freedom on the articulation root
        // (physics_gateway.cpp:224-250).
        replay("factory joint targets",
               { { packet("write { update { keys { attribute { attribute_name: \"usd-path\" } values { packed_string { "
                          "values: \"/World/Arm\" } } } values { attribute { attribute_name: "
                          "\"articulation:dof:0:position\" } values { packed_double { values: [0.25] } } } } } write { "
                          "update { keys { attribute { attribute_name: \"usd-path\" } values { packed_string { values: "
                          "\"/World/Arm\" } } } values { attribute { attribute_name: \"articulation:dof:1:position\" } "
                          "values { packed_double { values: [0.5] } } } } }"),
                   "status: 0" } },
               { arm });
        // The combined conveyor: an update and an advance of the time in one request (combined-conveyor/main.cpp:
        // 231-274), refused whole, so the update's column is not taken.
        replay("conveyor update and advance",
               { { [](int64_t ordinal)
                   {
                       auto request = peerWrite(ordinal,
                                                "write { update { keys { attribute { attribute_name: "
                                                "\"usd-path\" } values { packed_string { values: "
                                                "\"/World/Lamp\" } } } values { attribute { attribute_name: "
                                                "\"intensity\" } values { packed_float { values: [9] } } } } }");
                       request.add_write()->mutable_update_simulation_time_ns()->set_simulation_time_ns(ordinal);
                       return request;
                   },
                   "status: 12" } },
               { lamp });
        golden.reply("timestamped poses",
                     replyOf(host, withHistory(readPaths({ "xformOp:translate", "xformOp:orient", "physics:reset" },
                                                         { "/World/Body", "/World/Other", "/World/Cart" }),
                                               wire::LATEST_TIMESTAMPED)));
        golden.finish();
    }
}
