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
#include <grpcpp/server_context.h>
#include <grpcpp/support/status.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/context/remote/RemoteExecutionEndpoint.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/transport/grpc/GrpcCall.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>

#include <FakeSimulation.hpp>
#include <KeylessTrailerCheck.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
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
namespace interfaces = isaacsim::common::interfaces;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;
namespace protocol = isaacsim::protocol::ovsim;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace remote = isaacsim::context::remote;
namespace progression = interfaces::details::progression;

/** @brief A gRPC connection to an address; nothing is sent before the first call. */
std::shared_ptr<transport::GrpcConnection> connectTo(const std::string& target)
{
    auto created = transport::GrpcConnection::create({ target });
    REQUIRE(created.hasValue());
    return created.getValue();
}

/**
 * @brief Ordinal of a time on the plain route, by the fake simulation's mapping: the end of its time step, and its
 * position zero, as the mapping has one role. Time -1 gives the initial world.
 */
constexpr int64_t ordinalOf(interfaces::Timestamp time)
{
    return time + 2;
}

using interfaces::StatusCode;
using interfaces::details::QueryAccess;

using isaacsim::testing::FakeSimulation;

const std::string g_kToken(32, 'k');

/**
 * @brief A fake simulation served as its own context, with a client and a raw protocol stub.
 * @details Every call the server answers is checked: none of these requests opts in to the host's context, so no reply
 * may carry a trailer that only an opted-in reply carries.
 */
struct Fixture
{
    explicit Fixture(std::string token = "",
                     int maximumRequestBytes = 64 * 1024 * 1024,
                     server::ParticipantBinder bindParticipant = {})
    {
        listener = transport::GrpcListener::create({ "127.0.0.1:0", maximumRequestBytes }).getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { check = std::make_shared<isaacsim::testing::KeylessTrailerCheck>(listener) };
        config.accessToken = token;
        config.bindParticipant = std::move(bindParticipant);
        auto started = server::SimulationServer::start(simulation, simulation, config);
        REQUIRE(started.hasValue());
        grpcServer = std::move(started.getValue());
        target = "127.0.0.1:" + std::to_string(listener->getPort());
        auto connected =
            remote::RemoteSimulationData::connect({ connectTo(target), "sim", token, std::chrono::seconds(10) });
        REQUIRE(connected.hasValue());
        client = connected.getValue();
        stub = wire::WorldStateService::NewStub(::grpc::CreateChannel(target, ::grpc::InsecureChannelCredentials()));
    }

    ~Fixture()
    {
        CHECK_MESSAGE(check->violations().empty(), check->violations());
    }

    /** @brief Send a raw read, returning its gRPC status. */
    ::grpc::Status rawRead(const wire::ReadWorldStateRequest& request, wire::ReadWorldStateResponse& response) const
    {
        ::grpc::ClientContext context;
        return stub->ReadWorldState(&context, request, &response);
    }

    /**
     * @brief Store a value in the fake simulation at a time, as a participant's output would publish it: a client has
     * no participant identity, so it writes no time.
     */
    interfaces::Result<void> seed(const std::vector<std::string>& paths,
                                  std::string_view attribute,
                                  interfaces::Values values,
                                  interfaces::Timestamp time) const
    {
        return static_cast<interfaces::IData&>(*simulation)
            .write(interfaces::Query(paths), attribute, std::move(values), time);
    }

    ::grpc::StatusCode rawWrite(const wire::WriteWorldStateRequest& request) const
    {
        ::grpc::ClientContext context;
        wire::WriteWorldStateResponse response;
        return stub->WriteWorldState(&context, request, &response).error_code();
    }

    std::shared_ptr<FakeSimulation> simulation = std::make_shared<FakeSimulation>();
    std::shared_ptr<transport::GrpcListener> listener;
    std::shared_ptr<isaacsim::testing::KeylessTrailerCheck> check;
    std::unique_ptr<server::SimulationServer> grpcServer;
    std::string target;
    std::shared_ptr<remote::RemoteSimulationData> client;
    std::unique_ptr<wire::WorldStateService::Stub> stub;
};

interfaces::Values typed(interfaces::Values values, std::string name)
{
    values.setTypeName(std::move(name));
    return values;
}

array::Array rows(std::vector<float> values, int64_t components)
{
    const auto count = static_cast<int64_t>(values.size()) / components;
    return array::Array(std::move(values)).reshape(array::Shape({ count, components }));
}

wire::ReadWorldStateRequest readRequest(std::vector<std::string> select, std::vector<std::string> paths)
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id("sim");
    request.mutable_read();
    for (auto& name : select)
    {
        request.mutable_read()->add_select(std::move(name));
    }
    if (!paths.empty())
    {
        REQUIRE(protocol::encodeQuery(interfaces::Query(std::move(paths)), *request.mutable_read()->mutable_filter())
                    .hasValue());
    }
    return request;
}

/** @brief Endpoint whose calls a test scripts and records, standing in for a participant of the served simulation. */
class ScriptedEndpoint final : public interfaces::details::IExecutionEndpoint
{
public:
    mutable std::mutex mutex;
    std::vector<std::string> calls;
    bool ready = true;
    std::vector<interfaces::details::ActivationReply> replies;
    std::optional<interfaces::Status> writeFailure;
    std::optional<interfaces::Status> stageFailure;
    std::optional<interfaces::Status> readFailure;
    std::optional<interfaces::Status> openFailure;
    std::vector<interfaces::details::StepWrite> steps;
    interfaces::Timestamp current = 0;
    interfaces::details::EndpointBinding binding{ "physics", 3, false, {}, interfaces::RationalRate{ 60, 1 } };
    std::atomic<int> closes{ 0 };
    /** @brief How long step writes and activation waits take, to outlast a client's deadline. */
    std::atomic<int> writeDelayMs{ 0 };
    /** @brief Throw from the next step write after applying it, as a server bug would. */
    std::atomic<bool> throwAfterWrite{ false };
    /** @brief Throw a non-std exception from failure reports after recording them. */
    std::atomic<bool> throwOnFailureReport{ false };
    std::atomic<int> waitDelayMs{ 0 };
    /** @brief Prims that lack an attribute, by attribute. */
    std::map<std::string, std::set<std::string>> missing;
    /** @brief Prims whose values are doubles rather than int64; read together with others, they fail as absent. */
    std::set<std::string> doubles;
    /** @brief The prims a HAS read lists, as a scripted endpoint that cannot see computed attributes lists none. */
    std::optional<std::vector<std::string>> holding;
    /** @brief The prims a HAS read of `usd-path` lists: the prims that exist, if the endpoint can tell. */
    std::optional<std::vector<std::string>> existing;
    /** @brief Whether the endpoint cannot evaluate a HAS read. */
    bool rejectHas = false;

    interfaces::Result<bool> open(const interfaces::details::ExecutionCallContext& /*context*/) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        calls.emplace_back("open");
        if (openFailure)
        {
            return interfaces::Unexpected(*openFailure);
        }
        return ready;
    }
    interfaces::Result<void> stageWrite(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& /*values*/,
                                        std::optional<interfaces::Timestamp> time) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto* list = QueryAccess::pathList(paths);
        calls.push_back("stage " + std::string(attribute) + " " + (list ? list->front() : "?") + " " +
                        (time ? std::to_string(*time) : "now"));
        if (stageFailure)
        {
            return interfaces::Unexpected(*stageFailure);
        }
        return {};
    }
    interfaces::Result<void> stageStructure(const std::vector<std::string>& /*paths*/,
                                            const std::string& /*source*/) override
    {
        return {};
    }
    interfaces::Result<void> write(const interfaces::details::StepWrite& step,
                                   const interfaces::details::ExecutionCallContext& /*context*/) override
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(writeDelayMs.load()));
        std::lock_guard<std::mutex> lock(mutex);
        // The payload is staged with the step write, as a real endpoint applies it.
        for (const auto& column : step.payload)
        {
            calls.push_back("stage " + column.attribute + " " + column.paths.front() + " " +
                            (column.time ? std::to_string(*column.time) : "now"));
            if (stageFailure)
            {
                return interfaces::Unexpected(*stageFailure);
            }
        }
        calls.emplace_back("write");
        if (writeFailure)
        {
            return interfaces::Unexpected(*writeFailure);
        }
        steps.push_back(step);
        if (throwAfterWrite.exchange(false))
        {
            throw std::runtime_error("applied, then failed");
        }
        return {};
    }
    interfaces::Result<interfaces::details::ActivationReply> waitForActivation(
        const interfaces::details::ExecutionCallContext& /*context*/) override
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(waitDelayMs.load()));
        std::lock_guard<std::mutex> lock(mutex);
        calls.emplace_back("wait");
        if (replies.empty())
        {
            return interfaces::details::ActivationReply{};
        }
        auto reply = replies.front();
        replies.erase(replies.begin());
        if (reply.outcome == interfaces::details::ActivationOutcome::eActivation)
        {
            current = reply.time;
        }
        return reply;
    }
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> /*time*/) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        calls.push_back("read " + std::string(attribute));
        if (readFailure)
        {
            return interfaces::Unexpected(*readFailure);
        }
        const auto* list = QueryAccess::pathList(paths);
        if (!list && attribute == "usd-path")
        {
            if (rejectHas)
            {
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "no HAS", {} });
            }
            const auto& predicates = QueryAccess::predicates(paths);
            const bool existence = !predicates.empty() && predicates.back().attribute == "usd-path";
            if (const auto& listing = existence ? existing : holding)
            {
                return interfaces::Values(interfaces::Values::StringList(*listing));
            }
        }
        const auto lacking = missing.find(std::string(attribute));
        if (list && lacking != missing.end() &&
            std::any_of(
                list->begin(), list->end(), [&](const std::string& path) { return lacking->second.count(path) != 0; }))
        {
            return interfaces::Unexpected(interfaces::details::makeAbsent(
                list->front(), interfaces::details::Absence::eAttribute, "no such attribute"));
        }
        if (list && !doubles.empty() &&
            std::any_of(list->begin(), list->end(), [&](const std::string& path) { return doubles.count(path) != 0; }))
        {
            if (list->size() > 1)
            {
                return interfaces::Unexpected(interfaces::details::makeAbsent(
                    list->front(), interfaces::details::Absence::eAttribute, "mixed types"));
            }
            return interfaces::Values(array::Array(std::vector<double>{ static_cast<double>(current) }));
        }
        return interfaces::Values(array::Array(std::vector<int64_t>(list ? list->size() : 0, current)));
    }
    interfaces::Timestamp getCurrentTime() const override
    {
        std::lock_guard<std::mutex> lock(mutex);
        return current;
    }
    interfaces::Result<interfaces::details::EndpointBinding> getBinding() const override
    {
        std::lock_guard<std::mutex> lock(mutex);
        return binding;
    }
    uint64_t getEpoch() const override
    {
        return 0;
    }
    interfaces::Result<void> participantFailed(std::string_view message) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        calls.push_back("failed " + std::string(message));
        if (throwOnFailureReport)
        {
            // Not a std::exception, as a foreign or status-throwing endpoint may throw.
            throw interfaces::Status{ StatusCode::eInternalError, "cannot report", {} };
        }
        return {};
    }
    void close() noexcept override
    {
        ++closes;
    }

    std::vector<std::string> takeCalls()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return std::exchange(calls, {});
    }
};

/** @brief The status and trailing metadata of one raw call. */
struct RawReply
{
    ::grpc::Status status;
    std::multimap<std::string, std::string> trailers;

    std::string trailer(const std::string& key) const
    {
        const auto found = trailers.find(key);
        return found == trailers.end() ? std::string() : found->second;
    }
};

RawReply collect(const ::grpc::ClientContext& context, ::grpc::Status status)
{
    RawReply reply{ std::move(status), {} };
    for (const auto& [key, value] : context.GetServerTrailingMetadata())
    {
        reply.trailers.emplace(std::string(key.data(), key.size()), std::string(value.data(), value.size()));
    }
    return reply;
}

/** @brief Send a participant-route read with the given request metadata. */
RawReply participantRead(const Fixture& fixture,
                         const std::vector<std::pair<std::string, std::string>>& metadata,
                         const wire::ReadWorldStateRequest& request,
                         wire::ReadWorldStateResponse& response)
{
    ::grpc::ClientContext context;
    for (const auto& [key, value] : metadata)
    {
        context.AddMetadata(key, value);
    }
    auto status = fixture.stub->ReadWorldState(&context, request, &response);
    return collect(context, std::move(status));
}

/** @brief Send a participant-route write with the given request metadata. */
RawReply participantWrite(const Fixture& fixture,
                          const std::vector<std::pair<std::string, std::string>>& metadata,
                          const wire::WriteWorldStateRequest& request)
{
    ::grpc::ClientContext context;
    for (const auto& [key, value] : metadata)
    {
        context.AddMetadata(key, value);
    }
    wire::WriteWorldStateResponse response;
    auto status = fixture.stub->WriteWorldState(&context, request, &response);
    return collect(context, std::move(status));
}

/** @brief A step write of physics: one payload update, then the progress update of the activation at time. */
wire::WriteWorldStateRequest stepRequest(int64_t time,
                                         int64_t deadline,
                                         std::vector<std::string> payloadPaths = { "/A" },
                                         std::string attribute = "m")
{
    wire::WriteWorldStateRequest request;
    request.set_simulation_id("sim");
    const auto keyed = [](wire::Update& update, std::vector<std::string> paths)
    {
        update.mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
        REQUIRE(protocol::encodeValues(interfaces::Values(std::move(paths)), *update.mutable_keys()->mutable_values())
                    .hasValue());
    };
    auto* payload = request.add_write()->mutable_update();
    keyed(*payload, payloadPaths);
    payload->set_simulation_time_ns(time);
    auto* column = payload->add_values();
    column->mutable_attribute()->set_attribute_name(attribute);
    REQUIRE(protocol::encodeValues(array::Array(std::vector<double>(payloadPaths.size(), 1.0)), *column->mutable_values())
                .hasValue());
    auto* progress = request.add_write()->mutable_update();
    keyed(*progress, { "/__sp/physics" });
    progress->set_simulation_time_ns(time);
    auto* deadlineColumn = progress->add_values();
    deadlineColumn->mutable_attribute()->set_attribute_name("__sp:deadlineNs");
    REQUIRE(protocol::encodeValues(array::Array(std::vector<int64_t>{ deadline }), *deadlineColumn->mutable_values())
                .hasValue());
    return request;
}

/** @brief The one int64 value of a result set's column. */
int64_t int64Of(const wire::ResultSet& set, const std::string& attribute)
{
    for (int column = 0; column < set.attributes_size(); ++column)
    {
        if (set.attributes(column) == attribute)
        {
            auto values = protocol::decodeValues(set.columns(column));
            REQUIRE(values.hasValue());
            const auto* stored = std::get_if<array::Array>(&values.getValue().getStorage());
            REQUIRE(stored != nullptr);
            REQUIRE(stored->size() == 1);
            return stored->item<int64_t>();
        }
    }
    FAIL("No column '" << attribute << "'");
    return 0;
}

/** @brief A fixture whose server serves the scripted endpoint as participant `physics`. */
struct RouteFixture
{
    explicit RouteFixture(std::string token = "") : fixture(std::move(token), 64 * 1024 * 1024, binder())
    {
    }

    server::ParticipantBinder binder()
    {
        return [endpoint = endpoint, camera = camera, binds = binds](const std::string& participantId)
                   -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
        {
            ++*binds;
            if (participantId == "physics")
            {
                return std::shared_ptr<interfaces::details::IExecutionEndpoint>(endpoint);
            }
            if (participantId == "camera")
            {
                return std::shared_ptr<interfaces::details::IExecutionEndpoint>(camera);
            }
            if (participantId == "ghost")
            {
                return std::shared_ptr<interfaces::details::IExecutionEndpoint>();
            }
            if (participantId == "misconfigured")
            {
                return interfaces::Unexpected(
                    interfaces::Status{ StatusCode::eInvalidArgument, "the rate does not match", {} });
            }
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotFound, "unknown", {} });
        };
    }

    std::shared_ptr<ScriptedEndpoint> endpoint = std::make_shared<ScriptedEndpoint>();
    std::shared_ptr<ScriptedEndpoint> camera = std::make_shared<ScriptedEndpoint>();
    std::shared_ptr<std::atomic<int>> binds = std::make_shared<std::atomic<int>>(0);
    Fixture fixture;
    const std::vector<std::pair<std::string, std::string>> physics{ { "participant_id", "physics" } };
};

std::vector<std::string> pathsOf(const wire::ResultSet& set)
{
    auto values = protocol::decodeValues(set.columns(0));
    REQUIRE(values.hasValue());
    return std::get<interfaces::Values::StringList>(values.getValue().getStorage());
}

/** @brief Whether two reads agree: both fail with the same code, or return equal values and timestamps. */
bool sameRead(const interfaces::Result<interfaces::TimestampedValues>& remote,
              const interfaces::Result<interfaces::TimestampedValues>& local)
{
    if (remote.hasValue() != local.hasValue())
    {
        return false;
    }
    if (!remote.hasValue())
    {
        return remote.getError().code == local.getError().code;
    }
    wire::ValueColumn left;
    wire::ValueColumn right;
    const bool encoded = protocol::encodeValues(remote.getValue().values, left).hasValue() &&
                         protocol::encodeValues(local.getValue().values, right).hasValue();
    // Values that crossed the protocol name its type even where a local read names none, such as computed text.
    const auto& localType = local.getValue().values.getTypeName();
    return encoded && left.SerializeAsString() == right.SerializeAsString() &&
           (!localType || remote.getValue().values.getTypeName() == localType) &&
           remote.getValue().timestamps == local.getValue().timestamps;
}

} // namespace

TEST_SUITE("isaacsim.context.remote.WorldStateService")
{
    TEST_CASE("Values written through the client read back in path order, with their types")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        // Without a time, the simulation writes them at its earliest input position.
        REQUIRE(client.write({ "/A", "/B" }, "position", typed(rows({ 1, 2, 3, 4, 5, 6 }, 3), "point3f")).hasValue());
        REQUIRE(client.write({ "/A", "/B" }, "label", interfaces::Values::StringList{ "a", "b" }).hasValue());
        fixture.simulation->current = 10;

        auto positions = client.read({ "/B", "/A", "/B" }, "position");
        REQUIRE(positions.hasValue());
        CHECK_EQ(positions.getValue().getTypeName(), std::optional<std::string>("point3f"));
        CHECK_EQ(std::get<array::Array>(positions.getValue().getStorage()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 4, 5, 6 }, { 1, 2, 3 }, { 4, 5, 6 } });
        auto labels = client.read({ "/B", "/A" }, "label", 10);
        REQUIRE(labels.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(labels.getValue().getStorage()),
                 interfaces::Values::StringList{ "b", "a" });
        auto none = client.read(std::vector<std::string>{}, "label");
        REQUIRE(none.hasValue());
        CHECK_EQ(none.getValue().getBatchSize(), 0);
        auto time = client.readSimulationTime();
        REQUIRE(time.hasValue());
        CHECK_EQ(time.getValue(), 10);
    }

    TEST_CASE("Reads report publication times, and read the latest value at or before a time")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        REQUIRE(fixture.seed({ "/A" }, "mass", array::Array(std::vector<double>{ 1.0 }), 5).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "mass", array::Array(std::vector<double>{ 2.0 }), 10).hasValue());
        REQUIRE(fixture.seed({ "/A" }, "mass", array::Array(std::vector<double>{ 3.0 }), 20).hasValue());
        fixture.simulation->current = 20;

        auto latest = client.readWithTimestamps(interfaces::Query{ "/B", "/A" }, "mass");
        REQUIRE(latest.hasValue());
        CHECK_EQ(latest.getValue().timestamps, std::vector<interfaces::Timestamp>{ 10, 20 });
        CHECK_EQ(std::get<array::Array>(latest.getValue().values.getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 2.0, 3.0 });
        auto earlier = client.readWithTimestamps(interfaces::Query{ "/A", "/B" }, "mass", 15);
        REQUIRE(earlier.hasValue());
        CHECK_EQ(earlier.getValue().timestamps, std::vector<interfaces::Timestamp>{ 5, 10 });
        CHECK_EQ(std::get<array::Array>(earlier.getValue().values.getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 1.0, 2.0 });
    }

    TEST_CASE("Failures keep their StatusCode across the connection")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        REQUIRE(fixture.seed({ "/A" }, "mass", array::Array(std::vector<double>{ 1.0 }), 5).hasValue());
        fixture.simulation->current = 5;

        CHECK_EQ(client.read({ "/A", "/Missing" }, "mass").getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(client.read({ "/A" }, "mass", 6).getError().code, StatusCode::eOutOfRange);
        // A client has no participant identity, so a write at a time is refused before it is sent.
        CHECK_EQ(client.write({ "/A" }, "mass", array::Array(std::vector<double>{ 2.0 }), 5).getError().code,
                 StatusCode::eInvalidArgument);
        CHECK_EQ(fixture.simulation->untimedWrites, 0);
        fixture.simulation->failNext = interfaces::Status{ StatusCode::ePreconditionFailed, "paused", {} };
        const auto failed = client.read({ "/A" }, "mass");
        REQUIRE_FALSE(failed.hasValue());
        CHECK_EQ(failed.getError().code, StatusCode::ePreconditionFailed);
        CHECK_EQ(failed.getError().message, "paused");
        fixture.simulation->failNext = interfaces::Status{ StatusCode::eDataLoss, "lost", {} };
        CHECK_EQ(client.write({ "/A" }, "mass", array::Array(std::vector<double>{ 2.0 })).getError().code,
                 StatusCode::eDataLoss);

        // A write without a time reaches the simulation without one, which writes it at its earliest input position.
        auto untimed = client.write({ "/A" }, "mass", array::Array(std::vector<double>{ 4.0 }));
        REQUIRE_MESSAGE(untimed.hasValue(), (untimed ? std::string() : untimed.getError().message));
        CHECK_EQ(fixture.simulation->untimedWrites, 1);
        fixture.simulation->current = 6;
        CHECK_EQ(std::get<array::Array>(client.read({ "/A" }, "mass").getValue().getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 4.0 });
        // The simulation's refusal of it is the write's failure; nothing is sent again.
        fixture.simulation->failNext = interfaces::Status{ StatusCode::eOutOfRange, "no input position", {} };
        CHECK_EQ(client.write({ "/A" }, "mass", array::Array(std::vector<double>{ 8.0 })).getError().code,
                 StatusCode::eOutOfRange);
        CHECK_EQ(fixture.simulation->untimedWrites, 1);
        // An invalid write fails as such.
        CHECK_EQ(client.write({ "/A" }, "", array::Array(std::vector<double>{ 1.0 })).getError().code,
                 StatusCode::eInvalidArgument);
        // The protocol cannot write to prims chosen by predicates.
        interfaces::Query massive;
        massive.has("mass");
        CHECK_EQ(client.write(massive, "mass", array::Array(std::vector<double>{ 2.0 })).getError().code,
                 StatusCode::eNotSupported);
    }

    TEST_CASE("Predicates reach the simulation, which chooses the prims")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        REQUIRE(fixture.seed({ "/A", "/C" }, "mass", array::Array(std::vector<double>{ 1.0, 3.0 }), 1).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "label", interfaces::Values::StringList{ "b" }, 1).hasValue());
        fixture.simulation->current = 1;
        interfaces::Query massive;
        massive.has("mass");
        auto masses = client.read(massive, "mass");
        REQUIRE(masses.hasValue());
        CHECK_EQ(std::get<array::Array>(masses.getValue().getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 1.0, 3.0 });
        CHECK_EQ(fixture.simulation->lastHasCount(), 1);
    }

    TEST_CASE("A read returns the prims that have each attribute, split by type")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        REQUIRE(fixture.seed({ "/A" }, "v", typed(rows({ 1, 2, 3 }, 3), "float3"), 1).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "v", typed(rows({ 4, 5, 6 }, 3), "color3f"), 1).hasValue());
        REQUIRE(fixture.seed({ "/A" }, "w", array::Array(std::vector<int32_t>{ 7 }), 1).hasValue());
        fixture.simulation->current = 1;

        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path", "v", "w" }, { "/A", "/B", "/C" }), response).ok());
        REQUIRE_EQ(response.result_sets_size(), 3);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });
        CHECK_EQ(response.result_sets(0).attributes(1), "v");
        CHECK_FALSE(response.result_sets(0).columns(1).has_type_name());
        CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/B" });
        CHECK_EQ(response.result_sets(1).columns(1).type_name(), "color3f");
        CHECK_EQ(pathsOf(response.result_sets(2)), std::vector<std::string>{ "/A" });
        CHECK_EQ(response.result_sets(2).attributes(1), "w");
        CHECK_FALSE(response.result_sets(0).has_simulation_time_ns());
        CHECK_EQ(response.read_watermark_ns(), ordinalOf(1));
        CHECK_EQ(response.available_watermark_ns(), ordinalOf(1));

        // The client cannot combine one attribute's values of different types.
        CHECK_EQ(client.read({ "/A", "/B" }, "v").getError().code, StatusCode::eInvalidArgument);

        // Paths alone list the prims that exist.
        wire::ReadWorldStateResponse prims;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path" }, { "/A", "/C", "/B" }), prims).ok());
        REQUIRE_EQ(prims.result_sets_size(), 1);
        CHECK_EQ(pathsOf(prims.result_sets(0)), std::vector<std::string>{ "/A", "/B" });
    }

    TEST_CASE("Timestamped and ranged reads group rows by publication time")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 5).hasValue());
        REQUIRE(fixture.seed({ "/B", "/C" }, "m", array::Array(std::vector<double>{ 2.0, 3.0 }), 10).hasValue());
        fixture.simulation->current = 10;

        auto request = readRequest({ "usd-path", "m" }, { "/A", "/B", "/C" });
        request.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(request, response).ok());
        REQUIRE_EQ(response.result_sets_size(), 2);
        CHECK_EQ(response.result_sets(0).simulation_time_ns(), ordinalOf(5));
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });
        CHECK_EQ(response.result_sets(1).simulation_time_ns(), ordinalOf(10));
        CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/B", "/C" });

        // A start time keeps the rows published since then; LATEST combines them in one untimed set.
        request.mutable_read()->set_history(wire::LATEST);
        request.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(ordinalOf(6));
        wire::ReadWorldStateResponse changed;
        REQUIRE(fixture.rawRead(request, changed).ok());
        REQUIRE_EQ(changed.result_sets_size(), 1);
        CHECK_FALSE(changed.result_sets(0).has_simulation_time_ns());
        CHECK_EQ(pathsOf(changed.result_sets(0)), std::vector<std::string>{ "/B", "/C" });
    }

    TEST_CASE("A long-poll read waits for progress, within its budget")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 1).hasValue());
        fixture.simulation->current = 1;
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(ordinalOf(50));

        wire::ReadWorldStateResponse response;
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        request.set_max_wait_ms(30);
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);

        request.set_max_wait_ms(5000);
        std::thread advance(
            [&]
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                fixture.simulation->current = 50;
            });
        const auto waited = fixture.rawRead(request, response);
        advance.join();
        REQUIRE(waited.ok());
        CHECK_EQ(response.read_watermark_ns(), ordinalOf(50));
        REQUIRE_EQ(response.result_sets_size(), 1);

        // A simulation that ends stops the wait.
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(ordinalOf(90));
        fixture.simulation->stop();
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
    }

    TEST_CASE("Shutting down ends waiting reads as not running and releases the simulation")
    {
        Fixture fixture;
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(ordinalOf(50));
        request.set_max_wait_ms(5000);
        std::atomic<bool> done{ false };
        ::grpc::Status status;
        std::thread reader(
            [&]
            {
                wire::ReadWorldStateResponse response;
                status = fixture.rawRead(request, response);
                done = true;
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const auto started = std::chrono::steady_clock::now();
        fixture.grpcServer->shutdown();
        reader.join();
        CHECK(done);
        // The server retires the simulation it serves: FAILED_PRECONDITION with the canonical termination detail of
        // a read, which applied nothing.
        CHECK_EQ(status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(status.error_details(), protocol::encodeTermination(protocol::MutationApplication::eNotApplicable));
        const auto converted = protocol::fromCallStatus(transport::toCallStatus(status), std::nullopt);
        CHECK_EQ(converted.code, StatusCode::eStopped);
        CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(2));
        CHECK_EQ(fixture.simulation.use_count(), 1);
        fixture.grpcServer->shutdown();
    }

    TEST_CASE("Requests the server does not support, or that are malformed, are rejected")
    {
        Fixture fixture;
        wire::ReadWorldStateResponse response;
        CHECK_EQ(fixture.rawRead(readRequest({ "*" }, {}), response).error_code(), ::grpc::StatusCode::UNIMPLEMENTED);
        CHECK_EQ(fixture.rawRead(readRequest({ "physics:*" }, {}), response).error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        REQUIRE(fixture.rawRead(readRequest({}, {}), response).ok());
        CHECK_EQ(response.result_sets_size(), 0);
        wire::ReadWorldStateRequest continuation;
        continuation.set_simulation_id("sim");
        continuation.set_iterator("next");
        CHECK_EQ(fixture.rawRead(continuation, response).error_code(), ::grpc::StatusCode::INVALID_ARGUMENT);
        auto full = readRequest({ "m" }, { "/A" });
        full.mutable_read()->set_history(wire::FULL);
        CHECK_EQ(fixture.rawRead(full, response).error_code(), ::grpc::StatusCode::UNIMPLEMENTED);
        auto ranged = readRequest({ "m" }, { "/A" });
        ranged.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(0);
        CHECK_EQ(fixture.rawRead(ranged, response).error_code(), ::grpc::StatusCode::UNIMPLEMENTED);
        auto other = readRequest({ "m" }, { "/A" });
        other.set_simulation_id("other");
        CHECK_EQ(fixture.rawRead(other, response).error_code(), ::grpc::StatusCode::NOT_FOUND);

        const auto update = [](wire::WriteWorldStateRequest& request, std::string attribute, size_t count)
        {
            auto* op = request.add_write()->mutable_update();
            op->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "/A" }, *op->mutable_keys()->mutable_values())
                        .hasValue());
            auto* column = op->add_values();
            column->mutable_attribute()->set_attribute_name(std::move(attribute));
            REQUIRE(protocol::encodeValues(array::Array(std::vector<double>(count, 1.0)), *column->mutable_values())
                        .hasValue());
            return op;
        };
        wire::WriteWorldStateRequest empty;
        empty.set_simulation_id("sim");
        CHECK_EQ(fixture.rawWrite(empty), ::grpc::StatusCode::INVALID_ARGUMENT);
        // An update without a time is input at the simulation's earliest input position, as on the outside-in route.
        wire::WriteWorldStateRequest untimed;
        untimed.set_simulation_id("sim");
        update(untimed, "m", 1);
        CHECK_EQ(fixture.rawWrite(untimed), ::grpc::StatusCode::OK);
        CHECK_EQ(fixture.simulation->untimedWrites, 1);
        wire::WriteWorldStateRequest paths;
        paths.set_simulation_id("sim");
        update(paths, "usd-path", 1);
        CHECK_EQ(fixture.rawWrite(paths), ::grpc::StatusCode::INVALID_ARGUMENT);
        wire::WriteWorldStateRequest mismatched;
        mismatched.set_simulation_id("sim");
        update(mismatched, "m", 2);
        CHECK_EQ(fixture.rawWrite(mismatched), ::grpc::StatusCode::INVALID_ARGUMENT);
        wire::WriteWorldStateRequest insert;
        insert.set_simulation_id("sim");
        update(insert, "m", 1)->set_write_mode(wire::INSERT);
        CHECK_EQ(fixture.rawWrite(insert), ::grpc::StatusCode::UNIMPLEMENTED);
        // Unsupported operations take precedence over malformed ones.
        wire::WriteWorldStateRequest advance;
        advance.set_simulation_id("sim");
        update(advance, "usd-path", 2);
        advance.add_write()->mutable_update_simulation_time_ns()->set_simulation_time_ns(5);
        CHECK_EQ(fixture.rawWrite(advance), ::grpc::StatusCode::UNIMPLEMENTED);
        wire::WriteWorldStateRequest keysOnly;
        keysOnly.set_simulation_id("sim");
        update(keysOnly, "m", 1)->clear_values();
        // An update without columns writes nothing, and so does one without keys, even with its value arms unset.
        CHECK_EQ(fixture.rawWrite(keysOnly), ::grpc::StatusCode::OK);
        wire::WriteWorldStateRequest noKeys;
        noKeys.set_simulation_id("sim");
        auto* none = update(noKeys, "m", 0);
        none->mutable_keys()->mutable_values()->Clear();
        none->mutable_values(0)->mutable_values()->Clear();
        CHECK_EQ(fixture.rawWrite(noKeys), ::grpc::StatusCode::OK);
        // A request without participant identity sets no time: the request's or an update's, even one that writes
        // nothing, refuses it whole before anything else, as omniverse-simulation's outside-in endpoint refuses it.
        keysOnly.set_simulation_time_ns(1);
        CHECK_EQ(fixture.rawWrite(keysOnly), ::grpc::StatusCode::INVALID_ARGUMENT);
        noKeys.mutable_write(0)->mutable_update()->set_simulation_time_ns(1);
        CHECK_EQ(fixture.rawWrite(noKeys), ::grpc::StatusCode::INVALID_ARGUMENT);
        advance.set_simulation_time_ns(1);
        CHECK_EQ(fixture.rawWrite(advance), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(fixture.simulation->untimedWrites, 1);
        // `*` names no attribute of a write, even of one that writes nothing.
        for (const auto* starred : { "*", "m*" })
        {
            wire::WriteWorldStateRequest star;
            star.set_simulation_id("sim");
            update(star, starred, 1);
            CHECK_EQ(fixture.rawWrite(star), ::grpc::StatusCode::INVALID_ARGUMENT);
            wire::WriteWorldStateRequest emptyStar;
            emptyStar.set_simulation_id("sim");
            update(emptyStar, starred, 0)->mutable_keys()->mutable_values()->Clear();
            CHECK_EQ(fixture.rawWrite(emptyStar), ::grpc::StatusCode::INVALID_ARGUMENT);
        }
        // This fake simulation has no atomic batch interface. The server does not split the request.
        wire::WriteWorldStateRequest twoColumns;
        twoColumns.set_simulation_id("sim");
        update(twoColumns, "m", 1);
        update(twoColumns, "n", 1);
        CHECK_EQ(fixture.rawWrite(twoColumns), ::grpc::StatusCode::UNIMPLEMENTED);
        wire::WriteWorldStateRequest remove;
        remove.set_simulation_id("sim");
        remove.add_write()->mutable_delete_()->add_delete_("m");
        CHECK_EQ(fixture.rawWrite(remove), ::grpc::StatusCode::UNIMPLEMENTED);

        wire::ReadSimulationTimeRequest perAttribute;
        perAttribute.set_simulation_id("sim");
        perAttribute.add_attributes("m");
        ::grpc::ClientContext context;
        wire::ReadSimulationTimeResponse time;
        CHECK_EQ(fixture.stub->ReadSimulationTime(&context, perAttribute, &time).error_code(),
                 ::grpc::StatusCode::UNIMPLEMENTED);
    }

    TEST_CASE("The access token admits requests")
    {
        Fixture fixture(g_kToken);
        // A client holding the token writes, without a time.
        REQUIRE(fixture.client->write({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 })).hasValue());
        wire::ReadWorldStateResponse response;
        CHECK_EQ(fixture.rawRead(readRequest({ "m" }, { "/A" }), response).error_code(),
                 ::grpc::StatusCode::UNAUTHENTICATED);
        auto wrong = remote::RemoteSimulationData::connect(
            { connectTo(fixture.target), "sim", std::string(32, 'x'), std::chrono::seconds(10) });
        REQUIRE(wrong.hasValue());
        CHECK_EQ(wrong.getValue()->read({ "/A" }, "m").getError().code, StatusCode::ePreconditionFailed);
        auto other = remote::RemoteSimulationData::connect(
            { connectTo(fixture.target), "other", g_kToken, std::chrono::seconds(10) });
        REQUIRE(other.hasValue());
        CHECK_EQ(other.getValue()->read({ "/A" }, "m").getError().code, StatusCode::eNotFound);
        // A repeated token entry is malformed, even when each entry holds the token.
        const auto readWith = [&](int entries)
        {
            ::grpc::ClientContext context;
            for (int entry = 0; entry < entries; ++entry)
            {
                context.AddMetadata("isaac-world-state-access-token-bin", g_kToken);
            }
            return fixture.stub->ReadWorldState(&context, readRequest({ "m" }, { "/A" }), &response).error_code();
        };
        CHECK_EQ(readWith(1), ::grpc::StatusCode::OK);
        CHECK_EQ(readWith(2), ::grpc::StatusCode::UNAUTHENTICATED);
    }

    TEST_CASE("Client configuration is validated, and an unreachable service fails calls")
    {
        CHECK_EQ(remote::RemoteSimulationData::connect({ connectTo("127.0.0.1:1"), "sim", "", {} }).getError().code,
                 StatusCode::eInvalidArgument);
        CHECK_EQ(remote::RemoteSimulationData::connect({ nullptr, "sim", "", std::chrono::seconds(1) }).getError().code,
                 StatusCode::eInvalidArgument);
        CHECK_EQ(remote::RemoteSimulationData::connect({ connectTo("127.0.0.1:1"), "sim", "short", {} }).getError().code,
                 StatusCode::eInvalidArgument);

        // Nothing listens on port 1.
        auto unreachable = remote::RemoteSimulationData::connect(
            { connectTo("127.0.0.1:1"), "sim", "", std::chrono::milliseconds(500) });
        REQUIRE(unreachable.hasValue());
        const auto code = unreachable.getValue()->read({ "/A" }, "m").getError().code;
        CHECK((code == StatusCode::eUnavailable || code == StatusCode::eTimeout));
    }

    TEST_CASE("Remote reads agree with reading the simulation directly")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        auto& simulation = *fixture.simulation;
        // Different publication times, a prim without the attribute, mixed types, and prims of two attributes.
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 10).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "m", array::Array(std::vector<double>{ 2.0 }), 5).hasValue());
        REQUIRE(
            fixture.seed({ "/A", "/B", "/C" }, "label", interfaces::Values::StringList{ "a", "b", "c" }, 5).hasValue());
        REQUIRE(fixture.seed({ "/A" }, "v", typed(rows({ 1, 2, 3 }, 3), "float3"), 5).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "v", typed(rows({ 4, 5, 6 }, 3), "color3f"), 5).hasValue());
        simulation.current = 10;

        const auto has = [](const std::string& name)
        {
            interfaces::Query query;
            query.has(name);
            return query;
        };
        const std::vector<std::pair<interfaces::Query, std::string>> reads{
            { has("m"), "m" },
            { has("label"), "m" },
            { has("label"), "label" },
            { has("label"), "usd-path" },
            { has("v"), "v" },
            { has("missing"), "m" },
            { interfaces::Query(std::vector<std::string>{ "/B", "/A", "/B" }), "m" },
            { interfaces::Query(std::vector<std::string>{ "/A", "/C" }), "m" },
            { interfaces::Query(std::vector<std::string>{ "/C", "/A" }), "usd-path" },
            { interfaces::Query(std::vector<std::string>{ "/A", "/Nope" }), "usd-path" },
            { interfaces::Query(std::vector<std::string>{}), "m" },
            { interfaces::Query(std::vector<std::string>{}), "usd-path" },
            { interfaces::Query(std::vector<std::string>{ "/A", "/C" }), "kids" },
            { has("label"), "kids" },
            { interfaces::Query(std::vector<std::string>{ "/A", "/Nope" }), "kids" },
        };
        for (const auto& [query, attribute] : reads)
        {
            for (const std::optional<interfaces::Timestamp> time :
                 { std::optional<interfaces::Timestamp>{}, std::optional<interfaces::Timestamp>(7) })
            {
                CAPTURE(attribute);
                CAPTURE(time.value_or(-1));
                CAPTURE(QueryAccess::predicates(query).size());
                const auto plain = [&](const interfaces::IData& data) -> interfaces::Result<interfaces::TimestampedValues>
                {
                    auto values = data.read(query, attribute, time);
                    if (!values)
                    {
                        return interfaces::Unexpected(values.getError());
                    }
                    return interfaces::TimestampedValues{ std::move(values.getValue()), {} };
                };
                CHECK(sameRead(plain(client), plain(simulation)));
                if (attribute != "usd-path")
                {
                    CHECK(sameRead(client.readWithTimestamps(query, attribute, time),
                                   simulation.readWithTimestamps(query, attribute, time)));
                }
            }
        }

        // Empty reads have the value types of a local OVStage read.
        auto empty = client.read(has("missing"), "m");
        REQUIRE(empty.hasValue());
        CHECK(std::holds_alternative<array::Array>(empty.getValue().getStorage()));
        CHECK_EQ(client.readWithTimestamps(has("label"), "usd-path").getError().code, StatusCode::eNotSupported);
    }

    TEST_CASE("One client serves reads from several threads")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A", "/B" }, "m", array::Array(std::vector<double>{ 1.0, 2.0 }), 1).hasValue());
        fixture.simulation->current = 1;
        std::atomic<int> failures{ 0 };
        std::vector<std::thread> readers;
        for (int thread = 0; thread < 8; ++thread)
        {
            readers.emplace_back(
                [&, thread]
                {
                    for (int read = 0; read < 50; ++read)
                    {
                        const std::vector<std::string> order = (thread + read) % 2 ?
                                                                   std::vector<std::string>{ "/B", "/A" } :
                                                                   std::vector<std::string>{ "/A", "/B" };
                        auto values = fixture.client->read(order, "m");
                        const double first = order.front() == "/A" ? 1.0 : 2.0;
                        if (!values ||
                            std::get<array::Array>(values.getValue().getStorage()).get<std::vector<double>>().front() !=
                                first)
                        {
                            ++failures;
                        }
                    }
                });
        }
        for (auto& reader : readers)
        {
            reader.join();
        }
        CHECK_EQ(failures.load(), 0);
    }

    TEST_CASE("A read waits until the simulation can read its time, not only until its current time reaches it")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 0).hasValue());
        fixture.simulation->sealed = false;
        CHECK_EQ(fixture.client->read({ "/A" }, "m", 0).getError().code, StatusCode::eOutOfRange);
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(ordinalOf(0));
        wire::ReadWorldStateResponse response;
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);

        request.set_max_wait_ms(5000);
        std::thread seal(
            [&]
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                fixture.simulation->sealed = true;
            });
        const auto waited = fixture.rawRead(request, response);
        seal.join();
        REQUIRE(waited.ok());
        CHECK_EQ(response.result_sets_size(), 1);
    }

    TEST_CASE("Prims without the attribute are skipped one at a time when the simulation cannot test HAS")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        REQUIRE(fixture.seed({ "/A", "/B" }, "m", array::Array(std::vector<double>{ 1.0, 2.0 }), 1).hasValue());
        REQUIRE(fixture.seed({ "/C" }, "label", interfaces::Values::StringList{ "c" }, 1).hasValue());
        fixture.simulation->current = 1;
        fixture.simulation->rejectHas = true;

        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path", "m" }, { "/B", "/C", "/A", "/Nope" }), response).ok());
        // /C exists without m, so its path is listed on its own.
        REQUIRE_EQ(response.result_sets_size(), 2);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/B", "/A" });
        CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/C" });
        wire::ReadWorldStateResponse prims;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path" }, { "/C", "/Nope", "/A" }), prims).ok());
        CHECK_EQ(pathsOf(prims.result_sets(0)), std::vector<std::string>{ "/C", "/A" });
        CHECK_EQ(client.read({ "/A", "/C" }, "m").getError().code, StatusCode::eInvalidArgument);
        auto values = client.read({ "/B", "/A" }, "m");
        REQUIRE(values.hasValue());
        CHECK_EQ(std::get<array::Array>(values.getValue().getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 2.0, 1.0 });
    }

    TEST_CASE("A publication between listing and reading never pairs a prim with another prim's value")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A", "/X" }, "m", array::Array(std::vector<double>{ 1.0, 2.0 }), 1).hasValue());
        fixture.simulation->current = 1;
        fixture.simulation->moveAfterListing = true;
        wire::ReadWorldStateRequest request;
        request.set_simulation_id("sim");
        request.mutable_read()->add_select("usd-path");
        request.mutable_read()->add_select("m");
        interfaces::Query query;
        query.has("m");
        REQUIRE(protocol::encodeQuery(query, *request.mutable_read()->mutable_filter()).hasValue());
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(request, response).ok());
        std::map<std::string, double> pairs;
        for (const auto& set : response.result_sets())
        {
            const auto paths = pathsOf(set);
            auto values = protocol::decodeValues(set.columns(1));
            REQUIRE(values.hasValue());
            const auto numbers = std::get<array::Array>(values.getValue().getStorage()).get<std::vector<double>>();
            for (size_t row = 0; row < paths.size(); ++row)
            {
                pairs[paths[row]] = numbers[row];
            }
        }
        // /X moved to /Y after the listing, so /X has no value to read, and nothing is paired with /X.
        CHECK_EQ(pairs, std::map<std::string, double>{ { "/A", 1.0 } });
    }

    TEST_CASE("A request over the server's size limit is refused")
    {
        Fixture fixture("", 1024);
        const auto rejected = fixture.client->write({ "/A" }, "big", array::Array(std::vector<double>(4096, 1.0)));
        REQUIRE_FALSE(rejected.hasValue());
        CHECK_EQ(rejected.getError().code, StatusCode::eResourceExhausted);
        CHECK(fixture.client->write({ "/A" }, "small", array::Array(std::vector<double>{ 1.0 })).hasValue());
    }
    TEST_CASE("A missing prim does not drop the computed values of the prims that exist")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 1).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "label", interfaces::Values::StringList{ "b" }, 1).hasValue());
        fixture.simulation->current = 1;
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path", "kids" }, { "/A", "/Nope", "/B" }), response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A", "/B" });
    }

    TEST_CASE("Mixed types and missing prims are read by halves at any prim count, without HAS")
    {
        Fixture fixture;
        std::vector<std::string> first;
        std::vector<std::string> second;
        for (int index = 0; index < 1025; ++index)
        {
            (index % 2 ? second : first).push_back("/P" + std::to_string(index));
        }
        const auto vectors = [](size_t count) { return rows(std::vector<float>(count * 3, 1.f), 3); };
        REQUIRE(fixture.seed(first, "v", typed(vectors(first.size()), "float3"), 1).hasValue());
        REQUIRE(fixture.seed(second, "v", typed(vectors(second.size()), "color3f"), 1).hasValue());
        fixture.simulation->current = 1;
        std::vector<std::string> all = first;
        all.insert(all.end(), second.begin(), second.end());
        const auto rowCount = [](const wire::ReadWorldStateResponse& response)
        {
            size_t count = 0;
            for (const auto& set : response.result_sets())
            {
                count += pathsOf(set).size();
            }
            return count;
        };

        // Mixed types above 1024 prims: a set per type, every prim kept.
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path", "v" }, all), response).ok());
        CHECK_EQ(response.result_sets_size(), 2);
        CHECK_EQ(rowCount(response), all.size());

        // Missing prims above 1024 prims, also where the simulation cannot evaluate HAS: the prims that exist are read.
        auto withMissing = all;
        withMissing.push_back("/Nope");
        REQUIRE(fixture.seed(all, "m", array::Array(std::vector<double>(all.size(), 1.0)), 1).hasValue());
        for (const bool rejectHas : { false, true })
        {
            CAPTURE(rejectHas);
            fixture.simulation->rejectHas = rejectHas;
            REQUIRE(fixture.rawRead(readRequest({ "usd-path", "m" }, withMissing), response).ok());
            REQUIRE_EQ(response.result_sets_size(), 1);
            CHECK_EQ(pathsOf(response.result_sets(0)).size(), all.size());
            REQUIRE(fixture.rawRead(readRequest({ "usd-path" }, withMissing), response).ok());
            CHECK_EQ(pathsOf(response.result_sets(0)).size(), all.size());
        }
    }

    TEST_CASE("A HAS listing the simulation refuses is no hint: the read keeps the prims that give a value")
    {
        Fixture fixture;
        auto& client = *fixture.client;
        REQUIRE(fixture.seed({ "/A", "/B" }, "m", array::Array(std::vector<double>{ 1.0, 2.0 }), 1).hasValue());
        REQUIRE(fixture.seed({ "/C" }, "label", interfaces::Values::StringList{ "c" }, 1).hasValue());
        fixture.simulation->current = 1;
        fixture.simulation->rejectHas = true;
        for (const auto code : { StatusCode::eOutOfRange, StatusCode::eUnavailable, StatusCode::eNotSupported })
        {
            const auto value = static_cast<int>(code);
            CAPTURE(value);
            fixture.simulation->hasRefusal = code;
            wire::ReadWorldStateResponse response;
            REQUIRE(fixture.rawRead(readRequest({ "usd-path", "m" }, { "/B", "/C", "/A", "/Nope" }), response).ok());
            REQUIRE_EQ(response.result_sets_size(), 2);
            CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/B", "/A" });
            CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/C" });
        }
    }

    TEST_CASE("A path list's pseudo-root is left out only when absent; another failure of its read fails the read")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 1).hasValue());
        fixture.simulation->current = 1;
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path" }, { "/A", "/", "/Nope" }), response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });
        fixture.simulation->failRoot = interfaces::Status{ StatusCode::eInternalError, "root unreadable", {} };
        wire::ReadWorldStateResponse failed;
        CHECK_EQ(fixture.rawRead(readRequest({ "usd-path" }, { "/A", "/", "/Nope" }), failed).error_code(),
                 ::grpc::StatusCode::INTERNAL);
    }

    TEST_CASE("A time before zero is out of range, without waiting")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 0).hasValue());
        CHECK_EQ(fixture.client->read({ "/A" }, "m", -5).getError().code, StatusCode::eOutOfRange);
        for (auto request : { readRequest({ "m" }, { "/A" }), readRequest({}, {}) })
        {
            request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(-5);
            request.set_max_wait_ms(5000);
            wire::ReadWorldStateResponse response;
            const auto started = std::chrono::steady_clock::now();
            CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::OUT_OF_RANGE);
            CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(2));
        }
    }

    TEST_CASE("A prim that leaves during a read does not narrow away computed values of the prims that remain")
    {
        // Between a predicate's listing and its read.
        {
            Fixture fixture;
            REQUIRE(fixture.seed({ "/A", "/X" }, "m", array::Array(std::vector<double>{ 1.0, 2.0 }), 1).hasValue());
            fixture.simulation->current = 1;
            fixture.simulation->moveAfterListing = true;
            wire::ReadWorldStateRequest request;
            request.set_simulation_id("sim");
            request.mutable_read()->add_select("usd-path");
            request.mutable_read()->add_select("kids");
            interfaces::Query query;
            query.has("m");
            REQUIRE(protocol::encodeQuery(query, *request.mutable_read()->mutable_filter()).hasValue());
            wire::ReadWorldStateResponse response;
            REQUIRE(fixture.rawRead(request, response).ok());
            REQUIRE_EQ(response.result_sets_size(), 1);
            CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });
        }
        // Between two attributes of a path list: the prims listed for the first are stale for the second.
        {
            Fixture fixture;
            REQUIRE(fixture.seed({ "/A", "/X" }, "m", array::Array(std::vector<double>{ 1.0, 2.0 }), 1).hasValue());
            fixture.simulation->current = 1;
            fixture.simulation->moveAfterListing = true;
            wire::ReadWorldStateResponse response;
            REQUIRE(fixture.rawRead(readRequest({ "usd-path", "m", "kids" }, { "/A", "/X", "/Nope" }), response).ok());
            REQUIRE_EQ(response.result_sets_size(), 2);
            CHECK_EQ(response.result_sets(0).attributes(1), "m");
            CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });
            CHECK_EQ(response.result_sets(1).attributes(1), "kids");
            CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/A" });
        }
    }

    TEST_CASE("A start before zero is out of range too")
    {
        Fixture fixture;
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(-1);
        request.mutable_read()->set_history(wire::LATEST);
        wire::ReadWorldStateResponse response;
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::OUT_OF_RANGE);
    }

    TEST_CASE("Selecting prim paths lists matched prims without the other selected attributes")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 1).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "label", interfaces::Values::StringList{ "b" }, 1).hasValue());
        fixture.simulation->current = 1;

        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path", "m" }, { "/A", "/B", "/Nope" }), response).ok());
        REQUIRE_EQ(response.result_sets_size(), 2);
        CHECK_EQ(response.result_sets(0).attributes(1), "m");
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });
        REQUIRE_EQ(response.result_sets(1).attributes_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/B" });

        wire::ReadWorldStateResponse none;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path", "missing" }, { "/A", "/B" }), none).ok());
        REQUIRE_EQ(none.result_sets_size(), 1);
        CHECK_EQ(pathsOf(none.result_sets(0)), std::vector<std::string>{ "/A", "/B" });

        // Predicates list their matched prims the same way, and the client still reads the attribute alone.
        wire::ReadWorldStateRequest request;
        request.set_simulation_id("sim");
        request.mutable_read()->add_select("usd-path");
        request.mutable_read()->add_select("m");
        interfaces::Query labelled;
        labelled.has("label");
        REQUIRE(protocol::encodeQuery(labelled, *request.mutable_read()->mutable_filter()).hasValue());
        wire::ReadWorldStateResponse predicate;
        REQUIRE(fixture.rawRead(request, predicate).ok());
        REQUIRE_EQ(predicate.result_sets_size(), 1);
        CHECK_EQ(pathsOf(predicate.result_sets(0)), std::vector<std::string>{ "/B" });
        auto masses = fixture.client->read({ "/A" }, "m");
        REQUIRE(masses.hasValue());
        CHECK_EQ(std::get<array::Array>(masses.getValue().getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 1.0 });
    }

    TEST_CASE("A server owns its port, and serves as many requests at once as its thread limit")
    {
        Fixture fixture;
        server::SimulationServerConfig taken;
        taken.listeners = { transport::GrpcListener::create({ fixture.target }).getValue() };
        taken.simulationId = "other";
        taken.maximumWait = std::chrono::seconds(1);
        const auto otherSimulation = std::make_shared<FakeSimulation>();
        auto other = server::SimulationServer::start(otherSimulation, otherSimulation, taken);
        REQUIRE_FALSE(other.hasValue());
        CHECK_EQ(other.getError().code, StatusCode::ePreconditionFailed);

        for (const int threads : { 1, 2 })
        {
            CAPTURE(threads);
            auto simulation = std::make_shared<FakeSimulation>();
            auto listener = transport::GrpcListener::create({ "127.0.0.1:0", 64 * 1024 * 1024, threads }).getValue();
            server::SimulationServerConfig config;
            config.simulationId = "sim";
            config.listeners = { listener };
            config.maximumWait = std::chrono::seconds(5);
            auto grpcServer = server::SimulationServer::start(simulation, simulation, config);
            REQUIRE(grpcServer.hasValue());
            const auto target = "127.0.0.1:" + std::to_string(listener->getPort());
            auto client =
                remote::RemoteSimulationData::connect({ connectTo(target), "sim", "", std::chrono::seconds(10) });
            REQUIRE(client.hasValue());
            CHECK(client.getValue()->readSimulationTime().hasValue());

            // One request waits in a long-poll; a second is served only when the limit leaves room for it.
            auto stub =
                wire::WorldStateService::NewStub(::grpc::CreateChannel(target, ::grpc::InsecureChannelCredentials()));
            auto request = readRequest({ "m" }, { "/A" });
            request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(ordinalOf(50));
            request.set_max_wait_ms(5000);
            ::grpc::StatusCode waited = ::grpc::StatusCode::UNKNOWN;
            std::thread waiting(
                [&]
                {
                    ::grpc::ClientContext context;
                    wire::ReadWorldStateResponse response;
                    waited = stub->ReadWorldState(&context, request, &response).error_code();
                });
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            const auto second = client.getValue()->readSimulationTime();
            if (threads == 1)
            {
                REQUIRE_FALSE(second.hasValue());
                CHECK_EQ(second.getError().code, StatusCode::eResourceExhausted);
            }
            else
            {
                CHECK(second.hasValue());
            }
            simulation->current = 50;
            waiting.join();
            CHECK_EQ(waited, ::grpc::StatusCode::OK);
        }
    }

    TEST_CASE("Watermarks report only times the simulation can read")
    {
        Fixture fixture;
        fixture.simulation->sealed = false;
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({}, {}), response).ok());
        CHECK_EQ(response.available_watermark_ns(), ordinalOf(-1));
        CHECK_EQ(response.read_watermark_ns(), ordinalOf(-1));
        fixture.simulation->sealed = true;
        fixture.simulation->current = 7;
        REQUIRE(fixture.rawRead(readRequest({}, {}), response).ok());
        CHECK_EQ(response.available_watermark_ns(), ordinalOf(7));
    }

    TEST_CASE("A write that sets a time is refused whole, by the client and by the server, and only one without is taken")
    {
        Fixture fixture;
        fixture.simulation->current = 10;
        // The client has no participant identity, so it refuses a time before anything is sent, even a sealed one.
        const auto calls = fixture.check->checkedCalls();
        for (const interfaces::Timestamp time : { 5, 11 })
        {
            const auto rejected = fixture.client->write({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), time);
            REQUIRE_FALSE(rejected.hasValue());
            CHECK_EQ(rejected.getError().code, StatusCode::eInvalidArgument);
            const auto batch = fixture.client->writeBatch(
                { { interfaces::Query("/A"), "m", array::Array(std::vector<double>{ 1.0 }) } }, time);
            REQUIRE_FALSE(batch.hasValue());
            CHECK_EQ(batch.getError().code, StatusCode::eInvalidArgument);
        }
        CHECK_EQ(fixture.check->checkedCalls(), calls);
        // The server refuses a request's time and an update's own, in either combination, as one with neither is taken.
        const auto write = [&](std::optional<int64_t> requestOrdinal, std::optional<int64_t> updateOrdinal, double value)
        {
            wire::WriteWorldStateRequest request;
            request.set_simulation_id("sim");
            if (requestOrdinal)
            {
                request.set_simulation_time_ns(*requestOrdinal);
            }
            auto* update = request.add_write()->mutable_update();
            if (updateOrdinal)
            {
                update->set_simulation_time_ns(*updateOrdinal);
            }
            update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            REQUIRE(protocol::encodeValues(
                        interfaces::Values::StringList{ "/A" }, *update->mutable_keys()->mutable_values())
                        .hasValue());
            auto* column = update->add_values();
            column->mutable_attribute()->set_attribute_name("m");
            REQUIRE(
                protocol::encodeValues(array::Array(std::vector<double>{ value }), *column->mutable_values()).hasValue());
            return fixture.rawWrite(request);
        };
        CHECK_EQ(write(std::nullopt, ordinalOf(11), 1.0), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(write(ordinalOf(11), std::nullopt, 1.0), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(write(ordinalOf(11), ordinalOf(12), 2.0), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(write(ordinalOf(5), std::nullopt, 2.0), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(fixture.simulation->untimedWrites, 0);
        CHECK_EQ(write(std::nullopt, std::nullopt, 3.0), ::grpc::StatusCode::OK);
        CHECK_EQ(fixture.simulation->untimedWrites, 1);
        fixture.simulation->current = 11;
        const auto stored = fixture.client->readWithTimestamps(interfaces::Query("/A"), "m");
        REQUIRE(stored.hasValue());
        CHECK_EQ(std::get<array::Array>(stored.getValue().values.getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 3.0 });
        CHECK_EQ(stored.getValue().timestamps, std::vector<interfaces::Timestamp>{ 11 });
        // A simulation that has no input position left refuses an untimed write; that is no write conflict.
        fixture.simulation->failNext = interfaces::Status{ StatusCode::eOutOfRange, "no input position", {} };
        CHECK_EQ(write(std::nullopt, std::nullopt, 4.0), ::grpc::StatusCode::OUT_OF_RANGE);
    }

    TEST_CASE("Only untimed full reads list prims without the selected attributes")
    {
        Fixture fixture;
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 1).hasValue());
        REQUIRE(fixture.seed({ "/B" }, "label", interfaces::Values::StringList{ "b" }, 1).hasValue());
        REQUIRE(fixture.seed({ "/C" }, "other", interfaces::Values::StringList{ "c" }, 1).hasValue());
        fixture.simulation->current = 1;

        // A prim with any selected attribute is not listed again; /C has none.
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "usd-path", "m", "label" }, { "/A", "/B", "/C" }), response).ok());
        REQUIRE_EQ(response.result_sets_size(), 3);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });
        CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/B" });
        REQUIRE_EQ(response.result_sets(2).attributes_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(2)), std::vector<std::string>{ "/C" });

        // Timestamped reads, and reads from a start time, list only prims with values, each set stamped.
        auto timestamped = readRequest({ "usd-path", "m" }, { "/A", "/B" });
        timestamped.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
        REQUIRE(fixture.rawRead(timestamped, response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK(response.result_sets(0).has_simulation_time_ns());
        auto changes = readRequest({ "usd-path", "m" }, { "/A", "/B" });
        changes.mutable_read()->set_history(wire::LATEST);
        changes.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(0);
        REQUIRE(fixture.rawRead(changes, response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A" });

        // Prim paths alone, timestamped, are stamped with the read time.
        auto paths = readRequest({ "usd-path" }, { "/A", "/B" });
        paths.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
        REQUIRE(fixture.rawRead(paths, response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(response.result_sets(0).simulation_time_ns(), ordinalOf(1));
    }

    TEST_CASE("The plain route reads time by the ordinals of the run's mapping and refuses a write's time")
    {
        Fixture fixture;
        // Three roles: step t ends at 10 + 3t + 2, and input takes position zero at 10 + 3t.
        fixture.simulation->mapping = progression::TimeMapping{ 10, 3 };
        const auto writeAt = [&](int64_t ordinal)
        {
            wire::WriteWorldStateRequest request;
            request.set_simulation_id("sim");
            request.set_simulation_time_ns(ordinal);
            auto* update = request.add_write()->mutable_update();
            update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            REQUIRE(protocol::encodeValues(
                        interfaces::Values::StringList{ "/A" }, *update->mutable_keys()->mutable_values())
                        .hasValue());
            auto* column = update->add_values();
            column->mutable_attribute()->set_attribute_name("m");
            REQUIRE(protocol::encodeValues(
                        array::Array(std::vector<double>{ static_cast<double>(ordinal) }), *column->mutable_values())
                        .hasValue());
            return fixture.rawWrite(request);
        };

        // A plain-route write sets no time, whatever ordinal it names.
        CHECK_EQ(writeAt(10 + 3 * 4), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(writeAt(10 + 3 * 5 + 1), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(writeAt(9), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(fixture.simulation->untimedWrites, 0);
        REQUIRE(fixture.seed({ "/A" }, "m", array::Array(std::vector<double>{ 22.0 }), 4).hasValue());
        fixture.simulation->current = 6;
        auto stored = fixture.simulation->readWithTimestamps(interfaces::Query(std::string("/A")), "m", std::nullopt);
        REQUIRE(stored);
        CHECK(stored.getValue().timestamps == std::vector<interfaces::Timestamp>{ 4 });

        // Reads end at the end of a time step; publication times are the ends of their steps.
        auto request = readRequest({ "usd-path", "m" }, { "/A" });
        request.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(10 + 3 * 5 + 2);
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(request, response).ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(response.result_sets(0).simulation_time_ns(), 10 + 3 * 4 + 2);
        CHECK_EQ(response.read_watermark_ns(), 10 + 3 * 5 + 2);
        CHECK_EQ(response.available_watermark_ns(), 10 + 3 * 6 + 2);
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(10 + 3 * 5 + 1);
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::UNIMPLEMENTED);
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(5);
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::OUT_OF_RANGE);
        // A read of changes starts with a time step.
        auto changes = readRequest({ "usd-path", "m" }, { "/A" });
        changes.mutable_read()->set_history(wire::LATEST);
        changes.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(10 + 3 * 5);
        REQUIRE(fixture.rawRead(changes, response).ok());
        CHECK_EQ(response.result_sets_size(), 0);
        changes.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(10 + 3 * 4);
        REQUIRE(fixture.rawRead(changes, response).ok());
        CHECK_EQ(response.result_sets_size(), 1);

        ::grpc::ClientContext context;
        wire::ReadSimulationTimeRequest timeRequest;
        timeRequest.set_simulation_id("sim");
        wire::ReadSimulationTimeResponse time;
        REQUIRE(fixture.stub->ReadSimulationTime(&context, timeRequest, &time).ok());
        CHECK_EQ(time.simulation_time_ns(), 10 + 3 * 6 + 2);

        // The client speaks time and converts through the mapping it reads from /__sp.
        auto& client = *fixture.client;
        CHECK_EQ(client.readSimulationTime().getValue(), 6);
        auto timestamped = client.readWithTimestamps(interfaces::Query(std::string("/A")), "m", 5);
        REQUIRE(timestamped);
        CHECK(timestamped.getValue().timestamps == std::vector<interfaces::Timestamp>{ 4 });
        REQUIRE(fixture.seed({ "/B" }, "m", array::Array(std::vector<double>{ 2.0 }), 6).hasValue());
        auto written = fixture.simulation->readWithTimestamps(interfaces::Query(std::string("/B")), "m", std::nullopt);
        REQUIRE(written);
        CHECK(written.getValue().timestamps == std::vector<interfaces::Timestamp>{ 6 });
    }

    TEST_CASE("Before the run fixes its mapping, only untimed reads are served")
    {
        Fixture fixture;
        fixture.simulation->mapping.reset();
        REQUIRE(fixture.client->write({ "/A" }, "m", array::Array(std::vector<double>{ 1.0 }), 0).getError().code ==
                StatusCode::eInvalidArgument);
        auto& simulation = *fixture.simulation;
        REQUIRE(simulation.write(interfaces::Query(std::string("/A")), "m", array::Array(std::vector<double>{ 1.0 }), 0));

        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "m" }, { "/A" }), response).ok());
        CHECK_EQ(response.available_watermark_ns(), -1);
        CHECK(fixture.client->read({ "/A" }, "m").hasValue());
        auto timed = readRequest({ "m" }, { "/A" });
        timed.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(2);
        CHECK_EQ(fixture.rawRead(timed, response).error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(fixture.client->read({ "/A" }, "m", 0).getError().code, StatusCode::eOutOfRange);
        CHECK_EQ(fixture.client->readSimulationTime().getValue(), -1);
    }

    TEST_CASE("A read ending at the initial world reads the latest state until time zero is readable")
    {
        Fixture fixture;
        fixture.simulation->mapping = progression::TimeMapping{ 10, 3 };
        REQUIRE(fixture.simulation->write(
            interfaces::Query(std::string("/A")), "m", array::Array(std::vector<double>{ 1.0 }), 0));
        fixture.simulation->sealed = false;
        // The server advertises the initial world while nothing is readable, and a read may end there.
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "m" }, { "/A" }), response).ok());
        REQUIRE_EQ(response.available_watermark_ns(), 9);
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(response.available_watermark_ns());
        REQUIRE(fixture.rawRead(request, response).ok());
        CHECK_EQ(response.read_watermark_ns(), 9);
        CHECK_EQ(response.result_sets_size(), 1);
        // Once time zero is readable, the initial world is gone.
        fixture.simulation->sealed = true;
        CHECK_EQ(fixture.rawRead(request, response).error_code(), ::grpc::StatusCode::OUT_OF_RANGE);
    }

    TEST_CASE("A simulation that publishes no mapping is served untimed reads")
    {
        Fixture fixture;
        fixture.simulation->mapping.reset();
        fixture.simulation->missingMapping = StatusCode::eNotFound;
        REQUIRE(fixture.simulation->write(
            interfaces::Query(std::string("/A")), "m", array::Array(std::vector<double>{ 1.0 }), 0));
        wire::ReadWorldStateResponse response;
        REQUIRE(fixture.rawRead(readRequest({ "m" }, { "/A" }), response).ok());
        CHECK_EQ(response.available_watermark_ns(), -1);
        CHECK(fixture.client->read({ "/A" }, "m").hasValue());
        CHECK_EQ(fixture.client->readSimulationTime().getValue(), -1);
        auto timed = readRequest({ "m" }, { "/A" });
        timed.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(2);
        CHECK_EQ(fixture.rawRead(timed, response).error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
    }

    TEST_CASE("The participant route admits only named, served participants")
    {
        // Without a binder, the route is not served; the plain route still is.
        Fixture plain;
        wire::ReadWorldStateResponse response;
        CHECK_EQ(participantRead(plain, { { "participant_id", "physics" } }, readRequest({ "m" }, { "/A" }), response)
                     .status.error_code(),
                 ::grpc::StatusCode::UNIMPLEMENTED);

        RouteFixture route;
        CHECK_EQ(
            participantRead(route.fixture, { { "participant_id", "lidar" } }, readRequest({ "m" }, { "/A" }), response)
                .status.error_code(),
            ::grpc::StatusCode::NOT_FOUND);
        CHECK_EQ(participantRead(route.fixture, { { "participant_id", "physics" }, { "participant_id", "lidar" } },
                                 readRequest({ "m" }, { "/A" }), response)
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantRead(route.fixture, { { "participant_id", std::string(1025, 'x') } },
                                 readRequest({ "m" }, { "/A" }), response)
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        auto other = readRequest({ "m" }, { "/A" });
        other.set_simulation_id("other");
        CHECK_EQ(participantRead(route.fixture, route.physics, other, response).status.error_code(),
                 ::grpc::StatusCode::NOT_FOUND);
        // The simulation time is always read on the plain route.
        ::grpc::ClientContext context;
        context.AddMetadata("participant_id", "physics");
        wire::ReadSimulationTimeRequest timeRequest;
        timeRequest.set_simulation_id("sim");
        wire::ReadSimulationTimeResponse time;
        CHECK(route.fixture.stub->ReadSimulationTime(&context, timeRequest, &time).ok());

        // A binder that binds nothing does not serve the participant.
        CHECK_EQ(
            participantRead(route.fixture, { { "participant_id", "ghost" } }, readRequest({ "m" }, { "/A" }), response)
                .status.error_code(),
            ::grpc::StatusCode::NOT_FOUND);
    }

    TEST_CASE("Each participant is bound once, on first use")
    {
        RouteFixture route;
        route.endpoint->current = -1;
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(-1);
        wire::ReadWorldStateResponse response;
        REQUIRE(participantRead(route.fixture, route.physics, request, response).status.ok());
        REQUIRE(participantRead(route.fixture, route.physics, request, response).status.ok());
        CHECK_EQ(route.binds->load(), 1);
        REQUIRE(participantRead(route.fixture, { { "participant_id", "camera" } }, request, response).status.ok());
        CHECK_EQ(route.binds->load(), 2);
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "read m", "read m" });
        CHECK_EQ(route.camera->takeCalls(), std::vector<std::string>{ "read m" });
    }

    TEST_CASE("A request that waited on a failed bind binds afresh, and the bound endpoint is served and closed")
    {
        auto endpoint = std::make_shared<ScriptedEndpoint>();
        std::atomic<int> binds{ 0 };
        std::atomic<bool> release{ false };
        Fixture fixture(
            "", 64 * 1024 * 1024,
            [&](const std::string& /*participantId*/)
                -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
            {
                // The first bind fails once released; later binds succeed.
                if (++binds == 1)
                {
                    while (!release.load())
                    {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                    return interfaces::Unexpected(interfaces::Status{ StatusCode::ePreconditionFailed, "not yet", {} });
                }
                return std::shared_ptr<interfaces::details::IExecutionEndpoint>(endpoint);
            });
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(-1);
        const std::vector<std::pair<std::string, std::string>> physics{ { "participant_id", "physics" } };
        const auto read = [&]
        {
            wire::ReadWorldStateResponse response;
            return participantRead(fixture, physics, request, response).status.error_code();
        };
        auto failing = std::async(std::launch::async, read);
        while (binds.load() == 0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        // The second request waits on the same entry while the first bind runs.
        auto waiting = std::async(std::launch::async, read);
        CHECK(waiting.wait_for(std::chrono::milliseconds(100)) == std::future_status::timeout);
        release = true;
        CHECK_EQ(failing.get(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(waiting.get(), ::grpc::StatusCode::OK);
        CHECK_EQ(binds.load(), 2);
        // Later requests use the endpoint the waiting request bound, and shutting down closes it.
        CHECK_EQ(read(), ::grpc::StatusCode::OK);
        CHECK_EQ(binds.load(), 2);
        fixture.grpcServer->shutdown();
        CHECK_EQ(endpoint->closes.load(), 1);
    }

    TEST_CASE("The participant route needs the access token too")
    {
        RouteFixture route(g_kToken);
        auto request = readRequest({ "m" }, { "/A" });
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(-1);
        wire::ReadWorldStateResponse response;
        CHECK_EQ(participantRead(route.fixture, route.physics, request, response).status.error_code(),
                 ::grpc::StatusCode::UNAUTHENTICATED);
        CHECK_EQ(route.binds->load(), 0);
        CHECK(participantRead(route.fixture,
                              { { "participant_id", "physics" }, { "isaac-world-state-access-token-bin", g_kToken } },
                              request, response)
                  .status.ok());
    }

    TEST_CASE("Opening is the run barrier, and answers the participant's binding")
    {
        RouteFixture route;
        auto request = readRequest(
            { "usd-path", "__sp:position", "__sp:roleCount", "__sp:timeZeroOrdinal", "__sp:reactive",
              "__sp:latencyMinNs", "__sp:latencyMinDivisor", "__sp:rateNumerator", "__sp:rateDenominator",
              "__sp:inputs", "__sp:outputRateNumerator", "__sp:outputRateDenominator", "__sp:trailingOutputs" },
            { "/__sp", "/__sp/physics" });
        request.set_max_wait_ms(30);
        const std::vector<std::pair<std::string, std::string>> barrier{ { "participant_id", "physics" },
                                                                        { "isaac-component-run-barrier", "1" } };
        wire::ReadWorldStateResponse response;

        // Not open yet, and then not started: both end the wait idle.
        route.endpoint->ready = false;
        auto waited = participantRead(route.fixture, barrier, request, response);
        CHECK_EQ(waited.status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
        CHECK_EQ(waited.trailer("long-poll-idle"), "1");
        route.endpoint->ready = true;
        route.fixture.simulation->mapping.reset();
        waited = participantRead(route.fixture, barrier, request, response);
        CHECK_EQ(waited.status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
        CHECK_EQ(waited.trailer("long-poll-idle"), "1");

        route.endpoint->binding.outputRate = interfaces::RationalRate{ 30, 1 };
        // The mapping appears while one call waits for it.
        route.fixture.simulation->mapping = progression::TimeMapping{ 10, 4 };
        route.fixture.simulation->mappingHiddenReads = 3;
        request.set_max_wait_ms(5000);
        auto opened = participantRead(route.fixture, barrier, request, response);
        INFO(opened.status.error_message());
        REQUIRE(opened.status.ok());
        CHECK_EQ(route.fixture.simulation->mappingHiddenReads.load(), 0);
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "open", "open", "open" });
        REQUIRE_EQ(response.result_sets_size(), 2);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/__sp" });
        CHECK_EQ(int64Of(response.result_sets(0), "__sp:timeZeroOrdinal"), 10);
        CHECK_EQ(int64Of(response.result_sets(0), "__sp:roleCount"), 4);
        const auto& own = response.result_sets(1);
        CHECK_EQ(pathsOf(own), std::vector<std::string>{ "/__sp/physics" });
        CHECK_EQ(int64Of(own, "__sp:position"), 3);
        CHECK_EQ(int64Of(own, "__sp:latencyMinNs"), 0);
        CHECK_EQ(int64Of(own, "__sp:latencyMinDivisor"), 1);
        CHECK_EQ(int64Of(own, "__sp:rateNumerator"), 60);
        CHECK_EQ(int64Of(own, "__sp:rateDenominator"), 1);
        CHECK_EQ(int64Of(own, "__sp:outputRateNumerator"), 30);
        CHECK_EQ(int64Of(own, "__sp:outputRateDenominator"), 1);
        CHECK_EQ(own.attributes_size(), 9);
        auto reactiveFlag = protocol::decodeValues(own.columns(2));
        REQUIRE(reactiveFlag.hasValue());
        CHECK_EQ(own.attributes(2), "__sp:reactive");
        const auto* flag = std::get_if<array::Array>(&reactiveFlag.getValue().getStorage());
        REQUIRE(flag != nullptr);
        CHECK(flag->dtype() == array::Dtype::Bool());
        CHECK_FALSE(*static_cast<const bool*>(flag->data()));

        route.endpoint->binding = interfaces::details::EndpointBinding{ "physics",    3,
                                                                        true,         { "camera" },
                                                                        std::nullopt, std::chrono::nanoseconds(250) };
        REQUIRE(participantRead(route.fixture, barrier, request, response).status.ok());
        const auto& reactive = response.result_sets(response.result_sets_size() - 1);
        CHECK_EQ(int64Of(reactive, "__sp:latencyMinNs"), 250);
        CHECK_EQ(int64Of(reactive, "__sp:latencyMinDivisor"), 1);
        CHECK_EQ(reactive.attributes(1), "__sp:position");
        CHECK_EQ(reactive.attributes(reactive.attributes_size() - 1), "__sp:inputs");
        auto inputs = protocol::decodeValues(reactive.columns(reactive.attributes_size() - 1));
        REQUIRE(inputs.hasValue());
        const auto* nested = std::get_if<interfaces::Values::NestedStringList>(&inputs.getValue().getStorage());
        REQUIRE(nested != nullptr);
        CHECK_EQ(*nested, interfaces::Values::NestedStringList{ { "/__sp/camera" } });
    }

    TEST_CASE("A participant read waits no longer than its call allows, and shutting down ends the wait")
    {
        RouteFixture route;
        route.fixture.simulation->mapping.reset();
        auto request = readRequest({ "__sp:roleCount" }, { "/__sp" });
        request.set_max_wait_ms(10000);
        const std::vector<std::pair<std::string, std::string>> barrier{ { "participant_id", "physics" },
                                                                        { "isaac-component-run-barrier", "1" } };
        // The call's deadline ends the wait long before the request's own budget.
        {
            ::grpc::ClientContext context;
            context.AddMetadata("participant_id", "physics");
            context.AddMetadata("isaac-component-run-barrier", "1");
            context.set_deadline(std::chrono::system_clock::now() + std::chrono::milliseconds(200));
            wire::ReadWorldStateResponse response;
            const auto started = std::chrono::steady_clock::now();
            auto status = route.fixture.stub->ReadWorldState(&context, request, &response);
            CHECK_EQ(status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
            CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(5));
        }
        // Shutting down ends a waiting barrier read with UNAVAILABLE.
        auto waiting = std::async(std::launch::async,
                                  [&]
                                  {
                                      wire::ReadWorldStateResponse response;
                                      return participantRead(route.fixture, barrier, request, response);
                                  });
        CHECK(waiting.wait_for(std::chrono::milliseconds(100)) == std::future_status::timeout);
        const auto started = std::chrono::steady_clock::now();
        route.fixture.grpcServer->shutdown();
        REQUIRE(waiting.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(5));
        CHECK_EQ(waiting.get().status.error_code(), ::grpc::StatusCode::UNAVAILABLE);
    }

    TEST_CASE("A remote endpoint receives the binding the host serves, latency and inputs included")
    {
        RouteFixture route;
        route.endpoint->binding = interfaces::details::EndpointBinding{ "physics",    3,
                                                                        true,         { "camera", "lidar" },
                                                                        std::nullopt, std::chrono::nanoseconds(250) };
        remote::RemoteExecutionEndpointConfig config;
        config.connection = connectTo(route.fixture.target);
        config.simulationId = "sim";
        config.participantId = "physics";
        auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
        REQUIRE(endpoint->open({}).getValue());
        const auto binding = endpoint->getBinding().getValue();
        CHECK_EQ(binding.identity, "physics");
        CHECK_EQ(binding.position, 3u);
        CHECK(binding.reactive);
        CHECK_EQ(binding.producers, std::vector<std::string>{ "camera", "lidar" });
        CHECK_FALSE(binding.rate.has_value());
        CHECK_EQ(binding.latencyMin.count(), 250);
        // Opening again keeps the binding without asking the host.
        route.endpoint->takeCalls();
        REQUIRE(endpoint->open({}).getValue());
        CHECK(route.endpoint->takeCalls().empty());
    }

    TEST_CASE("A remote endpoint resends a step write whose outcome it does not know, and does not send it twice")
    {
        RouteFixture route;
        remote::RemoteExecutionEndpointConfig config;
        config.connection = connectTo(route.fixture.target);
        config.simulationId = "sim";
        config.participantId = "physics";
        config.deadline = std::chrono::milliseconds(100);
        config.pollInterval = std::chrono::milliseconds(10);
        auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
        const auto activation = [](int64_t time) {
            return interfaces::details::ActivationReply{ interfaces::details::ActivationOutcome::eActivation, time, 0 };
        };
        const interfaces::Query prim(std::string("/A"));
        REQUIRE(endpoint->open({}).getValue());
        REQUIRE(endpoint->write({}, {}));
        route.endpoint->replies = { activation(5) };
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 5);
        route.endpoint->takeCalls();

        // The host applies the step write after the client stopped waiting for the answer.
        REQUIRE(endpoint->stageWrite(
            prim, "m", interfaces::Values(array::Array(std::vector<double>{ 1.0 })), std::nullopt));
        route.endpoint->writeDelayMs = 300;
        CHECK_FALSE(endpoint->write({ 10, std::nullopt, {} }, {}));
        // Until the outcome is known, nothing new is staged; the next step write resends the same attempt.
        CHECK_EQ(
            endpoint->stageWrite(prim, "m", interfaces::Values(array::Array(std::vector<double>{ 2.0 })), std::nullopt)
                .getError()
                .code,
            StatusCode::ePreconditionFailed);
        route.endpoint->writeDelayMs = 0;
        // Let the host finish applying it, so the resend is answered within the client's deadline.
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        REQUIRE(endpoint->write({ 10, std::nullopt, {} }, {}));
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "stage m /A now", "write" });

        // The wait for the activation fails; stepping again waits again, without a second step write.
        route.endpoint->waitDelayMs = 300;
        route.endpoint->replies = { activation(6), activation(6), activation(6), activation(6), activation(6) };
        CHECK_FALSE(endpoint->waitForActivation({}));
        route.endpoint->waitDelayMs = 0;
        // A payload of its own would be lost, so it is refused.
        CHECK_EQ(endpoint
                     ->write({ 10,
                               std::nullopt,
                               { { { "/A" }, "m", interfaces::Values(array::Array(std::vector<double>{ 3.0 })), {} } } },
                             {})
                     .getError()
                     .code,
                 StatusCode::ePreconditionFailed);
        REQUIRE(endpoint->write({ 10, std::nullopt, {} }, {}));
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 6);
        const auto calls = route.endpoint->takeCalls();
        CHECK(std::count(calls.begin(), calls.end(), "write") == 0);

        // A host endpoint that throws after applying the step write leaves its outcome unresolved: the host fails
        // the participant, and neither a resend nor a corrected attempt is applied again.
        route.endpoint->throwAfterWrite = true;
        CHECK_EQ(endpoint->write({ 20, std::nullopt, {} }, {}).getError().code, StatusCode::eAmbiguousWrite);
        CHECK_EQ(
            endpoint->stageWrite(prim, "m", interfaces::Values(array::Array(std::vector<double>{ 4.0 })), std::nullopt)
                .getError()
                .code,
            StatusCode::eAmbiguousWrite);
        CHECK_EQ(endpoint->write({ 20, std::nullopt, {} }, {}).getError().code, StatusCode::eAmbiguousWrite);
        CHECK_EQ(route.endpoint->takeCalls(),
                 std::vector<std::string>{ "write", "failed The step write failed while applied: applied, then failed" });
        endpoint->close();
    }

    TEST_CASE("A remote endpoint's writes staged through one query carry its paths with each step's values")
    {
        RouteFixture route;
        remote::RemoteExecutionEndpointConfig config;
        config.connection = connectTo(route.fixture.target);
        config.simulationId = "sim";
        config.participantId = "physics";
        auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
        const auto activation = [](int64_t time) {
            return interfaces::details::ActivationReply{ interfaces::details::ActivationOutcome::eActivation, time, 0 };
        };
        REQUIRE(endpoint->open({}).getValue());
        REQUIRE(endpoint->write({}, {}));
        route.endpoint->replies = { activation(5), activation(6), activation(7), activation(8) };
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 5);
        const auto step = [&](const interfaces::Query& query, std::vector<double> values, int64_t next)
        {
            REQUIRE(endpoint->stageWrite(query, "m", interfaces::Values(array::Array(values)), std::nullopt));
            REQUIRE(endpoint->write({ next, std::nullopt, {} }, {}));
            REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, next);
            std::lock_guard<std::mutex> lock(route.endpoint->mutex);
            REQUIRE_FALSE(route.endpoint->steps.empty());
            const auto& payload = route.endpoint->steps.back().payload;
            REQUIRE_EQ(payload.size(), 1u);
            return std::make_pair(
                payload[0].paths, std::get<array::Array>(payload[0].values.getStorage()).get<std::vector<double>>());
        };
        const interfaces::Query pair(std::vector<std::string>{ "/A", "/B" });
        const std::vector<std::string> forward{ "/A", "/B" };
        CHECK(step(pair, { 1.0, 2.0 }, 6) == std::make_pair(forward, std::vector<double>{ 1.0, 2.0 }));
        CHECK(step(pair, { 3.0, 4.0 }, 7) == std::make_pair(forward, std::vector<double>{ 3.0, 4.0 }));
        const interfaces::Query reversed(std::vector<std::string>{ "/B", "/A" });
        CHECK(step(reversed, { 5.0, 6.0 }, 8) ==
              std::make_pair(std::vector<std::string>{ "/B", "/A" }, std::vector<double>{ 5.0, 6.0 }));
        endpoint->close();
    }

    TEST_CASE("A remote endpoint refuses a column staged twice in one activation and keeps the other outputs")
    {
        RouteFixture route;
        remote::RemoteExecutionEndpointConfig config;
        config.connection = connectTo(route.fixture.target);
        config.simulationId = "sim";
        config.participantId = "physics";
        auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
        const auto activation = [](int64_t time) {
            return interfaces::details::ActivationReply{ interfaces::details::ActivationOutcome::eActivation, time, 0 };
        };
        REQUIRE(endpoint->open({}).getValue());
        REQUIRE(endpoint->write({}, {}));
        route.endpoint->replies = { activation(5), activation(6), activation(7) };
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 5);
        const auto detail = [](const interfaces::Result<void>& result, const char* name)
        {
            const auto& details = result.getError().details;
            const auto found = details.find(name);
            return found == details.end() ? std::nullopt : std::optional<interfaces::DetailValue>(found->second);
        };
        const auto stage = [&](std::vector<std::string> paths, const char* attribute, double value)
        {
            const std::vector<double> values(paths.size(), value);
            return endpoint->stageWrite(
                interfaces::Query(std::move(paths)), attribute, interfaces::Values(array::Array(values)), std::nullopt);
        };
        const auto staged = [&](int64_t next)
        {
            REQUIRE(endpoint->write({ next, std::nullopt, {} }, {}));
            REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, next);
            std::lock_guard<std::mutex> lock(route.endpoint->mutex);
            std::vector<std::tuple<std::vector<std::string>, std::string, std::vector<double>>> columns;
            for (const auto& column : route.endpoint->steps.back().payload)
            {
                columns.emplace_back(column.paths, column.attribute,
                                     std::get<array::Array>(column.values.getStorage()).get<std::vector<double>>());
            }
            return columns;
        };
        REQUIRE(stage({ "/A" }, "m", 1.0));
        REQUIRE(stage({ "/B" }, "m", 2.0));
        REQUIRE(stage({ "/A" }, "n", 3.0));
        const auto repeated = stage({ "/A" }, "m", 4.0);
        REQUIRE_FALSE(repeated);
        CHECK_EQ(repeated.getError().code, StatusCode::eWriteConflict);
        CHECK(detail(repeated, "path") == interfaces::DetailValue(std::string("/A")));
        CHECK(detail(repeated, "attribute") == interfaces::DetailValue(std::string("m")));
        CHECK(detail(repeated, "timestamp") == interfaces::DetailValue(int64_t{ 5 }));
        // A path repeated in one list is refused whole, and stages none of its paths. As in process, the list is
        // checked first: the repeated path is named, without a timestamp, even where an earlier write overlaps.
        const auto inList = stage({ "/A", "/C", "/D", "/C" }, "m", 5.0);
        REQUIRE_FALSE(inList);
        CHECK_EQ(inList.getError().code, StatusCode::eWriteConflict);
        CHECK(detail(inList, "path") == interfaces::DetailValue(std::string("/C")));
        CHECK(detail(inList, "attribute") == interfaces::DetailValue(std::string("m")));
        CHECK_FALSE(detail(inList, "timestamp"));
        // An overlap with an earlier write names the first overlapping path in list order.
        const auto overlap = stage({ "/E", "/B" }, "m", 5.0);
        REQUIRE_FALSE(overlap);
        CHECK(detail(overlap, "path") == interfaces::DetailValue(std::string("/B")));
        REQUIRE(stage({ "/C" }, "m", 6.0));
        // The same query staged again for one attribute is refused at its first path.
        const interfaces::Query pair(std::vector<std::string>{ "/D", "/F" });
        const interfaces::Values two(array::Array(std::vector<double>{ 7.0, 7.0 }));
        REQUIRE(endpoint->stageWrite(pair, "m", two, std::nullopt));
        const auto again = endpoint->stageWrite(pair, "m", two, std::nullopt);
        REQUIRE_FALSE(again);
        CHECK(detail(again, "path") == interfaces::DetailValue(std::string("/D")));
        using Column = std::tuple<std::vector<std::string>, std::string, std::vector<double>>;
        CHECK(staged(6) == std::vector<Column>{ { { "/A" }, "m", { 1.0 } },
                                                { { "/B" }, "m", { 2.0 } },
                                                { { "/A" }, "n", { 3.0 } },
                                                { { "/C" }, "m", { 6.0 } },
                                                { { "/D", "/F" }, "m", { 7.0, 7.0 } } });
        // The next activation may write each column again.
        REQUIRE(stage({ "/A" }, "m", 8.0));
        CHECK(staged(7) == std::vector<Column>{ { { "/A" }, "m", { 8.0 } } });
        endpoint->close();
    }

    TEST_CASE("A remote endpoint checks many one-prim writes of one attribute in an activation against each other")
    {
        RouteFixture route;
        remote::RemoteExecutionEndpointConfig config;
        config.connection = connectTo(route.fixture.target);
        config.simulationId = "sim";
        config.participantId = "physics";
        auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
        const auto activation = [](int64_t time) {
            return interfaces::details::ActivationReply{ interfaces::details::ActivationOutcome::eActivation, time, 0 };
        };
        REQUIRE(endpoint->open({}).getValue());
        REQUIRE(endpoint->write({}, {}));
        route.endpoint->replies = { activation(5), activation(6) };
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 5);
        const interfaces::Values one(array::Array(std::vector<double>{ 1.0 }));
        constexpr int kWrites = 4000;
        int accepted = 0;
        for (int index = 0; index < kWrites; ++index)
        {
            const interfaces::Query prim(std::vector<std::string>{ "/P" + std::to_string(index) });
            accepted += endpoint->stageWrite(prim, "m", one, std::nullopt) ? 1 : 0;
        }
        CHECK_EQ(accepted, kWrites);
        const auto again = endpoint->stageWrite(interfaces::Query(std::vector<std::string>{ "/P1234" }), "m", one, {});
        REQUIRE_FALSE(again);
        CHECK(again.getError().details.at("path") == interfaces::DetailValue(std::string("/P1234")));
        const interfaces::Values two(array::Array(std::vector<double>{ 1.0, 1.0 }));
        const auto last =
            endpoint->stageWrite(interfaces::Query(std::vector<std::string>{ "/Q", "/P3999" }), "m", two, {});
        REQUIRE_FALSE(last);
        CHECK(last.getError().details.at("path") == interfaces::DetailValue(std::string("/P3999")));
        REQUIRE(endpoint->write({ 6, std::nullopt, {} }, {}));
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 6);
        std::lock_guard<std::mutex> lock(route.endpoint->mutex);
        CHECK_EQ(route.endpoint->steps.back().payload.size(), static_cast<size_t>(kWrites));
        endpoint->close();
    }

    TEST_CASE("A remote endpoint forgets the columns staged in an activation the host moved past")
    {
        RouteFixture route;
        remote::RemoteExecutionEndpointConfig config;
        config.connection = connectTo(route.fixture.target);
        config.simulationId = "sim";
        config.participantId = "physics";
        auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
        const auto activation = [](int64_t time) {
            return interfaces::details::ActivationReply{ interfaces::details::ActivationOutcome::eActivation, time, 0 };
        };
        REQUIRE(endpoint->open({}).getValue());
        REQUIRE(endpoint->write({}, {}));
        // The host answers a new activation while the endpoint's last one is still open, with outputs staged.
        route.endpoint->replies = { activation(5), activation(6), activation(7) };
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 5);
        const interfaces::Query prim(std::vector<std::string>{ "/A" });
        REQUIRE(endpoint->stageWrite(prim, "m", interfaces::Values(array::Array(std::vector<double>{ 1.0 })), {}));
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 6);
        // The new activation may write the column again, and its step write carries only its own output.
        REQUIRE(endpoint->stageWrite(prim, "m", interfaces::Values(array::Array(std::vector<double>{ 2.0 })), {}));
        REQUIRE(endpoint->write({ 7, std::nullopt, {} }, {}));
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 7);
        std::lock_guard<std::mutex> lock(route.endpoint->mutex);
        const auto& payload = route.endpoint->steps.back().payload;
        REQUIRE_EQ(payload.size(), 1u);
        CHECK(std::get<array::Array>(payload[0].values.getStorage()).get<std::vector<double>>() ==
              std::vector<double>{ 2.0 });
        endpoint->close();
    }

    TEST_CASE("A step write whose payload cannot be encoded keeps the outputs staged before it")
    {
        RouteFixture route;
        remote::RemoteExecutionEndpointConfig config;
        config.connection = connectTo(route.fixture.target);
        config.simulationId = "sim";
        config.participantId = "physics";
        auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
        const auto activation = [](int64_t time) {
            return interfaces::details::ActivationReply{ interfaces::details::ActivationOutcome::eActivation, time, 0 };
        };
        REQUIRE(endpoint->open({}).getValue());
        REQUIRE(endpoint->write({}, {}));
        route.endpoint->replies = { activation(5), activation(6) };
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 5);
        const interfaces::Query prim(std::vector<std::string>{ "/A" });
        REQUIRE(endpoint->stageWrite(
            prim, "m", interfaces::Values(array::Array(std::vector<double>{ 1.0 })), std::nullopt));
        // Multi-array values have no World State encoding, so this step write is refused before it is sent.
        const auto sent = [&]
        {
            std::lock_guard<std::mutex> lock(route.endpoint->mutex);
            return route.endpoint->steps.size();
        };
        const auto before = sent();
        const interfaces::Values unencodable(
            interfaces::Values::ArrayList{ array::Array(std::vector<double>{ 2.0 }).reshape({ 1, 1 }) });
        CHECK_FALSE(endpoint->write({ 6, std::nullopt, { { { "/B" }, "n", unencodable, {} } } }, {}));
        CHECK(sent() == before);
        // The corrected step write still carries the staged output.
        REQUIRE(endpoint->write({ 6, std::nullopt, {} }, {}));
        REQUIRE_EQ(endpoint->waitForActivation({}).getValue().time, 6);
        std::lock_guard<std::mutex> lock(route.endpoint->mutex);
        const auto& payload = route.endpoint->steps.back().payload;
        REQUIRE_EQ(payload.size(), 1u);
        CHECK_EQ(payload[0].attribute, "m");
        CHECK(payload[0].paths == std::vector<std::string>{ "/A" });
        CHECK(std::get<array::Array>(payload[0].values.getStorage()).get<std::vector<double>>() ==
              std::vector<double>{ 1.0 });
        endpoint->close();
    }

    TEST_CASE("Activation reads answer the activation's input, its time, a stopped run, or an idle wait")
    {
        RouteFixture route;
        const std::vector<std::pair<std::string, std::string>> activation{ { "participant_id", "physics" },
                                                                           { "isaac-component-activation-read", "1" } };
        route.endpoint->replies = { { interfaces::details::ActivationOutcome::eActivation, 7, 0 },
                                    { interfaces::details::ActivationOutcome::eNotReady, 0, 0 },
                                    { interfaces::details::ActivationOutcome::eStopped, 7, 0 } };
        wire::ReadWorldStateResponse response;
        auto opened =
            participantRead(route.fixture, activation, readRequest({ "usd-path", "m" }, { "/A", "/B" }), response);
        REQUIRE(opened.status.ok());
        CHECK_EQ(opened.trailer("isaac-component-activation-time-ns"), "7");
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A", "/B" });
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "wait", "read m" });

        // An attribute some prims lack is answered for the prims that have it, and one none has is left out.
        route.endpoint->replies.insert(
            route.endpoint->replies.begin(), { interfaces::details::ActivationOutcome::eActivation, 8, 0 });
        route.endpoint->missing = { { "n", { "/B" } }, { "o", { "/A", "/B" } } };
        auto sparse = participantRead(
            route.fixture, activation, readRequest({ "usd-path", "m", "n", "o" }, { "/A", "/B" }), response);
        INFO(sparse.status.error_message());
        REQUIRE(sparse.status.ok());
        REQUIRE_EQ(response.result_sets_size(), 2);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A", "/B" });
        CHECK_EQ(response.result_sets(0).attributes(1), "m");
        CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/A" });
        CHECK_EQ(response.result_sets(1).attributes(1), "n");
        CHECK_EQ(int64Of(response.result_sets(1), "n"), 8);
        route.endpoint->takeCalls();

        // Prims that hold an attribute with different types answer one result set per type.
        route.endpoint->replies.insert(
            route.endpoint->replies.begin(), { interfaces::details::ActivationOutcome::eActivation, 9, 0 });
        route.endpoint->missing.clear();
        route.endpoint->doubles = { "/B" };
        auto mixed = participantRead(route.fixture, activation, readRequest({ "m" }, { "/A", "/B", "/C" }), response);
        INFO(mixed.status.error_message());
        REQUIRE(mixed.status.ok());
        REQUIRE_EQ(response.result_sets_size(), 2);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A", "/C" });
        CHECK_EQ(pathsOf(response.result_sets(1)), std::vector<std::string>{ "/B" });
        route.endpoint->doubles.clear();
        route.endpoint->takeCalls();

        auto idle = participantRead(route.fixture, activation, readRequest({ "m" }, { "/A" }), response);
        CHECK_EQ(idle.status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
        CHECK_EQ(idle.trailer("long-poll-idle"), "1");

        wire::ReadWorldStateResponse stopped;
        auto ended = participantRead(route.fixture, activation, readRequest({ "m" }, { "/A" }), stopped);
        REQUIRE(ended.status.ok());
        CHECK_EQ(ended.trailer("isaac-component-run-state"), "stopped");
        CHECK_EQ(stopped.result_sets_size(), 0);

        // Both selectors at once, or a selector with another value, are malformed.
        CHECK_EQ(participantRead(route.fixture,
                                 { { "participant_id", "physics" },
                                   { "isaac-component-activation-read", "1" },
                                   { "isaac-component-run-barrier", "1" } },
                                 readRequest({ "m" }, { "/A" }), response)
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantRead(route.fixture,
                                 { { "participant_id", "physics" }, { "isaac-component-activation-read", "2" } },
                                 readRequest({ "m" }, { "/A" }), response)
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
    }

    TEST_CASE("Activation reads of an attribute some prims lack answer the prims that hold it")
    {
        RouteFixture route;
        const std::vector<std::pair<std::string, std::string>> activation{ { "participant_id", "physics" },
                                                                           { "isaac-component-activation-read", "1" } };
        for (interfaces::Timestamp time = 1; time <= 8; ++time)
        {
            route.endpoint->replies.push_back({ interfaces::details::ActivationOutcome::eActivation, time, 0 });
        }
        wire::ReadWorldStateResponse response;

        // Up to the limit, prims are read one at a time, so an attribute the HAS read cannot see is still answered.
        route.endpoint->missing = { { "n", { "/B" } }, { "kids", { "/Nope" } } };
        route.endpoint->holding = std::vector<std::string>{};
        auto each = participantRead(
            route.fixture, activation, readRequest({ "usd-path", "n" }, { "/A", "/B", "/A", "/C" }), response);
        REQUIRE(each.status.ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A", "/A", "/C" });
        auto computed = participantRead(
            route.fixture, activation, readRequest({ "usd-path", "kids" }, { "/A", "/Nope", "/B" }), response);
        REQUIRE(computed.status.ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), std::vector<std::string>{ "/A", "/B" });

        // Above it, the prims a HAS read lists are read together, in the selection's order with its repeats.
        std::vector<std::string> many;
        for (int index = 0; index < 1100; ++index)
        {
            many.push_back("/P" + std::to_string(index));
        }
        auto listed = many;
        listed.erase(listed.begin() + 7);
        route.endpoint->missing = { { "n", { "/P7" } } };
        route.endpoint->holding = listed;
        auto selection = many;
        selection.push_back("/P0");
        auto expected = listed;
        expected.push_back("/P0");
        auto holders = participantRead(route.fixture, activation, readRequest({ "usd-path", "n" }, selection), response);
        INFO(holders.status.error_message());
        REQUIRE(holders.status.ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), expected);

        // A holder with another type fails the read, with the failure of the holders' read.
        const auto failureOf = [&](const std::vector<std::string>& paths)
        {
            auto reply = participantRead(route.fixture, activation, readRequest({ "usd-path", "n" }, paths), response);
            CHECK_EQ(reply.status.error_code(), ::grpc::StatusCode::INVALID_ARGUMENT);
            return reply.status.error_message();
        };
        route.endpoint->doubles = { "/P9" };
        CHECK_NE(failureOf(many).find("mixed types"), std::string::npos);
        route.endpoint->doubles.clear();

        // An endpoint that cannot evaluate HAS, or answers a listing that is not paths, leaves the failure of the
        // whole read, which names the missing attribute.
        route.endpoint->rejectHas = true;
        CHECK_NE(failureOf(many).find("no such attribute"), std::string::npos);
        route.endpoint->rejectHas = false;
        route.endpoint->holding.reset();
        CHECK_NE(failureOf(many).find("no such attribute"), std::string::npos);

        // A selection that names a prim that does not exist is first narrowed to the prims that do, which are read
        // together although the HAS read cannot see their computed attribute.
        auto withMissing = many;
        withMissing.push_back("/Nope");
        route.endpoint->missing = { { "kids", { "/Nope" } }, { "usd-path", { "/Nope" } } };
        route.endpoint->existing = many;
        route.endpoint->holding = std::vector<std::string>{};
        REQUIRE(participantRead(route.fixture, activation, readRequest({ "usd-path", "kids" }, withMissing), response)
                    .status.ok());
        REQUIRE_EQ(response.result_sets_size(), 1);
        CHECK_EQ(pathsOf(response.result_sets(0)), many);
        route.endpoint->missing.clear();
        route.endpoint->existing.reset();

        // No prim holds it: nothing is answered.
        route.endpoint->holding = std::vector<std::string>{};
        route.endpoint->missing = { { "n", std::set<std::string>(many.begin(), many.end()) } };
        REQUIRE(participantRead(route.fixture, activation, readRequest({ "usd-path", "n" }, many), response).status.ok());
        CHECK_EQ(response.result_sets_size(), 0);
    }

    TEST_CASE("Ordinary participant reads name -1 during initialization and the open activation's time after")
    {
        RouteFixture route;
        route.endpoint->current = 5;
        auto request = readRequest({ "m" }, { "/A" });
        wire::ReadWorldStateResponse response;
        CHECK_EQ(participantRead(route.fixture, route.physics, request, response).status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        const auto readAt = [&](int64_t time)
        {
            request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(time);
            return participantRead(route.fixture, route.physics, request, response).status.error_code();
        };
        CHECK_EQ(readAt(-1), ::grpc::StatusCode::OK);
        CHECK_EQ(response.result_sets_size(), 1);
        CHECK_EQ(readAt(5), ::grpc::StatusCode::UNIMPLEMENTED);

        route.endpoint->replies = { { interfaces::details::ActivationOutcome::eActivation, 6, 0 } };
        REQUIRE(participantRead(route.fixture,
                                { { "participant_id", "physics" }, { "isaac-component-activation-read", "1" } },
                                readRequest({ "m" }, { "/A" }), response)
                    .status.ok());
        CHECK_EQ(readAt(6), ::grpc::StatusCode::OK);
        CHECK_EQ(readAt(-1), ::grpc::StatusCode::UNIMPLEMENTED);
        CHECK_EQ(readAt(5), ::grpc::StatusCode::UNIMPLEMENTED);

        // A read the endpoint refuses because the run ended answers the run state, as open() reports it.
        route.endpoint->readFailure = interfaces::Status{ StatusCode::ePreconditionFailed, "no activation", {} };
        route.endpoint->openFailure = interfaces::Status{ StatusCode::eStopped, "stopped", {} };
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(6);
        auto ended = participantRead(route.fixture, route.physics, request, response);
        CHECK_EQ(ended.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(ended.trailer("isaac-component-run-state"), "stopped");
        // Without a run end, the refusal stands.
        route.endpoint->openFailure.reset();
        auto refused = participantRead(route.fixture, route.physics, request, response);
        CHECK_EQ(refused.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK(refused.trailer("isaac-component-run-state").empty());
    }

    TEST_CASE("A step write carries its payload, ends the open activation, and is answered once per attempt")
    {
        RouteFixture route;
        wire::ReadWorldStateResponse response;
        const auto activate = [&](int64_t time)
        {
            route.endpoint->replies = { { interfaces::details::ActivationOutcome::eActivation, time, 0 } };
            REQUIRE(participantRead(route.fixture,
                                    { { "participant_id", "physics" }, { "isaac-component-activation-read", "1" } },
                                    readRequest({ "m" }, { "/A" }), response)
                        .status.ok());
            route.endpoint->takeCalls();
        };
        const auto attempt = [](int number) -> std::vector<std::pair<std::string, std::string>> {
            return { { "participant_id", "physics" }, { "participant-step-attempt", std::to_string(number) } };
        };

        // Before the first activation, a step write ends the initialization, at -1.
        REQUIRE(participantWrite(route.fixture, route.physics, stepRequest(-1, 0)).status.ok());
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "stage m /A now", "write" });
        CHECK_EQ(participantWrite(route.fixture, attempt(2), stepRequest(5, 10)).status.error_code(),
                 ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK(route.endpoint->takeCalls().empty());

        activate(5);
        auto first = participantWrite(route.fixture, route.physics, stepRequest(5, 10));
        REQUIRE(first.status.ok());
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "stage m /A now", "write" });
        REQUIRE_EQ(route.endpoint->steps.size(), 2u);
        CHECK_EQ(route.endpoint->steps.back().deadline.value(), 10);
        CHECK_FALSE(route.endpoint->steps.back().latencyMin.has_value());
        REQUIRE_EQ(route.endpoint->steps.back().payload.size(), 1u);
        CHECK_EQ(route.endpoint->steps.back().payload[0].paths, std::vector<std::string>{ "/A" });

        // An identical resend of the accepted attempt is answered without applying it again.
        REQUIRE(participantWrite(route.fixture, route.physics, stepRequest(5, 10)).status.ok());
        CHECK(route.endpoint->takeCalls().empty());
        // A new attempt is applied; no deadline is INT64_MAX.
        REQUIRE(
            participantWrite(route.fixture, attempt(2), stepRequest(5, std::numeric_limits<int64_t>::max())).status.ok());
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "stage m /A now", "write" });
        CHECK_FALSE(route.endpoint->steps.back().deadline.has_value());

        // Malformed step writes change nothing.
        CHECK_EQ(participantWrite(route.fixture, attempt(3), stepRequest(5, 10, { "/__sp/physics" })).status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(
            participantWrite(route.fixture, attempt(3), stepRequest(5, 10, { "/A" }, "__sp:error")).status.error_code(),
            ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantWrite(route.fixture, attempt(3), stepRequest(5, 10, { "/A" }, "isaacsim:input:x"))
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        auto unkeyed = stepRequest(5, 10);
        unkeyed.mutable_write()->RemoveLast();
        CHECK_EQ(participantWrite(route.fixture, attempt(3), unkeyed).status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantWrite(route.fixture, attempt(0), stepRequest(5, 10)).status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        // An attempt beyond uint32 is malformed, not read as the first attempt.
        CHECK_EQ(participantWrite(route.fixture,
                                  { { "participant_id", "physics" }, { "participant-step-attempt", "4294967296" } },
                                  stepRequest(5, 10))
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK(route.endpoint->takeCalls().empty());
        // A step write is checked whole: an invalid later update sends none of the earlier ones.
        auto laterInvalid = stepRequest(5, 10);
        *laterInvalid.add_write() = laterInvalid.write(0);
        laterInvalid.mutable_write(2)->mutable_update()->mutable_values(0)->mutable_attribute()->set_attribute_name(
            "__sp:error");
        laterInvalid.mutable_write()->SwapElements(1, 2);
        CHECK_EQ(participantWrite(route.fixture, attempt(3), laterInvalid).status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK(route.endpoint->takeCalls().empty());

        // A rejected attempt is not recorded, so its resend is applied.
        route.endpoint->writeFailure = interfaces::Status{ StatusCode::eInvalidArgument, "late", {} };
        CHECK_EQ(participantWrite(route.fixture, attempt(3), stepRequest(5, 10)).status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        route.endpoint->writeFailure.reset();
        REQUIRE(participantWrite(route.fixture, attempt(3), stepRequest(5, 10)).status.ok());
        CHECK_EQ(route.endpoint->takeCalls(),
                 std::vector<std::string>{ "stage m /A now", "write", "stage m /A now", "write" });
        // A new activation clears the record of the last accepted attempt, even at the same time.
        activate(5);
        REQUIRE(participantWrite(route.fixture, attempt(3), stepRequest(5, 10)).status.ok());
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "stage m /A now", "write" });
        // A stale step write, for an activation that is no longer open, ends nothing and fails its precondition,
        // without the run-state trailer of a run that ended.
        activate(6);
        auto stale = participantWrite(route.fixture, attempt(3), stepRequest(5, 10));
        CHECK_EQ(stale.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK(stale.trailer("isaac-component-run-state").empty());
        CHECK(route.endpoint->takeCalls().empty());

        // A stopped run answers FAILED_PRECONDITION with the run state.
        route.endpoint->writeFailure = interfaces::Status{ StatusCode::eStopped, "stopped", {} };
        auto stopped = participantWrite(route.fixture, route.physics, stepRequest(6, 10));
        CHECK_EQ(stopped.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(stopped.trailer("isaac-component-run-state"), "stopped");
        // A failed run answers FAILED_PRECONDITION with the run state and its failure.
        route.endpoint->writeFailure =
            interfaces::Status{ StatusCode::eInternalError, "physics diverged", { { "runFailed", true } } };
        auto failed = participantWrite(route.fixture, route.physics, stepRequest(6, 10));
        CHECK_EQ(failed.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(failed.trailer("isaac-component-run-state"), "failed");
        CHECK_EQ(failed.trailer("isaac-simulation-failure-bin"), "physics diverged");
        // A rejected payload ends nothing.
        route.endpoint->writeFailure.reset();
        route.endpoint->stageFailure = interfaces::Status{ StatusCode::eInvalidArgument, "bad", {} };
        route.endpoint->takeCalls();
        CHECK_EQ(participantWrite(route.fixture, route.physics, stepRequest(6, 10)).status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "stage m /A now" });

        // An accepted step write's time is stale once the next activation opens, whatever its attempt number.
        route.endpoint->stageFailure.reset();
        REQUIRE(participantWrite(route.fixture, attempt(4), stepRequest(6, 10)).status.ok());
        activate(7);
        CHECK_EQ(participantWrite(route.fixture, attempt(4), stepRequest(6, 10)).status.error_code(),
                 ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(participantWrite(route.fixture, attempt(5), stepRequest(6, 10)).status.error_code(),
                 ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK(route.endpoint->takeCalls().empty());
    }

    TEST_CASE("A terminal view's activation read is never parked: it answers the run's end or the terminal answer")
    {
        RouteFixture route;
        wire::ReadWorldStateResponse response;
        auto request = readRequest({ "m" }, { "/A" });
        request.set_max_wait_ms(5000);
        const auto terminalRead = [&](const std::string& terminal)
        {
            return participantRead(route.fixture,
                                   { { "participant_id", "physics" },
                                     { "isaac-component-activation-read", "1" },
                                     { "isaac-component-view-terminal", terminal } },
                                   request, response);
        };
        // A scripted activation is ready, but a terminal view never opens one.
        route.endpoint->replies = { { interfaces::details::ActivationOutcome::eActivation, 5, 0 } };
        const auto started = std::chrono::steady_clock::now();
        auto unresolved = terminalRead("unresolved");
        CHECK_EQ(unresolved.status.error_code(), ::grpc::StatusCode::UNKNOWN);
        CHECK_EQ(unresolved.trailer("isaac-component-write-outcome"), "unresolved");
        auto terminal = terminalRead("terminal");
        CHECK_EQ(terminal.status.error_code(), ::grpc::StatusCode::INTERNAL);
        CHECK_EQ(terminal.trailer("isaac-component-write-outcome"), "terminal");
        CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(2));
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "open", "open" });
        CHECK_EQ(route.endpoint->replies.size(), 1u);
        // After the run's end, it answers the run's end.
        route.endpoint->openFailure = interfaces::Status{ StatusCode::eStopped, "stopped", {} };
        auto ended = terminalRead("terminal");
        CHECK_EQ(ended.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(ended.trailer("isaac-component-run-state"), "stopped");
        CHECK(ended.trailer("isaac-component-write-outcome").empty());
        // The entry is one entry of an activation read, unresolved or terminal.
        route.endpoint->openFailure.reset();
        CHECK_EQ(terminalRead("broken").status.error_code(), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantRead(route.fixture,
                                 { { "participant_id", "physics" },
                                   { "isaac-component-run-barrier", "1" },
                                   { "isaac-component-view-terminal", "terminal" } },
                                 request, response)
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantRead(route.fixture,
                                 { { "participant_id", "physics" },
                                   { "isaac-component-activation-read", "1" },
                                   { "isaac-component-view-terminal", "terminal" },
                                   { "isaac-component-view-terminal", "terminal" } },
                                 request, response)
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
    }

    TEST_CASE("An output time advance is a no-op up to the open activation, and needs output latency beyond it")
    {
        RouteFixture route;
        wire::ReadWorldStateResponse response;
        wire::WriteWorldStateRequest empty;
        empty.set_simulation_id("sim");
        const auto advance = [&](const std::string& time)
        {
            return participantWrite(
                       route.fixture,
                       { { "participant_id", "physics" }, { "isaac-component-advance-output-time-ns", time } }, empty)
                .status.error_code();
        };
        // Before the first activation, the open time is the initialization's.
        CHECK_EQ(advance("-1"), ::grpc::StatusCode::OK);
        CHECK_EQ(advance("0"), ::grpc::StatusCode::UNIMPLEMENTED);
        route.endpoint->replies = { { interfaces::details::ActivationOutcome::eActivation, 5, 0 } };
        REQUIRE(participantRead(route.fixture,
                                { { "participant_id", "physics" }, { "isaac-component-activation-read", "1" } },
                                readRequest({ "m" }, { "/A" }), response)
                    .status.ok());
        route.endpoint->takeCalls();
        CHECK_EQ(advance("4"), ::grpc::StatusCode::OK);
        CHECK_EQ(advance("5"), ::grpc::StatusCode::OK);
        CHECK_EQ(advance("6"), ::grpc::StatusCode::UNIMPLEMENTED);
        // A time beyond int64 is malformed, not read as zero.
        CHECK_EQ(advance("9223372036854775808"), ::grpc::StatusCode::INVALID_ARGUMENT);
        // An advance writes nothing.
        CHECK(route.endpoint->takeCalls().empty());
        CHECK(route.endpoint->steps.empty());
        // It is malformed with writes, without one decimal time, or with a failure report.
        CHECK_EQ(advance("5x"), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(advance(""), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantWrite(route.fixture,
                                  { { "participant_id", "physics" }, { "isaac-component-advance-output-time-ns", "5" } },
                                  stepRequest(5, 10))
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(participantWrite(route.fixture,
                                  { { "participant_id", "physics" },
                                    { "isaac-component-advance-output-time-ns", "5" },
                                    { "isaac-component-participant-failure-bin", "broken" } },
                                  empty)
                     .status.error_code(),
                 ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK(route.endpoint->takeCalls().empty());
    }

    TEST_CASE("A binding the host refuses as invalid is the endpoint's configuration error")
    {
        RouteFixture route;
        wire::ReadWorldStateResponse response;
        auto request = readRequest({ "__sp:position" }, { "/__sp/misconfigured" });
        auto refused = participantRead(route.fixture,
                                       { { "participant_id", "misconfigured" }, { "isaac-component-run-barrier", "1" } },
                                       request, response);
        CHECK_EQ(refused.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(refused.trailer("isaac-component-endpoint-error"), "invalid_configuration");
        CHECK(refused.trailer("isaac-component-run-state").empty());
        CHECK_EQ(participantWrite(route.fixture, { { "participant_id", "misconfigured" } }, stepRequest(-1, 0))
                     .trailer("isaac-component-endpoint-error"),
                 "invalid_configuration");
        // Other bind failures keep their status.
        CHECK_EQ(
            participantRead(route.fixture, { { "participant_id", "stranger" } }, request, response).status.error_code(),
            ::grpc::StatusCode::NOT_FOUND);
    }

    TEST_CASE("A step write's latency travels with its divisor, which divides it into whole nanoseconds")
    {
        RouteFixture route;
        wire::ReadWorldStateResponse response;
        route.endpoint->replies = { { interfaces::details::ActivationOutcome::eActivation, 5, 0 } };
        REQUIRE(participantRead(route.fixture,
                                { { "participant_id", "physics" }, { "isaac-component-activation-read", "1" } },
                                readRequest({ "m" }, { "/A" }), response)
                    .status.ok());
        route.endpoint->takeCalls();
        int attemptNumber = 0;
        const auto send = [&](std::optional<int64_t> latency, std::optional<int64_t> divisor)
        {
            auto request = stepRequest(5, 10);
            auto* progress = request.mutable_write(request.write_size() - 1)->mutable_update();
            const auto add = [&](const char* name, int64_t value)
            {
                auto* column = progress->add_values();
                column->mutable_attribute()->set_attribute_name(name);
                REQUIRE(protocol::encodeValues(array::Array(std::vector<int64_t>{ value }), *column->mutable_values())
                            .hasValue());
            };
            if (latency)
            {
                add("__sp:latencyMinNs", *latency);
            }
            if (divisor)
            {
                add("__sp:latencyMinDivisor", *divisor);
            }
            return participantWrite(route.fixture,
                                    { { "participant_id", "physics" },
                                      { "participant-step-attempt", std::to_string(++attemptNumber) } },
                                    request)
                .status.error_code();
        };

        REQUIRE_EQ(send(250, 1), ::grpc::StatusCode::OK);
        CHECK_EQ(route.endpoint->steps.back().latencyMin.value().count(), 250);
        REQUIRE_EQ(send(500, 2), ::grpc::StatusCode::OK);
        CHECK_EQ(route.endpoint->steps.back().latencyMin.value().count(), 250);
        // The divisor is optional with the latency.
        REQUIRE_EQ(send(40, std::nullopt), ::grpc::StatusCode::OK);
        CHECK_EQ(route.endpoint->steps.back().latencyMin.value().count(), 40);
        const auto accepted = route.endpoint->steps.size();
        // A divisor below 1, or without the latency, is malformed; a fractional latency is not supported.
        CHECK_EQ(send(250, 0), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(send(250, -1), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(send(std::nullopt, 1), ::grpc::StatusCode::INVALID_ARGUMENT);
        CHECK_EQ(send(251, 2), ::grpc::StatusCode::UNIMPLEMENTED);
        CHECK_EQ(route.endpoint->steps.size(), accepted);
    }

    TEST_CASE("A step write whose outcome the host cannot tell is unresolved, and nothing after it is applied")
    {
        RouteFixture route;
        wire::ReadWorldStateResponse response;
        const auto activate = [&](int64_t time)
        {
            route.endpoint->replies = { { interfaces::details::ActivationOutcome::eActivation, time, 0 } };
            REQUIRE(participantRead(route.fixture,
                                    { { "participant_id", "physics" }, { "isaac-component-activation-read", "1" } },
                                    readRequest({ "m" }, { "/A" }), response)
                        .status.ok());
            route.endpoint->takeCalls();
        };
        const auto attempt = [](int number) -> std::vector<std::pair<std::string, std::string>> {
            return { { "participant_id", "physics" }, { "participant-step-attempt", std::to_string(number) } };
        };
        const auto checkUnresolved = [](const RawReply& reply)
        {
            CHECK_EQ(reply.status.error_code(), ::grpc::StatusCode::UNKNOWN);
            CHECK_EQ(reply.trailer("isaac-component-write-outcome"), "unresolved");
        };
        activate(5);

        // The endpoint answers that it cannot tell whether it applied the step write, and cannot take up the
        // participant's failure either.
        route.endpoint->writeFailure = interfaces::Status{ StatusCode::eAmbiguousWrite, "lost track", {} };
        route.endpoint->throwOnFailureReport = true;
        checkUnresolved(participantWrite(route.fixture, attempt(1), stepRequest(5, 10)));
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "stage m /A now", "write", "failed lost track" });
        route.endpoint->writeFailure.reset();
        // Neither its resend nor a new attempt of the same activation reaches the endpoint.
        checkUnresolved(participantWrite(route.fixture, attempt(1), stepRequest(5, 10)));
        checkUnresolved(participantWrite(route.fixture, attempt(2), stepRequest(5, 10)));
        CHECK(route.endpoint->takeCalls().empty());

        // No later activation read clears it, whether it answers the same activation or a later one, so nothing of
        // this participant is applied again even if its failure was not taken up.
        activate(5);
        checkUnresolved(participantWrite(route.fixture, attempt(1), stepRequest(5, 10)));
        activate(6);
        checkUnresolved(participantWrite(route.fixture, attempt(1), stepRequest(6, 10)));
        CHECK(route.endpoint->takeCalls().empty());
    }

    TEST_CASE("Participants report failures, and shutting down closes their endpoints")
    {
        RouteFixture route;
        wire::WriteWorldStateRequest report;
        report.set_simulation_id("sim");
        REQUIRE(participantWrite(
                    route.fixture,
                    { { "participant_id", "physics" }, { "isaac-component-participant-failure-bin", "boom" } }, report)
                    .status.ok());
        CHECK_EQ(route.endpoint->takeCalls(), std::vector<std::string>{ "failed boom" });
        CHECK_EQ(
            participantWrite(route.fixture,
                             { { "participant_id", "physics" }, { "isaac-component-participant-failure-bin", "boom" } },
                             stepRequest(5, 10))
                .status.error_code(),
            ::grpc::StatusCode::INVALID_ARGUMENT);
        // Shutting down closes the bound endpoints, and releases them and the binder.
        const std::weak_ptr<ScriptedEndpoint> bound = route.endpoint;
        const std::weak_ptr<std::atomic<int>> binder = route.binds;
        route.fixture.grpcServer->shutdown();
        CHECK_EQ(route.endpoint->closes.load(), 1);
        route.endpoint.reset();
        route.camera.reset();
        route.binds.reset();
        CHECK(bound.expired());
        CHECK(binder.expired());
    }
}
