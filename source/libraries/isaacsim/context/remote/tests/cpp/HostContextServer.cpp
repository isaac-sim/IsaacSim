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
 * @brief A SimulationServer started with a host LocalContext, over a real simulation: its opted-in rows reads against
 * the context itself, the run they serve, the waits they are bounded in, and how the server releases what it holds;
 * and the opted-in RemoteSimulationData client, against such a server and a scripted service; and the clients against
 * a service shaped as an omniverse-simulation peer, which serves no Isaac Sim trailer, row table or generated field.
 */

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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.pb.h>

#include <IsaacSimTest.hpp>
#include <KeylessTrailerCheck.hpp>
#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <ios>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace
{

using namespace std::chrono_literals;
namespace array = isaacsim::common::array;
namespace calls = isaacsim::common::exceptions::details;
namespace interfaces = isaacsim::common::interfaces;
namespace local = isaacsim::context::local;
namespace manager = isaacsim::physics::manager;
namespace protocol = isaacsim::protocol::ovsim;
namespace registration = isaacsim::physics::registration;
namespace remote = isaacsim::context::remote;
namespace runtime = isaacsim::simulation;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace ovstage = isaacsim::usd::ovstage;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::StatusCode;

/** @brief The served stage: scalar, tuple and array attributes, rows of different lengths, and a prim without any. */
constexpr const char* g_kStage = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "World"
{
    def Xform "Box"
    {
        float mass = 2.5
        float3 velocity = (0.5, 0, -1)
        int[] ids = [1, 2, 3]
    }

    def Xform "Crate"
    {
        float mass = 4
        int[] ids = [4]
    }

    def Xform "Empty"
    {
    }
}
)usda";

/** @brief Activation period of the native participant: 10 ms. */
constexpr interfaces::Timestamp g_kPeriod = 10'000'000;

/** @brief Native participant that publishes every g_kPeriod; its close can fail. */
class Native final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    explicit Native(int closeFailures = 0) : m_closeFailures(closeFailures)
    {
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }

    interfaces::Result<void> close() override
    {
        if (m_closeFailures > 0)
        {
            --m_closeFailures;
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, "cannot close yet", {} });
        }
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& /*init*/) override
    {
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        m_next = activation.time + g_kPeriod;
        return false;
    }

    std::string getStagePopulation() const override
    {
        return {};
    }

private:
    int m_closeFailures;
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/**
 * @brief A context that forwards to a LocalContext, and runs a hook before its reads; it records whether each payload
 * read's call scope was admitted.
 * @details A read issued to it is forwarded issued to the LocalContext, with the rest of its call scope, which then
 * checks the scope's target. The server's reads of the time-to-ordinal mapping (`/__sp`) and its readability probes (a
 * read of no prims) have hooks of their own, so a hook stops the call it means to.
 */
class HookedContext final : public interfaces::IData, public interfaces::details::IRunBoundData
{
public:
    explicit HookedContext(std::shared_ptr<local::LocalContext> context) : m_context(std::move(context))
    {
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) const override
    {
        return _forward(kindOf(paths, attribute),
                        [&]() -> interfaces::Result<interfaces::Values>
                        {
                            if (auto refused = _refusesHas(paths))
                            {
                                return interfaces::Unexpected(std::move(*refused));
                            }
                            return m_context->read(paths, attribute, time);
                        });
    }

    interfaces::Result<interfaces::TimestampedValues> readWithTimestamps(
        const interfaces::Query& paths, std::string_view attribute, std::optional<interfaces::Timestamp> time) const override
    {
        return _forward(kindOf(paths, attribute),
                        [&]() -> interfaces::Result<interfaces::TimestampedValues>
                        {
                            if (auto refused = _refusesHas(paths))
                            {
                                return interfaces::Unexpected(std::move(*refused));
                            }
                            return m_context->readWithTimestamps(paths, attribute, time);
                        });
    }

    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time) override
    {
        return m_context->write(paths, attribute, std::move(values), time);
    }

    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) const override
    {
        return _forward(ReadKind::ePayload, [&] { return m_context->readAttributes(paths, attributes, time); });
    }

    std::shared_ptr<const void> servedRun() const override
    {
        return m_context->servedRun();
    }

    int64_t servedStageId() const override
    {
        return m_context->servedStageId();
    }

    /** @brief What a read is for the server. */
    enum class ReadKind
    {
        /** @brief A read the request asked for. */
        ePayload,
        /** @brief A read of the time-to-ordinal mapping: a `__sp:` attribute of `/__sp` alone. */
        eMapping,
        /** @brief A readability probe: a read of no prims. */
        eProbe,
    };

    /** @brief The kind of a read of one attribute. */
    static ReadKind kindOf(const interfaces::Query& paths, std::string_view attribute)
    {
        const auto* list = interfaces::details::QueryAccess::pathList(paths);
        if (list && list->empty())
        {
            return ReadKind::eProbe;
        }
        if (list && *list == std::vector<std::string>{ "/__sp" } && attribute.rfind("__sp:", 0) == 0)
        {
            return ReadKind::eMapping;
        }
        return ReadKind::ePayload;
    }

    /** @brief Runs before each payload read, on the server's thread, inside its call scope. */
    std::function<void()> before;
    /** @brief True to refuse every read with a HAS predicate as out of range, as one at a past end can be. */
    std::atomic<bool> refuseHas{ false };
    /** @brief Runs before each read of the mapping, on the server's thread, inside its call scope. */
    std::function<void()> beforeMapping;
    /** @brief Runs before each readability probe, on the server's thread, inside its call scope. */
    std::function<void()> beforeProbe;
    /** @brief The run the last payload read's scope expected, before the context's call. */
    mutable std::optional<const void*> expectedBefore;
    /** @brief Whether the context admitted the last payload read's scope. */
    mutable bool admitted = false;

private:
    /** @brief The refusal of a read with a HAS predicate while refuseHas is set, or none. */
    std::optional<interfaces::Status> _refusesHas(const interfaces::Query& paths) const
    {
        const auto& predicates = interfaces::details::QueryAccess::predicates(paths);
        const bool has = std::any_of(predicates.begin(), predicates.end(),
                                     [](const auto& predicate)
                                     { return predicate.operation == interfaces::details::QueryOperation::eHas; });
        if (!refuseHas || !has)
        {
            return std::nullopt;
        }
        return interfaces::Status{ interfaces::StatusCode::eOutOfRange, "HAS refused at this end", {} };
    }

    template <class Call>
    auto _forward(ReadKind kind, const Call& call) const -> decltype(call())
    {
        const auto* scope = calls::currentCallScope();
        const bool payload = kind == ReadKind::ePayload;
        if (payload)
        {
            expectedBefore =
                scope && scope->target ? std::optional<const void*>(scope->target->expectedRun) : std::nullopt;
        }
        const auto& hook = payload ? before : kind == ReadKind::eMapping ? beforeMapping : beforeProbe;
        if (hook)
        {
            hook();
        }
        if (!scope || !scope->target || scope->target->provider != static_cast<const IRunBoundData*>(this))
        {
            if (payload)
            {
                admitted = false;
            }
            return call();
        }
        auto target = *scope->target;
        target.provider = static_cast<const IRunBoundData*>(m_context.get());
        const auto forwarded = calls::enterCallScope(scope->deadline, scope->cancelled, target, scope->reads);
        auto result = call();
        // A routed call clears its scope's budget and expected run.
        if (payload)
        {
            scope = calls::currentCallScope();
            admitted = scope && !scope->target && !scope->deadline && !scope->cancelled;
        }
        return result;
    }

    std::shared_ptr<local::LocalContext> m_context;
};

/** @brief Entity view of HookedEngine: "hooked" reads as three float32 per prim. */
class HookedView final : public manager::EntityView
{
public:
    explicit HookedView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        const auto count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        registration::TensorSpecification specification;
        specification.dtype = array::Dtype::Float32();
        specification.shapeHint = { count, 3 };
        specification.supports = true;
        registerImplementation("hooked",
                               manager::GetImplementationFunction(
                                   [count](const auto&, const auto&)
                                   {
                                       return array::Array(std::vector<float>(static_cast<size_t>(count * 3), 1.f))
                                           .reshape(array::Shape(std::vector<int64_t>{ count, 3 }));
                                   }),
                               specification);
    }
};

/**
 * @brief The active physics engine for the duration of a test: every selection is one entity type, registered without
 * a catalog, whose view serves "hooked", so physics serves it while the published state classifies it as a stage
 * attribute.
 */
struct HookedEngine
{
    HookedEngine()
    {
        registration::SimulationBackend backend;
        backend.simulationFunctions.initialize = [](void*, const char*) { return true; };
        backend.simulationFunctions.close = [] { return true; };
        backend.simulationFunctions.hasAttachedStage = [] { return false; };
        backend.simulationFunctions.getAttachedStage = []() -> int64_t { return 0; };
        id = registration::registerSimulation(backend, s_kName);
        REQUIRE(manager::PhysicsManager::getInstance().switchPhysicsEngine(s_kName));
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            s_kName, "custom",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<HookedView>(paths); });
        registry.registerEntityTypeResolver(
            s_kName, [](const std::vector<std::string>&) { return std::vector<std::string>{ "custom" }; });
    }

    ~HookedEngine()
    {
        auto& registry = registration::TensorRegistry::getInstance();
        registry.unregisterEntityTypeResolver(s_kName);
        registry.unregisterEntity(s_kName, "custom");
        registration::unregisterSimulation(id);
    }

    HookedEngine(const HookedEngine&) = delete;
    HookedEngine& operator=(const HookedEngine&) = delete;

    static constexpr const char* s_kName = "host-context-test";
    registration::SimulationId id;
};

/** @brief What a test host serves. */
struct HostOptions
{
    int closeFailures = 0;
    bool acceptControl = false;
    /** @brief Serve the LocalContext through a HookedContext. */
    bool hooked = false;
    /** @brief The served stage. */
    const char* stage = g_kStage;
};

/**
 * @brief The time-to-ordinal mapping, `/__sp`'s `__sp:timeZeroOrdinal` and `__sp:roleCount`, of a Host's run, which
 * starts with the native participant alone: frozen from the simulation's scheduler as a read of `/__sp` gave it after
 * the first start.
 */
constexpr interfaces::details::progression::TimeMapping g_kNativeMapping{ 4, 3 };

/** @brief A simulation over an imported stage with a native participant, served with a LocalContext of the stage. */
struct Host
{
    explicit Host(HostOptions options = {})
    {
        stageId = ovstage::importStageFromString(options.stage);
        REQUIRE(stageId >= 0);
        simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
        native = std::make_shared<Native>(options.closeFailures);
        REQUIRE(simulation->attachParticipant("native", native, 1));
        auto made = local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE(made.hasValue());
        context = made.getValue();
        std::shared_ptr<interfaces::IData> served = context;
        if (options.hooked)
        {
            hooked = std::make_shared<HookedContext>(context);
            served = hooked;
        }
        listener = transport::GrpcListener::create({}).getValue();
        check = std::make_shared<isaacsim::testing::KeylessTrailerCheck>(listener);
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { check };
        config.acceptControl = options.acceptControl;
        auto started = server::SimulationServer::start(simulation, served, std::move(config));
        REQUIRE(started.hasValue());
        grpcServer = std::move(started.getValue());
        address = "127.0.0.1:" + std::to_string(listener->getPort());
        stub = wire::WorldStateService::NewStub(::grpc::CreateChannel(address, ::grpc::InsecureChannelCredentials()));
    }

    ~Host()
    {
        grpcServer->shutdown();
        simulation->stop();
        replacement.reset();
        simulation.reset();
        hooked.reset();
        context.reset();
        ovstage::closeStage(stageId);
        CHECK_MESSAGE(check->violations().empty(), check->violations());
    }

    /**
     * @brief The run's time-to-ordinal mapping, fixed at its first start, as frozen from the simulation's scheduler for
     * this run: the server maps requests through the mapping it publishes, so that is no oracle for them. Checks that
     * the host's context serves the frozen mapping.
     */
    interfaces::details::progression::TimeMapping mapping(const interfaces::details::progression::TimeMapping& frozen) const
    {
        const auto served = interfaces::details::progression::readTimeMapping(*context);
        REQUIRE(served.hasValue());
        CHECK_EQ(served.getValue().timeZeroOrdinal, frozen.timeZeroOrdinal);
        CHECK_EQ(served.getValue().roleCount, frozen.roleCount);
        return frozen;
    }

    /**
     * @brief Close the served simulation and create another over the stage, as a replaced provider.
     * @details Called on a server thread too, so it checks without throwing.
     */
    void replace()
    {
        CHECK(simulation->close());
        replacement = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        CHECK(replacement->create());
    }

    int64_t stageId = -1;
    std::shared_ptr<runtime::Simulation> simulation;
    std::shared_ptr<runtime::Simulation> replacement;
    std::shared_ptr<Native> native;
    std::shared_ptr<local::LocalContext> context;
    std::shared_ptr<HookedContext> hooked;
    std::shared_ptr<transport::GrpcListener> listener;
    std::shared_ptr<isaacsim::testing::KeylessTrailerCheck> check;
    std::unique_ptr<server::SimulationServer> grpcServer;
    std::string address;
    std::unique_ptr<wire::WorldStateService::Stub> stub;
};

/** @brief A latest read of attributes, of a selection. */
wire::ReadWorldStateRequest readOf(std::vector<std::string> select, const interfaces::Query& selection)
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id("sim");
    for (auto& name : select)
    {
        request.mutable_read()->add_select(std::move(name));
    }
    REQUIRE(protocol::encodeQuery(selection, *request.mutable_read()->mutable_filter()).hasValue());
    return request;
}

/** @brief A finished read: its status, response and trailers. */
struct Reply
{
    ::grpc::Status status;
    wire::ReadWorldStateResponse response;
    std::map<std::string, std::string> trailers;

    std::optional<std::string> trailer(std::string_view key) const
    {
        const auto found = trailers.find(std::string(key));
        return found == trailers.end() ? std::nullopt : std::optional<std::string>(found->second);
    }
};

/** @brief Send a read, opted in to a rows read or not, through a client context the caller may cancel. */
Reply send(const Host& host, const wire::ReadWorldStateRequest& request, bool optIn, ::grpc::ClientContext& context)
{
    if (optIn)
    {
        context.AddMetadata(std::string(protocol::g_kHostContextMetadata), "1");
        context.AddMetadata(std::string(protocol::g_kReadRowsMetadata), "1");
    }
    Reply reply;
    reply.status = host.stub->ReadWorldState(&context, request, &reply.response);
    for (const auto& [key, value] : context.GetServerTrailingMetadata())
    {
        reply.trailers.emplace(std::string(key.data(), key.size()), std::string(value.data(), value.size()));
    }
    return reply;
}

/** @brief Send a read, opted in to a rows read or not, with a deadline. */
Reply send(const Host& host,
           const wire::ReadWorldStateRequest& request,
           bool optIn = true,
           std::chrono::milliseconds budget = 30s)
{
    ::grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + budget);
    return send(host, request, optIn, context);
}

/** @brief Check a read refused because the run it expected retired: not running, nothing applied, acknowledged. */
void checkRetired(const Reply& reply, bool optedIn = true)
{
    CHECK_EQ(reply.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
    CHECK_EQ(reply.status.error_details(), protocol::encodeTermination(protocol::MutationApplication::eNotApplicable));
    CHECK_EQ(reply.trailer(protocol::g_kStatusDetailsMetadata), std::optional<std::string>("run_retired"));
    CHECK_EQ(
        reply.trailer(protocol::g_kHostContextMetadata), optedIn ? std::optional<std::string>("rows") : std::nullopt);
}

/** @brief The prim paths of a value column. */
std::vector<std::string> pathsOf(const wire::ValueColumn& column)
{
    auto values = protocol::decodeValues(column);
    REQUIRE(values.hasValue());
    const auto* paths = std::get_if<interfaces::Values::StringList>(&values.getValue().getStorage());
    REQUIRE(paths != nullptr);
    return *paths;
}

/** @brief The table of a rows reply, for the attributes it was asked for. */
interfaces::AttributeTable tableOf(const Reply& reply, const std::vector<std::string>& attributes)
{
    REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
    interfaces::AttributeTable table;
    REQUIRE(reply.response.result_sets_size() >= 1);
    table.paths = pathsOf(reply.response.result_sets(0).columns(0));
    for (const auto& attribute : attributes)
    {
        table.columns.push_back({ attribute, std::vector<std::optional<array::Array>>(table.paths.size()), std::nullopt });
    }
    for (int index = 1; index < reply.response.result_sets_size(); ++index)
    {
        const auto& set = reply.response.result_sets(index);
        REQUIRE_EQ(set.attributes_size(), 2);
        const auto named = std::find_if(table.columns.begin(), table.columns.end(),
                                        [&](const auto& column) { return column.attribute == set.attributes(1); });
        REQUIRE(named != table.columns.end());
        auto* column = &*named;
        if (set.columns(1).has_type_name())
        {
            column->typeName = set.columns(1).type_name();
        }
        const auto paths = pathsOf(set.columns(0));
        auto rows = protocol::decodeRows(set.columns(1));
        REQUIRE(rows.hasValue());
        REQUIRE_EQ(rows.getValue().size(), paths.size());
        for (size_t row = 0; row < paths.size(); ++row)
        {
            const auto at = std::find(table.paths.begin(), table.paths.end(), paths[row]);
            REQUIRE(at != table.paths.end());
            column->rows[static_cast<size_t>(at - table.paths.begin())] = rows.getValue()[row];
        }
    }
    const auto time = reply.trailer(protocol::g_kTableTimeMetadata);
    REQUIRE(time.has_value());
    table.time = std::stoll(*time);
    return table;
}

/** @brief Whether two rows hold the same elements of the same type; a scalar is one element either way. */
bool sameRow(const array::Array& first, const array::Array& second)
{
    if (!(first.dtype() == second.dtype()) || first.size() != second.size() ||
        (first.ndim() > 1 && !(first.shape() == second.shape())))
    {
        return false;
    }
    const auto left = first.contiguous();
    const auto right = second.contiguous();
    return std::memcmp(left.data(), right.data(), left.nbytes()) == 0;
}

/** @brief Check a rows reply against the context's own table: its prims, rows and time. */
void checkSameTable(const interfaces::AttributeTable& remote, const interfaces::AttributeTable& direct)
{
    CHECK_EQ(remote.paths, direct.paths);
    CHECK_EQ(remote.time, direct.time);
    REQUIRE_EQ(remote.columns.size(), direct.columns.size());
    for (size_t index = 0; index < direct.columns.size(); ++index)
    {
        const auto& expected = direct.columns[index];
        const auto& actual = remote.columns[index];
        CAPTURE(expected.attribute);
        CHECK_EQ(actual.attribute, expected.attribute);
        // The protocol names semantic types only; a structural type is the encoding itself.
        if (actual.typeName)
        {
            CHECK_EQ(actual.typeName, expected.typeName);
        }
        REQUIRE_EQ(actual.rows.size(), expected.rows.size());
        for (size_t row = 0; row < expected.rows.size(); ++row)
        {
            CAPTURE(row);
            REQUIRE_EQ(actual.rows[row].has_value(), expected.rows[row].has_value());
            if (expected.rows[row])
            {
                CHECK_MESSAGE(sameRow(*actual.rows[row], *expected.rows[row]),
                              actual.rows[row]->toString() << " != " << expected.rows[row]->toString());
            }
        }
    }
}

/** @brief A connection that records the request metadata of each call it prepares, and forwards the calls. */
class RecordingConnection final : public protocol::IWorldStateConnection
{
public:
    explicit RecordingConnection(std::shared_ptr<protocol::IWorldStateConnection> inner) : m_inner(std::move(inner))
    {
    }

    protocol::Capabilities getCapabilities() const noexcept override
    {
        return m_inner->getCapabilities();
    }

    std::unique_ptr<protocol::IClientCall> prepareCall(protocol::CallOptions options) override
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_sent.push_back(options.metadata);
        }
        return m_inner->prepareCall(std::move(options));
    }

    protocol::CallStatus readWorldState(protocol::IClientCall& call,
                                        const wire::ReadWorldStateRequest& request,
                                        wire::ReadWorldStateResponse& response) override
    {
        return m_inner->readWorldState(call, request, response);
    }

    protocol::CallStatus writeWorldState(protocol::IClientCall& call,
                                         const wire::WriteWorldStateRequest& request,
                                         wire::WriteWorldStateResponse& response) override
    {
        return m_inner->writeWorldState(call, request, response);
    }

    protocol::CallStatus readSimulationTime(protocol::IClientCall& call,
                                            const wire::ReadSimulationTimeRequest& request,
                                            wire::ReadSimulationTimeResponse& response) override
    {
        return m_inner->readSimulationTime(call, request, response);
    }

    /** @brief The metadata of each call prepared so far, in order. */
    std::vector<protocol::Metadata> sent() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_sent;
    }

private:
    std::shared_ptr<protocol::IWorldStateConnection> m_inner;
    mutable std::mutex m_mutex;
    std::vector<protocol::Metadata> m_sent;
};

/** @brief Whether request metadata holds a key. */
bool carries(const protocol::Metadata& metadata, std::string_view key)
{
    return std::any_of(metadata.begin(), metadata.end(), [&](const auto& entry) { return entry.first == key; });
}

/** @brief A data client of a server at an address, opted in to the host's context or not, over a recording connection.
 */
struct Client
{
    Client(const std::string& address, bool hostContext, std::chrono::milliseconds deadline = 10s)
    {
        connection = std::make_shared<RecordingConnection>(transport::GrpcConnection::create({ address }).getValue());
        remote::RemoteSimulationClientConfig config;
        config.connection = connection;
        config.simulationId = "sim";
        config.deadline = deadline;
        config.hostContext = hostContext;
        auto connected = remote::RemoteSimulationData::connect(std::move(config));
        REQUIRE(connected.hasValue());
        data = connected.getValue();
    }

    std::shared_ptr<RecordingConnection> connection;
    std::shared_ptr<remote::RemoteSimulationData> data;
};

/** @brief A read table, or the failure's message. */
const interfaces::AttributeTable& tableOf(const interfaces::Result<interfaces::AttributeTable>& read)
{
    REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
    return read.getValue();
}

/** @brief Check two tables are the same: prims, time, and each column's type and rows. */
void checkEqualTables(const interfaces::AttributeTable& actual, const interfaces::AttributeTable& expected)
{
    checkSameTable(actual, expected);
    for (size_t index = 0; index < expected.columns.size(); ++index)
    {
        CHECK_EQ(actual.columns[index].typeName, expected.columns[index].typeName);
    }
}

/**
 * @brief A World State service with Isaac Sim's request metadata, whose answer to a read that asks for a table the
 * test scripts; it answers every other call as a service without the opt-in, and records what each call carried.
 * @details Its time is -1: no run has started, so a read of the current state is of the initial world. A read of /A
 * and /B answers `m` as 1 and 2; its scripted table holds /A and /B, with `m` of 5 at /A only.
 */
class ScriptedService final : public wire::WorldStateService::Service
{
public:
    /** @brief What a call carried. */
    struct Call
    {
        bool optedIn;
        bool asksForTable;
    };

    /** @brief Whether a read that asks for a table gets the scripted answer; otherwise it is read as any other. */
    bool answersTables = true;
    /** @brief Trailers of the scripted answer. */
    std::vector<std::pair<std::string, std::string>> trailers{ { "isaacsim-host-context", "rows" },
                                                               { "isaacsim-table-time", "123" } };
    /** @brief Status of the scripted answer; a failure answers no table. */
    ::grpc::Status status = ::grpc::Status::OK;
    /** @brief How long the scripted answer takes. */
    std::chrono::milliseconds delay{ 0 };
    /** @brief Whether every other read is answered as a page with an iterator to continue it. */
    std::atomic<bool> pages{ false };
    /** @brief When set, writes the result sets of every other read in place of /A and /B, given the selected attribute.
     */
    std::function<void(wire::ReadWorldStateResponse&, const std::string&)> plainSets;
    /** @brief The scripted table's result sets; by default /A and /B, with `m` of 5 at /A only. */
    std::function<void(wire::ReadWorldStateResponse&)> table = [](wire::ReadWorldStateResponse& response)
    {
        auto* prims = response.add_result_sets();
        prims->add_attributes("usd-path");
        REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "/A", "/B" }, *prims->add_columns()));
        auto* rows = response.add_result_sets();
        rows->add_attributes("usd-path");
        rows->add_attributes("m");
        REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "/A" }, *rows->add_columns()));
        REQUIRE(protocol::encodeValues(array::Array(std::vector<double>{ 5.0 }), *rows->add_columns()));
    };

    std::vector<Call> calls() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_calls;
    }

    ::grpc::Status ReadSimulationTime(::grpc::ServerContext* context,
                                      const wire::ReadSimulationTimeRequest* /*request*/,
                                      wire::ReadSimulationTimeResponse* response) override
    {
        _record(*context);
        response->set_simulation_time_ns(-1);
        return ::grpc::Status::OK;
    }

    ::grpc::Status ReadWorldState(::grpc::ServerContext* context,
                                  const wire::ReadWorldStateRequest* request,
                                  wire::ReadWorldStateResponse* response) override
    {
        if (_record(*context).asksForTable && answersTables)
        {
            std::this_thread::sleep_for(delay);
            for (const auto& [key, value] : trailers)
            {
                context->AddTrailingMetadata(key, value);
            }
            if (!status.ok())
            {
                return status;
            }
            table(*response);
            return ::grpc::Status::OK;
        }
        if (plainSets)
        {
            plainSets(*response, request->read().select_size() > 1 ? request->read().select(1) : std::string());
            return ::grpc::Status::OK;
        }
        // As a service without the opt-in: /A and /B, with the values of the selected attribute.
        auto* set = response->add_result_sets();
        set->add_attributes("usd-path");
        REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "/A", "/B" }, *set->add_columns()));
        if (request->read().select_size() > 1)
        {
            set->add_attributes(request->read().select(1));
            REQUIRE(protocol::encodeValues(array::Array(std::vector<double>{ 1.0, 2.0 }), *set->add_columns()));
        }
        if (pages)
        {
            response->set_iterator("next");
        }
        return ::grpc::Status::OK;
    }

private:
    Call _record(const ::grpc::ServerContext& context)
    {
        const auto& metadata = context.client_metadata();
        const auto has = [&](std::string_view key)
        { return metadata.find(::grpc::string_ref(key.data(), key.size())) != metadata.end(); };
        const Call call{ has(protocol::g_kHostContextMetadata), has(protocol::g_kReadRowsMetadata) };
        std::lock_guard<std::mutex> lock(m_mutex);
        m_calls.push_back(call);
        return call;
    }

    mutable std::mutex m_mutex;
    std::vector<Call> m_calls;
};

/** @brief A ScriptedService served on a loopback port. */
struct ScriptedHost
{
    ScriptedHost()
    {
        int port = 0;
        ::grpc::ServerBuilder builder;
        builder.AddListeningPort("127.0.0.1:0", ::grpc::InsecureServerCredentials(), &port);
        builder.RegisterService(&service);
        grpcServer = builder.BuildAndStart();
        REQUIRE(grpcServer);
        address = "127.0.0.1:" + std::to_string(port);
    }

    ~ScriptedHost()
    {
        grpcServer->Shutdown();
    }

    ScriptedService service;
    std::unique_ptr<::grpc::Server> grpcServer;
    std::string address;
};

/**
 * @brief A World State service shaped as an omniverse-simulation peer serves its plain route: it sends no `isaacsim-*`
 * trailer, serves no row tables, and serves no generated field, schema fallback or derived value, only the columns
 * written to it, each row at the ordinal it was written for.
 * @details Its run maps time zero to ordinal 2 with one position per nanosecond, as `/__sp` `__sp:timeZeroOrdinal` and
 * `__sp:roleCount` say from the initial world, ordinal 1, which seed() writes. A read serves, for each prim of a path
 * list or of the prims every HAS predicate names, the latest row of each selected attribute at or before its end, or
 * the sealed ordinal without one; one result set per attribute and encoding, and per ordinal with publication times,
 * with `usd-path` when selected. An end past the sealed ordinal fails FAILED_PRECONDITION. A write's updates go to
 * their own ordinal, the request's, or without either the next one; the request is taken whole or refused: ABORTED for
 * a column written again at one ordinal or at a sealed one, INVALID_ARGUMENT for rows that do not match the keys, a
 * prim it does not hold or a `__sp:` name, and UNIMPLEMENTED for a delete or an advance of the time. step() seals
 * ordinals. `ReadSimulationTime` reports the sealed ordinal.
 */
class PeerService final : public wire::WorldStateService::Service
{
public:
    PeerService()
    {
        define("/__sp", "", {});
        seed({ "/__sp" }, "__sp:timeZeroOrdinal", interfaces::Values(array::Array(std::vector<int64_t>{ 2 })));
        seed({ "/__sp" }, "__sp:roleCount", interfaces::Values(array::Array(std::vector<int64_t>{ 1 })));
    }

    /** @brief Hold a prim of a type and applied schemas, served as `usd-prim-type` and `usd-schemas`. */
    void define(const std::string& path, const std::string& type, interfaces::Values::StringList schemas)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_prims.push_back(path);
        }
        if (!type.empty())
        {
            seed({ path }, "usd-prim-type", interfaces::Values(interfaces::Values::StringList{ type }));
        }
        seed({ path }, "usd-schemas", interfaces::Values(interfaces::Values::NestedStringList{ std::move(schemas) }));
    }

    /** @brief Store rows of an attribute of some prims at an ordinal, the initial world by default, as published. */
    void seed(const std::vector<std::string>& paths,
              const std::string& attribute,
              const interfaces::Values& values,
              int64_t ordinal = 1)
    {
        wire::ValueColumn column;
        REQUIRE(protocol::encodeValues(values, column));
        std::lock_guard<std::mutex> lock(m_mutex);
        for (size_t row = 0; row < paths.size(); ++row)
        {
            wire::ValueColumn one;
            REQUIRE(protocol::appendRows(column, { static_cast<int>(row) }, one));
            m_store[paths[row]][attribute][ordinal] = std::move(one);
        }
    }

    /** @brief Seal the next @p ordinals ordinals, as the peer's run steps through as many nanoseconds. */
    void step(int64_t ordinals)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_sealed += ordinals;
    }

    /** @brief The latest sealed ordinal. */
    int64_t sealed() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_sealed;
    }

    /** @brief How many calls the service answered. */
    int calls() const
    {
        return m_calls.load();
    }

    /** @brief How many `WriteWorldState` calls the service answered. */
    int writes() const
    {
        return m_writes.load();
    }

    ::grpc::Status ReadSimulationTime(::grpc::ServerContext* context,
                                      const wire::ReadSimulationTimeRequest* request,
                                      wire::ReadSimulationTimeResponse* response) override
    {
        _count(*context);
        if (request->attributes_size() > 0)
        {
            return ::grpc::Status(::grpc::StatusCode::UNIMPLEMENTED, "no attribute progress");
        }
        response->set_simulation_time_ns(sealed());
        return ::grpc::Status::OK;
    }

    ::grpc::Status ReadWorldState(::grpc::ServerContext* context,
                                  const wire::ReadWorldStateRequest* request,
                                  wire::ReadWorldStateResponse* response) override
    {
        _count(*context);
        const auto& read = request->read();
        auto query = protocol::decodeFilter(read.filter());
        if (!query)
        {
            return ::grpc::Status(::grpc::StatusCode::INVALID_ARGUMENT, query.getError().message);
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        int64_t end = m_sealed;
        if (read.simulation_time_range().has_simulation_time_ns())
        {
            end = read.simulation_time_range().simulation_time_ns();
            if (end > m_sealed)
            {
                return ::grpc::Status(::grpc::StatusCode::FAILED_PRECONDITION, "not sealed yet");
            }
        }
        const bool stamped = read.history() == wire::LATEST_TIMESTAMPED;
        const int64_t start = read.simulation_time_range().has_start_simulation_time_ns() ?
                                  read.simulation_time_range().start_simulation_time_ns() :
                                  0;
        const auto latest = [&](const std::string& path,
                                const std::string& attribute) -> const std::pair<const int64_t, wire::ValueColumn>*
        {
            const auto prim = m_store.find(path);
            if (prim == m_store.end())
            {
                return nullptr;
            }
            const auto rows = prim->second.find(attribute);
            if (rows == prim->second.end())
            {
                return nullptr;
            }
            auto found = rows->second.upper_bound(end);
            if (found == rows->second.begin())
            {
                return nullptr;
            }
            return &*std::prev(found);
        };
        // The selected prims: those of a path list, in its order, or every prim, that hold every attribute a HAS
        // predicate names.
        std::vector<std::string> candidates = m_prims;
        std::vector<std::string> held;
        for (const auto& predicate : interfaces::details::QueryAccess::predicates(query.getValue()))
        {
            const auto* listed = std::get_if<std::vector<std::string>>(&predicate.operand);
            if (predicate.operation == interfaces::details::QueryOperation::eIn && predicate.attribute == "usd-path" &&
                listed && !predicate.negated)
            {
                candidates = *listed;
            }
            else if (predicate.operation == interfaces::details::QueryOperation::eHas && !predicate.negated)
            {
                held.push_back(predicate.attribute);
            }
            else
            {
                return ::grpc::Status(::grpc::StatusCode::UNIMPLEMENTED, "only path lists and HAS predicates");
            }
        }
        std::vector<std::string> prims;
        for (const auto& path : candidates)
        {
            if (std::find(m_prims.begin(), m_prims.end(), path) != m_prims.end() &&
                std::all_of(held.begin(), held.end(),
                            [&](const auto& attribute) { return latest(path, attribute) != nullptr; }))
            {
                prims.push_back(path);
            }
        }
        const bool withPaths = std::find(read.select().begin(), read.select().end(), "usd-path") != read.select().end();
        if (withPaths && read.select_size() == 1)
        {
            auto* set = response->add_result_sets();
            set->add_attributes("usd-path");
            if (!protocol::encodeValues(interfaces::Values(prims), *set->add_columns()))
            {
                return _internal("the prims of a read could not be encoded");
            }
        }
        for (const auto& attribute : read.select())
        {
            if (attribute == "usd-path")
            {
                continue;
            }
            // One set per encoding, and per ordinal with publication times, in the order of their first prim.
            struct Set
            {
                std::vector<std::string> paths;
                wire::ValueColumn values;
                int64_t ordinal;
            };
            std::vector<Set> sets;
            for (const auto& path : prims)
            {
                const auto* row = latest(path, attribute);
                if (!row || (stamped && row->first < start))
                {
                    continue;
                }
                auto set = std::find_if(sets.begin(), sets.end(),
                                        [&](const Set& candidate) {
                                            return protocol::sameEncoding(candidate.values, row->second) &&
                                                   (!stamped || candidate.ordinal == row->first);
                                        });
                if (set == sets.end())
                {
                    sets.push_back({ {}, {}, row->first });
                    set = std::prev(sets.end());
                }
                set->paths.push_back(path);
                if (!protocol::appendRows(row->second, { 0 }, set->values))
                {
                    return _internal("a stored row of '" + attribute + "' could not be read");
                }
            }
            for (auto& set : sets)
            {
                auto* result = response->add_result_sets();
                if (withPaths)
                {
                    result->add_attributes("usd-path");
                    if (!protocol::encodeValues(interfaces::Values(set.paths), *result->add_columns()))
                    {
                        return _internal("the prims of a result set could not be encoded");
                    }
                }
                result->add_attributes(attribute);
                *result->add_columns() = std::move(set.values);
                if (stamped)
                {
                    result->set_simulation_time_ns(set.ordinal);
                }
            }
        }
        response->set_read_watermark_ns(end);
        response->set_available_watermark_ns(m_sealed);
        return ::grpc::Status::OK;
    }

    ::grpc::Status WriteWorldState(::grpc::ServerContext* context,
                                   const wire::WriteWorldStateRequest* request,
                                   wire::WriteWorldStateResponse* /*response*/) override
    {
        _count(*context);
        ++m_writes;
        std::lock_guard<std::mutex> lock(m_mutex);
        // Check every update first, so the request is taken whole or not at all.
        std::vector<std::tuple<std::string, std::string, int64_t, wire::ValueColumn>> rows;
        for (const auto& operation : request->write())
        {
            if (!operation.has_update())
            {
                return ::grpc::Status(::grpc::StatusCode::UNIMPLEMENTED, "only updates");
            }
            const auto& update = operation.update();
            const int64_t ordinal = update.has_simulation_time_ns()   ? update.simulation_time_ns() :
                                    request->has_simulation_time_ns() ? request->simulation_time_ns() :
                                                                        m_sealed + 1;
            if (ordinal <= m_sealed)
            {
                return ::grpc::Status(::grpc::StatusCode::ABORTED, "sealed");
            }
            auto keys = protocol::decodeValues(update.keys().values());
            const auto* paths =
                keys ? std::get_if<interfaces::Values::StringList>(&keys.getValue().getStorage()) : nullptr;
            if (update.keys().attribute().attribute_name() != "usd-path" || !paths)
            {
                return ::grpc::Status(::grpc::StatusCode::INVALID_ARGUMENT, "keys are paths");
            }
            for (const auto& path : *paths)
            {
                if (std::find(m_prims.begin(), m_prims.end(), path) == m_prims.end() || path.rfind("/__sp", 0) == 0)
                {
                    return ::grpc::Status(::grpc::StatusCode::INVALID_ARGUMENT, "no prim " + path);
                }
            }
            for (const auto& column : update.values())
            {
                const auto& attribute = column.attribute().attribute_name();
                if (attribute.rfind("__sp:", 0) == 0 ||
                    protocol::rowCount(column.values()) != static_cast<int>(paths->size()))
                {
                    return ::grpc::Status(::grpc::StatusCode::INVALID_ARGUMENT, "bad column " + attribute);
                }
                for (size_t row = 0; row < paths->size(); ++row)
                {
                    const auto& path = (*paths)[row];
                    const bool repeated = m_store[path][attribute].count(ordinal) != 0 ||
                                          std::any_of(rows.begin(), rows.end(),
                                                      [&](const auto& taken) {
                                                          return std::get<0>(taken) == path &&
                                                                 std::get<1>(taken) == attribute &&
                                                                 std::get<2>(taken) == ordinal;
                                                      });
                    if (repeated)
                    {
                        return ::grpc::Status(::grpc::StatusCode::ABORTED, "written");
                    }
                    wire::ValueColumn one;
                    if (!protocol::appendRows(column.values(), { static_cast<int>(row) }, one))
                    {
                        return _internal("a written row of '" + attribute + "' could not be taken");
                    }
                    rows.emplace_back(path, attribute, ordinal, std::move(one));
                }
            }
        }
        for (auto& [path, attribute, ordinal, one] : rows)
        {
            m_store[path][attribute][ordinal] = std::move(one);
        }
        return ::grpc::Status::OK;
    }

    /** @brief What the handlers failed to do, which they answer INTERNAL on a gRPC thread; empty when nothing failed.
     */
    std::string failures() const
    {
        std::lock_guard<std::mutex> lock(m_failuresMutex);
        return m_failures;
    }

private:
    /** @brief Note a handler's failure for failures(), which the test's thread checks, and answer it INTERNAL. */
    ::grpc::Status _internal(const std::string& what)
    {
        std::lock_guard<std::mutex> lock(m_failuresMutex);
        m_failures += what + "\n";
        return ::grpc::Status(::grpc::StatusCode::INTERNAL, what);
    }

    void _count(const ::grpc::ServerContext& /*context*/)
    {
        ++m_calls;
    }

    mutable std::mutex m_mutex;
    std::vector<std::string> m_prims;
    std::map<std::string, std::map<std::string, std::map<int64_t, wire::ValueColumn>>> m_store;
    int64_t m_sealed = 1;
    std::atomic<int> m_calls{ 0 };
    std::atomic<int> m_writes{ 0 };
    mutable std::mutex m_failuresMutex;
    std::string m_failures;
};

/** @brief A PeerService served on a loopback port. */
struct PeerHost
{
    PeerHost()
    {
        int port = 0;
        ::grpc::ServerBuilder builder;
        builder.AddListeningPort("127.0.0.1:0", ::grpc::InsecureServerCredentials(), &port);
        builder.RegisterService(&service);
        grpcServer = builder.BuildAndStart();
        REQUIRE(grpcServer);
        address = "127.0.0.1:" + std::to_string(port);
    }

    ~PeerHost()
    {
        grpcServer->Shutdown();
        CHECK_MESSAGE(service.failures().empty(), service.failures());
    }

    /** @brief A stage-free RemoteContext of the peer's simulation, over a recording connection. */
    std::shared_ptr<remote::RemoteContext> join(std::shared_ptr<RecordingConnection>* recording = nullptr) const
    {
        auto connection =
            std::make_shared<RecordingConnection>(transport::GrpcConnection::create({ address }).getValue());
        if (recording)
        {
            *recording = connection;
        }
        remote::RemoteContextConfig config;
        config.connection = connection;
        config.simulationId = "sim";
        config.stageFree = true;
        auto made = remote::makeRemoteContext(config);
        REQUIRE_MESSAGE(made.hasValue(), (made ? std::string() : made.getError().message));
        return made.getValue();
    }

    PeerService service;
    std::unique_ptr<::grpc::Server> grpcServer;
    std::string address;
};

/** @brief The scripted table of a ScriptedService. */
interfaces::AttributeTable scriptedTable()
{
    interfaces::AttributeTable table;
    table.paths = { "/A", "/B" };
    table.columns.push_back({ "m", { array::Array(std::vector<double>{ 5.0 }), std::nullopt }, std::nullopt });
    table.time = 123;
    return table;
}

/** @brief A prim's row of one attribute in a reply: its wire encoding, element type, numbers or text. */
struct WireRow
{
    std::string encoding;
    array::Dtype dtype = array::Dtype::UInt8();
    std::vector<double> numbers;
    std::vector<std::string> text;
};

/** @brief The name of the field a value column's packed values travel in, such as `packed_float`. */
std::string encodingOf(const wire::ValueColumn& column)
{
    const auto* packed = column.GetDescriptor()->FindOneofByName("packed");
    REQUIRE(packed != nullptr);
    const auto* field = column.GetReflection()->GetOneofFieldDescriptor(column, packed);
    return field ? std::string(field->name()) : std::string();
}

/**
 * @brief Each prim's row of an attribute in a reply's sets, and how many sets the attribute's rows travel in.
 * @details A prim may appear once only.
 */
std::map<std::string, WireRow> wireRowsOf(const Reply& reply, const std::string& attribute, size_t* sets = nullptr)
{
    REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
    std::map<std::string, WireRow> rows;
    size_t count = 0;
    for (const auto& set : reply.response.result_sets())
    {
        if (set.attributes_size() < 2 || set.attributes(1) != attribute)
        {
            continue;
        }
        ++count;
        const auto paths = pathsOf(set.columns(0));
        const auto& column = set.columns(1);
        const auto encoding = encodingOf(column);
        // Arrays of different lengths decode one array per prim.
        auto values = protocol::decodeValues(column);
        if (!values)
        {
            auto ragged = protocol::decodeRows(column);
            REQUIRE_MESSAGE(ragged.hasValue(), (ragged ? std::string() : ragged.getError().message));
            values = interfaces::Values(interfaces::Values::ArrayList(ragged.getValue()));
        }
        const auto& storage = values.getValue().getStorage();
        for (size_t row = 0; row < paths.size(); ++row)
        {
            WireRow wireRow;
            wireRow.encoding = encoding;
            if (const auto* numbers = std::get_if<array::Array>(&storage))
            {
                wireRow.dtype = numbers->dtype();
                if (numbers->ndim() > 0 && numbers->shape()[0] == static_cast<int64_t>(paths.size()))
                {
                    wireRow.numbers = numbers->at(static_cast<int64_t>(row))
                                          .flatten()
                                          .toDtype(array::Dtype::Float64())
                                          .get<std::vector<double>>();
                }
            }
            else if (const auto* strings = std::get_if<interfaces::Values::StringList>(&storage))
            {
                wireRow.text = { (*strings)[row] };
            }
            else if (const auto* arrays = std::get_if<interfaces::Values::ArrayList>(&storage))
            {
                wireRow.dtype = (*arrays)[row].dtype();
                wireRow.numbers = (*arrays)[row].flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>();
            }
            CHECK_MESSAGE(rows.emplace(paths[row], std::move(wireRow)).second, paths[row]);
        }
    }
    if (sets)
    {
        *sets = count;
    }
    return rows;
}

/** @brief The scene of the row type reads: `inputs:angle` stored or declared in several types, and other mixes. */
constexpr const char* g_kRowTypesStage = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "X"
{
    int inputs:angle = 3
}
def Xform "F"
{
    double inputs:angle = 7
}
def Xform "G"
{
    double inputs:angle = 0.1
}
def Xform "F0"
{
    float inputs:angle = 2
}
def DistantLight "L"
{
}
def Xform "A1"
{
    float[] inputs:angle = [5]
}
def Xform "XS"
{
    int inputs:shaping:focus = 3
}
def SphereLight "SL" (prepend apiSchemas = ["ShapingAPI"])
{
}
def Xform "T"
{
    token size = "hey"
}
def Cube "C"
{
}
def Xform "P1"
{
    float[] points = [1, 2]
}
def Xform "P2"
{
    float[] points = [3]
}
def Xform "DR" (prepend apiSchemas = ["PhysicsDriveAPI:a:b"])
{
}
def Xform "I"
{
    int drive:a:b:physics:stiffness = 4
}
def Xform "Z"
{
}
def Xform "Z2"
{
}
)usda";

/** @brief A host over g_kRowTypesStage, with prims defined on the populated stage, stepped once. */
struct RowTypesHost
{
    RowTypesHost() : host(optionsOf())
    {
        // Defined on the populated stage, so they store no schema attribute: a light's angle is its fallback.
        REQUIRE(host.context->definePrim(std::string("/D"), "DistantLight"));
        REQUIRE(host.context->definePrim(std::string("/RT"), "RenderVar"));
        REQUIRE(host.context->definePrim(std::string("/RV"), "RenderVar"));
        REQUIRE(host.context->createPrimAttribute(std::string("/RT"), "sourceName", "token"));
        interfaces::Values hello(interfaces::Values::StringList{ "hello" });
        hello.setTypeName("token");
        REQUIRE(host.context->write(std::string("/RT"), "sourceName", hello));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        // The writes before the first start take ordinals of their own, so time zero is later than in g_kNativeMapping.
        const auto mapping = interfaces::details::progression::readTimeMapping(*host.context);
        REQUIRE(mapping.hasValue());
        end = *mapping.getValue().getStepEnd(20'000'000);
    }

    static HostOptions optionsOf()
    {
        HostOptions options;
        options.stage = g_kRowTypesStage;
        return options;
    }

    /** @brief A plain read of an attribute of some prims, at the end ordinal or untimed, of a history mode. */
    Reply read(const std::vector<std::string>& paths,
               const std::string& attribute,
               bool atEnd,
               wire::History history = wire::LATEST,
               bool rows = false) const
    {
        auto request = readOf({ "usd-path", attribute }, interfaces::Query(paths));
        request.mutable_read()->set_history(history);
        if (atEnd)
        {
            request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
        }
        return send(host, request, rows);
    }

    Host host;
    int64_t end = 0;
};

} // namespace

TEST_SUITE("isaacsim.context.remote.host_context_server")
{
    TEST_CASE("A server refuses a context over another stage before any listener starts")
    {
        Host first;
        const int64_t otherStage = ovstage::importStageFromString(g_kStage);
        REQUIRE(otherStage >= 0);
        {
            auto other = std::make_shared<runtime::Simulation>(otherStage, 60s, 15s);
            auto otherContext = local::makeLocalContext(otherStage, isaacsim::context::usd::Backend::eOvStage).getValue();
            auto listener = transport::GrpcListener::create({}).getValue();
            server::SimulationServerConfig config;
            config.simulationId = "sim";
            config.listeners = { listener };
            // Crossed: each simulation with the other's context.
            for (const auto& [simulation, context] :
                 { std::make_pair(first.simulation, std::static_pointer_cast<interfaces::IData>(otherContext)),
                   std::make_pair(other, std::static_pointer_cast<interfaces::IData>(first.context)) })
            {
                const auto started = server::SimulationServer::start(simulation, context, config);
                REQUIRE_FALSE(started.hasValue());
                CHECK_EQ(started.getError().code, StatusCode::eInvalidArgument);
            }
            // The listener never started: a listener serves one server once, and it can still serve this one.
            auto matched = server::SimulationServer::start(other, otherContext, config);
            REQUIRE(matched.hasValue());
            matched.getValue()->shutdown();
        }
        ovstage::closeStage(otherStage);
    }

    TEST_CASE("An opted-in rows read equals the context's own table read on the same host")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const std::vector<std::string> attributes{ "mass", "velocity", "ids" };
        interfaces::Query having(std::vector<std::string>{ "/World/Box", "/World/Crate", "/World/Empty" });
        having.has("mass");
        const std::vector<std::pair<std::string, interfaces::Query>> selections{
            { "path list", interfaces::Query(std::vector<std::string>{ "/World/Crate", "/World/Empty", "/World/Box" }) },
            { "predicate", having },
        };
        for (const auto& [name, selection] : selections)
        {
            CAPTURE(name);
            std::vector<std::string> select{ "usd-path" };
            select.insert(select.end(), attributes.begin(), attributes.end());
            const auto reply = send(host, readOf(select, selection));
            CHECK_EQ(reply.trailer(protocol::g_kHostContextMetadata), std::optional<std::string>("rows"));
            const auto direct = host.context->readAttributes(selection, attributes);
            REQUIRE(direct.hasValue());
            checkSameTable(tableOf(reply, attributes), direct.getValue());
            // The same read without the opt-in is a keyless reply, without any of the new trailers.
            const auto keyless = send(host, readOf(select, selection), false);
            CHECK_FALSE(keyless.trailer(protocol::g_kHostContextMetadata));
            CHECK_FALSE(keyless.trailer(protocol::g_kTableTimeMetadata));
        }
        // At an explicit end, the table of the end of that time step.
        const auto mapping = host.mapping(g_kNativeMapping);
        const interfaces::Query boxes(std::vector<std::string>{ "/World/Box", "/World/Crate" });
        auto atEnd = readOf({ "mass", "ids" }, boxes);
        atEnd.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(*mapping.getStepEnd(20'000'000));
        const auto reply = send(host, atEnd);
        const auto direct = host.context->readAttributes(boxes, { "mass", "ids" }, 20'000'000);
        REQUIRE(direct.hasValue());
        checkSameTable(tableOf(reply, { "mass", "ids" }), direct.getValue());
    }

    TEST_CASE("A rows read that names an attribute or a prim twice is the context's refusal, where a keyless read is not")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        const interfaces::Query twice(std::vector<std::string>{ "/World/Box", "/World/Box" });
        for (const auto& request : { readOf({ "mass", "mass" }, box), readOf({ "mass" }, twice) })
        {
            const auto reply = send(host, request);
            CHECK_EQ(reply.status.error_code(), ::grpc::StatusCode::INVALID_ARGUMENT);
            CHECK_EQ(reply.trailer(protocol::g_kHostContextMetadata), std::optional<std::string>("rows"));
            CHECK(send(host, request, false).status.ok());
        }
        CHECK_FALSE(host.context->readAttributes(box, { "mass", "mass" }).hasValue());
    }

    TEST_CASE("An opted-in read under the server's scope is admitted by the context of the expected run")
    {
        HostOptions options;
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        const auto served = host.simulation->servedRun();
        const auto reply = send(host, readOf({ "mass" }, box));
        REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
        CHECK_EQ(host.hooked->expectedBefore, std::optional<const void*>(served.get()));
        CHECK(host.hooked->admitted);
    }

    TEST_CASE("A run replaced between the server's check and the context's route refuses the read, applying nothing")
    {
        HostOptions options;
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        // The barrier: after the server checked the run, before the context routes the read.
        host.hooked->before = [&host] { host.replace(); };
        const auto reply = send(host, readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" })));
        checkRetired(reply);
        CHECK_FALSE(host.hooked->admitted);
        // Every later read is refused before the context's call, keyless ones without the acknowledgment.
        host.hooked->before = nullptr;
        checkRetired(send(host, readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" }))));
        checkRetired(
            send(host, readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" })), false), false);
        CHECK_FALSE(host.hooked->admitted);
    }

    TEST_CASE("A keyless read whose run is replaced between the server's check and the context's route is refused")
    {
        HostOptions options;
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto request = readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" }));
        const auto served = host.simulation->servedRun();
        REQUIRE(send(host, request, false).status.ok());
        CHECK_EQ(host.hooked->expectedBefore, std::optional<const void*>(served.get()));
        CHECK(host.hooked->admitted);
        // The barrier: after the server checked the run, before the context routes the read.
        host.hooked->before = [&host] { host.replace(); };
        checkRetired(send(host, request, false), false);
        CHECK_FALSE(host.hooked->admitted);
    }

    TEST_CASE("A context finalized again over another stage after the server's check refuses the read, applying nothing")
    {
        HostOptions options;
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto request = readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" }));
        // The barrier: after the server checked the run, before the context routes the read. The new stage has the
        // same prims, so a read routed to it would succeed.
        host.hooked->before = [&host]
        {
            CHECK(host.context->close());
            CHECK(host.context->create(interfaces::SerializedUsd{ g_kStage, std::nullopt }));
            CHECK(host.context->finalize());
            CHECK_NE(host.context->getStageId(), host.stageId);
        };
        checkRetired(send(host, request));
        CHECK_FALSE(host.hooked->admitted);
        // The context no longer serves the run: later reads are refused before its call, keyless ones too.
        host.hooked->before = nullptr;
        checkRetired(send(host, request));
        checkRetired(send(host, request, false), false);
        CHECK_FALSE(host.hooked->admitted);
    }

    TEST_CASE("Calls over other contexts nested in an opted-in read are served under its budget, and leave it to admit")
    {
        HostOptions options;
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        // Another context over the served stage, and one over a stage without a simulation.
        auto second = local::makeLocalContext(host.stageId, isaacsim::context::usd::Backend::eOvStage).getValue();
        const int64_t otherStage = ovstage::importStageFromString(g_kStage);
        REQUIRE(otherStage >= 0);
        auto other = local::makeLocalContext(otherStage, isaacsim::context::usd::Backend::eOvStage).getValue();
        bool nestedServed = false;
        bool budgetKept = false;
        host.hooked->before = [&]
        {
            nestedServed = second->readAttributes(box, { "mass" }).hasValue() &&
                           other->readAttributes(box, { "mass" }).hasValue() && other->read(box, "mass").hasValue();
            const auto* scope = calls::currentCallScope();
            budgetKept = scope && scope->target && scope->deadline;
        };
        const auto reply = send(host, readOf({ "mass" }, box));
        REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
        CHECK(nestedServed);
        CHECK(budgetKept);
        CHECK(host.hooked->admitted);
        other.reset();
        second.reset();
        ovstage::closeStage(otherStage);
    }

    TEST_CASE("An opted-in read of prims that store an attribute with different types equals the context's own table")
    {
        // Scalars, tuples, tuple arrays and arrays of int, float and double, another type on each prim, and a column
        // of one type.
        static constexpr const char* s_kMixed = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    double s = 4
    float3 t = (1, 2, 3)
    float3[] v = [(1, 2, 3), (4, 5, 6)]
    float[] r = [1.5, 2.5]
    int2 p = (1, 2)
    float u = 1
}

def Xform "B"
{
    int s = 2
    double3 t = (4, 5, 6)
    double3[] v = [(7, 8, 9)]
    int[] r = [7, 8, 9]
    float2 p = (3.5, 4.5)
    float u = 2
}

def Xform "C"
{
    float s = 0.5
    int3 t = (7, 8, 9)
    float3[] v = [(10, 11, 12)]
    double[] r = [9.25]
    double2 p = (5, 6)
    float u = 3
}
)usda";
        HostOptions options;
        options.stage = s_kMixed;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const std::vector<std::string> attributes{ "s", "t", "v", "r", "p", "u" };
        for (const auto& paths : { std::vector<std::string>{ "/A", "/B", "/C" }, std::vector<std::string>{ "/C", "/B" } })
        {
            CAPTURE(paths.front());
            const interfaces::Query selection(paths);
            const auto direct = host.context->readAttributes(selection, attributes);
            REQUIRE_MESSAGE(direct.hasValue(), (direct ? std::string() : direct.getError().message));
            std::vector<std::string> select{ "usd-path" };
            select.insert(select.end(), attributes.begin(), attributes.end());
            const auto reply = send(host, readOf(select, selection));
            checkSameTable(tableOf(reply, attributes), direct.getValue());
            // Each row is the prim's own value.
            for (size_t column = 0; column < attributes.size(); ++column)
            {
                for (size_t row = 0; row < paths.size(); ++row)
                {
                    CAPTURE(attributes[column]);
                    CAPTURE(paths[row]);
                    const auto alone = host.context->read(interfaces::Query(paths[row]), attributes[column]);
                    REQUIRE(alone.hasValue());
                    const auto& stored = *direct.getValue().columns[column].rows[row];
                    CHECK(sameRow(stored, std::get<array::Array>(alone.getValue().getStorage()).at(0)));
                }
            }
        }
    }

    TEST_CASE("An opted-in read of a column that physics serves in another type than the stage's equals the context's")
    {
        static constexpr const char* s_kStored = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    double hooked = 8
    double weight = 5
}
)usda";
        const HookedEngine engine;
        HostOptions options;
        options.stage = s_kStored;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        // Physics serves "hooked" as three float32, not the stage's double; "weight" comes from the stage.
        const interfaces::Query a(std::vector<std::string>{ "/A" });
        const std::vector<std::string> attributes{ "hooked", "weight" };
        const auto direct = host.context->readAttributes(a, attributes);
        REQUIRE_MESSAGE(direct.hasValue(), (direct ? std::string() : direct.getError().message));
        REQUIRE(direct.getValue().columns[0].rows[0].has_value());
        CHECK_EQ(direct.getValue().columns[0].rows[0]->size(), 3u);
        const auto reply = send(host, readOf({ "usd-path", "hooked", "weight" }, a));
        checkSameTable(tableOf(reply, attributes), direct.getValue());
    }

    TEST_CASE("An opted-in read of prims that store different types gives an unauthored row its schema's own type")
    {
        // "/X" stores the light schema's float "inputs:angle" as an int, and "/L" stores the float.
        static constexpr const char* s_kAngles = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "X"
{
    int inputs:angle = 3
}

def DistantLight "L"
{
}
)usda";
        HostOptions options;
        options.stage = s_kAngles;
        Host host(options);
        // A light defined on the populated stage stores no "inputs:angle", so its row is the schema fallback.
        REQUIRE(host.context->definePrim(std::string("/D"), "DistantLight"));
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const interfaces::Query selection(std::vector<std::string>{ "/X", "/L", "/D" });
        const auto direct = host.context->readAttributes(selection, { "inputs:angle" });
        REQUIRE_MESSAGE(direct.hasValue(), (direct ? std::string() : direct.getError().message));
        const auto reply = send(host, readOf({ "usd-path", "inputs:angle" }, selection));
        const auto table = tableOf(reply, { "inputs:angle" });
        checkSameTable(table, direct.getValue());
        const auto& light = table.columns[0].rows[2];
        REQUIRE(light.has_value());
        CHECK_EQ(light->dtype(), array::Dtype::Float32());
        CHECK_EQ(light->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ static_cast<double>(0.53f) });
    }

    TEST_CASE("An opted-in read of `uint64` columns while the host is idle serves their numbers, as a keyless one does")
    {
        // A frame id of the sensor outputs, which readOutputFrames() reads, and a USD string, which the stage stores as
        // a dictionary id in the `uint64` layout.
        static constexpr const char* s_kNumbered = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    uint64 sensor:frame:frameId = 9007199254740993
    uint64[] ids = [1, 18446744073709551615]
    string label = "hi"
    double weight = 5
}
)usda";
        HostOptions options;
        options.stage = s_kNumbered;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const interfaces::Query a(std::vector<std::string>{ "/A" });
        const std::vector<std::string> attributes{ "weight", "sensor:frame:frameId", "ids", "label" };
        const auto direct = host.context->readAttributes(a, attributes);
        REQUIRE_MESSAGE(direct.hasValue(), (direct ? std::string() : direct.getError().message));
        const std::vector<std::vector<uint64_t>> numbers{ { 9007199254740993ull }, { 1ull, 18446744073709551615ull } };
        for (size_t column = 1; column <= numbers.size(); ++column)
        {
            CAPTURE(attributes[column]);
            const auto& row = direct.getValue().columns[column].rows[0];
            REQUIRE(row.has_value());
            CHECK_EQ(row->dtype(), array::Dtype::UInt64());
            CHECK_EQ(row->flatten().get<std::vector<uint64_t>>(), numbers[column - 1]);
        }
        std::vector<std::string> select{ "usd-path" };
        select.insert(select.end(), attributes.begin(), attributes.end());
        const auto reply = send(host, readOf(select, a));
        CHECK_EQ(reply.trailer(protocol::g_kHostContextMetadata), std::optional<std::string>("rows"));
        const auto table = tableOf(reply, attributes);
        checkSameTable(table, direct.getValue());
        Client optedIn(host.address, true);
        checkSameTable(tableOf(optedIn.data->readAttributes(a, attributes)), direct.getValue());
        // A keyless read serves the published state: the same numbers in every column, and no type name for the
        // `uint64` layout. The opted-in table names the type the host's context declares, `double` for the weight.
        Client keyless(host.address, false);
        const auto published = keyless.data->readAttributes(a, attributes);
        REQUIRE_MESSAGE(published.hasValue(), (published ? std::string() : published.getError().message));
        for (size_t column = 0; column < attributes.size(); ++column)
        {
            CAPTURE(attributes[column]);
            const auto& expected = published.getValue().columns[column];
            CHECK_EQ(table.columns[column].typeName, direct.getValue().columns[column].typeName);
            CHECK_EQ(direct.getValue().columns[column].typeName.has_value(), column == 0);
            REQUIRE(expected.rows[0].has_value());
            const auto& actual = *table.columns[column].rows[0];
            CHECK_MESSAGE(
                sameRow(actual, *expected.rows[0]), actual.toString() << " != " << expected.rows[0]->toString());
        }
        // A read() gives the string the same number, with or without the opt-in.
        for (const auto* client : { &optedIn, &keyless })
        {
            const auto label = client->data->read(a, "label");
            REQUIRE_MESSAGE(label.hasValue(), (label ? std::string() : label.getError().message));
            CHECK_EQ(std::get<array::Array>(label.getValue().getStorage()).flatten().get<std::vector<uint64_t>>(),
                     table.columns[3].rows[0]->flatten().get<std::vector<uint64_t>>());
        }
    }

    TEST_CASE("An opted-in read without attributes lists the selected prims, as a keyless one does")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        interfaces::Query holding(std::vector<std::string>{ "/World/Box", "/World/Crate", "/World/Empty" });
        holding.has("mass");
        for (const auto& selection :
             { interfaces::Query(std::vector<std::string>{ "/World/Crate", "/World/Empty", "/World/Box" }), holding })
        {
            const auto reply = send(host, readOf({ "usd-path" }, selection));
            const auto table = tableOf(reply, {});
            CHECK_EQ(reply.trailer(protocol::g_kHostContextMetadata), std::optional<std::string>("rows"));
            const auto keyless = send(host, readOf({ "usd-path" }, selection), false);
            REQUIRE_MESSAGE(keyless.status.ok(), keyless.status.error_message());
            REQUIRE(keyless.response.result_sets_size() >= 1);
            CHECK_EQ(table.paths, pathsOf(keyless.response.result_sets(0).columns(0)));
            const auto direct = host.context->readAttributes(selection, {});
            REQUIRE_MESSAGE(direct.hasValue(), (direct ? std::string() : direct.getError().message));
            CHECK_EQ(table.paths, direct.getValue().paths);
        }
    }

    TEST_CASE("A keyless read leaves out what the context refuses as unpublished, at a time and timestamped too")
    {
        Host host;
        const std::string generated = "xform:local:translation";
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        // The reply serves the attribute where the context's own read does, and leaves it out, saying why, where the
        // context refuses it as unpublished; `mass`, a published attribute, keeps its cells either way.
        const auto check =
            [&](const std::string& form, wire::ReadWorldStateRequest request, std::optional<interfaces::Timestamp> time)
        {
            CAPTURE(form);
            const bool timestamped = request.read().history() == wire::LATEST_TIMESTAMPED;
            std::optional<interfaces::Status> refusal;
            if (timestamped)
            {
                auto direct = host.context->readWithTimestamps(box, generated, time);
                refusal = direct ? std::nullopt : std::optional(direct.getError());
            }
            else
            {
                auto direct = host.context->read(box, generated, time);
                refusal = direct ? std::nullopt : std::optional(direct.getError());
            }
            const bool served = !refusal;
            const auto reply = send(host, request, false);
            REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
            std::set<std::string> attributes;
            for (const auto& set : reply.response.result_sets())
            {
                attributes.insert(set.attributes().begin(), set.attributes().end());
            }
            CHECK_EQ(attributes.count(generated), served ? 1u : 0u);
            CHECK_EQ(attributes.count("mass"), 1u);
            if (served)
            {
                CHECK_FALSE(reply.trailer(protocol::g_kStatusDetailsMetadata).has_value());
            }
            else
            {
                REQUIRE_EQ(refusal->details.count("unpublished"), 1u);
                CHECK_EQ(reply.trailer(protocol::g_kStatusDetailsMetadata), std::optional<std::string>("unpublished"));
            }
            return served;
        };
        const auto untimed = readOf({ generated, "mass" }, box);
        auto stamped = untimed;
        stamped.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
        SUBCASE("before the first start: the live stage serves it")
        {
            CHECK(check("untimed", untimed, std::nullopt));
            check("timestamped", stamped, std::nullopt);
        }
        SUBCASE("paused: at a time and timestamped, the published state does not hold it")
        {
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            const auto mapping = host.mapping(g_kNativeMapping);
            CHECK(check("untimed", untimed, std::nullopt));
            auto atEnd = untimed;
            atEnd.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(*mapping.getStepEnd(20'000'000));
            CHECK_FALSE(check("at an end ordinal", atEnd, 20'000'000));
            auto stampedAtEnd = stamped;
            stampedAtEnd.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(
                *mapping.getStepEnd(20'000'000));
            CHECK_FALSE(check("timestamped at an end ordinal", stampedAtEnd, 20'000'000));
            check("timestamped", stamped, std::nullopt);
        }
    }

    TEST_CASE("A keyless path-list read keeps the rows of every prim that gives a value, at any prim count")
    {
        // A keyless reply's rows of an attribute, by prim, and the row values as doubles.
        const auto rowsOf = [](const Reply& reply, const std::string& attribute)
        {
            std::map<std::string, std::vector<double>> rows;
            for (const auto& set : reply.response.result_sets())
            {
                if (set.attributes_size() != 2 || set.attributes(1) != attribute)
                {
                    continue;
                }
                const auto paths = pathsOf(set.columns(0));
                const auto values = protocol::decodeValues(set.columns(1));
                REQUIRE(values.hasValue());
                const auto& numbers = std::get<array::Array>(values.getValue().getStorage());
                const auto flat = numbers.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>();
                const size_t width = paths.empty() ? 0 : flat.size() / paths.size();
                for (size_t row = 0; row < paths.size(); ++row)
                {
                    rows[paths[row]] = std::vector<double>(flat.begin() + static_cast<std::ptrdiff_t>(row * width),
                                                           flat.begin() + static_cast<std::ptrdiff_t>((row + 1) * width));
                }
            }
            return rows;
        };
        SUBCASE("stage data beside one prim whose engine data the published state does not hold")
        {
            // Every /P<i> stores "hooked", stage data published at each step; /Body does not, so physics serves it
            // there, and a read at an end ordinal refuses it as unpublished. A list of both is engine data as a whole.
            const HookedEngine engine;
            for (const size_t count : { size_t{ 1024 }, size_t{ 1025 } })
            {
                CAPTURE(count);
                std::string stage = ISAACSIM_TEST_STAGE_HEADER;
                std::vector<std::string> paths;
                for (size_t index = 0; index + 1 < count; ++index)
                {
                    stage += "def Xform \"P" + std::to_string(index) + "\"\n{\n    float3 hooked = (2, 2, 2)\n}\n";
                    paths.push_back("/P" + std::to_string(index));
                }
                stage += "def Xform \"Body\"\n{\n}\n";
                paths.push_back("/Body");
                HostOptions options;
                options.stage = stage.c_str();
                options.hooked = true;
                Host host(options);
                REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
                const auto end = *host.mapping(g_kNativeMapping).getStepEnd(20'000'000);
                // Host code refuses the list, and /Body alone, as unpublished, and reads /P0 alone.
                const auto direct = host.context->read(interfaces::Query(paths), "hooked", 20'000'000);
                REQUIRE_FALSE(direct.hasValue());
                CHECK_EQ(direct.getError().details.count("unpublished"), 1u);
                CHECK_FALSE(host.context->read(interfaces::Query(std::string("/Body")), "hooked", 20'000'000));
                REQUIRE(host.context->read(interfaces::Query(std::string("/P0")), "hooked", 20'000'000));

                auto request = readOf({ "usd-path", "hooked" }, interfaces::Query(paths));
                request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
                int reads = 0;
                host.hooked->before = [&] { ++reads; };
                const auto reply = send(host, request, false);
                host.hooked->before = nullptr;
                REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
                CHECK_EQ(reply.trailer(protocol::g_kStatusDetailsMetadata), std::optional<std::string>("unpublished"));
                // usd-path; then the whole list, a read of no prims, the HAS listing, the listed prims and /Body.
                CHECK_LE(reads, 6);
                const auto rows = rowsOf(reply, "hooked");
                CHECK_EQ(rows.size(), count - 1);
                CHECK_EQ(rows.count("/Body"), 0u);
                CHECK_EQ(rows.count("/P" + std::to_string(count - 2)), 1u);
                CHECK_EQ(rows.at("/P0"), std::vector<double>{ 2, 2, 2 });
                // A remote context refuses the list as host code does, before and after the fix.
                const Client client(host.address, false);
                const auto remote = client.data->read(interfaces::Query(paths), "hooked", 20'000'000);
                REQUIRE_FALSE(remote.hasValue());
                CHECK_EQ(remote.getError().code, direct.getError().code);
            }
        }
        SUBCASE("engine data of many prims, beside one prim's stage data, in a bounded number of reads")
        {
            // Prims the engine serves "hooked" on, which a read at the latest end ordinal refuses, and /H, which
            // stores it; also with the HAS listing refused at that end, as a context can refuse it at a past one.
            const HookedEngine engine;
            for (const size_t count : { size_t{ 1025 }, size_t{ 8193 } })
            {
                std::string stage = ISAACSIM_TEST_STAGE_HEADER;
                std::vector<std::string> paths;
                for (size_t index = 0; index < count; ++index)
                {
                    stage += "def Xform \"B" + std::to_string(index) + "\"\n{\n}\n";
                    paths.push_back("/B" + std::to_string(index));
                }
                stage += "def Xform \"H\"\n{\n    float3 hooked = (4, 4, 4)\n}\n";
                paths.insert(paths.begin() + 500, "/H");
                HostOptions options;
                options.stage = stage.c_str();
                options.hooked = true;
                Host host(options);
                REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
                const auto end = *host.mapping(g_kNativeMapping).getStepEnd(20'000'000);
                REQUIRE_FALSE(host.context->read(interfaces::Query(std::string("/B0")), "hooked", 20'000'000));
                int depth = 0;
                while ((size_t{ 1 } << depth) < paths.size())
                {
                    ++depth;
                }
                for (const bool refused : { false, true })
                {
                    CAPTURE(count);
                    CAPTURE(refused);
                    host.hooked->refuseHas = refused;
                    int reads = 0;
                    host.hooked->before = [&] { ++reads; };
                    auto request = readOf({ "usd-path", "hooked" }, interfaces::Query(paths));
                    request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
                    const auto reply = send(host, request, false);
                    host.hooked->before = nullptr;
                    host.hooked->refuseHas = false;
                    REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
                    CHECK_EQ(
                        reply.trailer(protocol::g_kStatusDetailsMetadata), std::optional<std::string>("unpublished"));
                    const auto rows = rowsOf(reply, "hooked");
                    if (!refused)
                    {
                        // usd-path; the whole list, the HAS listing, /H, and the unlisted prims' types.
                        CHECK_LE(reads, 6);
                        CHECK_EQ(rows.size(), 1u);
                        REQUIRE_EQ(rows.count("/H"), 1u);
                        CHECK_EQ(rows.at("/H"), std::vector<double>{ 4, 4, 4 });
                    }
                    else
                    {
                        // usd-path, the whole list and the refused listing; then at most 2 * 8 parts a level.
                        CHECK_LE(reads, 3 + 2 * 8 * depth);
                        CHECK_LE(rows.size(), 1u);
                    }
                }
            }
        }
        SUBCASE(
            "a typeless prim's stage data, which a HAS listing does not name, beside a prim whose engine data the "
            "published state does not hold")
        {
            const HookedEngine engine;
            HostOptions options;
            options.stage = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "P1"
{
    float3 hooked = (2, 2, 2)
}
def "Plain"
{
    float3 hooked = (3, 3, 3)
}
def Xform "Body"
{
}
)usda";
            options.hooked = true;
            Host host(options);
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            const auto end = *host.mapping(g_kNativeMapping).getStepEnd(20'000'000);
            const std::vector<std::string> paths{ "/Plain", "/P1", "/Body" };
            // Host code refuses the list as unpublished, and reads the typeless prim alone.
            const auto direct = host.context->read(interfaces::Query(paths), "hooked", 20'000'000);
            REQUIRE_FALSE(direct.hasValue());
            CHECK_EQ(direct.getError().details.count("unpublished"), 1u);
            REQUIRE(host.context->read(interfaces::Query(std::string("/Plain")), "hooked", 20'000'000));
            int reads = 0;
            host.hooked->before = [&] { ++reads; };
            auto request = readOf({ "usd-path", "hooked" }, interfaces::Query(paths));
            request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
            const auto reply = send(host, request, false);
            host.hooked->before = nullptr;
            REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
            CHECK_EQ(reply.trailer(protocol::g_kStatusDetailsMetadata), std::optional<std::string>("unpublished"));
            const auto rows = rowsOf(reply, "hooked");
            CHECK_EQ(rows.size(), 2u);
            REQUIRE_EQ(rows.count("/Plain"), 1u);
            CHECK_EQ(rows.at("/Plain"), std::vector<double>{ 3, 3, 3 });
            CHECK_EQ(rows.count("/P1"), 1u);
            // usd-path; then the whole list, a read of no prims, the HAS listing, the listed /P1, the unlisted prims'
            // types, the typeless /Plain.
            CHECK_LE(reads, 9);
            // The rows keep the list's order, though the HAS-listed prim was read first.
            for (const auto& set : reply.response.result_sets())
            {
                if (set.attributes_size() == 2 && set.attributes(1) == "hooked")
                {
                    CHECK_EQ(pathsOf(set.columns(0)), std::vector<std::string>{ "/Plain", "/P1" });
                }
            }
        }
        SUBCASE("the pseudo-root's stage metadata beside a missing prim or a prim without it")
        {
            Host host;
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            const auto end = *host.mapping(g_kNativeMapping).getStepEnd(20'000'000);
            const std::string meters = "usd-metadata:metersPerUnit";
            const std::vector<std::string> withMissing{ "/", "/Missing" };
            const std::vector<std::string> withWorld{ "/", "/World" };
            for (const auto& paths : { withMissing, withWorld })
            {
                for (const bool atEnd : { false, true })
                {
                    CAPTURE(paths.back());
                    CAPTURE(atEnd);
                    auto request = readOf({ "usd-path", meters }, interfaces::Query(paths));
                    if (atEnd)
                    {
                        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
                    }
                    const auto reply = send(host, request, false);
                    REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
                    const auto rows = rowsOf(reply, meters);
                    CHECK_EQ(rows.size(), 1u);
                    CHECK_EQ(rows.count("/"), 1u);
                    if (rows.count("/"))
                    {
                        CHECK_EQ(rows.at("/"), std::vector<double>{ 1.0 });
                    }
                }
            }
            // Selecting only paths lists the pseudo-root, without a time; at a time the context holds no path of it.
            const auto listed = send(host, readOf({ "usd-path" }, interfaces::Query(withMissing)), false);
            REQUIRE_MESSAGE(listed.status.ok(), listed.status.error_message());
            REQUIRE_EQ(listed.response.result_sets_size(), 1);
            CHECK_EQ(pathsOf(listed.response.result_sets(0).columns(0)), std::vector<std::string>{ "/" });
            // A remote context's table of the root and /World gives the root's row; its read of the root and a missing
            // prim fails as host code's does.
            const Client client(host.address, false);
            const auto table = client.data->readAttributes(interfaces::Query(withWorld), { meters }, 20'000'000);
            REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
            REQUIRE(table.getValue().columns[0].rows[0].has_value());
            CHECK_FALSE(table.getValue().columns[0].rows[1].has_value());
            CHECK_FALSE(client.data->read(interfaces::Query(withMissing), meters, 20'000'000).hasValue());
            CHECK_FALSE(host.context->read(interfaces::Query(withMissing), meters).hasValue());
        }
    }

    TEST_CASE("A keyless path-list read that fails as a whole recovers in as few context reads as develop's")
    {
        // 1025 prims, the even ones with "mass".
        std::string stage = ISAACSIM_TEST_STAGE_HEADER;
        std::vector<std::string> paths;
        std::vector<std::string> holding;
        for (size_t index = 0; index < 1025; ++index)
        {
            const auto name = "P" + std::to_string(index);
            stage += "def Xform \"" + name + "\"\n{\n" + (index % 2 ? std::string() : "    float mass = 1\n") + "}\n";
            paths.push_back("/" + name);
            if (index % 2 == 0)
            {
                holding.push_back("/" + name);
            }
        }
        HostOptions options;
        options.stage = stage.c_str();
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto end = *host.mapping(g_kNativeMapping).getStepEnd(20'000'000);
        int payload = 0;
        int probes = 0;
        host.hooked->before = [&] { ++payload; };
        host.hooked->beforeProbe = [&] { ++probes; };
        // A read's context reads of the request's prims and of no prims, and the prims of its rows of an attribute.
        const auto read =
            [&](const std::vector<std::string>& selected, const std::string& attribute, std::optional<int64_t> ordinal)
        {
            auto request = readOf({ "usd-path", attribute }, interfaces::Query(selected));
            if (ordinal)
            {
                request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(*ordinal);
            }
            payload = 0;
            probes = 0;
            const auto reply = send(host, request, false);
            REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
            std::vector<std::string> rows;
            for (const auto& set : reply.response.result_sets())
            {
                if (set.attributes_size() == 2 && set.attributes(1) == attribute)
                {
                    const auto listed = pathsOf(set.columns(0));
                    rows.insert(rows.end(), listed.begin(), listed.end());
                }
            }
            return std::make_tuple(rows, payload, probes, reply.trailer(protocol::g_kStatusDetailsMetadata));
        };
        auto withMissing = paths;
        withMissing.push_back("/Missing");
        // Each read below also lists the prims without the attribute by their paths, in two reads.
        SUBCASE("an attribute some prims lack, beside a missing prim: develop's 8 reads")
        {
            // The whole read, the existing prims (a read of their paths and a HAS listing), their read, the HAS
            // listing of the attribute, and the read of the prims it lists.
            const auto [rows, reads, none, reasons] = read(withMissing, "mass", std::nullopt);
            CHECK_EQ(rows, holding);
            CHECK_LE(reads, 8);
            CHECK_FALSE(reasons);
        }
        SUBCASE("an attribute no prim has, beside a missing prim: develop's 7 reads")
        {
            const auto [rows, reads, none, reasons] = read(withMissing, "nothing", std::nullopt);
            CHECK(rows.empty());
            CHECK_LE(reads, 7);
        }
        SUBCASE("an attribute refused by its name at an end: develop's 2 reads, and one of no prims")
        {
            const auto control = std::get<2>(read(holding, "mass", end));
            const auto [rows, reads, none, reasons] = read(paths, "xform:local:translation", end);
            CHECK(rows.empty());
            CHECK_EQ(reads, 2);
            CHECK_LE(none, control + 1);
            CHECK_EQ(reasons, std::optional<std::string>("unpublished"));
        }
    }

    TEST_CASE("A keyless read of prims that lack an attribute beside prims that show its schema fallback serves those")
    {
        static constexpr const char* s_kCubes = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "X"
{
}
def Cube "C1"
{
}
def Cube "C2"
{
}
)usda";
        HostOptions options;
        options.stage = s_kCubes;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto end = *host.mapping(g_kNativeMapping).getStepEnd(20'000'000);
        for (const bool atEnd : { false, true })
        {
            CAPTURE(atEnd);
            auto request =
                readOf({ "usd-path", "size" }, interfaces::Query(std::vector<std::string>{ "/C1", "/X", "/C2" }));
            if (atEnd)
            {
                request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
            }
            const auto reply = send(host, request, false);
            REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
            std::vector<std::string> rows;
            for (const auto& set : reply.response.result_sets())
            {
                if (set.attributes_size() == 2 && set.attributes(1) == "size")
                {
                    const auto listed = pathsOf(set.columns(0));
                    rows.insert(rows.end(), listed.begin(), listed.end());
                    const auto values = protocol::decodeValues(set.columns(1));
                    REQUIRE(values.hasValue());
                    CHECK_EQ(std::get<array::Array>(values.getValue().getStorage())
                                 .toDtype(array::Dtype::Float64())
                                 .flatten()
                                 .get<std::vector<double>>(),
                             std::vector<double>(listed.size(), 2.0));
                }
            }
            CHECK_EQ(rows, std::vector<std::string>{ "/C1", "/C2" });
        }
    }

    TEST_CASE("A plain read of prims whose rows have different types serves each row in its own type and encoding")
    {
        RowTypesHost served;
        const std::string angle = "inputs:angle";
        const auto light = static_cast<double>(0.53f);
        struct Expected
        {
            std::string encoding;
            array::Dtype dtype;
            double number;
        };
        const Expected intX{ "packed_int", array::Dtype::Int32(), 3 };
        const Expected floatL{ "packed_float", array::Dtype::Float32(), light };
        const Expected doubleF{ "packed_double", array::Dtype::Float64(), 7 };
        const std::vector<std::pair<std::vector<std::string>, std::map<std::string, Expected>>> cases{
            { { "/X", "/L" }, { { "/X", intX }, { "/L", floatL } } },
            { { "/L", "/X" }, { { "/X", intX }, { "/L", floatL } } },
            { { "/X", "/L", "/Z", "/Z2" }, { { "/X", intX }, { "/L", floatL } } },
            { { "/X", "/D" }, { { "/X", intX }, { "/D", floatL } } },
            { { "/X", "/F", "/L" }, { { "/X", intX }, { "/F", doubleF }, { "/L", floatL } } },
            { { "/X", "/L", "/F" }, { { "/X", intX }, { "/F", doubleF }, { "/L", floatL } } },
            { { "/X", "/F", "/D" }, { { "/X", intX }, { "/F", doubleF }, { "/D", floatL } } },
            // Returned rows only: /D's absence drops it after the holders are read, as B34 documents.
            { { "/X", "/D", "/Z" }, { { "/X", intX } } },
            { { "/F0", "/G", "/D" },
              { { "/F0", { "packed_float", array::Dtype::Float32(), 2 } },
                { "/G", { "packed_double", array::Dtype::Float64(), 0.1 } },
                { "/D", floatL } } },
            { { "/XS", "/SL" },
              { { "/XS", { "packed_int", array::Dtype::Int32(), 3 } },
                { "/SL", { "packed_float", array::Dtype::Float32(), 0 } } } },
        };
        for (const bool atEnd : { true, false })
        {
            for (const auto history : { wire::LATEST, wire::LATEST_TIMESTAMPED })
            {
                if (!atEnd && history == wire::LATEST_TIMESTAMPED)
                {
                    continue;
                }
                for (const auto& [paths, expected] : cases)
                {
                    CAPTURE(atEnd);
                    CAPTURE(static_cast<int>(history));
                    CAPTURE(paths.front());
                    CAPTURE(paths.back());
                    // An untimed read of a prim without the value and without a fallback fails as before.
                    if (!atEnd && paths.back() == "/Z")
                    {
                        continue;
                    }
                    const auto attribute = paths.front() == "/XS" ? std::string("inputs:shaping:focus") : angle;
                    size_t sets = 0;
                    const auto rows = wireRowsOf(served.read(paths, attribute, atEnd, history), attribute, &sets);
                    CHECK_EQ(rows.size(), expected.size());
                    std::set<std::string> encodings;
                    for (const auto& [path, want] : expected)
                    {
                        CAPTURE(path);
                        REQUIRE_EQ(rows.count(path), 1u);
                        const auto& row = rows.at(path);
                        CHECK_EQ(row.encoding, want.encoding);
                        CHECK_EQ(row.dtype, want.dtype);
                        REQUIRE_EQ(row.numbers.size(), 1u);
                        // Exact: a double is never a float on the way.
                        CHECK_EQ(row.numbers.front(), want.number);
                        encodings.insert(row.encoding);
                    }
                    // One set per encoding at least; timestamped sets also part by publication time.
                    CHECK_GE(sets, encodings.size());
                }
            }
        }
        // A ragged control: arrays of one type and different lengths stay one ragged set on a keyless read.
        size_t sets = 0;
        const auto ragged = wireRowsOf(served.read({ "/P1", "/P2" }, "points", true), "points", &sets);
        CHECK_EQ(sets, 1u);
        REQUIRE_EQ(ragged.size(), 2u);
        CHECK_EQ(ragged.at("/P1").numbers, std::vector<double>{ 1, 2 });
        CHECK_EQ(ragged.at("/P2").numbers, std::vector<double>{ 3 });
        // A token beside a string fallback keeps each text type on the wire: of the paused stage, and at the end, also
        // with publication times.
        for (const auto& [atEnd, history] : std::vector<std::pair<bool, wire::History>>{
                 { false, wire::LATEST }, { true, wire::LATEST }, { true, wire::LATEST_TIMESTAMPED } })
        {
            for (const auto& paths :
                 { std::vector<std::string>{ "/RT", "/RV" }, std::vector<std::string>{ "/RV", "/RT" } })
            {
                CAPTURE(atEnd);
                CAPTURE(static_cast<int>(history));
                CAPTURE(paths.front());
                const auto text = wireRowsOf(served.read(paths, "sourceName", atEnd, history), "sourceName");
                REQUIRE_EQ(text.size(), 2u);
                CHECK_EQ(text.at("/RT").encoding, "packed_token");
                CHECK_EQ(text.at("/RT").text, std::vector<std::string>{ "hello" });
                CHECK_EQ(text.at("/RV").encoding, "packed_string");
                CHECK_EQ(text.at("/RV").text, std::vector<std::string>{ "" });
            }
        }
        // The token alone, untimed, of the paused stage.
        const auto lone = wireRowsOf(served.read({ "/RT" }, "sourceName", false), "sourceName");
        REQUIRE_EQ(lone.size(), 1u);
        CHECK_EQ(lone.at("/RT").encoding, "packed_token");
        // Text beside a numeric fallback: each prim in its own kind.
        for (const auto& paths : { std::vector<std::string>{ "/T", "/C" }, std::vector<std::string>{ "/C", "/T" } })
        {
            const auto kinds = wireRowsOf(served.read(paths, "size", true), "size");
            REQUIRE_EQ(kinds.size(), 2u);
            CHECK_EQ(kinds.at("/T").encoding, "packed_token");
            CHECK_EQ(kinds.at("/C").encoding, "packed_double");
            CHECK_EQ(kinds.at("/C").numbers, std::vector<double>{ 2 });
        }
    }

    TEST_CASE("An opted-in rows read refuses a published table of mixed types, and keeps each row's bytes otherwise")
    {
        RowTypesHost served;
        const std::string angle = "inputs:angle";
        for (const bool atEnd : { true, false })
        {
            CAPTURE(atEnd);
            // A known limit, the same before: a published table's unnamed column lays out a scalar and a one-element
            // array alike, so only the bytes are pinned.
            for (const auto& paths : { std::vector<std::string>{ "/A1", "/L" }, std::vector<std::string>{ "/L", "/A1" } })
            {
                CAPTURE(paths.front());
                const auto rows = wireRowsOf(served.read(paths, angle, atEnd, wire::LATEST, true), angle);
                REQUIRE_EQ(rows.size(), 2u);
                CHECK_EQ(rows.at("/L").numbers, std::vector<double>{ static_cast<double>(0.53f) });
                CHECK_EQ(rows.at("/A1").numbers, std::vector<double>{ 5 });
            }
        }
        // At an end the published table refuses, as Q-P1-3 documents; paused, the stage reads each prim alone.
        for (const auto& [paths, attribute] : std::vector<std::pair<std::vector<std::string>, std::string>>{
                 { { "/X", "/L" }, angle }, { { "/X", "/D" }, angle }, { { "/DR", "/I" }, "drive:a:b:physics:stiffness" } })
        {
            CAPTURE(paths.front());
            CAPTURE(paths.back());
            const auto refused = served.read(paths, attribute, true, wire::LATEST, true);
            CHECK_EQ(refused.status.error_code(), grpc::StatusCode::INVALID_ARGUMENT);
        }
        const auto mixed = wireRowsOf(served.read({ "/X", "/L", "/D", "/F" }, angle, false, wire::LATEST, true), angle);
        REQUIRE_EQ(mixed.size(), 4u);
        CHECK_EQ(mixed.at("/X").dtype, array::Dtype::Int32());
        CHECK_EQ(mixed.at("/L").dtype, array::Dtype::Float32());
        CHECK_EQ(mixed.at("/D").dtype, array::Dtype::Float32());
        CHECK_EQ(mixed.at("/D").numbers, std::vector<double>{ static_cast<double>(0.53f) });
        CHECK_EQ(mixed.at("/F").dtype, array::Dtype::Float64());
    }

    TEST_CASE("A remote context's read at a time refuses rows of different encodings, and arrays of different lengths")
    {
        RowTypesHost served;
        const Client client(served.host.address, false);
        const auto mixed =
            client.data->read(interfaces::Query(std::vector<std::string>{ "/X", "/L" }), "inputs:angle", 20'000'000);
        REQUIRE_FALSE(mixed.hasValue());
        CHECK_EQ(mixed.getError().code, interfaces::StatusCode::eInvalidArgument);
        const auto ragged =
            client.data->read(interfaces::Query(std::vector<std::string>{ "/P1", "/P2" }), "points", 20'000'000);
        REQUIRE_FALSE(ragged.hasValue());
        CHECK_UNARY(interfaces::details::isIncompatibleRows(ragged.getError()));
        CHECK_EQ(ragged.getError().details.at("attribute"), interfaces::DetailValue(std::string("points")));
    }

    TEST_CASE("Typeless prims and the root are read as prims that exist, beside a missing prim, untimed and at an end")
    {
        // 1,100 typeless prims that hold `v`, a typed prim that holds it too, a cube that holds no `size`, and a cube
        // defined after population, which shows only `size`'s schema fallback.
        static constexpr size_t s_kTypeless = 1100;
        std::string stage = ISAACSIM_TEST_STAGE_HEADER;
        std::vector<std::string> typeless;
        for (size_t index = 0; index < s_kTypeless; ++index)
        {
            stage += "def \"T" + std::to_string(index) + "\"\n{\n    float v = " + std::to_string(index) + "\n}\n";
            typeless.push_back("/T" + std::to_string(index));
        }
        stage += "def Xform \"Typed\"\n{\n    float v = -1\n}\ndef Cube \"Cube\"\n{\n}\n";
        HostOptions options;
        options.stage = stage.c_str();
        Host host(options);
        ovstage::definePrim(host.stageId, "/Late", "Cube");
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        // Defining the prim took an ordinal before the first start.
        const auto end =
            *host.mapping({ g_kNativeMapping.timeZeroOrdinal + 1, g_kNativeMapping.roleCount }).getStepEnd(20'000'000);

        // A reply's rows, by attribute: their prims in order, and their values as doubles where numeric.
        struct Rows
        {
            std::vector<std::string> paths;
            std::vector<double> numbers;
            std::vector<std::string> texts;
        };
        const auto read = [&](const std::vector<std::string>& select, const interfaces::Query& query, bool atEnd)
        {
            auto request = readOf(select, query);
            if (atEnd)
            {
                request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
            }
            const auto reply = send(host, request, false);
            REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
            std::map<std::string, Rows> rows;
            for (const auto& set : reply.response.result_sets())
            {
                auto& found = rows[set.attributes(set.attributes_size() - 1)];
                const auto listed = pathsOf(set.columns(0));
                found.paths.insert(found.paths.end(), listed.begin(), listed.end());
                if (set.attributes_size() != 2)
                {
                    continue;
                }
                const auto values = protocol::decodeValues(set.columns(1));
                REQUIRE(values.hasValue());
                if (const auto* numbers = std::get_if<array::Array>(&values.getValue().getStorage()))
                {
                    const auto flat = numbers->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>();
                    found.numbers.insert(found.numbers.end(), flat.begin(), flat.end());
                }
                else if (const auto* texts = std::get_if<interfaces::Values::StringList>(&values.getValue().getStorage()))
                {
                    found.texts.insert(found.texts.end(), texts->begin(), texts->end());
                }
            }
            return rows;
        };
        const auto sorted = [](std::vector<std::string> paths)
        {
            std::sort(paths.begin(), paths.end());
            return paths;
        };
        std::vector<double> typelessValues;
        for (size_t index = 0; index < s_kTypeless; ++index)
        {
            typelessValues.push_back(static_cast<double>(index));
        }
        for (const bool atEnd : { false, true })
        {
            CAPTURE(atEnd);
            for (const bool missingFirst : { true, false })
            {
                CAPTURE(missingFirst);
                const auto withMissing = [&](std::vector<std::string> paths)
                {
                    paths.insert(missingFirst ? paths.begin() : paths.end(), "/Missing");
                    return paths;
                };
                // Every typeless row of `v`, in the request's order.
                auto rows = read({ "usd-path", "v" }, interfaces::Query(withMissing(typeless)), atEnd);
                CHECK_EQ(rows["v"].paths, typeless);
                CHECK_EQ(rows["v"].numbers, typelessValues);
                // Prim paths alone, of typeless prims and of the root.
                rows = read({ "usd-path" }, interfaces::Query(withMissing({ "/T0", "/", "/T1099" })), atEnd);
                CHECK_EQ(rows["usd-path"].paths, std::vector<std::string>{ "/T0", "/", "/T1099" });
                // A typeless prim's `v` beside a typed attribute, and the typed control.
                rows = read(
                    { "usd-path", "v", "size" }, interfaces::Query(withMissing({ "/T7", "/Cube", "/Typed" })), atEnd);
                CHECK_EQ(rows["v"].paths, std::vector<std::string>{ "/T7", "/Typed" });
                CHECK_EQ(rows["v"].numbers, std::vector<double>{ 7, -1 });
                CHECK_EQ(rows["size"].paths, std::vector<std::string>{ "/Cube" });
                CHECK_EQ(rows["size"].numbers, std::vector<double>{ 2 });
                // A prim defined after population, which shows only the schema fallback that no HAS listing names.
                rows = read({ "usd-path", "size" }, interfaces::Query(withMissing({ "/Late" })), atEnd);
                CHECK_EQ(rows["size"].paths, std::vector<std::string>{ "/Late" });
                CHECK_EQ(rows["size"].numbers, std::vector<double>{ 2 });
                // The root's stage metadata.
                rows = read({ "usd-path", "usd-metadata:metersPerUnit", "usd-metadata:upAxis" },
                            interfaces::Query(withMissing({ "/" })), atEnd);
                CHECK_EQ(rows["usd-metadata:metersPerUnit"].paths, std::vector<std::string>{ "/" });
                CHECK_EQ(rows["usd-metadata:metersPerUnit"].numbers, std::vector<double>{ 1 });
                CHECK_EQ(rows["usd-metadata:upAxis"].paths, std::vector<std::string>{ "/" });
                CHECK_EQ(rows["usd-metadata:upAxis"].texts, std::vector<std::string>{ "Z" });
                // A list's HAS selection.
                rows = read(
                    { "usd-path", "v" }, interfaces::Query(withMissing({ "/T3", "/Typed", "/Cube" })).has("v"), atEnd);
                CHECK_EQ(sorted(rows["v"].paths), std::vector<std::string>{ "/T3", "/Typed" });
            }
            // A plain HAS selection lists every holder, typeless or not.
            auto holders = typeless;
            holders.push_back("/Typed");
            const auto rows = read({ "usd-path" }, interfaces::Query().has("v"), atEnd);
            CHECK_EQ(sorted(rows.at("usd-path").paths), sorted(holders));
        }
    }

    TEST_CASE("A keyless timestamped read reports a publication that lands during it at its own ordinal")
    {
        HostOptions options;
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto mapping = host.mapping(g_kNativeMapping);
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        // The barrier: after the server took the read watermark, before the context reads; the step publishes the mass
        // written as its input.
        std::atomic<bool> stepped{ false };
        host.hooked->before = [&]
        {
            if (!stepped.exchange(true))
            {
                CHECK(host.simulation->step(interfaces::Duration(g_kPeriod)));
            }
        };
        for (const bool fromNextStep : { false, true })
        {
            CAPTURE(fromNextStep);
            const auto sealed = *mapping.getStepEnd(host.simulation->getCurrentTime());
            const float written = fromNextStep ? 8.0F : 7.0F;
            REQUIRE(host.context->write(box, "mass", interfaces::Values(array::Array(std::vector<float>{ written }))));
            auto request = readOf({ "mass" }, box);
            request.mutable_read()->set_history(wire::LATEST_TIMESTAMPED);
            if (fromNextStep)
            {
                // Changes from the step after the sealed one, which only the publication during the read holds.
                request.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(sealed + 1);
            }
            stepped = false;
            const auto reply = send(host, request, false);
            REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
            REQUIRE(stepped);
            CHECK_EQ(reply.response.read_watermark_ns(), sealed);
            REQUIRE_EQ(reply.response.result_sets_size(), 1);
            const auto& set = reply.response.result_sets(0);
            REQUIRE_EQ(set.attributes_size(), 1);
            const auto mass = protocol::decodeValues(set.columns(0));
            REQUIRE(mass.hasValue());
            CHECK_EQ(std::get<array::Array>(mass.getValue().getStorage()).flatten().get<std::vector<float>>(),
                     std::vector<float>{ written });
            // Not backdated to the watermark taken before the publication, so not below the start of the read either.
            CHECK_GT(set.simulation_time_ns(), sealed);
            CHECK_LE(set.simulation_time_ns(), reply.response.available_watermark_ns());
        }
    }

    TEST_CASE("A failed native close with the listener alive refuses opted-in and keyless reads")
    {
        HostOptions options;
        options.closeFailures = 1;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto request = readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" }));
        REQUIRE(send(host, request).status.ok());
        REQUIRE_FALSE(host.simulation->close());
        // The stage stays registered, but the run's close() has begun.
        CHECK(ovstage::lookupRunAccess(host.stageId).access);
        checkRetired(send(host, request));
        // A keyless read is refused as the run retired, without the acknowledgment.
        checkRetired(send(host, request, false), false);
        REQUIRE(host.simulation->close());
        checkRetired(send(host, request));
        checkRetired(send(host, request, false), false);
    }

    TEST_CASE("A read waiting in the context's route behind a pending start ends at its cancellation or shutdown")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        // A lease held here holds off the start, and a lease taken after the start was asked for waits behind it.
        std::optional<ovstage::RunLease> lease = ovstage::lookupRunAccess(host.stageId).access->acquire().getValue();
        auto playing = std::async(std::launch::async, [&] { return host.simulation->play().hasValue(); });
        CHECK_EQ(playing.wait_for(200ms), std::future_status::timeout);
        const auto request = readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" }));
        SUBCASE("a caller that runs out of time, then one that cancels; the listener then drains")
        {
            const auto timed = send(host, request, true, 300ms);
            CHECK_EQ(timed.status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
            ::grpc::ClientContext context;
            context.set_deadline(std::chrono::system_clock::now() + 30s);
            auto waiting = std::async(std::launch::async, [&] { return send(host, request, true, context); });
            CHECK_EQ(waiting.wait_for(300ms), std::future_status::timeout);
            context.TryCancel();
            CHECK_EQ(waiting.wait_for(10s), std::future_status::ready);
            CHECK_EQ(waiting.get().status.error_code(), ::grpc::StatusCode::CANCELLED);
            const auto shutdownStart = std::chrono::steady_clock::now();
            host.grpcServer->shutdown();
            CHECK(std::chrono::steady_clock::now() - shutdownStart < 10s);
        }
        SUBCASE("a server that shuts down: not running, nothing applied")
        {
            auto waiting = std::async(std::launch::async, [&] { return send(host, request); });
            CHECK_EQ(waiting.wait_for(300ms), std::future_status::timeout);
            const auto shutdownStart = std::chrono::steady_clock::now();
            host.grpcServer->shutdown();
            CHECK(std::chrono::steady_clock::now() - shutdownStart < 10s);
            const auto reply = waiting.get();
            CHECK_EQ(reply.status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
            CHECK_EQ(reply.status.error_details(),
                     protocol::encodeTermination(protocol::MutationApplication::eNotApplicable));
            CHECK_EQ(reply.trailer(protocol::g_kHostContextMetadata), std::optional<std::string>("rows"));
        }
        // The given-up reads held nothing: the start goes on once the lease here is released.
        lease.reset();
        CHECK(playing.get());
        host.simulation->stop();
    }

    TEST_CASE("A keyless read behind a pending start waits for it up to its call's deadline, a long-poll one too")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        // A lease held here holds off the start, and a lease taken after the start was asked for waits behind it.
        std::optional<ovstage::RunLease> lease = ovstage::lookupRunAccess(host.stageId).access->acquire().getValue();
        auto playing = std::async(std::launch::async, [&] { return host.simulation->play().hasValue(); });
        CHECK_EQ(playing.wait_for(200ms), std::future_status::timeout);
        auto request = readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" }));
        SUBCASE("a long-poll read: its wait budget bounds only the wait for its end")
        {
            request.set_max_wait_ms(300);
            const auto sent = std::chrono::steady_clock::now();
            const auto reply = send(host, request, false, 1500ms);
            const auto waited = std::chrono::steady_clock::now() - sent;
            CHECK_EQ(reply.status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
            CHECK_GE(waited, 1s);
            CHECK_LT(waited, 5s);
        }
        SUBCASE("an immediate read waits no longer than its call's deadline")
        {
            request.set_max_wait_ms(0);
            const auto sent = std::chrono::steady_clock::now();
            const auto reply = send(host, request, false, 500ms);
            const auto waited = std::chrono::steady_clock::now() - sent;
            CHECK_EQ(reply.status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
            CHECK_LT(waited, 5s);
        }
        // The reads held nothing: the start goes on once the lease here is released.
        lease.reset();
        CHECK(playing.get());
        host.simulation->stop();
    }

    TEST_CASE("A long-poll read whose wait ends near its budget still serves its context calls behind a pending start")
    {
        HostOptions options;
        options.hooked = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto mapping = host.mapping(g_kNativeMapping);
        const auto end = *mapping.getStepEnd(host.simulation->getCurrentTime() + g_kPeriod);
        // The barrier: after the wait for the end, before the context's call. A lease held here holds off a start,
        // and the context's call, which takes a lease after the start was asked for, waits behind it past the read's
        // wait budget.
        std::atomic<bool> held{ false };
        std::future<bool> playing;
        std::future<void> holding;
        host.hooked->before = [&]
        {
            if (held.exchange(true))
            {
                return;
            }
            std::promise<void> asked;
            auto startAsked = asked.get_future();
            holding = std::async(std::launch::async,
                                 [&, asked = std::move(asked)]() mutable
                                 {
                                     std::optional<ovstage::RunLease> lease =
                                         ovstage::lookupRunAccess(host.stageId).access->acquire().getValue();
                                     playing = std::async(
                                         std::launch::async, [&] { return host.simulation->play().hasValue(); });
                                     asked.set_value();
                                     std::this_thread::sleep_for(400ms);
                                     lease.reset();
                                 });
            startAsked.wait();
            std::this_thread::sleep_for(200ms);
        };
        // The step that makes the end readable lands shortly before the wait budget is spent.
        auto stepping = std::async(std::launch::async,
                                   [&]
                                   {
                                       std::this_thread::sleep_for(200ms);
                                       return host.simulation->step(interfaces::Duration(g_kPeriod)).hasValue();
                                   });
        auto request = readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" }));
        request.set_max_wait_ms(300);
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(end);
        const auto sent = std::chrono::steady_clock::now();
        const auto reply = send(host, request, false, 10s);
        const auto waited = std::chrono::steady_clock::now() - sent;
        CHECK(stepping.get());
        REQUIRE(held);
        holding.get();
        CHECK(playing.get());
        host.simulation->stop();
        // Served, although the context's call outlived the wait budget.
        REQUIRE_MESSAGE(reply.status.ok(), reply.status.error_message());
        CHECK_GE(waited, 300ms);
        REQUIRE_EQ(reply.response.result_sets_size(), 1);
        CHECK_EQ(reply.response.result_sets(0).attributes_size(), 1);
    }

    TEST_CASE("A read during a close() in progress is refused at once, and the listener drains")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        // A lease held here keeps the close() in progress.
        std::optional<ovstage::RunLease> lease = ovstage::lookupRunAccess(host.stageId).access->acquire().getValue();
        auto closing = std::async(std::launch::async, [&] { return host.simulation->close().hasValue(); });
        const auto deadline = std::chrono::steady_clock::now() + 10s;
        while (host.simulation->servedRun() && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(1ms);
        }
        REQUIRE_FALSE(host.simulation->servedRun());
        CHECK_EQ(closing.wait_for(100ms), std::future_status::timeout);
        const auto reply = send(host, readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" })));
        checkRetired(reply);
        const auto shutdownStart = std::chrono::steady_clock::now();
        host.grpcServer->shutdown();
        CHECK(std::chrono::steady_clock::now() - shutdownStart < 10s);
        lease.reset();
        CHECK(closing.get());
    }

    TEST_CASE("A host callback that starts the run through the same server during an opted-in read ends by deadlines")
    {
        // Unsupported, and bounded: the read holds an idle lease while its callback asks the control route to run,
        // whose start waits for that lease.
        HostOptions options;
        options.hooked = true;
        options.acceptControl = true;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        ::grpc::StatusCode control = ::grpc::StatusCode::OK;
        std::optional<std::chrono::steady_clock::time_point> released;
        bool startedDuringRead = false;
        host.hooked->before = [&]
        {
            auto acquired = ovstage::lookupRunAccess(host.stageId).access->acquire();
            CHECK(acquired.hasValue());
            auto stub = wire::WorldStateService::NewStub(
                ::grpc::CreateChannel(host.address, ::grpc::InsecureChannelCredentials()));
            ::grpc::ClientContext context;
            context.set_deadline(std::chrono::system_clock::now() + 1500ms);
            context.AddMetadata("participant_id", "__cp");
            wire::WriteWorldStateRequest command;
            command.set_simulation_id("sim");
            auto* update = command.add_write()->mutable_update();
            update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            CHECK(protocol::encodeValues(interfaces::Values(interfaces::Values::StringList{ "/__sp" }),
                                         *update->mutable_keys()->mutable_values()));
            auto* state = update->add_values();
            state->mutable_attribute()->set_attribute_name("__sp:requestedState");
            CHECK(protocol::encodeValues(
                interfaces::Values(interfaces::Values::StringList{ "running" }), *state->mutable_values()));
            wire::WriteWorldStateResponse response;
            control = stub->WriteWorldState(&context, command, &response).error_code();
            startedDuringRead = host.simulation->getState() == interfaces::SimulationState::eRunning;
            released = std::chrono::steady_clock::now();
        };
        const auto outer =
            send(host, readOf({ "mass" }, interfaces::Query(std::vector<std::string>{ "/World/Box" })), true, 500ms);
        CHECK_EQ(outer.status.error_code(), ::grpc::StatusCode::DEADLINE_EXCEEDED);
        // The start happens once the read's handler releases its lease.
        const auto deadline = std::chrono::steady_clock::now() + 20s;
        while (host.simulation->getState() != interfaces::SimulationState::eRunning &&
               std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(1ms);
        }
        CHECK_EQ(control, ::grpc::StatusCode::DEADLINE_EXCEEDED);
        CHECK(released.has_value());
        CHECK_FALSE(startedDuringRead);
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::eRunning);
        host.simulation->stop();
        const auto shutdownStart = std::chrono::steady_clock::now();
        host.grpcServer->shutdown();
        CHECK(std::chrono::steady_clock::now() - shutdownStart < 10s);
    }

    TEST_CASE("Shutting down releases the simulation, then the context that owns the stage")
    {
        auto context = local::makeLocalContext();
        REQUIRE(context->create(interfaces::SerializedUsd{ g_kStage, std::nullopt }));
        REQUIRE(context->finalize());
        const int64_t stageId = context->getStageId();
        REQUIRE(ovstage::getStagePtr(stageId) != nullptr);
        auto simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("native", std::make_shared<Native>(), 1));
        REQUIRE(simulation->step(interfaces::Duration(25'000'000)));
        auto listener = transport::GrpcListener::create({}).getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { listener };
        auto started = server::SimulationServer::start(simulation, context, std::move(config));
        REQUIRE(started.hasValue());
        // The server holds the last references to both.
        std::weak_ptr<runtime::Simulation> simulationLeft = simulation;
        std::weak_ptr<local::LocalContext> contextLeft = context;
        simulation.reset();
        context.reset();
        started.getValue()->shutdown();
        CHECK(simulationLeft.expired());
        CHECK(contextLeft.expired());
        CHECK_FALSE(ovstage::lookupRunAccess(stageId).access);
        CHECK(ovstage::getStagePtr(stageId) == nullptr);
    }
}

TEST_SUITE("isaacsim.context.remote.host_context_client")
{
    TEST_CASE("An opted-in client reads the table of the host's context, at the time the host reports")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        Client client(host.address, true);
        const std::vector<std::string> attributes{ "mass", "velocity", "ids" };
        interfaces::Query having(std::vector<std::string>{ "/World/Box", "/World/Crate", "/World/Empty" });
        having.has("mass");
        const std::vector<std::pair<std::string, interfaces::Query>> selections{
            { "path list", interfaces::Query(std::vector<std::string>{ "/World/Crate", "/World/Empty", "/World/Box" }) },
            { "predicate", having },
        };
        for (const auto& [name, selection] : selections)
        {
            CAPTURE(name);
            const auto direct = host.context->readAttributes(selection, attributes);
            REQUIRE(direct.hasValue());
            checkSameTable(tableOf(client.data->readAttributes(selection, attributes)), direct.getValue());
        }
        // At a time: the table of the end of that time step.
        const interfaces::Query boxes(std::vector<std::string>{ "/World/Box", "/World/Crate" });
        const auto direct = host.context->readAttributes(boxes, { "mass", "ids" }, 20'000'000);
        REQUIRE(direct.hasValue());
        checkSameTable(tableOf(client.data->readAttributes(boxes, { "mass", "ids" }, 20'000'000)), direct.getValue());
        // Each table was one call, opted in to the table form; the mapping read for the time opted in as every call.
        const auto sent = client.connection->sent();
        const auto tables =
            std::count_if(sent.begin(), sent.end(),
                          [](const auto& metadata) { return carries(metadata, protocol::g_kReadRowsMetadata); });
        CHECK_EQ(tables, 3);
        CHECK(std::all_of(sent.begin(), sent.end(),
                          [](const auto& metadata) { return carries(metadata, protocol::g_kHostContextMetadata); }));
        // The client still checks its arguments before it sends anything.
        CHECK_EQ(client.data->readAttributes(boxes, { "mass", "mass" }).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(client.data->readAttributes(boxes, { "mass" }, -1).getError().code, StatusCode::eOutOfRange);
        CHECK_EQ(client.connection->sent().size(), sent.size());
    }

    TEST_CASE("A table of no prims has the host's time, asks for no table, and refuses a time the host has not reached")
    {
        // No request selects a list of no prims, so the client answers it from the host's progress.
        const interfaces::Query none(std::vector<std::string>{});
        const std::vector<std::string> attributes{ "mass" };
        const auto asksForTable = [](const auto& metadata) { return carries(metadata, protocol::g_kReadRowsMetadata); };
        const auto checkEmpty = [&](const interfaces::Result<interfaces::AttributeTable>& read)
        {
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            CHECK(read.getValue().paths.empty());
            REQUIRE_EQ(read.getValue().columns.size(), 1u);
            CHECK_EQ(read.getValue().columns[0].attribute, "mass");
            return read.getValue().time;
        };
        Host host;
        for (const bool hostContext : { false, true })
        {
            CAPTURE(hostContext);
            Client client(host.address, hostContext);
            // Before the first start: the initial world, at time zero, and no time to read at.
            CHECK_EQ(checkEmpty(client.data->readAttributes(none, attributes)), 0);
            CHECK_EQ(client.data->readAttributes(none, attributes, 0).getError().code, StatusCode::eOutOfRange);
            const auto sent = client.connection->sent();
            CHECK(std::none_of(sent.begin(), sent.end(), asksForTable));
        }
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        const auto reached = host.simulation->getCurrentTime();
        REQUIRE_GT(reached, 20'000'000);
        for (const bool hostContext : { false, true })
        {
            CAPTURE(hostContext);
            Client client(host.address, hostContext);
            // The latest completed time, or the given time once the host reached it.
            CHECK_EQ(checkEmpty(client.data->readAttributes(none, attributes)), reached);
            CHECK_EQ(checkEmpty(client.data->readAttributes(none, attributes, 20'000'000)), 20'000'000);
            CHECK_EQ(client.data->readAttributes(none, attributes, -1).getError().code, StatusCode::eOutOfRange);
            CHECK_EQ(client.data->readAttributes(none, attributes, reached + 1'000'000'000).getError().code,
                     StatusCode::eOutOfRange);
            const auto sent = client.connection->sent();
            CHECK(std::none_of(sent.begin(), sent.end(), asksForTable));
        }
    }

    TEST_CASE("A keyless client's read of an attribute the host's context leaves out fails as that context's read does")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        Client client(host.address, false);
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        // A generated transform at a time is not in the published state: the server leaves it out, and the client
        // refuses it.
        const std::string generated = "xform:local:translation";
        const auto direct = host.context->read(box, generated, 20'000'000);
        REQUIRE_FALSE(direct.hasValue());
        REQUIRE_EQ(direct.getError().details.count("unpublished"), 1u);
        const auto checkRefusal = [&](const interfaces::Status& refusal)
        {
            CHECK_EQ(refusal.code, direct.getError().code);
            CHECK_EQ(refusal.details.count("unpublished"), 1u);
        };
        const auto read = client.data->read(box, generated, 20'000'000);
        REQUIRE_FALSE(read.hasValue());
        checkRefusal(read.getError());
        const auto stamped = client.data->readWithTimestamps(box, generated, 20'000'000);
        REQUIRE_FALSE(stamped.hasValue());
        checkRefusal(stamped.getError());
        // A table of the same step is the host context's table, which refuses it too, for one attribute or several.
        for (const auto& attributes :
             { std::vector<std::string>{ generated }, std::vector<std::string>{ generated, "mass" } })
        {
            CAPTURE(attributes.size());
            const auto local = host.context->readAttributes(box, attributes, 20'000'000);
            REQUIRE_FALSE(local.hasValue());
            const auto table = client.data->readAttributes(box, attributes, 20'000'000);
            REQUIRE_FALSE(table.hasValue());
            CHECK_EQ(table.getError().code, local.getError().code);
            CHECK_EQ(table.getError().details.count("unpublished"), local.getError().details.count("unpublished"));
        }
        // A published attribute reads as before.
        CHECK(client.data->read(box, "mass", 20'000'000).hasValue());
    }

    TEST_CASE("A table whose run the host retired fails as received, with the detail")
    {
        HostOptions options;
        options.closeFailures = 1;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        Client client(host.address, true);
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        REQUIRE(client.data->readAttributes(box, { "mass" }).hasValue());
        REQUIRE_FALSE(host.simulation->close());
        const auto refused = client.data->readAttributes(box, { "mass" });
        REQUIRE_FALSE(refused.hasValue());
        CHECK_EQ(refused.getError().code, StatusCode::eStopped);
        CHECK(interfaces::details::isRunRetired(refused.getError()));
        REQUIRE(host.simulation->close());
    }

    TEST_CASE("A simulation time read that names a participant takes the plain route: refused with the detail, unflagged")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        REQUIRE(host.simulation->close());
        wire::ReadSimulationTimeRequest request;
        request.set_simulation_id("sim");
        wire::ReadSimulationTimeResponse response;
        ::grpc::ClientContext context;
        context.set_deadline(std::chrono::system_clock::now() + 30s);
        context.AddMetadata(std::string(protocol::g_kParticipantIdMetadata), "physics");
        const auto status = host.stub->ReadSimulationTime(&context, request, &response);
        CHECK_EQ(status.error_code(), ::grpc::StatusCode::FAILED_PRECONDITION);
        const auto& trailers = context.GetServerTrailingMetadata();
        const auto details = trailers.find(std::string(protocol::g_kStatusDetailsMetadata));
        REQUIRE(details != trailers.end());
        CHECK_EQ(std::string(details->second.data(), details->second.size()), "run_retired");
        // The keyless trailer check takes the reply's one status details trailer as the plain route's.
        CHECK_MESSAGE(host.check->violations().empty(), host.check->violations());
    }

    TEST_CASE("A simulation time read whose run the host retired fails with the detail, as the reads that use it")
    {
        const auto checkRetired = [](const interfaces::Status& refusal)
        {
            CHECK_EQ(refusal.code, StatusCode::eStopped);
            CHECK(interfaces::details::isRunRetired(refusal));
        };
        SUBCASE("no request reached the server before the close")
        {
            HostOptions options;
            options.closeFailures = 1;
            Host host(options);
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            REQUIRE_FALSE(host.simulation->close());
            Client client(host.address, false);
            const auto time = client.data->readSimulationTime();
            REQUIRE_FALSE(time.hasValue());
            checkRetired(time.getError());
            // A table without the opt-in reads the host's progress first.
            const auto table =
                client.data->readAttributes(interfaces::Query(std::vector<std::string>{ "/World/Box" }), { "mass" });
            REQUIRE_FALSE(table.hasValue());
            checkRetired(table.getError());
            REQUIRE(host.simulation->close());
        }
        SUBCASE("the client read the time before the host closed its run")
        {
            Host host;
            REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
            Client client(host.address, false);
            const auto before = client.data->readSimulationTime();
            REQUIRE(before.hasValue());
            CHECK_GT(before.getValue(), 0);
            REQUIRE(host.simulation->close());
            const auto time = client.data->readSimulationTime();
            REQUIRE_FALSE(time.hasValue());
            checkRetired(time.getError());
        }
    }

    TEST_CASE("A client decodes a table only from a reply that acknowledges the table form, and refuses others")
    {
        ScriptedHost host;
        const interfaces::Query paths(std::vector<std::string>{ "/A", "/B" });
        // Whole names of the list count, and unknown ones are ignored.
        const std::vector<std::pair<std::optional<std::string>, bool>> acknowledgments{
            { "rows", true },
            { "plain,rows,batch", true },
            { "activation,rows", true },
            { "plain", false },
            { "rowsx", false },
            { "row", false },
            { "plain,rows2", false },
            { "", false },
            { std::nullopt, false },
        };
        // The read since an index was one call that opted in and asked for the table, with or without the opt-in of
        // the client's other calls: nothing is read again without it.
        const auto checkOneTableCall = [&](size_t before)
        {
            const auto calls = host.service.calls();
            REQUIRE_EQ(calls.size() - before, 1u);
            CHECK(calls[before].optedIn);
            CHECK(calls[before].asksForTable);
        };
        for (const bool hostContext : { false, true })
        {
            CAPTURE(hostContext);
            for (const auto& [acknowledgment, decoded] : acknowledgments)
            {
                CAPTURE(acknowledgment.value_or("(none)"));
                Client client(host.address, hostContext);
                host.service.trailers = { { "isaacsim-table-time", "123" } };
                if (acknowledgment)
                {
                    host.service.trailers.emplace_back("isaacsim-host-context", *acknowledgment);
                }
                const auto before = host.service.calls().size();
                const auto read = client.data->readAttributes(paths, { "m" });
                checkOneTableCall(before);
                if (decoded)
                {
                    checkEqualTables(tableOf(read), scriptedTable());
                    continue;
                }
                // A successful reply without the acknowledgment is not from a SimulationServer of this release.
                REQUIRE_FALSE(read.hasValue());
                CHECK_EQ(read.getError().code, StatusCode::eNotSupported);
            }
        }
        // A failure without the acknowledgment keeps its own status, and the next read asks again.
        Client client(host.address, true);
        host.service.trailers.clear();
        host.service.status = ::grpc::Status(::grpc::StatusCode::INVALID_ARGUMENT, "unknown metadata");
        auto before = host.service.calls().size();
        const auto refused = client.data->readAttributes(paths, { "m" });
        checkOneTableCall(before);
        REQUIRE_FALSE(refused.hasValue());
        CHECK_EQ(refused.getError().code, StatusCode::eInvalidArgument);
        host.service.status = ::grpc::Status::OK;
        host.service.trailers = { { "isaacsim-host-context", "rows" }, { "isaacsim-table-time", "123" } };
        before = host.service.calls().size();
        checkEqualTables(tableOf(client.data->readAttributes(paths, { "m" })), scriptedTable());
        checkOneTableCall(before);
        // A service that answers no table form at all.
        host.service.answersTables = false;
        before = host.service.calls().size();
        const auto plain = client.data->readAttributes(paths, { "m" });
        checkOneTableCall(before);
        REQUIRE_FALSE(plain.hasValue());
        CHECK_EQ(plain.getError().code, StatusCode::eNotSupported);
    }

    TEST_CASE("A read whose reply is paged fails as malformed, since a SimulationServer answers every read whole")
    {
        ScriptedHost host;
        Client client(host.address, false);
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        REQUIRE_MESSAGE(client.data->read(both, "m").hasValue(), "the unpaged read is the baseline");
        host.service.pages = true;
        CHECK_EQ(client.data->read(both, "m").getError().code, StatusCode::eInternalError);
        // A predicate selection's listing is paged too.
        interfaces::Query having(std::vector<std::string>{ "/A", "/B" });
        having.has("m");
        CHECK_EQ(client.data->read(having, "m").getError().code, StatusCode::eInternalError);
    }

    TEST_CASE("A read whose result set is not `usd-path` then the attribute fails as malformed")
    {
        ScriptedHost host;
        Client client(host.address, false);
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        const auto paths = [](wire::ResultSet& set) {
            REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "/A", "/B" }, *set.add_columns()));
        };
        const auto values = [](wire::ResultSet& set) {
            REQUIRE(protocol::encodeValues(array::Array(std::vector<double>{ 1.0, 2.0 }), *set.add_columns()));
        };
        // The well-formed shape through the same hook is the baseline.
        host.service.plainSets = [&](wire::ReadWorldStateResponse& response, const std::string& attribute)
        {
            auto* set = response.add_result_sets();
            set->add_attributes("usd-path");
            set->add_attributes(attribute);
            paths(*set);
            values(*set);
        };
        REQUIRE_MESSAGE(client.data->read(both, "m").hasValue(), "the well-formed set is the baseline");
        const std::vector<std::pair<std::string, std::function<void(wire::ResultSet&, const std::string&)>>> shapes{
            { "another attribute's values",
              [&](wire::ResultSet& set, const std::string&)
              {
                  set.add_attributes("usd-path");
                  set.add_attributes("other");
                  paths(set);
                  values(set);
              } },
            { "the attribute before `usd-path`",
              [&](wire::ResultSet& set, const std::string& attribute)
              {
                  set.add_attributes(attribute);
                  set.add_attributes("usd-path");
                  values(set);
                  paths(set);
              } },
            { "a third column",
              [&](wire::ResultSet& set, const std::string& attribute)
              {
                  set.add_attributes("usd-path");
                  set.add_attributes(attribute);
                  set.add_attributes("other");
                  paths(set);
                  values(set);
                  values(set);
              } },
            { "fewer columns than attributes",
              [&](wire::ResultSet& set, const std::string& attribute)
              {
                  set.add_attributes("usd-path");
                  set.add_attributes(attribute);
                  paths(set);
              } },
        };
        for (const auto& [name, shape] : shapes)
        {
            CAPTURE(name);
            host.service.plainSets = [&shape](wire::ReadWorldStateResponse& response, const std::string& attribute)
            { shape(*response.add_result_sets(), attribute); };
            const auto read = client.data->read(both, "m");
            REQUIRE_FALSE(read.hasValue());
            CHECK_EQ(read.getError().code, StatusCode::eInternalError);
        }
    }

    TEST_CASE("A table call that ends without a reply fails, and is not read again")
    {
        ScriptedHost host;
        host.service.delay = 1500ms;
        Client client(host.address, true, 300ms);
        const auto read = client.data->readAttributes(interfaces::Query(std::vector<std::string>{ "/A", "/B" }), { "m" });
        REQUIRE_FALSE(read.hasValue());
        CHECK_EQ(read.getError().code, StatusCode::eTimeout);
        CHECK_EQ(client.connection->sent().size(), 1u);
        // The next read asks again.
        host.service.delay = 0ms;
        checkEqualTables(
            tableOf(client.data->readAttributes(interfaces::Query(std::vector<std::string>{ "/A", "/B" }), { "m" })),
            scriptedTable());
        CHECK_EQ(client.connection->sent().size(), 2u);
        // A service that cannot be reached: the connection fails at once, or, where the platform retries the connect,
        // at the deadline. Either way the call has no reply, so the next read asks for a table again.
        Client unreachable("127.0.0.1:1", true, 2s);
        for (size_t attempt = 1; attempt <= 2; ++attempt)
        {
            const auto code =
                unreachable.data->readAttributes(interfaces::Query(std::vector<std::string>{ "/A" }), { "m" })
                    .getError()
                    .code;
            CHECK_MESSAGE((code == StatusCode::eUnavailable || code == StatusCode::eTimeout), static_cast<int>(code));
            const auto sent = unreachable.connection->sent();
            REQUIRE_EQ(sent.size(), attempt);
            CHECK(carries(sent.back(), protocol::g_kHostContextMetadata));
        }
    }

    TEST_CASE("An acknowledged table merges an attribute's sets of each encoding, and refuses a malformed one")
    {
        ScriptedHost host;
        Client client(host.address, true);
        const interfaces::Query paths(std::vector<std::string>{ "/A", "/B", "/C" });
        // /A's color as named float3, /B's as unnamed double3, /C without one: a type name shared by every set only.
        const auto addSet = [](wire::ReadWorldStateResponse& response, std::string prim, interfaces::Values values)
        {
            auto* set = response.add_result_sets();
            set->add_attributes("usd-path");
            set->add_attributes("color");
            REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ std::move(prim) }, *set->add_columns()));
            REQUIRE(protocol::encodeValues(values, *set->add_columns()));
        };
        const auto prims = [](wire::ReadWorldStateResponse& response)
        {
            auto* set = response.add_result_sets();
            set->add_attributes("usd-path");
            REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "/A", "/B", "/C" }, *set->add_columns()));
        };
        interfaces::Values named(array::Array(std::vector<float>{ 1.0F, 0.5F, 0.0F }).reshape(array::Shape({ 1, 3 })));
        named.setTypeName("color3f");
        const interfaces::Values unnamed(
            array::Array(std::vector<double>{ 0.0, 1.0, 2.0 }).reshape(array::Shape({ 1, 3 })));
        host.service.table = [&](wire::ReadWorldStateResponse& response)
        {
            prims(response);
            addSet(response, "/A", named);
            addSet(response, "/B", unnamed);
        };
        const auto mixed = tableOf(client.data->readAttributes(paths, { "color" }));
        REQUIRE_EQ(mixed.columns.size(), 1u);
        const auto& column = mixed.columns[0];
        CHECK_FALSE(column.typeName.has_value());
        REQUIRE(column.rows[0]);
        REQUIRE(column.rows[1]);
        CHECK_FALSE(column.rows[2]);
        CHECK_EQ(column.rows[0]->get<std::vector<float>>(), std::vector<float>{ 1.0F, 0.5F, 0.0F });
        CHECK_EQ(column.rows[1]->get<std::vector<double>>(), std::vector<double>{ 0.0, 1.0, 2.0 });
        host.service.table = [&](wire::ReadWorldStateResponse& response)
        {
            prims(response);
            addSet(response, "/A", named);
        };
        CHECK_EQ(tableOf(client.data->readAttributes(paths, { "color" })).columns[0].typeName,
                 std::optional<std::string>("color3f"));
        // Malformed tables: a prim listed twice, a prim twice in a column, a prim or an attribute not asked for, no
        // prims first.
        const std::vector<std::pair<const char*, std::function<void(wire::ReadWorldStateResponse&)>>> malformed{
            { "prim listed twice",
              [&](auto& response)
              {
                  auto* set = response.add_result_sets();
                  set->add_attributes("usd-path");
                  REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "/A", "/B", "/A" }, *set->add_columns()));
                  addSet(response, "/A", named);
              } },
            { "prim twice",
              [&](auto& response)
              {
                  prims(response);
                  addSet(response, "/A", named);
                  addSet(response, "/A", unnamed);
              } },
            { "other prim",
              [&](auto& response)
              {
                  prims(response);
                  addSet(response, "/D", named);
              } },
            { "other attribute",
              [&](auto& response)
              {
                  prims(response);
                  addSet(response, "/A", named);
                  response.mutable_result_sets(1)->set_attributes(1, "other");
              } },
            { "no prims first", [&](auto& response) { addSet(response, "/A", named); } },
        };
        for (const auto& [name, table] : malformed)
        {
            CAPTURE(name);
            host.service.table = table;
            const auto read = client.data->readAttributes(paths, { "color" });
            REQUIRE_FALSE(read.hasValue());
            CHECK_EQ(read.getError().code, StatusCode::eInternalError);
        }
    }

    TEST_CASE("An acknowledged table takes its time from the reply, and fails without one")
    {
        ScriptedHost host;
        Client client(host.address, true);
        const interfaces::Query paths(std::vector<std::string>{ "/A", "/B" });
        for (const auto& [time, expected] : std::vector<std::pair<std::optional<std::string>, std::optional<int64_t>>>{
                 { "123", 123 },
                 { "-1", -1 },
                 { "9007199254740993", 9007199254740993 },
                 { std::nullopt, std::nullopt },
                 { "", std::nullopt },
                 { "12x", std::nullopt },
                 { " 1", std::nullopt } })
        {
            CAPTURE(time.value_or("(none)"));
            host.service.trailers = { { "isaacsim-host-context", "rows" } };
            if (time)
            {
                host.service.trailers.emplace_back("isaacsim-table-time", *time);
            }
            const auto read = client.data->readAttributes(paths, { "m" });
            if (expected)
            {
                CHECK_EQ(tableOf(read).time, *expected);
            }
            else
            {
                REQUIRE_FALSE(read.hasValue());
                CHECK_EQ(read.getError().code, StatusCode::eInternalError);
            }
        }
    }

    TEST_CASE("An acknowledged refusal keeps the details of the host's context, and the local code they mark")
    {
        ScriptedHost host;
        Client client(host.address, true);
        const interfaces::Query paths(std::vector<std::string>{ "/A", "/B" });
        struct Refusal
        {
            const char* name;
            ::grpc::Status status;
            std::string details;
            StatusCode code;
        };
        const std::string termination = protocol::encodeTermination(protocol::MutationApplication::eNotApplicable);
        // Without Isaac Sim's status code trailer, so only the details decide the code.
        for (const auto& refusal : std::vector<Refusal>{
                 { "simulation running", ::grpc::Status(::grpc::StatusCode::INTERNAL, "running"), "simulation_running",
                   StatusCode::ePreconditionFailed },
                 { "unpublished", ::grpc::Status(::grpc::StatusCode::FAILED_PRECONDITION, "unpublished"), "unpublished",
                   StatusCode::eNotSupported },
                 { "run retired", ::grpc::Status(::grpc::StatusCode::FAILED_PRECONDITION, "retired", termination),
                   "run_retired", StatusCode::eStopped },
                 { "several", ::grpc::Status(::grpc::StatusCode::INVALID_ARGUMENT, "mixed"), "scalar_fallback,unknown",
                   StatusCode::eInvalidArgument },
             })
        {
            CAPTURE(refusal.name);
            host.service.status = refusal.status;
            host.service.trailers = { { "isaacsim-host-context", "rows" },
                                      { "isaacsim-status-details", refusal.details } };
            const auto before = host.service.calls().size();
            const auto read = client.data->readAttributes(paths, { "m" });
            REQUIRE_FALSE(read.hasValue());
            CHECK_EQ(read.getError().code, refusal.code);
            const auto& details = read.getError().details;
            const auto name = refusal.details.substr(0, refusal.details.find(','));
            CHECK_EQ(details.count(name), 1u);
            CHECK_EQ(details.count("unknown"), 0u);
            // An acknowledged failure is not read again.
            CHECK_EQ(host.service.calls().size() - before, 1u);
        }
    }

    TEST_CASE("A joined context's batch without a time reads the host's table, then fills schema fallbacks")
    {
        // `size` is authored on /World/Box only; the Cube's schema fallback fills /World/Crate's.
        static constexpr const char* s_kCubes = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "World"
{
    def Cube "Box"
    {
        float mass = 2.5
        double size = 3
    }

    def Cube "Crate"
    {
        float mass = 4
    }
}
)usda";
        const auto massOf = [](const interfaces::Values& values)
        { return std::get<array::Array>(values.getStorage()).flatten().get<std::vector<float>>(); };
        const auto rowsCalls = [](const RecordingConnection& connection)
        {
            const auto sent = connection.sent();
            return std::count_if(sent.begin(), sent.end(),
                                 [](const auto& metadata) { return carries(metadata, protocol::g_kReadRowsMetadata); });
        };
        HostOptions options;
        options.stage = s_kCubes;
        Host host(options);
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        auto connection =
            std::make_shared<RecordingConnection>(transport::GrpcConnection::create({ host.address }).getValue());
        remote::RemoteContextConfig config;
        config.connection = connection;
        config.simulationId = "sim";
        config.stageFree = true;
        auto made = remote::makeRemoteContext(config);
        REQUIRE(made.hasValue());
        auto context = made.getValue();
        const interfaces::Query boxes(std::vector<std::string>{ "/World/Box", "/World/Crate" });
        const std::vector<std::string> attributes{ "mass", "size" };
        const auto before = rowsCalls(*connection);
        const auto batch = context->readBatch(boxes, attributes);
        REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
        REQUIRE_EQ(batch.getValue().size(), 2);
        // The table read asks for rows once.
        CHECK_EQ(rowsCalls(*connection) - before, 1);
        CHECK_EQ(massOf(batch.getValue()[0]), std::vector<float>{ 2.5F, 4.0F });
        CHECK_EQ(std::get<array::Array>(batch.getValue()[1].getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 3.0, 2.0 });
        // The batch equals the densified table, which a second read of the context's table gives.
        const auto table = tableOf(context->readAttributes(boxes, attributes));
        REQUIRE_EQ(table.columns.size(), 2);
        REQUIRE(table.columns[0].rows[0].has_value());
        REQUIRE(table.columns[0].rows[1].has_value());
        CHECK_EQ(massOf(batch.getValue()[0]),
                 std::vector<float>{ table.columns[0].rows[0]->flatten().get<std::vector<float>>()[0],
                                     table.columns[0].rows[1]->flatten().get<std::vector<float>>()[0] });
        const auto again = rowsCalls(*connection);
        REQUIRE(context->readBatch(boxes, attributes).hasValue());
        CHECK_EQ(rowsCalls(*connection) - again, 1);
        CHECK(context->close());
    }

    TEST_CASE("A paused context host serves read() and tables live, with or without the opt-in")
    {
        // A derived pose: the live stage gives it, and the published state does not hold it.
        const std::string generated = "xform:local:translation";
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        Client optedIn(host.address, true);
        Client keyless(host.address, false);
        const auto live = keyless.data->read(box, generated);
        const auto keylessRows = tableOf(keyless.data->readAttributes(box, { generated, "mass" }));
        const auto rows = tableOf(optedIn.data->readAttributes(box, { generated, "mass" }));
        // The host reads the live stage for read() and for every table.
        REQUIRE_MESSAGE(live.hasValue(), (live ? std::string() : live.getError().message));
        const auto direct = host.context->read(box, generated);
        REQUIRE(direct.hasValue());
        CHECK(sameRow(std::get<array::Array>(live.getValue().getStorage()),
                      std::get<array::Array>(direct.getValue().getStorage())));
        for (const auto* table : { &keylessRows, &rows })
        {
            REQUIRE_EQ(table->columns.size(), 2);
            CHECK(table->columns[0].rows.at(0).has_value());
            REQUIRE(table->columns[1].rows.at(0).has_value());
            CHECK_EQ(table->columns[1].rows[0]->flatten().get<std::vector<float>>(), std::vector<float>{ 2.5F });
        }
    }

    TEST_CASE("A timestamped read before the first start reports zero, and a start that overtakes it its own times")
    {
        const interfaces::Query box(std::vector<std::string>{ "/World/Box" });
        for (const bool hostContext : { false, true })
        {
            // The run starts either before the server takes its mapping for the read, which it then reports by the
            // run's ordinals, or after, while the read waits: then the server took no mapping and reports the
            // ordinal before any, though the value it reads was published at a later step.
            for (const bool afterSnapshot : { false, true })
            {
                CAPTURE(hostContext);
                CAPTURE(afterSnapshot);
                HostOptions options;
                options.hooked = true;
                Host host(options);
                Client client(host.address, hostContext);
                const auto stable = client.data->readWithTimestamps(box, "mass");
                REQUIRE_MESSAGE(stable.hasValue(), (stable ? std::string() : stable.getError().message));
                CHECK_EQ(stable.getValue().timestamps, std::vector<interfaces::Timestamp>{ 0 });
                const auto local = host.context->readWithTimestamps(box, "mass");
                REQUIRE(local.hasValue());
                CHECK_EQ(local.getValue().timestamps, stable.getValue().timestamps);

                // A write while paused after the first start is the run's input, published at the next step.
                bool started = false;
                const auto start = [&]
                {
                    if (started)
                    {
                        return;
                    }
                    started = true;
                    std::thread(
                        [&]
                        {
                            CHECK(host.simulation->step(interfaces::Duration(25'000'000)));
                            CHECK(host.context->write(box, "mass", array::Array(std::vector<float>{ 7.0F })));
                            CHECK(host.simulation->step(interfaces::Duration(25'000'000)));
                        })
                        .join();
                };
                // The client reads the mapping, which it does not have yet, in a request of its own first.
                int mappingReads = 0;
                REQUIRE_FALSE(interfaces::details::progression::readTimeMapping(*client.data).hasValue());
                host.hooked->beforeMapping = [&] { ++mappingReads; };
                REQUIRE_FALSE(interfaces::details::progression::readTimeMapping(*client.data).hasValue());
                const int clientMappingReads = mappingReads;
                mappingReads = 0;
                if (afterSnapshot)
                {
                    host.hooked->before = start;
                }
                else
                {
                    host.hooked->beforeMapping = [&]
                    {
                        if (++mappingReads > clientMappingReads)
                        {
                            start();
                        }
                    };
                }
                const auto raced = client.data->readWithTimestamps(box, "mass");
                host.hooked->before = nullptr;
                host.hooked->beforeMapping = nullptr;
                REQUIRE(started);
                REQUIRE_MESSAGE(raced.hasValue(), (raced ? std::string() : raced.getError().message));
                const auto published = host.context->readWithTimestamps(box, "mass");
                REQUIRE(published.hasValue());
                CHECK_GT(published.getValue().timestamps.at(0), 0);
                CHECK_EQ(raced.getValue().timestamps, published.getValue().timestamps);
                CHECK_EQ(std::get<array::Array>(raced.getValue().values.getStorage()).flatten().get<std::vector<float>>(),
                         std::vector<float>{ 7.0F });
            }
        }
    }

    TEST_CASE("A joined context opts in for its reads and tables, not for its writes")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(25'000'000)));
        auto connection =
            std::make_shared<RecordingConnection>(transport::GrpcConnection::create({ host.address }).getValue());
        remote::RemoteContextConfig config;
        config.connection = connection;
        config.simulationId = "sim";
        config.stageFree = true;
        auto made = remote::makeRemoteContext(config);
        REQUIRE(made.hasValue());
        auto context = made.getValue();
        const interfaces::Query boxes(std::vector<std::string>{ "/World/Box", "/World/Crate" });
        const auto direct = host.context->readAttributes(boxes, { "mass", "ids" });
        REQUIRE(direct.hasValue());
        checkSameTable(tableOf(context->readAttributes(boxes, { "mass", "ids" })), direct.getValue());
        const auto afterTable = connection->sent().size();
        REQUIRE(context->read(boxes, "mass").hasValue());
        REQUIRE(context->readWithTimestamps(boxes, "mass").hasValue());
        const auto afterReads = connection->sent().size();
        REQUIRE(afterReads > afterTable);
        REQUIRE(context->write(boxes, "mass", array::Array(std::vector<float>{ 1.0F, 2.0F })).hasValue());
        const auto sent = connection->sent();
        REQUIRE(sent.size() > afterReads);
        for (size_t index = 0; index < sent.size(); ++index)
        {
            CAPTURE(index);
            CHECK_EQ(carries(sent[index], protocol::g_kHostContextMetadata), index < afterReads);
            // Only the table asks for rows.
            CHECK_EQ(carries(sent[index], protocol::g_kReadRowsMetadata), index < afterTable);
        }
        CHECK(context->close());
    }
}

TEST_SUITE("isaacsim.context.remote.peer_fake")
{
    TEST_CASE("A read of a peer's array rows of different lengths is refused as rows that cannot form one array")
    {
        PeerHost host;
        for (const auto* path : { "/World", "/World/Box", "/World/Crate" })
        {
            host.service.define(path, "Xform", {});
        }
        const auto ids = [](std::vector<int32_t> row)
        {
            const auto count = static_cast<int64_t>(row.size());
            interfaces::Values values(array::Array(std::move(row)).reshape(array::Shape({ 1, count })));
            values.setTypeName(std::string("int[]"));
            return values;
        };
        host.service.seed({ "/World/Box" }, "ids", ids({ 1, 2, 3 }));
        host.service.seed({ "/World/Crate" }, "ids", ids({ 4 }));
        host.service.step(25'000'000);
        const interfaces::Query both(std::vector<std::string>{ "/World/Box", "/World/Crate" });
        for (const bool hostContext : { false, true })
        {
            CAPTURE(hostContext);
            Client client(host.address, hostContext);
            for (const auto& time :
                 { std::optional<interfaces::Timestamp>{}, std::optional<interfaces::Timestamp>(10'000'000) })
            {
                CAPTURE(time.value_or(-1));
                const auto read = client.data->read(both, "ids", time);
                REQUIRE_FALSE(read.hasValue());
                CHECK_MESSAGE(interfaces::details::isIncompatibleRows(read.getError()), read.getError().message);
                const auto attribute = read.getError().details.find("attribute");
                REQUIRE(attribute != read.getError().details.end());
                CHECK_EQ(std::get<std::string>(attribute->second), "ids");
            }
            // One prim's row reads as its own array.
            const auto one = client.data->read(interfaces::Query(std::vector<std::string>{ "/World/Box" }), "ids");
            REQUIRE_MESSAGE(one.hasValue(), (one ? std::string() : one.getError().message));
            CHECK_EQ(std::get<array::Array>(one.getValue().getStorage()).shape()[1], 3);
        }
    }

    TEST_CASE("A stage-free context writes generated fields to a peer as given")
    {
        PeerHost host;
        for (const auto* path : { "/A", "/B" })
        {
            host.service.define(path, "Xform", { "PhysicsRigidBodyAPI" });
        }
        // Poses and link masses as a peer's run publishes them, raw.
        host.service.seed({ "/A", "/B" }, "rigid-body:transforms",
                          interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3, 0, 0, 1, 0, 4, 5, 6, 0, 1, 0, 0 })
                                                 .reshape(array::Shape({ 2, 7 }))));
        host.service.seed(
            { "/A", "/B" }, "articulation:masses",
            interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }).reshape(array::Shape({ 2, 3 }))));
        host.service.step(10'000'000);
        const auto context = host.join();
        const interfaces::Query ab(std::vector<std::string>{ "/A", "/B" });
        const interfaces::Query reversed(std::vector<std::string>{ "/B", "/A" });
        const auto numbers = [&](const interfaces::Query& paths, const std::string& attribute)
        {
            const auto values = context->read(paths, attribute);
            REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
            return std::get<array::Array>(values.getValue().getStorage())
                .toDtype(array::Dtype::Float32())
                .flatten()
                .get<std::vector<float>>();
        };

        // Writes go as given, so a peer stores each as a column under its own name. Positions only, for the bodies in
        // reverse order, replace the published seven-lane poses with three lanes; a masked update of the middle link's
        // mass is a column of its own, which leaves the published masses and is read back as written.
        REQUIRE(context->write(
            reversed, "rigid-body:transforms",
            interfaces::Values(
                array::Array(std::vector<float>{ 40, 41, 42, 30, 31, 32 }).reshape(array::Shape({ 2, 3 })))));
        const auto masked = array::Array(std::vector<float>{ 0, 0, 32, 1, 0, 0, 0, 0, 42, 1, 0, 0 });
        REQUIRE(context->write(
            reversed, "articulation:masses:masked", interfaces::Values(masked.reshape(array::Shape({ 2, 3, 2 })))));
        // A second write of either column for the same input is the peer's conflict, and changes nothing.
        const auto orientations = context->write(
            ab, "rigid-body:transforms",
            interfaces::Values(
                array::Array(std::vector<float>{ 0, 0, 0, 1, 0, 0, 0, 1 }).reshape(array::Shape({ 2, 4 }))));
        REQUIRE_FALSE(orientations.hasValue());
        CHECK_EQ(orientations.getError().code, interfaces::StatusCode::eWriteConflict);
        host.service.step(10'000'000);
        CHECK_EQ(numbers(ab, "rigid-body:transforms"), std::vector<float>{ 30, 31, 32, 40, 41, 42 });
        CHECK_EQ(numbers(ab, "articulation:masses"), std::vector<float>{ 1, 2, 3, 4, 5, 6 });
        CHECK_EQ(numbers(reversed, "articulation:masses:masked"), masked.get<std::vector<float>>());

        // A batch with values that have no wire form is refused before any request, so the peer takes none of it.
        const auto requests = host.service.writes();
        const auto unencodable = context->writeBatch(
            { { ab, "rigid-body:transforms",
                interfaces::Values(
                    array::Array(std::vector<float>{ 0, 0, 0, 1, 0, 0, 0, 1 }).reshape(array::Shape({ 2, 4 }))) },
              { ab, "articulation:dof-limits:masked",
                interfaces::Values(array::Array(std::vector<float>(16, 1.0F)).reshape(array::Shape({ 2, 1, 2, 4 }))) } });
        REQUIRE_FALSE(unencodable.hasValue());
        CHECK_EQ(unencodable.getError().code, interfaces::StatusCode::eInvalidArgument);
        // Nor is such a write retried with the type the peer stores, which would flatten a pose of rank four into one
        // that the peer takes.
        const auto flattened = context->write(
            ab, "rigid-body:transforms",
            interfaces::Values(array::Array(std::vector<float>(14, 1.0F)).reshape(array::Shape({ 2, 1, 1, 7 }))));
        REQUIRE_FALSE(flattened.hasValue());
        CHECK_EQ(flattened.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(host.service.writes(), requests);
        host.service.step(10'000'000);
        CHECK_EQ(numbers(ab, "rigid-body:transforms"), std::vector<float>{ 30, 31, 32, 40, 41, 42 });

        // A reserved name is refused in this process: its write never reaches the peer.
        const auto writes = host.service.writes();
        const auto reserved =
            context->write(ab, "__sp:requestedState", interfaces::Values(interfaces::Values::StringList{ "a", "b" }));
        REQUIRE_FALSE(reserved.hasValue());
        CHECK_EQ(reserved.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(host.service.writes(), writes);

        // After close() reads and writes are refused as retired, before they reach the peer.
        REQUIRE(context->close());
        const auto calls = host.service.calls();
        const auto read = context->read(ab, "articulation:masses");
        REQUIRE_FALSE(read.hasValue());
        CHECK(interfaces::details::isRunRetired(read.getError()));
        const auto closed = context->write(
            ab, "articulation:masses",
            interfaces::Values(array::Array(std::vector<float>{ 1, 1, 1, 1, 1, 1 }).reshape(array::Shape({ 2, 3 }))));
        REQUIRE_FALSE(closed.hasValue());
        CHECK(interfaces::details::isRunRetired(closed.getError()));
        CHECK_EQ(host.service.calls(), calls);
    }

    TEST_CASE("Untyped values of rank three travel as the tuple array of their shape, and others are refused unsent")
    {
        PeerHost host;
        for (const auto* path : { "/A", "/B" })
        {
            host.service.define(path, "Xform", {});
        }
        const auto context = host.join();
        const interfaces::Query ab(std::vector<std::string>{ "/A", "/B" });
        const auto values = [](const std::vector<int64_t>& shape, array::Dtype dtype)
        {
            int64_t count = 1;
            for (const auto extent : shape)
            {
                count *= extent;
            }
            std::vector<double> numbers(static_cast<size_t>(count));
            for (size_t index = 0; index < numbers.size(); ++index)
            {
                numbers[index] = static_cast<double>(index % 7);
            }
            return array::Array(numbers).reshape(array::Shape(shape)).toDtype(dtype);
        };
        int attribute = 0;

        // Tuples of two to four components of every tuple dtype, and float64 3x3 and 4x4 matrices, decode to the
        // shape and dtype they were written with.
        struct Typed
        {
            array::Dtype dtype;
            int64_t width;
        };
        std::vector<Typed> typed;
        for (const auto& dtype :
             { array::Dtype::Float16(), array::Dtype::Float32(), array::Dtype::Float64(), array::Dtype::Int32() })
        {
            for (int64_t width = 2; width <= 4; ++width)
            {
                typed.push_back({ dtype, width });
            }
        }
        typed.push_back({ array::Dtype::Float64(), 9 });
        typed.push_back({ array::Dtype::Float64(), 16 });
        for (const auto& [dtype, width] : typed)
        {
            CAPTURE(dtype.toString());
            CAPTURE(width);
            const auto name = "custom:typed" + std::to_string(attribute++);
            const auto written = values({ 2, 3, width }, dtype);
            const auto sent = context->write(ab, name, interfaces::Values(written));
            REQUIRE_MESSAGE(sent.hasValue(), (sent ? std::string() : sent.getError().message));
            host.service.step(1);
            const auto read = context->read(ab, name);
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            const auto& stored = std::get<array::Array>(read.getValue().getStorage());
            CHECK_EQ(stored.shape().shape(), written.shape().shape());
            CHECK_EQ(stored.dtype(), dtype);
            CHECK_EQ(stored.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>(),
                     written.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>());
        }

        // Every other untyped value of rank three or more has no wire form, so no request is sent for it.
        struct Refused
        {
            std::vector<int64_t> shape;
            array::Dtype dtype;
        };
        const std::vector<Refused> refused{
            { { 2, 3, 1 }, array::Dtype::Float32() }, // one component decodes without its axis
            { { 2, 3, 0 }, array::Dtype::Float32() },
            { { 0, 3, 2 }, array::Dtype::Float32() }, // an empty column decodes without its rows' length
            { { 2, 3, 5 }, array::Dtype::Float32() },
            { { 2, 3, 9 }, array::Dtype::Float32() }, // matrices are float64
            { { 2, 3, 2, 2 }, array::Dtype::Float32() },
            { { 2, 3, 2 }, array::Dtype::UInt8() },
            { { 2, 3, 2 }, array::Dtype::Bool() },
            { { 2, 3, 2 }, array::Dtype::Int64() },
            { { 2, 3, 2 }, array::Dtype::UInt32() },
            { { 2, 3, 2 }, array::Dtype::UInt64() },
            { { 2, 3, 2 }, array::Dtype::Int16() },
        };
        const auto requests = host.service.writes();
        for (const auto& [shape, dtype] : refused)
        {
            CAPTURE(dtype.toString());
            CAPTURE(shape.size());
            const auto paths = shape[0] == 0 ? interfaces::Query(std::vector<std::string>{}) : ab;
            const auto sent = context->write(paths, "custom:refused", interfaces::Values(values(shape, dtype)));
            REQUIRE_FALSE(sent.hasValue());
            CHECK_EQ(sent.getError().code, StatusCode::eInvalidArgument);
            CHECK_NE(sent.getError().message.find("have no wire form"), std::string::npos);
        }
        CHECK_EQ(host.service.writes(), requests);
    }

    TEST_CASE("A stage-free write of an entity-scoped engine name reads nothing first, and a declared name is typed")
    {
        PeerHost host;
        host.service.define("/Robot", "Xform", { "PhysicsArticulationRootAPI" });
        host.service.define("/Box", "Cube", {});
        host.service.step(10'000'000);
        const auto context = host.join();
        const interfaces::Query robot(std::vector<std::string>{ "/Robot" });
        const auto reads = [&] { return host.service.calls() - host.service.writes(); };

        // No schema declares a name of an entity scope, so each write is one request and no read of the host's prims.
        for (const std::string name :
             { "articulation:dof-position-targets", "rigid-body:velocities", "surface-deformable-body:nodal-positions",
               "volume-deformable-body:nodal-positions" })
        {
            CAPTURE(name);
            const auto readsBefore = reads();
            const auto writesBefore = host.service.writes();
            const auto written = context->write(
                robot, name,
                interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3 }).reshape(array::Shape({ 1, 3 }))));
            REQUIRE_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
            CHECK_EQ(host.service.writes() - writesBefore, 1);
            CHECK_EQ(reads() - readsBefore, 0);
        }

        // A name a schema declares is still looked up on the host and written with its declared type.
        const interfaces::Query box(std::vector<std::string>{ "/Box" });
        const auto readsBefore = reads();
        const auto sized = context->write(box, "size", interfaces::Values(array::Array(std::vector<float>{ 3 })));
        REQUIRE_MESSAGE(sized.hasValue(), (sized ? std::string() : sized.getError().message));
        CHECK_GT(reads() - readsBefore, 0);
        host.service.step(10'000'000);
        const auto stored = context->read(box, "size");
        REQUIRE_MESSAGE(stored.hasValue(), (stored ? std::string() : stored.getError().message));
        CHECK_EQ(stored.getValue().getTypeName().value_or("untyped"), "double");
        CHECK_EQ(std::get<array::Array>(stored.getValue().getStorage()).dtype(), array::Dtype::Float64());
        CHECK(context->close());
    }
}

namespace
{

/** @brief A number in the shortest form that converts back to it, the same in every locale. */
std::string numberText(double number)
{
    char formatted[32];
    const auto converted = std::to_chars(formatted, formatted + sizeof(formatted), number);
    return std::string(formatted, converted.ptr);
}

/** @brief Values as short text: their type name, and their strings or their numbers with dtype and shape. */
std::string valuesText(const interfaces::Values& values)
{
    std::string text = values.getTypeName().value_or("untyped");
    if (const auto* strings = std::get_if<interfaces::Values::StringList>(&values.getStorage()))
    {
        for (const auto& entry : *strings)
        {
            text += " '" + entry + "'";
        }
        return text;
    }
    if (const auto* numbers = std::get_if<array::Array>(&values.getStorage()))
    {
        text += " " + numbers->dtype().toString() + " " + numbers->shape().toString();
        for (const auto number : numbers->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>())
        {
            text += " " + numberText(number);
        }
        return text;
    }
    return text + " other";
}

/** @brief A wire column as short text, or why it does not decode. */
std::string columnText(const wire::ValueColumn& column)
{
    const auto decoded = protocol::decodeValues(column);
    return decoded ? valuesText(decoded.getValue()) :
                     "undecodable " + std::to_string(static_cast<int>(decoded.getError().code));
}

/** @brief A filter as short text: each predicate's attribute, operation and operand. */
std::string filterText(const wire::Filter& filter)
{
    const auto query = protocol::decodeFilter(filter);
    if (!query)
    {
        return "undecodable";
    }
    std::string text;
    for (const auto& predicate : interfaces::details::QueryAccess::predicates(query.getValue()))
    {
        text += (text.empty() ? "" : " and ") + std::string(predicate.negated ? "not " : "") + predicate.attribute +
                " op " + std::to_string(static_cast<int>(predicate.operation));
        if (const auto* listed = std::get_if<std::vector<std::string>>(&predicate.operand))
        {
            for (const auto& entry : *listed)
            {
                text += " " + entry;
            }
        }
    }
    return text;
}

/** @brief A caller-visible outcome as text: success, or the status code, message and details. */
std::string outcomeText(const interfaces::Result<void>& result)
{
    if (result)
    {
        return "ok";
    }
    const auto& status = result.getError();
    std::string text = "code " + std::to_string(static_cast<int>(status.code)) + " '" + status.message + "'";
    for (const auto& [name, value] : status.details)
    {
        text += " " + name + "=";
        std::visit(
            [&](const auto& entry)
            {
                using Entry = std::decay_t<decltype(entry)>;
                if constexpr (std::is_same_v<Entry, std::string>)
                {
                    text += entry;
                }
                else if constexpr (std::is_same_v<Entry, double>)
                {
                    text += numberText(entry);
                }
                else
                {
                    text += std::to_string(entry);
                }
            },
            value);
    }
    return text;
}

/**
 * @brief A connection that forwards every call and, while armed, records the calls one thread makes: each request in
 * short, in order, with its outcome. It can hold that thread's next write before forwarding it, until released.
 */
class TranscriptConnection final : public protocol::IWorldStateConnection
{
public:
    explicit TranscriptConnection(std::shared_ptr<protocol::IWorldStateConnection> inner) : m_inner(std::move(inner))
    {
    }

    protocol::Capabilities getCapabilities() const noexcept override
    {
        return m_inner->getCapabilities();
    }

    std::unique_ptr<protocol::IClientCall> prepareCall(protocol::CallOptions options) override
    {
        return m_inner->prepareCall(std::move(options));
    }

    protocol::CallStatus readWorldState(protocol::IClientCall& call,
                                        const wire::ReadWorldStateRequest& request,
                                        wire::ReadWorldStateResponse& response) override
    {
        const auto status = m_inner->readWorldState(call, request, response);
        if (_recorded())
        {
            const auto& read = request.read();
            std::string text = "read";
            for (const auto& attribute : read.select())
            {
                text += " " + attribute;
            }
            text += " where " + filterText(read.filter()) + " history " + std::to_string(read.history());
            if (read.simulation_time_range().has_start_simulation_time_ns())
            {
                text += " from " + std::to_string(read.simulation_time_range().start_simulation_time_ns());
            }
            if (read.simulation_time_range().has_simulation_time_ns())
            {
                text += " to " + std::to_string(read.simulation_time_range().simulation_time_ns());
            }
            _note(text, status);
        }
        return status;
    }

    protocol::CallStatus writeWorldState(protocol::IClientCall& call,
                                         const wire::WriteWorldStateRequest& request,
                                         wire::WriteWorldStateResponse& response) override
    {
        const bool recorded = _recorded();
        if (recorded)
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            if (std::exchange(m_holdNextWrite, false))
            {
                m_held = true;
                m_changed.notify_all();
                m_changed.wait(lock, [&] { return m_released; });
            }
        }
        const auto status = m_inner->writeWorldState(call, request, response);
        if (recorded)
        {
            std::string text = "write";
            if (request.has_simulation_time_ns())
            {
                text += " at " + std::to_string(request.simulation_time_ns());
            }
            for (const auto& operation : request.write())
            {
                const auto& update = operation.update();
                text += " | " + columnText(update.keys().values());
                if (update.has_simulation_time_ns())
                {
                    text += " at " + std::to_string(update.simulation_time_ns());
                }
                for (const auto& column : update.values())
                {
                    text += "; " + column.attribute().attribute_name() + " " + columnText(column.values());
                }
            }
            _note(text, status);
        }
        return status;
    }

    protocol::CallStatus readSimulationTime(protocol::IClientCall& call,
                                            const wire::ReadSimulationTimeRequest& request,
                                            wire::ReadSimulationTimeResponse& response) override
    {
        const auto status = m_inner->readSimulationTime(call, request, response);
        if (_recorded())
        {
            _note("time", status);
        }
        return status;
    }

    /** @brief Start recording the calls of a thread, by default the calling one, from an empty transcript. */
    void arm(std::thread::id thread = std::this_thread::get_id())
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_thread = thread;
        m_transcript.clear();
    }

    /** @brief Stop recording, and return what was recorded. */
    std::vector<std::string> disarm()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_thread = std::thread::id();
        return std::move(m_transcript);
    }

    /** @brief Hold the recorded thread's next write before it is forwarded, until release(). */
    void holdNextWrite()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_holdNextWrite = true;
        m_held = false;
        m_released = false;
    }

    /** @brief Wait until a write is held; false if none is within the time. */
    bool waitHeld(std::chrono::milliseconds within)
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        return m_changed.wait_for(lock, within, [&] { return m_held; });
    }

    /** @brief Forward a held write. */
    void release()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_released = true;
        m_changed.notify_all();
    }

private:
    bool _recorded() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_thread != std::thread::id() && m_thread == std::this_thread::get_id();
    }

    void _note(const std::string& request, const protocol::CallStatus& status)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_transcript.push_back(request + " -> " + std::to_string(static_cast<int>(status.code)) +
                               (status.ok() ? std::string() : " '" + status.message + "'"));
    }

    std::shared_ptr<protocol::IWorldStateConnection> m_inner;
    mutable std::mutex m_mutex;
    std::condition_variable m_changed;
    std::thread::id m_thread;
    std::vector<std::string> m_transcript;
    bool m_holdNextWrite = false;
    bool m_held = false;
    bool m_released = false;
};

/**
 * @brief An articulation of two prismatic joints, whose link masses a peer publishes, a rigid body whose pose it
 * publishes, and one whose pose it does not.
 */
constexpr char g_kFacadeStage[] = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "World"
{
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "End" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/Robot/Base>
            rel physics:body1 = </World/Robot/Link>
            float physics:lowerLimit = -1
            float physics:upperLimit = 1
            float physxJoint:maxJointVelocity = 10
        }
        def PhysicsPrismaticJoint "Push" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/Robot/Link>
            rel physics:body1 = </World/Robot/End>
            float physics:lowerLimit = -2
            float physics:upperLimit = 2
            float physxJoint:maxJointVelocity = 20
        }
    }
    def Xform "Published" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Derived" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 2
    }
}
)usda";

/**
 * @brief A peer that holds the prims of g_kFacadeStage and publishes the pose of /World/Published only, and a context
 * of its simulation over a TranscriptConnection: stage-free, or a simulating companion over that stage.
 */
struct FacadePeer
{
    explicit FacadePeer(bool stageFree)
    {
        for (const auto* path : { "/World", "/World/Robot/Base", "/World/Robot/Link", "/World/Robot/End" })
        {
            host.service.define(path, "Xform", {});
        }
        host.service.define("/World/Robot", "Xform", { "PhysicsArticulationRootAPI" });
        for (const auto* joint : { "/World/Robot/Slide", "/World/Robot/Push" })
        {
            host.service.define(joint, "PhysicsPrismaticJoint", { "PhysxJointAPI" });
        }
        host.service.define("/World/Published", "Xform", { "PhysicsRigidBodyAPI" });
        host.service.define("/World/Derived", "Xform", { "PhysicsRigidBodyAPI", "PhysicsMassAPI" });
        host.service.seed(
            { "/World/Published" }, "rigid-body:transforms",
            interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3, 0, 0, 0, 1 }).reshape(array::Shape({ 1, 7 }))));
        host.service.seed(
            { "/World/Derived" }, "physics:mass", interfaces::Values(array::Array(std::vector<float>{ 2 })));
        host.service.seed(
            { "/World/Robot" }, "articulation:masses",
            interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3 }).reshape(array::Shape({ 1, 3 }))));
        host.service.step(10'000'000);
        connection =
            std::make_shared<TranscriptConnection>(transport::GrpcConnection::create({ host.address }).getValue());
        remote::RemoteContextConfig config;
        config.connection = connection;
        config.simulationId = "sim";
        config.stageFree = stageFree;
        auto made = remote::makeRemoteContext(config);
        REQUIRE_MESSAGE(made.hasValue(), (made ? std::string() : made.getError().message));
        context = made.getValue();
        if (!stageFree)
        {
            REQUIRE(context->create(interfaces::StageSource(interfaces::SerializedUsd{ g_kFacadeStage, std::nullopt })));
            REQUIRE(context->finalize());
            REQUIRE(context->isSimulating());
        }
    }

    /** @brief Run a call on this thread and record it: its requests in order, then its caller-visible outcome. */
    std::string record(const std::string& name, const std::function<interfaces::Result<void>()>& call)
    {
        connection->arm();
        const auto outcome = call();
        std::string text = name + "\n";
        for (const auto& line : connection->disarm())
        {
            text += "  " + line + "\n";
        }
        return text + "  => " + outcomeText(outcome) + "\n";
    }

    PeerHost host;
    std::shared_ptr<TranscriptConnection> connection;
    std::shared_ptr<remote::RemoteContext> context;
};

/** @brief Numbers of a write. */
interfaces::Values floats(std::vector<float> numbers, std::vector<int64_t> shape)
{
    return interfaces::Values(array::Array(std::move(numbers)).reshape(array::Shape(std::move(shape))));
}

/** @brief Each case of writes a context submits through its joined simulation, recorded. */
std::string facadeTranscripts(bool stageFree)
{
    const interfaces::Query published(std::vector<std::string>{ "/World/Published" });
    const interfaces::Query derived(std::vector<std::string>{ "/World/Derived" });
    const interfaces::Query robot(std::vector<std::string>{ "/World/Robot" });
    const auto pose = [] { return floats({ 4, 5, 6 }, { 1, 3 }); };
    std::string text;
    {
        FacadePeer peer(stageFree);
        auto& context = *peer.context;
        if (stageFree)
        {
            // Each case writes its own attribute, as all go to the same input position.
            text += peer.record(
                "untyped plain write", [&] { return context.write(published, "untyped", floats({ 1 }, { 1 })); });
            text += peer.record("typed plain write",
                                [&]
                                {
                                    auto typed = floats({ 2 }, { 1 });
                                    typed.setTypeName(std::string("float"));
                                    return context.write(published, "typed", std::move(typed));
                                });
            text += peer.record("reserved path", [&]
                                { return context.write(interfaces::Query("/__sp"), "weight", floats({ 1 }, { 1 })); });
            text += peer.record(
                "reserved attribute", [&] { return context.write(published, "__sp:weight", floats({ 1 }, { 1 })); });
            text += peer.record("batch of several columns",
                                [&]
                                {
                                    return context.writeBatch({ { published, "batched", floats({ 3 }, { 1 }) },
                                                                { derived, "batched", floats({ 4 }, { 1 }) } });
                                });
        }
        text += peer.record(
            "published generated field", [&] { return context.write(published, "rigid-body:transforms", pose()); });
        text += peer.record(
            "derived generated pose", [&] { return context.write(derived, "rigid-body:transforms", pose()); });
        text += peer.record("derived generated masses",
                            [&] {
                                return context.write(derived, "rigid-body:masses", floats({ 3 }, { 1, 1 }));
                            });
        text += peer.record(
            "all-masked edit",
            [&] {
                return context.write(robot, "articulation:masses:masked", floats({ 7, 0, 8, 0, 9, 0 }, { 1, 3, 2 }));
            });
        // The peer publishes no joint field. A companion maps an edit of one to the stage columns it changes; a
        // stage-free context has no stage to map it with, and submits to the host's run only an edit of a field the
        // peer publishes.
        text += peer.record("articulation edit of no column",
                            [&] {
                                return context.write(robot, "articulation:dof-max-velocities:masked",
                                                     floats({ 5, 0, 6, 0 }, { 1, 2, 2 }));
                            });
        text +=
            peer.record("articulation edit of one column",
                        [&] {
                            return context.write(robot, "articulation:dof-max-velocities", floats({ 5, 6 }, { 1, 2 }));
                        });
        text += peer.record(
            "articulation edit of several columns",
            [&] {
                return context.write(robot, "articulation:dof-limits", floats({ -3, 3, -4, 4 }, { 1, 2, 2 }));
            });
        if (stageFree)
        {
            text += peer.record(
                "articulation edit of one published cell", [&]
                { return context.write(robot, "articulation:masses:masked", floats({ 7, 1, 0, 0, 0, 0 }, { 1, 3, 2 })); });
        }
    }
    // Writes after this process's part of the run changed, each on its own context. A companion submits only generated
    // fields to the host's run.
    const auto write = [&](remote::RemoteContext& context, bool reserved)
    {
        if (!stageFree)
        {
            return context.write(published, "rigid-body:transforms", pose());
        }
        return reserved ? context.write(published, "__sp:weight", floats({ 1 }, { 1 })) :
                          context.write(published, "weight", floats({ 1 }, { 1 }));
    };
    {
        FacadePeer peer(stageFree);
        peer.context->getSimulation()->stop();
        text += peer.record("left run", [&] { return write(*peer.context, false); });
        if (stageFree)
        {
            text += peer.record("left run and reserved name", [&] { return write(*peer.context, true); });
        }
    }
    {
        FacadePeer peer(stageFree);
        peer.context->getSimulation()->fail(interfaces::Status{ StatusCode::eDataLoss, "this process broke", {} });
        text += peer.record("retained failure", [&] { return write(*peer.context, false); });
        if (stageFree)
        {
            text += peer.record("retained failure and reserved name", [&] { return write(*peer.context, true); });
        }
    }
    {
        FacadePeer peer(stageFree);
        REQUIRE(peer.context->getSimulation()->close());
        text += peer.record("after close", [&] { return write(*peer.context, false); });
    }
    {
        // The write passed its checks and is held before it reaches the peer while the simulation closes.
        FacadePeer peer(stageFree);
        peer.connection->holdNextWrite();
        std::promise<std::thread::id> writer;
        auto writing = std::async(std::launch::async,
                                  [&]
                                  {
                                      peer.connection->arm();
                                      writer.set_value(std::this_thread::get_id());
                                      const auto outcome = write(*peer.context, false);
                                      return std::make_pair(outcome, peer.connection->disarm());
                                  });
        writer.get_future().wait();
        // Declared before the release below, so a failed check releases the held write before the futures are
        // joined, and fails instead of hanging.
        std::future<interfaces::Result<void>> closing;
        struct ReleaseOnExit
        {
            TranscriptConnection& connection;
            ~ReleaseOnExit()
            {
                connection.release();
            }
        } releaseOnExit{ *peer.connection };
        REQUIRE(peer.connection->waitHeld(10s));
        // close() returns while the write is held; were it to wait for the write, the check fails after a bound.
        closing = std::async(std::launch::async, [&] { return peer.context->getSimulation()->close(); });
        const bool closedWhileHeld = closing.wait_for(10s) == std::future_status::ready;
        peer.connection->release();
        CHECK_MESSAGE(closedWhileHeld, "close() waited for the write in flight");
        const auto closed = closing.get();
        const auto [outcome, transcript] = writing.get();
        text += "in flight at close\n";
        for (const auto& line : transcript)
        {
            text += "  " + line + "\n";
        }
        text += "  => " + outcomeText(outcome) + "\n  close => " + outcomeText(closed) + "\n";
    }
    return text;
}

} // namespace

TEST_SUITE("isaacsim.context.remote.facade_transcripts")
{
    TEST_CASE("A context's writes to the host's run send the recorded requests and return the recorded results")
    {
        for (const bool stageFree : { true, false })
        {
            CAPTURE(stageFree);
            const auto fileName = std::string("facade_transcripts/") + (stageFree ? "stage_free" : "companion") + ".txt";
            const auto text = facadeTranscripts(stageFree);
            if (const char* record = std::getenv("ISAACSIM_RECORD_FACADE_TRANSCRIPTS"))
            {
                const auto path = std::filesystem::path(record) / fileName;
                std::filesystem::create_directories(path.parent_path());
                std::ofstream file(path, std::ios::binary);
                REQUIRE_MESSAGE(file.is_open(), "cannot write " << path.string());
                file << text;
                file.close();
                REQUIRE_MESSAGE(!file.fail(), "cannot write " << path.string());
                MESSAGE("recorded " << path.string());
                continue;
            }
            const auto path = isaacsim::common::test::resolveResourcePath("isaacsim.context.remote", fileName);
            std::ifstream file(path, std::ios::binary);
            std::string golden((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
            golden.erase(std::remove(golden.begin(), golden.end(), '\r'), golden.end());
            CHECK_MESSAGE(golden == text, "transcripts differ from " << path << ":\n" << text);
        }
    }

    TEST_CASE(
        "Once its joined simulation's close() is admitted, a context refuses every data call as retired, sending "
        "nothing")
    {
        const interfaces::Query published(std::vector<std::string>{ "/World/Published" });
        const auto pose = floats({ 4, 5, 6, 0, 0, 0, 1 }, { 1, 7 });
        for (const bool stageFree : { true, false })
        {
            for (const bool closeContext : { true, false })
            {
                CAPTURE(stageFree);
                CAPTURE(closeContext);
                FacadePeer peer(stageFree);
                auto& context = *peer.context;
                auto simulation = context.getSimulation();
                // A timed read keeps the run's mapping, which a later timed read would use without a request; the
                // simulation's time is the host's before close.
                REQUIRE(context.read(published, "rigid-body:transforms", 1'000'000));
                CHECK_GT(simulation->getCurrentTime(), 0);
                REQUIRE((closeContext ? context.close() : simulation->close()));
                const auto calls = peer.host.service.calls();
                std::vector<interfaces::Status> refusals;
                const auto note = [&](const auto& result)
                {
                    REQUIRE_FALSE(result.hasValue());
                    refusals.push_back(result.getError());
                };
                note(context.read(published, "rigid-body:transforms", std::nullopt));
                note(context.read(published, "rigid-body:transforms", 1'000'000));
                note(context.read(interfaces::Query(std::vector<std::string>{}), "rigid-body:transforms", std::nullopt));
                note(context.readColumns(published, "rigid-body:transforms", { 0 }, std::nullopt));
                note(context.readWithTimestamps(published, "rigid-body:transforms", std::nullopt));
                note(context.readAttributes(published, { "rigid-body:transforms" }, std::nullopt));
                note(context.readBatch(published, { "rigid-body:transforms" }, std::nullopt));
                note(context.write(published, "rigid-body:transforms", pose, std::nullopt));
                note(context.write(
                    interfaces::Query(std::vector<std::string>{}), "weight", floats({}, { 0 }), std::nullopt));
                note(context.writeBatch({ { published, "rigid-body:transforms", pose } }, std::nullopt));
                if (stageFree)
                {
                    note(context.isA(published, "Xform"));
                }
                for (const auto& refusal : refusals)
                {
                    CAPTURE(refusal.message);
                    CHECK(interfaces::details::isRunRetired(refusal));
                }
                CHECK_EQ(simulation->getCurrentTime(), 0);
                // stop() and fail() after the close leave the process's outcome as the close left it.
                const auto state = simulation->getState();
                simulation->stop();
                simulation->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "late", {} });
                CHECK_EQ(simulation->getState(), state);
                CHECK_EQ(peer.host.service.calls(), calls);
            }
        }
    }
}
