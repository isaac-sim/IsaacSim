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
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>

#include <FakeConnection.hpp>
#include <FakeSimulation.hpp>
#include <IsaacSimTest.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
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
using isaacsim::testing::FakeConnection;

// A joined context is a context that client APIs accept, with data access, prim authoring and stage operations.
static_assert(std::is_base_of_v<interfaces::IContext, remote::RemoteContext>);
static_assert(std::is_base_of_v<interfaces::IData, remote::RemoteContext>);
static_assert(std::is_base_of_v<interfaces::IPrim, remote::RemoteContext>);
static_assert(std::is_base_of_v<interfaces::IStage, remote::RemoteContext>);

namespace
{

const interfaces::Paths g_kBody = std::vector<std::string>{ "/Body" };

/** @brief A gRPC connection to an address; nothing is sent before the first call. */
std::shared_ptr<transport::GrpcConnection> connectTo(const std::string& target)
{
    auto created = transport::GrpcConnection::create({ target });
    REQUIRE(created.hasValue());
    return created.getValue();
}

interfaces::Values number(double value)
{
    return interfaces::Values(array::Array(std::vector<double>{ value }));
}

double numberOf(const interfaces::Result<interfaces::Values>& values)
{
    REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
    return std::get<array::Array>(values.getValue().getStorage()).flatten().get<std::vector<double>>().front();
}

/** @brief A host simulation over its own stage with /Body, run by a clock participant and served. */
struct Host
{
    explicit Host(int64_t importedStage = -1)
        : stageId(importedStage < 0 ? ovstage::createSimulationStage() : importedStage)
    {
        if (importedStage < 0)
        {
            ovstage::definePrim(stageId, "/Body", "Xform");
        }
        simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
        // A run needs a participant; the clock only steps.
        REQUIRE(simulation->attachParticipant("clock", false, 1));
        auto view = simulation->bindView({ "clock", interfaces::RationalRate{ 100, 1 } }).getValue();
        clock = std::async(std::launch::async,
                           [view]
                           {
                               while (view->step().getValue())
                               {
                               }
                           });
        listener = transport::GrpcListener::create({}).getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { listener };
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
        simulation->stop();
        clock.get();
        (void)simulation->close();
        simulation.reset();
        context.reset();
        ovstage::closeStage(stageId);
    }

    /** @brief The host's value of an attribute, as its context reads the state of the current time. */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths, std::string_view attribute) const
    {
        return context->read(paths, attribute, simulation->getCurrentTime());
    }

    /** @brief Input to the host's run at its earliest open input position, which a paused run keeps until it steps. */
    void seed(const interfaces::Query& paths, std::string_view attribute, const interfaces::Values& values) const
    {
        REQUIRE(simulation->inspectTiming().getValue().nextInputTime.has_value());
        REQUIRE(context->write(paths, attribute, values));
    }

    remote::RemoteContextConfig config() const
    {
        remote::RemoteContextConfig settings;
        settings.connection = connectTo("127.0.0.1:" + std::to_string(listener->getPort()));
        settings.simulationId = "sim";
        return settings;
    }

    int64_t stageId;
    std::shared_ptr<runtime::Simulation> simulation;
    /** @brief The host's context over its stage, through which the server serves the run. */
    std::shared_ptr<isaacsim::context::local::LocalContext> context;
    std::shared_ptr<transport::GrpcListener> listener;
    std::unique_ptr<server::SimulationServer> grpcServer;
    std::future<void> clock;
};

} // namespace

TEST_SUITE("isaacsim.context.remote")
{
    TEST_CASE("The settings of a joined simulation are checked when the context is made")
    {
        remote::RemoteContextConfig config;
        config.simulationId = "sim";
        CHECK_EQ(remote::makeRemoteContext(config).getError().code, StatusCode::eInvalidArgument);
        config.connection = connectTo("127.0.0.1:1");
        config.accessToken = "short";
        CHECK_EQ(remote::makeRemoteContext(config).getError().code, StatusCode::eInvalidArgument);
        config.accessToken.clear();
        config.deadline = 0ms;
        CHECK_EQ(remote::makeRemoteContext(config).getError().code, StatusCode::eInvalidArgument);
        config.deadline = 1s;
        auto made = remote::makeRemoteContext(config);
        REQUIRE(made.hasValue());
        CHECK_FALSE(made.getValue()->isSimulating());
        CHECK_EQ(made.getValue()->getStageId(), -1);
        CHECK_UNARY(made.getValue()->getConfig().connection == config.connection);
    }

    TEST_CASE("A stage-free context rejects settings that require a stage")
    {
        remote::RemoteContextConfig config;
        config.simulationId = "sim";
        config.stageFree = true;
        const auto connection = std::make_shared<FakeConnection>();
        config.connection = connection;
        REQUIRE(remote::makeRemoteContext(config));
        auto borrowed = remote::makeRemoteContext(config, -1, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE_FALSE(borrowed);
        CHECK_EQ(borrowed.getError().code, StatusCode::eInvalidArgument);

        config.syncedInputs = { { { "/Body" }, "mass" } };
        auto synced = remote::makeRemoteContext(config);
        REQUIRE_FALSE(synced);
        CHECK_EQ(synced.getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(connection->prepared.load(), 0);
    }

    TEST_CASE("Stage-free type checks report when the host does not support hierarchy predicates")
    {
        const auto host = std::make_shared<isaacsim::testing::FakeSimulation>();
        REQUIRE(host->write(interfaces::Query(g_kBody), "mass", number(1.0), 0));
        auto listener = transport::GrpcListener::create({});
        REQUIRE(listener);
        server::SimulationServerConfig serverConfig;
        serverConfig.simulationId = "sim";
        serverConfig.listeners = { listener.getValue() };
        auto started = server::SimulationServer::start(host, host, serverConfig);
        REQUIRE(started);

        remote::RemoteContextConfig config;
        config.connection = connectTo("127.0.0.1:" + std::to_string(listener.getValue()->getPort()));
        config.simulationId = serverConfig.simulationId;
        config.stageFree = true;
        auto context = remote::makeRemoteContext(config);
        REQUIRE(context);
        REQUIRE(context.getValue()->read(g_kBody, "usd-path"));
        auto checked = context.getValue()->isA(g_kBody, "Xform");
        REQUIRE_FALSE(checked);
        CHECK_EQ(checked.getError().code, StatusCode::eNotSupported);
    }

    TEST_CASE("Stage-free writes preserve the declared or stored type of a color array")
    {
        const int64_t stageId = ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER "def Cube \"Body\" {}\n");
        REQUIRE_GE(stageId, 0);
        Host host(stageId);
        auto config = host.config();
        config.stageFree = true;
        auto context = remote::makeRemoteContext(config);
        REQUIRE(context);
        const auto query = interfaces::Query(g_kBody);
        constexpr auto attribute = "primvars:displayColor";
        constexpr interfaces::Duration tick{ 10'000'000 };
        const auto color = [](float red)
        {
            return interfaces::Values(array::Array(std::vector<float>{ red, 0.25F, 0.5F })
                                          .reshape(array::Shape({ int64_t{ 1 }, int64_t{ 1 }, int64_t{ 3 } })));
        };
        REQUIRE(host.simulation->step(tick));
        {
            // The host stores no color yet, which the context could otherwise derive from a schema fallback.
            const auto access = ovstage::lookupRunAccess(host.stageId).access;
            REQUIRE(access != nullptr);
            const auto lease = access->acquire();
            REQUIRE(lease);
            const auto stored = ovstage::readPublished(host.stageId, query, attribute, std::nullopt);
            REQUIRE_FALSE(stored);
            CHECK_EQ(interfaces::details::getAbsence(stored.getError()), interfaces::details::Absence::eAttribute);
        }
        std::string expectedType = "color3f_array";
        SUBCASE("The first write uses the schema's color role")
        {
        }
        SUBCASE("An existing property keeps its different stored role")
        {
            expectedType = "float3_array";
            auto seed = color(0.0F);
            seed.setTypeName(expectedType);
            REQUIRE(context.getValue()->write(query, attribute, std::move(seed)));
            REQUIRE(host.simulation->step(tick));
        }
        const auto written = context.getValue()->write(query, attribute, color(0.75F));
        REQUIRE_MESSAGE(written, (written ? std::string() : written.getError().message));
        REQUIRE(host.simulation->step(tick));
        const auto stored = context.getValue()->read(query, attribute);
        REQUIRE(stored);
        CHECK_EQ(stored.getValue().getTypeName(), expectedType);
        const auto& numbers = std::get<array::Array>(stored.getValue().getStorage());
        CHECK_EQ(numbers.flatten().get<std::vector<float>>().front(), 0.75F);
    }

    TEST_CASE("A type a client names is checked against the stored type during a run; untyped rows keep their layout")
    {
        const int64_t stageId =
            ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER
                                           "def Xform \"Body\"\n{\n    custom double3 d3 = (1, 2, 3)\n"
                                           "    custom token t = \"x\"\n"
                                           "    custom float4[] f4a = [(1, 2, 3, 4), (5, 6, 7, 8)]\n}\n");
        REQUIRE_GE(stageId, 0);
        Host host(stageId);
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        auto stageFreeConfig = host.config();
        stageFreeConfig.stageFree = true;
        auto stageFree = remote::makeRemoteContext(stageFreeConfig).getValue();
        auto companion = remote::makeRemoteContext(host.config()).getValue();
        REQUIRE(companion->create());
        REQUIRE(companion->definePrim(g_kBody, "Xform"));
        REQUIRE(companion->finalize());
        // Named types whose values travel in the arm of untyped values: the host must not take them as untyped.
        interfaces::Values doubles(
            array::Array(std::vector<double>{ 4, 5, 6 }).reshape(array::Shape({ int64_t{ 1 }, int64_t{ 3 } })));
        doubles.setTypeName(std::string("double[]"));
        interfaces::Values text(interfaces::Values::StringList{ "y" });
        text.setTypeName(std::string("string"));
        for (const auto& [attribute, values] :
             std::vector<std::pair<std::string, interfaces::Values>>{ { "d3", doubles }, { "t", text } })
        {
            CAPTURE(attribute);
            const auto local = host.context->write(g_kBody, attribute, values);
            REQUIRE_FALSE(local);
            CHECK_EQ(local.getError().code, StatusCode::eInvalidArgument);
            for (const auto& client : { stageFree, companion })
            {
                const auto written = client->write(g_kBody, attribute, values);
                REQUIRE_FALSE(written);
                CHECK_EQ(written.getError().code, local.getError().code);
            }
        }

        // Untyped rows of rank three keep the name of their layout on direct writes, also four floating-point
        // components, which an existing float4[] takes without any retry.
        auto data = remote::RemoteSimulationData::connect({ host.config().connection, "sim", "", 5s });
        REQUIRE(data);
        const interfaces::Values quads(array::Array(std::vector<float>{ 2, 3, 4, 5, 6, 7, 8, 9 })
                                           .reshape(array::Shape({ int64_t{ 1 }, int64_t{ 2 }, int64_t{ 4 } })));
        const auto written = data.getValue()->write(interfaces::Query(g_kBody), "f4a", quads);
        REQUIRE_MESSAGE(written, (written ? std::string() : written.getError().message));
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        const auto stored = host.read(interfaces::Query(g_kBody), "f4a");
        REQUIRE(stored);
        CHECK_EQ(std::get<array::Array>(stored.getValue().getStorage()).flatten().get<std::vector<float>>(),
                 std::vector<float>{ 2, 3, 4, 5, 6, 7, 8, 9 });
    }

    TEST_CASE("A joined context needs a connection that carries every capability the protocol needs")
    {
        remote::RemoteContextConfig config;
        config.simulationId = "sim";
        const auto stageId = ovstage::createSimulationStage();
        const auto refused = [&]
        {
            const auto alone = remote::makeRemoteContext(config);
            const auto borrowing = remote::makeRemoteContext(config, stageId, isaacsim::context::usd::Backend::eOvStage);
            REQUIRE_FALSE(alone);
            REQUIRE_FALSE(borrowing);
            CHECK_EQ(alone.getError().code, borrowing.getError().code);
            return alone.getError().code;
        };
        CHECK_EQ(refused(), StatusCode::eInvalidArgument);
        const auto connection = std::make_shared<FakeConnection>();
        connection->capabilities.cancellation = false;
        config.connection = connection;
        CHECK_EQ(refused(), StatusCode::eNotSupported);
        CHECK_EQ(connection->prepared.load(), 0);
        ovstage::closeStage(stageId);
    }

    TEST_CASE("The inputs a context keeps in sync are checked when it is made")
    {
        remote::RemoteContextConfig config;
        config.connection = connectTo("127.0.0.1:1");
        config.simulationId = "sim";
        const isaacsim::common::ovstage::NativeInput valid{ { "/World/Light" }, "inputs:intensity" };
        // Each list has one bad input or path, after valid ones where it can, so a check of the first only fails.
        const std::vector<std::vector<isaacsim::common::ovstage::NativeInput>> invalid{
            { { { "/World/Light" }, "" } },
            { { { "/World/Light" }, "inputs:*" } },
            { { { "/World/Light" }, "_hidden" } },
            { { { "/World/Light" }, "usd-path" } },
            { { { "World/Light" }, "inputs:intensity" } },
            { { { "/World/Light", "World/Other" }, "inputs:intensity" } },
            { { { "/World/Light", "" }, "inputs:intensity" } },
            { { {}, "inputs:intensity" } },
            { valid, { { "/A" }, "_x" } },
            { valid, { { "/A", "B" }, "inputs:intensity" } },
            { valid, { {}, "inputs:intensity" } },
        };
        for (const auto& inputs : invalid)
        {
            config.syncedInputs = inputs;
            CHECK_EQ(remote::makeRemoteContext(config).getError().code, StatusCode::eInvalidArgument);
        }
        // The check precedes any context: the stage a caller lends is not adopted.
        config.syncedInputs = invalid.front();
        CHECK_EQ(remote::makeRemoteContext(config, -1, isaacsim::context::usd::Backend::eOvStage).getError().code,
                 StatusCode::eInvalidArgument);
        config.syncedInputs = { { { "/World/Light" }, "inputs:intensity" } };
        auto made = remote::makeRemoteContext(config);
        REQUIRE(made.hasValue());
        REQUIRE_EQ(made.getValue()->getConfig().syncedInputs.size(), 1u);
        CHECK_EQ(made.getValue()->getConfig().syncedInputs[0].attribute, "inputs:intensity");
    }

    TEST_CASE("A context authors this process's stage, then reads and writes the host's data")
    {
        Host host;
        host.seed(interfaces::Query(g_kBody), "mass", number(5.0));
        // A run fixes the host's time mapping, which timed reads and writes need.
        auto stepped = host.simulation->step(interfaces::Duration(10'000'000));
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));

        auto context = remote::makeRemoteContext(host.config()).getValue();
        // Python binds the context with IContext as its base and converts to it without a pointer adjustment.
        CHECK_UNARY(static_cast<const void*>(static_cast<interfaces::IContext*>(context.get())) ==
                    static_cast<const void*>(context.get()));
        REQUIRE(context->create());
        REQUIRE(context->definePrim(g_kBody, "Xform"));
        // Authoring stays in this process.
        REQUIRE(context->createPrimAttribute(g_kBody, "mass", "double"));
        REQUIRE(context->write(g_kBody, "mass", number(1.0)));
        CHECK_EQ(numberOf(context->read(g_kBody, "mass")), 1.0);
        REQUIRE(context->finalize());
        CHECK(context->isSimulating());
        CHECK(context->getStageId() >= 0);

        // Reads reach the host's data, not this process's stage.
        CHECK_EQ(numberOf(context->read(g_kBody, "mass")), 5.0);
        auto stamped = context->readWithTimestamps(interfaces::Query(std::vector<std::string>{ "/Body" }), "mass");
        REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
        CHECK_EQ(stamped.getValue().timestamps.size(), 1u);
        // A write without a time goes to the host's earliest input position.
        auto written = context->write(g_kBody, "mass", number(7.0));
        REQUIRE_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        CHECK_EQ(numberOf(host.read(interfaces::Query(g_kBody), "mass")), 7.0);

        // Structure answers from this process's stage, and stays as the host has it.
        auto isXform = context->isA(g_kBody, "Xform");
        REQUIRE(isXform.hasValue());
        CHECK(isXform.getValue() == std::vector<bool>{ true });
        const std::vector<std::pair<const char*, interfaces::Result<void>>> edits{
            { "definePrim", context->definePrim(std::vector<std::string>{ "/Other" }, "Xform") },
            { "removePrim", context->removePrim(g_kBody) },
            { "clonePrim", context->clonePrim("/Body", { "/Copy" }) },
            { "movePrim", context->movePrim("/Body", "/Moved") },
            { "createPrimAttribute", context->createPrimAttribute(g_kBody, "speed", "double") },
            { "removePrimAttribute", context->removePrimAttribute(g_kBody, "mass") },
            { "addReferenceToStage", context->addReferenceToStage("other.usda", g_kBody, "Xform") },
            { "setVariantSelection", context->setVariantSelection(g_kBody, interfaces::VariantSelection{}) },
            { "setPrimAttributeConnections", context->setPrimAttributeConnections(g_kBody, "mass", {}) },
            { "setPrimRelationshipTargets", context->setPrimRelationshipTargets(g_kBody, "proxy", { {} }) },
            { "setPrimPropertyMetadata", context->setPrimPropertyMetadata(g_kBody, "mass", "doc", number(1.0)) },
        };
        for (const auto& [name, result] : edits)
        {
            INFO(name);
            REQUIRE_FALSE(result);
            CHECK_EQ(result.getError().code, StatusCode::eNotSupported);
            // Refused by the context, not by this process's stage, which some of them would also refuse.
            CHECK(result.getError().message.find("joined simulation") != std::string::npos);
        }
        auto stillThere = context->isA(g_kBody, "Xform");
        REQUIRE(stillThere.hasValue());
        CHECK(stillThere.getValue() == std::vector<bool>{ true });
        CHECK_EQ(context->applyApi(g_kBody, "PhysicsRigidBodyAPI").getError().code, StatusCode::eNotSupported);
        CHECK_EQ(context->removeApi(g_kBody, "PhysicsRigidBodyAPI").getError().code, StatusCode::eNotSupported);
        // As for a LocalContext, the simulation phase cannot be saved, and finalizing again changes nothing.
        CHECK_EQ(context->save().getError().code, StatusCode::eNotSupported);
        const auto stageId = context->getStageId();
        REQUIRE(context->finalize());
        CHECK_EQ(context->getStageId(), stageId);

        // Closing returns to authoring, where operations stay in this process again.
        REQUIRE(context->close());
        CHECK_FALSE(context->isSimulating());
        CHECK_EQ(context->getStageId(), -1);
    }

    TEST_CASE("A batch of the host's data leaves the rows the companion stage cannot fill absent")
    {
        // The host holds a prim the companion stage lacks, and a mesh collision schema whose text attribute neither
        // stage authors.
        const auto hostStage = ovstage::createSimulationStage();
        ovstage::definePrim(hostStage, "/Body", "Xform");
        ovstage::definePrim(hostStage, "/HostOnly", "Xform");
        REQUIRE(ovstage::applyApi(hostStage, "/Body", "PhysicsMeshCollisionAPI"));
        Host host(hostStage);
        host.seed(interfaces::Query(g_kBody), "mass", number(5.0));
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        auto context = remote::makeRemoteContext(host.config()).getValue();
        REQUIRE(context->create());
        REQUIRE(context->definePrim(g_kBody, "Xform"));
        REQUIRE(context->applyApi(g_kBody, "PhysicsMeshCollisionAPI"));
        REQUIRE(context->finalize());
        const interfaces::Query both(std::vector<std::string>{ "/Body", "/HostOnly" });
        // The host's row of a prim the companion stage lacks reads as an absent value.
        const auto partial = context->readBatch(both, { "mass" });
        REQUIRE_FALSE(partial.hasValue());
        CHECK_EQ(interfaces::details::getAbsence(partial.getError()), interfaces::details::Absence::eAttribute);
        CHECK_FALSE(interfaces::details::allowsScalarFallback(partial.getError()));
        // Beside a field the host's context derives, the host's context declines the table to the scalar fallback,
        // which the context passes on to its caller.
        const auto derived = context->readBatch(both, { "mass", "rigid-body:masses" });
        REQUIRE_FALSE(derived.hasValue());
        CHECK_UNARY(interfaces::details::allowsScalarFallback(derived.getError()));
    }

    TEST_CASE("A batch the host's table refuses is read column by column from the host, whatever the companion holds")
    {
        // The host's /Thing is a Cube; the companion stage defines a Sphere there, so the two stages disagree.
        const auto hostStage = ovstage::createSimulationStage();
        ovstage::definePrim(hostStage, "/Thing", "Cube");
        Host host(hostStage);
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        auto companion = remote::makeRemoteContext(host.config()).getValue();
        REQUIRE(companion->create());
        const interfaces::Paths thingPath = std::vector<std::string>{ "/Thing" };
        REQUIRE(companion->definePrim(thingPath, "Sphere"));
        REQUIRE(companion->finalize());
        auto stageFreeConfig = host.config();
        stageFreeConfig.stageFree = true;
        auto stageFree = remote::makeRemoteContext(stageFreeConfig).getValue();
        const interfaces::Query thing(std::vector<std::string>{ "/Thing" });
        // The table refuses text with StatusCode::eNotSupported, so the batch reads each column from the host.
        const std::vector<std::string> attributes{ "visibility", "usd-prim-type" };
        const auto time = host.simulation->getCurrentTime();
        for (const auto* context : { companion.get(), stageFree.get() })
        {
            for (const auto& at : { std::optional<interfaces::Timestamp>{}, std::optional<interfaces::Timestamp>(time) })
            {
                CAPTURE(context == stageFree.get());
                CAPTURE(at.has_value());
                const auto batch = context->readBatch(thing, attributes, at);
                REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
                REQUIRE_EQ(batch.getValue().size(), 2);
                CHECK_EQ(std::get<interfaces::Values::StringList>(batch.getValue()[0].getStorage()),
                         interfaces::Values::StringList{ "inherited" });
                CHECK_EQ(std::get<interfaces::Values::StringList>(batch.getValue()[1].getStorage()),
                         interfaces::Values::StringList{ "Cube" });
            }
        }
        // A single structural read without a time stays the companion stage's, as documented.
        const auto local = companion->read(thing, "usd-prim-type");
        REQUIRE(local.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(local.getValue().getStorage()),
                 interfaces::Values::StringList{ "Sphere" });
        CHECK(stageFree->close());
        CHECK(companion->close());
    }

    TEST_CASE("A batch is checked before the host's table is read, and no check's failure is recovered from")
    {
        Host host;
        REQUIRE(host.simulation->step(interfaces::Duration(10'000'000)));
        auto stageFreeConfig = host.config();
        stageFreeConfig.stageFree = true;
        auto context = remote::makeRemoteContext(stageFreeConfig).getValue();
        // A text column makes the table refuse with StatusCode::eNotSupported, which a valid batch recovers from.
        interfaces::Query predicate;
        predicate.has("visibility");
        interfaces::Query listedAndFiltered(std::vector<std::string>{ "/Body" });
        listedAndFiltered.has("visibility");
        const interfaces::Query body(g_kBody);
        const interfaces::Query none(std::vector<std::string>{});
        const interfaces::Query twice(std::vector<std::string>{ "/Body", "/Body" });
        const std::vector<std::pair<interfaces::Query, std::vector<std::string>>> invalid{
            { predicate, { "visibility" } },
            { listedAndFiltered, { "visibility" } },
            { none, { "visibility" } },
            { twice, { "visibility" } },
            { body, {} },
            { body, { "visibility", "visibility" } },
        };
        const auto time = host.simulation->getCurrentTime();
        for (const auto& at : { std::optional<interfaces::Timestamp>{}, std::optional<interfaces::Timestamp>(time) })
        {
            CAPTURE(at.has_value());
            REQUIRE(context->readBatch(body, { "visibility" }, at).hasValue());
            for (size_t index = 0; index < invalid.size(); ++index)
            {
                CAPTURE(index);
                const auto& [paths, attributes] = invalid[index];
                const auto batch = context->readBatch(paths, attributes, at);
                REQUIRE_FALSE(batch.hasValue());
                // As IData's check of the selection refuses it: a predicate is not supported, any other selection is
                // invalid.
                CHECK_EQ(batch.getError().code, index < 2 ? StatusCode::eNotSupported : StatusCode::eInvalidArgument);
                const auto expected = interfaces::details::QueryAccess::requireBatchSelection(paths, attributes);
                REQUIRE_FALSE(expected.hasValue());
                CHECK_EQ(batch.getError().message, expected.getError().message);
            }
        }
        CHECK(context->close());
    }

    TEST_CASE("Reads after finalize fail as the host's data does when the host is not serving")
    {
        remote::RemoteContextConfig config;
        config.connection = connectTo("127.0.0.1:1");
        config.simulationId = "sim";
        config.deadline = 200ms;
        auto context = remote::makeRemoteContext(config).getValue();
        REQUIRE(context->create());
        REQUIRE(context->definePrim(g_kBody, "Xform"));
        REQUIRE(context->finalize());
        auto values = context->read(g_kBody, "mass");
        REQUIRE_FALSE(values);
        CHECK_NE(values.getError().code, StatusCode::eNotFound);
        // The structure is this process's, which needs no host.
        auto type = context->read(g_kBody, "usd-prim-type");
        REQUIRE_MESSAGE(type.hasValue(), (type ? std::string() : type.getError().message));
        CHECK(std::get<interfaces::Values::StringList>(type.getValue().getStorage()) ==
              interfaces::Values::StringList{ "Xform" });
    }
}
