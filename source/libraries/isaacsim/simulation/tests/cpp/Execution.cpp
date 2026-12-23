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
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace interfaces = isaacsim::common::interfaces;
namespace runtime = isaacsim::simulation;
using interfaces::details::ActivationOutcome;
using interfaces::details::ActivationReply;
using interfaces::details::ExecutionCallContext;
using interfaces::details::IExecution;
using interfaces::details::IExecutionEndpoint;
using interfaces::details::StepWrite;

namespace
{

/** @brief Endpoint that records the calls a view forwards to it, and opens each requested activation at once. */
class RecordingEndpoint final : public IExecutionEndpoint
{
public:
    std::vector<std::string> calls;
    std::vector<std::optional<interfaces::Timestamp>> requested;
    // Fails step writes with this status once set, as an execution that stopped or failed does.
    std::optional<interfaces::Status> ended;
    // Number of eNotReady replies to give before each activation, as a wait whose budget ends first.
    int notReady = 0;
    interfaces::Timestamp currentTime = 0;
    std::optional<interfaces::Timestamp> next;
    int closes = 0;
    // Number of open() calls whose wait budget ends first, and the failure open() returns once set.
    int openNotReady = 0;
    std::optional<interfaces::Status> openFailure;
    // The binding getBinding() returns, or its failure once set.
    interfaces::details::EndpointBinding binding{
        "app", 2, false, {}, interfaces::RationalRate{ 10, 1 }, interfaces::Duration{ 0 }, std::nullopt
    };
    std::optional<interfaces::Status> bindingFailure;
    // The failure waitForActivation() returns once set, or a stop reply when set.
    std::optional<interfaces::Status> waitFailure;
    bool waitStopped = false;
    // Activation time granted in place of the requested one, as an endpoint that disregards the step write.
    std::optional<interfaces::Timestamp> grant;
    // Results read() returns per attribute, in place of one "/A" row.
    std::map<std::string, interfaces::Result<interfaces::Values>> reads;

    interfaces::Result<bool> open(const ExecutionCallContext& /*context*/) override
    {
        calls.emplace_back("open");
        if (openFailure)
        {
            return interfaces::Unexpected(*openFailure);
        }
        if (openNotReady > 0)
        {
            --openNotReady;
            return false;
        }
        return true;
    }
    interfaces::Result<void> stageWrite(const interfaces::Query& /*paths*/,
                                        std::string_view attribute,
                                        const interfaces::Values& /*values*/,
                                        std::optional<interfaces::Timestamp> /*time*/) override
    {
        calls.push_back("stage " + std::string(attribute));
        return {};
    }
    interfaces::Result<void> stageStructure(const std::vector<std::string>& paths, const std::string& source) override
    {
        calls.push_back("prim " + source + ">" + paths.front());
        return {};
    }
    interfaces::Result<void> write(const StepWrite& step, const ExecutionCallContext& /*context*/) override
    {
        calls.emplace_back("write");
        if (ended)
        {
            return interfaces::Unexpected(*ended);
        }
        requested.push_back(step.deadline);
        next = step.deadline;
        return {};
    }
    interfaces::Result<ActivationReply> waitForActivation(const ExecutionCallContext& /*context*/) override
    {
        calls.emplace_back("wait");
        if (waitFailure)
        {
            return interfaces::Unexpected(*waitFailure);
        }
        if (waitStopped)
        {
            return ActivationReply{ ActivationOutcome::eStopped, currentTime, 3 };
        }
        if (notReady > 0)
        {
            --notReady;
            return ActivationReply{};
        }
        if (grant)
        {
            currentTime = *grant;
        }
        else if (next)
        {
            currentTime = *next;
        }
        return ActivationReply{ ActivationOutcome::eActivation, currentTime, 3 };
    }
    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*paths*/,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> /*time*/) override
    {
        calls.push_back("read " + std::string(attribute));
        if (const auto found = reads.find(std::string(attribute)); found != reads.end())
        {
            return found->second;
        }
        return interfaces::Values(interfaces::Values::StringList{ "/A" });
    }
    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& /*paths*/,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) override
    {
        std::string call = "readAttributes";
        for (const auto& attribute : attributes)
        {
            call += " " + attribute;
        }
        calls.push_back(call);
        interfaces::AttributeTable table;
        table.paths = { "/A" };
        table.time = time.value_or(currentTime);
        return table;
    }
    interfaces::Timestamp getCurrentTime() const override
    {
        return currentTime;
    }
    uint64_t getEpoch() const override
    {
        return 3;
    }
    interfaces::Result<interfaces::details::EndpointBinding> getBinding() const override
    {
        if (bindingFailure)
        {
            return interfaces::Unexpected(*bindingFailure);
        }
        return binding;
    }
    interfaces::Result<void> participantFailed(std::string_view message) override
    {
        calls.push_back("failed " + std::string(message));
        return {};
    }
    void close() noexcept override
    {
        ++closes;
    }
};

/** @brief Execution that records the calls a simulation forwards to it, without running anything. */
class RecordingExecution final : public IExecution
{
public:
    std::vector<std::string>& calls;
    std::shared_ptr<RecordingEndpoint> endpoint = std::make_shared<RecordingEndpoint>();
    ViewFactory factory;
    bool rejectFactory = false;
    bool onExecutionThread = false;
    std::vector<interfaces::SimulationViewContext> bound;

    explicit RecordingExecution(std::vector<std::string>& log) : calls(log)
    {
    }

    interfaces::Result<void> setViewFactory(ViewFactory viewFactory) override
    {
        if (rejectFactory)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "Participants are attached" });
        }
        factory = std::move(viewFactory);
        return {};
    }
    interfaces::Result<void> create() override
    {
        calls.emplace_back("create");
        return {};
    }
    interfaces::Result<void> attach(std::string identity,
                                    bool reactive,
                                    uint32_t position,
                                    std::vector<std::string> producers,
                                    bool initialization = false,
                                    std::optional<interfaces::RationalRate> /*outputRate*/ = std::nullopt) override
    {
        calls.push_back("attach " + identity + " " + std::to_string(reactive) + " " + std::to_string(position) + " " +
                        std::to_string(producers.size()) + " " + std::to_string(initialization));
        return {};
    }
    interfaces::Result<void> attach(std::string identity,
                                    std::shared_ptr<interfaces::IParticipant> /*participant*/,
                                    uint32_t position,
                                    bool reactive,
                                    std::vector<std::string> /*producers*/,
                                    std::optional<interfaces::RationalRate> /*outputRate*/ = std::nullopt) override
    {
        calls.push_back("attach native " + identity + " " + std::to_string(reactive) + " " + std::to_string(position));
        return {};
    }
    interfaces::Result<std::shared_ptr<IExecutionEndpoint>> bind(const interfaces::SimulationViewContext& context) override
    {
        calls.push_back("bind " + context.identity);
        bound.push_back(context);
        return std::shared_ptr<IExecutionEndpoint>(endpoint);
    }
    interfaces::Result<std::optional<interfaces::Timestamp>> start(std::optional<interfaces::Duration> duration) override
    {
        calls.push_back(duration ? "start " + std::to_string(duration->count()) : "start");
        return duration ? std::optional<interfaces::Timestamp>(100 + duration->count()) : std::nullopt;
    }
    interfaces::Result<void> startTo(interfaces::Timestamp target) override
    {
        calls.push_back("startTo " + std::to_string(target));
        return {};
    }
    interfaces::Result<std::unique_ptr<interfaces::IWaitHandle>> stepToAsync(
        interfaces::Timestamp target, std::function<void(interfaces::Result<void>)> /*completion*/) override
    {
        calls.push_back("stepToAsync " + std::to_string(target));
        return std::unique_ptr<interfaces::IWaitHandle>();
    }
    interfaces::Result<std::optional<interfaces::Timestamp>> runUntil(std::optional<interfaces::Timestamp> target) override
    {
        calls.push_back(target ? "runUntil " + std::to_string(*target) : std::string("runUntil"));
        return target;
    }
    interfaces::Result<void> pause() override
    {
        calls.push_back("pause");
        return {};
    }
    interfaces::Result<interfaces::SimulationTiming> waitForRunChange(const interfaces::SimulationTiming& /*seen*/,
                                                                      interfaces::Duration timeout) override
    {
        calls.push_back("waitForRunChange " + std::to_string(timeout.count()));
        return interfaces::SimulationTiming{};
    }
    interfaces::Result<void> waitForTarget(interfaces::Timestamp target) override
    {
        calls.push_back("waitForTarget " + std::to_string(target));
        return {};
    }
    interfaces::Result<void> waitForEnd() override
    {
        calls.emplace_back("waitForEnd");
        return {};
    }
    interfaces::SimulationTiming inspectTiming() const override
    {
        calls.emplace_back("inspectTiming");
        return {};
    }
    interfaces::Result<void> suspend(const std::string& identity) override
    {
        calls.push_back("suspend " + identity);
        return {};
    }
    interfaces::Result<void> resume(const std::string& identity) override
    {
        calls.push_back("resume " + identity);
        return {};
    }
    interfaces::Result<bool> isSuspended(const std::string& identity) const override
    {
        calls.push_back("isSuspended " + identity);
        return true;
    }
    void stop() override
    {
        calls.emplace_back("stop");
    }
    void fail(interfaces::Status error) override
    {
        calls.push_back("fail " + error.message);
    }
    interfaces::Result<void> close(bool retryFailed) override
    {
        calls.push_back(retryFailed ? "close retry" : "close");
        return {};
    }
    interfaces::SimulationState getState() const override
    {
        return interfaces::SimulationState::eRunning;
    }
    interfaces::Timestamp getCurrentTime() const override
    {
        return 42;
    }
    bool isOnExecutionThread() const override
    {
        return onExecutionThread;
    }
};

} // namespace

TEST_SUITE("Orchestration.Execution")
{
    TEST_CASE("A simulation forwards control and attachment to its execution")
    {
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        {
            runtime::Simulation simulation(execution);
            REQUIRE(execution->factory);
            CHECK(simulation.create());
            CHECK(simulation.attachParticipant("app", true, 2, { "native" }));
            CHECK(simulation.attachParticipant("setup", false, 3, {}, true));
            // A typed null: MSVC converts a bare nullptr to the reactive flag of the application overload.
            CHECK(simulation.attachParticipant("native", std::shared_ptr<interfaces::IParticipant>{}, 1));
            CHECK(simulation.play());
            CHECK(simulation.step(interfaces::Duration(5)));
            CHECK(simulation.stepTo(9));
            CHECK(simulation.stepToAsync(11, [](interfaces::Result<void>) {}));
            CHECK(simulation.runUntil(20).getValue() == std::optional<interfaces::Timestamp>(20));
            CHECK(simulation.runUntil(std::nullopt));
            CHECK(simulation.pause());
            CHECK(simulation.waitForRunChange(interfaces::SimulationTiming{}, interfaces::Duration(3)));
            CHECK(simulation.inspectTiming());
            CHECK(simulation.suspendParticipant("native"));
            CHECK(simulation.resumeParticipant("native"));
            CHECK(simulation.isParticipantSuspended("native").getValue());
            CHECK(simulation.getState() == interfaces::SimulationState::eRunning);
            CHECK(simulation.getCurrentTime() == 42);
            simulation.fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "broken" });
            simulation.stop();
            CHECK(simulation.close());
        }
        // Destruction closes without retrying failed participant closes.
        CHECK(calls == std::vector<std::string>{ "create",
                                                 "attach app 1 2 1 0",
                                                 "attach setup 0 3 0 1",
                                                 "attach native native 0 1",
                                                 "start",
                                                 "start 5",
                                                 "waitForTarget 105",
                                                 "startTo 9",
                                                 "waitForTarget 9",
                                                 "stepToAsync 11",
                                                 "runUntil 20",
                                                 "runUntil",
                                                 "pause",
                                                 "waitForRunChange 3",
                                                 "inspectTiming",
                                                 "suspend native",
                                                 "resume native",
                                                 "isSuspended native",
                                                 "fail broken",
                                                 "stop",
                                                 "close retry",
                                                 "close" });
    }

    TEST_CASE("A simulation released on an execution thread stops its execution instead of closing it")
    {
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        execution->onExecutionThread = true;
        {
            runtime::Simulation simulation(execution);
        }
        CHECK(calls == std::vector<std::string>{ "stop" });
    }

    TEST_CASE("Views forward to their endpoint, and application views keep the execution alive")
    {
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        std::weak_ptr<RecordingExecution> observed = execution;
        auto endpoint = execution->endpoint;
        std::shared_ptr<runtime::SimulationView> view;
        {
            runtime::Simulation simulation(std::move(execution));
            interfaces::SimulationViewContext context{ "app" };
            context.rate = interfaces::RationalRate{ 10, 1 };
            auto bound = simulation.bindView(context);
            REQUIRE(bound);
            view = bound.getValue();
        }
        CHECK_FALSE(observed.expired());

        // The view keeps its cadence: requested times come from the rate, not from the endpoint.
        CHECK(view->step().getValue());
        CHECK(view->step().getValue());
        CHECK(endpoint->requested == std::vector<std::optional<interfaces::Timestamp>>{
                                         interfaces::Timestamp(0), interfaces::Timestamp(100000000) });
        CHECK(view->getCurrentTime() == 100000000);
        CHECK(view->getEpoch() == 3);
        CHECK(view->read(interfaces::Query(std::string("/A")), "label"));
        CHECK(view->write(
            interfaces::Query(std::string("/A")), "label", interfaces::Values(interfaces::Values::StringList{ "a" })));
        CHECK(view->clonePrim("/A", { "/B" }));
        // The view opens its endpoint once, then steps with a step write and an activation wait.
        CHECK(endpoint->calls == std::vector<std::string>{ "open", "write", "wait", "write", "wait", "read label",
                                                           "stage label", "prim /A>/B" });

        // A wait whose budget ends first is repeated.
        endpoint->calls.clear();
        endpoint->notReady = 2;
        CHECK(view->step().getValue());
        CHECK(endpoint->calls == std::vector<std::string>{ "write", "wait", "wait", "wait" });
        CHECK(view->getCurrentTime() == 200000000);

        // A normal stop ends stepping with false; a failure is returned.
        endpoint->ended = interfaces::Status{ interfaces::StatusCode::eStopped, "stopped", {} };
        auto stopped = view->step();
        REQUIRE(stopped);
        CHECK_FALSE(stopped.getValue());
        endpoint->ended = interfaces::Status{ interfaces::StatusCode::eInternalError, "broken", {} };
        auto failed = view->step();
        REQUIRE_FALSE(failed);
        CHECK(failed.getError().code == interfaces::StatusCode::eInternalError);

        // Releasing the view closes its endpoint.
        CHECK(endpoint->closes == 0);
        view.reset();
        CHECK(endpoint->closes == 1);
        CHECK(observed.expired());
    }

    TEST_CASE("The installed view factory makes host-driven views that the application cannot step")
    {
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        runtime::Simulation simulation(execution);
        auto view = execution->factory(execution->endpoint);
        REQUIRE(static_cast<bool>(view));
        auto stepped = view->step();
        REQUIRE_FALSE(stepped);
        CHECK(stepped.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(view->read(interfaces::Query(std::string("/A")), "label"));
        CHECK(execution->endpoint->calls == std::vector<std::string>{ "read label" });
    }

    TEST_CASE("Host-driven views do not keep their execution alive")
    {
        // The execution owns the participant that holds this view, so a view holding the execution would be a cycle.
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        std::weak_ptr<RecordingExecution> observed = execution;
        std::shared_ptr<interfaces::ISimulationView> view;
        {
            runtime::Simulation simulation(execution);
            view = execution->factory(execution->endpoint);
        }
        REQUIRE(static_cast<bool>(view));
        execution.reset();
        CHECK(observed.expired());
    }

    TEST_CASE("A simulation rejects a missing execution and one that rejects its view factory")
    {
        // Braces, not parentheses: MSVC parses Simulation(std::shared_ptr<IExecution>()) as a declaration.
        CHECK_THROWS_AS(runtime::Simulation{ std::shared_ptr<IExecution>() }, interfaces::StatusError);
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        execution->rejectFactory = true;
        CHECK_THROWS_AS(runtime::Simulation{ execution }, interfaces::StatusError);
    }

    TEST_CASE("Views cannot author the progression protocol's reserved prims or names")
    {
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        runtime::Simulation simulation(execution);
        auto view = execution->factory(execution->endpoint);
        REQUIRE(static_cast<bool>(view));
        const interfaces::Values one(interfaces::Values::StringList{ "x" });
        CHECK_EQ(view->write(interfaces::Query(std::string("/__sp/physics")), "label", one).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(view->write(interfaces::Query(std::string("/A")), "__sp:deadlineNs", one).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(view->write(interfaces::Query(std::string("/A")), "isaacsim:input:x", one).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(view->clonePrim("/__sp", { "/Copy" }).getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(view->clonePrim("/A", { "/__sp/copy" }).getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK(execution->endpoint->calls.empty());
        CHECK(view->write(interfaces::Query(std::string("/A")), "label", one));
        CHECK(execution->endpoint->calls == std::vector<std::string>{ "stage label" });
    }

    TEST_CASE("A host binds a participant's endpoint to serve it to another process")
    {
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        runtime::Simulation simulation(execution);
        interfaces::SimulationViewContext context{ "app" };
        context.rate = interfaces::RationalRate{ 10, 1 };
        auto bound = simulation.bindEndpoint(context);
        REQUIRE(bound);
        CHECK(static_cast<bool>(bound.getValue() == execution->endpoint));
        CHECK(calls == std::vector<std::string>{ "bind app" });

        // The remote view keeps the cadence, but the rate and latency are checked here as for a local view.
        context.latency = interfaces::Duration(1);
        CHECK_EQ(simulation.bindEndpoint(context).getError().code, interfaces::StatusCode::eNotSupported);
        context.latency.reset();
        context.rate = interfaces::RationalRate{ 0, 1 };
        CHECK_FALSE(simulation.bindEndpoint(context));
        CHECK(calls.size() == 1);
    }

    TEST_CASE("A simulation over an execution other than its own local one serves no run access")
    {
        std::vector<std::string> calls;
        const runtime::Simulation simulation(std::make_shared<RecordingExecution>(calls));
        CHECK_FALSE(static_cast<bool>(simulation.servedRun()));
        CHECK_EQ(simulation.servedStageId(), -1);
    }

    TEST_CASE("An endpoint binder binds each participant it is asked for at its one rate")
    {
        std::vector<std::string> calls;
        auto execution = std::make_shared<RecordingExecution>(calls);
        auto simulation = std::make_shared<runtime::Simulation>(execution);
        auto fixed = runtime::makeEndpointBinder(simulation, interfaces::RationalRate{ 30, 1 }).getValue();
        auto reactive = runtime::makeEndpointBinder(simulation, std::nullopt).getValue();

        auto first = fixed("physics");
        REQUIRE(first);
        CHECK(static_cast<bool>(first.getValue() == execution->endpoint));
        REQUIRE(fixed("renderer"));
        REQUIRE(reactive("observer"));
        CHECK(calls == std::vector<std::string>{ "bind physics", "bind renderer", "bind observer" });
        REQUIRE(execution->bound.size() == 3);
        for (std::size_t index = 0; index < 2; ++index)
        {
            REQUIRE(execution->bound[index].rate);
            CHECK(execution->bound[index].rate->numerator == 30);
            CHECK(execution->bound[index].rate->denominator == 1);
            CHECK_FALSE(execution->bound[index].latency);
        }
        CHECK_FALSE(execution->bound[2].rate);

        // The rate is checked as bindEndpoint() checks it, at each bind.
        auto invalid = runtime::makeEndpointBinder(simulation, interfaces::RationalRate{ 0, 1 }).getValue();
        CHECK_FALSE(invalid("physics"));
        CHECK(calls.size() == 3);
        const auto unbound = runtime::makeEndpointBinder(nullptr, std::nullopt);
        REQUIRE_FALSE(unbound);
        CHECK(unbound.getError().code == interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("A view cannot be created over a missing endpoint")
    {
        const auto created = runtime::SimulationView::create(nullptr);
        REQUIRE_FALSE(created);
        CHECK(created.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(created.getError().message.find("endpoint") != std::string::npos);
    }

    TEST_CASE("A view reports each prim authoring operation it does not support by name, without calling its endpoint")
    {
        auto endpoint = std::make_shared<RecordingEndpoint>();
        auto view = runtime::SimulationView::create(endpoint).getValue();
        const interfaces::Query paths(std::string("/A"));
        const auto check = [](const std::string& operation, const interfaces::Status& error)
        {
            CAPTURE(operation);
            CHECK(error.code == interfaces::StatusCode::eNotSupported);
            CHECK(error.message == operation + " is not supported by the running view");
        };
        check("getVariantSets", view->getVariantSets(paths).getError());
        check("getVariantSelection", view->getVariantSelection(paths).getError());
        check("setVariantSelection", view->setVariantSelection(paths, { { "look", "red" } }).getError());
        check("applyApi", view->applyApi(paths, "PhysicsRigidBodyAPI", std::nullopt).getError());
        check("removeApi", view->removeApi(paths, "PhysicsRigidBodyAPI", std::nullopt).getError());
        check("isA", view->isA(paths, "Xform").getError());
        check("hasApi", view->hasApi(paths, "PhysicsRigidBodyAPI", std::nullopt).getError());
        check("definePrim", view->definePrim(paths, "Xform").getError());
        check("movePrim", view->movePrim("/A", "/B").getError());
        check("createPrimAttribute", view->createPrimAttribute(paths, "label", "string").getError());
        check("removePrimAttribute", view->removePrimAttribute(paths, "label").getError());
        check("getPrimAttributeConnections", view->getPrimAttributeConnections(paths, "label").getError());
        check("setPrimAttributeConnections",
              view->setPrimAttributeConnections(paths, "label", { { "/B.label" } }).getError());
        CHECK(endpoint->calls.empty());
    }

    TEST_CASE("A view forwards a multi-attribute read to its endpoint")
    {
        auto endpoint = std::make_shared<RecordingEndpoint>();
        auto view = runtime::SimulationView::create(endpoint).getValue();
        const auto table = view->readAttributes(interfaces::Query(std::string("/A")), { "x", "y" }, 5);
        REQUIRE(table);
        CHECK(table.getValue().paths == std::vector<std::string>{ "/A" });
        CHECK(table.getValue().time == 5);
        CHECK(endpoint->calls == std::vector<std::string>{ "readAttributes x y" });
    }

    TEST_CASE("A view rejects an interval that is not positive or overruns the timeline, and leaves its endpoint as it is")
    {
        auto endpoint = std::make_shared<RecordingEndpoint>();
        auto view = runtime::SimulationView::create(endpoint).getValue();
        const auto rejects = [&](interfaces::Duration interval)
        {
            CAPTURE(interval.count());
            const auto stepped = view->step(interval);
            REQUIRE_FALSE(stepped);
            CHECK(stepped.getError().code == interfaces::StatusCode::eInvalidArgument);
            CHECK(stepped.getError().message == "Activation interval must be positive and fit the timeline, got " +
                                                    std::to_string(interval.count()) + " ns");
        };
        // Before the endpoint is open, a rejected interval does not open it.
        rejects(interfaces::Duration(0));
        rejects(interfaces::Duration(-5));
        CHECK(endpoint->calls.empty());

        // Once open, a rejected interval sends no step write, so the activation stays open at its time.
        REQUIRE(view->step().getValue());
        endpoint->calls.clear();
        endpoint->currentTime = std::numeric_limits<interfaces::Timestamp>::max() - 5;
        rejects(interfaces::Duration(-1));
        rejects(interfaces::Duration(10));
        CHECK(endpoint->calls.empty());
        CHECK(view->getCurrentTime() == std::numeric_limits<interfaces::Timestamp>::max() - 5);
        CHECK(endpoint->closes == 0);
    }

    TEST_CASE("A view over an endpoint opens once the endpoint is ready and returns the endpoint's failures")
    {
        auto endpoint = std::make_shared<RecordingEndpoint>();
        std::shared_ptr<runtime::SimulationView> view = runtime::SimulationView::create(endpoint).getValue();
        const interfaces::Status broken{ interfaces::StatusCode::eInternalError, "broken", {} };
        const interfaces::Status stopped{ interfaces::StatusCode::eStopped, "stopped", {} };

        SUBCASE("An open whose budget ends first is repeated")
        {
            endpoint->openNotReady = 2;
            REQUIRE(view->step().getValue());
            CHECK(endpoint->calls == std::vector<std::string>{ "open", "open", "open", "write", "wait" });
        }
        SUBCASE("A stopped open ends stepping; a failed one is returned and the view opens later")
        {
            endpoint->openFailure = stopped;
            auto ended = view->step();
            REQUIRE(ended);
            CHECK_FALSE(ended.getValue());
            endpoint->openFailure = broken;
            CHECK(view->step().getError().message == "broken");
            endpoint->openFailure.reset();
            CHECK(view->step().getValue());
        }
        SUBCASE("A binding failure is returned")
        {
            endpoint->bindingFailure = interfaces::Status{ interfaces::StatusCode::eUnavailable, "closed", {} };
            const auto failed = view->step();
            REQUIRE_FALSE(failed);
            CHECK(failed.getError().code == interfaces::StatusCode::eUnavailable);
            CHECK(endpoint->calls == std::vector<std::string>{ "open" });
        }
        SUBCASE("A binding rate that makes no cadence is returned")
        {
            endpoint->binding.rate = interfaces::RationalRate{ 0, 1 };
            const auto failed = view->step();
            REQUIRE_FALSE(failed);
            CHECK(failed.getError().code == interfaces::StatusCode::eInvalidArgument);
            CHECK(endpoint->calls == std::vector<std::string>{ "open" });
        }
        SUBCASE("A stopped or failed wait ends stepping or is returned")
        {
            endpoint->waitStopped = true;
            auto ended = view->step();
            REQUIRE(ended);
            CHECK_FALSE(ended.getValue());
            endpoint->waitStopped = false;
            endpoint->waitFailure = stopped;
            ended = view->step();
            REQUIRE(ended);
            CHECK_FALSE(ended.getValue());
            endpoint->waitFailure = broken;
            CHECK(view->step().getError().message == "broken");
        }
    }

    TEST_CASE("A view over an endpoint takes its cadence or its absence from the binding")
    {
        auto endpoint = std::make_shared<RecordingEndpoint>();
        auto view = runtime::SimulationView::create(endpoint).getValue();

        SUBCASE("Without a rate, an interval requests a deadline that far ahead, and no interval none")
        {
            endpoint->binding.rate.reset();
            REQUIRE(view->step().getValue());
            REQUIRE(view->step(interfaces::Duration(7)).getValue());
            REQUIRE(view->step(interfaces::Duration(5)).getValue());
            CHECK(endpoint->requested == std::vector<std::optional<interfaces::Timestamp>>{
                                             std::nullopt, interfaces::Timestamp(7), interfaces::Timestamp(12) });
        }
        SUBCASE("An initialization activation comes first without a step write, then the cadence starts at zero")
        {
            endpoint->binding.initializationOrdinal = 4;
            endpoint->grant = -1;
            REQUIRE(view->step().getValue());
            CHECK(view->getCurrentTime() == -1);
            CHECK(endpoint->calls == std::vector<std::string>{ "open", "wait" });
            endpoint->grant.reset();
            REQUIRE(view->step().getValue());
            REQUIRE(view->step().getValue());
            CHECK(endpoint->requested == std::vector<std::optional<interfaces::Timestamp>>{
                                             interfaces::Timestamp(0), interfaces::Timestamp(100'000'000) });
        }
        SUBCASE("An activation at a time the cadence did not reach is returned")
        {
            REQUIRE(view->step().getValue());
            endpoint->grant = 0;
            const auto repeated = view->step();
            REQUIRE_FALSE(repeated);
            CHECK(repeated.getError().code == interfaces::StatusCode::eInvalidArgument);
        }
        SUBCASE("A cadence step past the end of the timeline is returned without a step write")
        {
            const auto last = std::numeric_limits<interfaces::Timestamp>::max() - 1;
            REQUIRE(view->step().getValue());
            REQUIRE(view->step(interfaces::Duration(last)).getValue());
            REQUIRE(view->getCurrentTime() == last);
            endpoint->calls.clear();
            const auto overrun = view->step();
            REQUIRE_FALSE(overrun);
            CHECK(overrun.getError().code == interfaces::StatusCode::eOutOfRange);
            CHECK(endpoint->calls.empty());
        }
    }

    TEST_CASE("Removing prims through a view returns read failures and malformed rows, and stages no reserved prim")
    {
        auto endpoint = std::make_shared<RecordingEndpoint>();
        auto view = runtime::SimulationView::create(endpoint).getValue();
        const interfaces::Query paths(std::string("/A"));
        const interfaces::Values noChildren(interfaces::Values::NestedStringList{ {} });
        const interfaces::Status broken{ interfaces::StatusCode::eInternalError, "broken", {} };

        SUBCASE("A prim without children is staged alone")
        {
            endpoint->reads.insert_or_assign("usd-children", noChildren);
            REQUIRE(view->removePrim(paths));
            CHECK(endpoint->calls == std::vector<std::string>{ "read usd-path", "read usd-children", "prim >/A" });
        }
        SUBCASE("A missing prim is not found")
        {
            endpoint->reads.insert_or_assign(
                "usd-path", interfaces::Result<interfaces::Values>(interfaces::Unexpected(interfaces::details::makeAbsent(
                                "/A", interfaces::details::Absence::ePrim, "No prim at '/A'"))));
            const auto removed = view->removePrim(paths);
            REQUIRE_FALSE(removed);
            CHECK(removed.getError().code == interfaces::StatusCode::eNotFound);
            CHECK(removed.getError().message == "No prim at '/A'");
        }
        SUBCASE("Selected paths that are not strings are an internal error")
        {
            endpoint->reads.insert_or_assign("usd-path", interfaces::Values(std::string("/A")));
            const auto removed = view->removePrim(paths);
            REQUIRE_FALSE(removed);
            CHECK(removed.getError().code == interfaces::StatusCode::eInternalError);
            CHECK(removed.getError().message == "Expected string rows for usd-path");
        }
        SUBCASE("A failed child read is returned")
        {
            endpoint->reads.insert_or_assign(
                "usd-children", interfaces::Result<interfaces::Values>(interfaces::Unexpected(broken)));
            CHECK(view->removePrim(paths).getError().message == "broken");
        }
        SUBCASE("Children that are not path lists are an internal error")
        {
            endpoint->reads.insert_or_assign(
                "usd-children", interfaces::Values(interfaces::Values::StringList{ "/A/B" }));
            const auto removed = view->removePrim(paths);
            REQUIRE_FALSE(removed);
            CHECK(removed.getError().code == interfaces::StatusCode::eInternalError);
            CHECK(removed.getError().message == "Expected path-list rows for usd-children");
        }
        SUBCASE("A subtree that reaches a reserved prim stages nothing")
        {
            endpoint->reads.insert_or_assign(
                "usd-children", interfaces::Values(interfaces::Values::NestedStringList{ { "/__sp/physics" } }));
            CHECK(view->removePrim(paths).getError().code == interfaces::StatusCode::eInvalidArgument);
            CHECK(std::none_of(endpoint->calls.begin(), endpoint->calls.end(),
                               [](const std::string& call) { return call.rfind("prim", 0) == 0; }));
        }
    }
}
