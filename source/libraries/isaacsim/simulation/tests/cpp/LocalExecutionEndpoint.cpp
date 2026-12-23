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

#include "LocalExecutionFixtures.hpp"
#include "isaacsim/common/array/Array.hpp"
#include "isaacsim/common/interfaces/Query.hpp"
#include "isaacsim/common/interfaces/Types.hpp"
#include "isaacsim/common/interfaces/details/IExecution.hpp"

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

using namespace test;

TEST_SUITE("Orchestration.LocalExecution")
{
    TEST_CASE("Endpoint handles step through step writes and activation waits, and fail once the host is gone")
    {
        using interfaces::details::ActivationOutcome;
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto bound = execution->bind(interfaces::SimulationViewContext{
            "producer", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto handle = bound.getValue();
        const interfaces::Query sensor(std::string("/sensor"));
        auto binding = handle->getBinding();
        REQUIRE(binding);
        CHECK_EQ(binding.getValue().identity, "producer");
        CHECK_EQ(binding.getValue().position, 1u);
        CHECK_FALSE(binding.getValue().reactive);
        CHECK(binding.getValue().producers.empty());
        REQUIRE(binding.getValue().rate.has_value());
        CHECK_EQ(binding.getValue().rate->numerator, 1000000000u);
        REQUIRE(handle->open({}).getValue());
        // Nothing waits for an activation before the first step write.
        CHECK_EQ(handle->waitForActivation({}).getError().code, interfaces::StatusCode::ePreconditionFailed);
        auto producing = std::async(
            std::launch::async,
            [&]
            {
                for (interfaces::Timestamp time = 0;; ++time)
                {
                    if (auto written = handle->write({ time, std::nullopt, {} }, {}); !written)
                    {
                        CHECK_EQ(written.getError().code, interfaces::StatusCode::eStopped);
                        return;
                    }
                    // A second step write before the activation opens is rejected and changes nothing; a stop may
                    // race it, as it may the first.
                    const auto second = handle->write({ time + 1, std::nullopt, {} }, {}).getError().code;
                    CHECK((second == interfaces::StatusCode::ePreconditionFailed ||
                           second == interfaces::StatusCode::eStopped));
                    auto reply = handle->waitForActivation({});
                    REQUIRE(reply);
                    if (reply.getValue().outcome == ActivationOutcome::eStopped)
                    {
                        return;
                    }
                    REQUIRE_EQ(reply.getValue().outcome, ActivationOutcome::eActivation);
                    CHECK_EQ(reply.getValue().time, time);
                    CHECK_EQ(handle->getCurrentTime(), time);
                    // Waiting again returns the open activation.
                    CHECK_EQ(handle->waitForActivation({}).getValue().time, time);
                    if (time > 0)
                    {
                        // The previous activation's output is the input of this one.
                        CHECK(first(handle->read(sensor, "value", std::nullopt)) == static_cast<float>(time - 1));
                    }
                    CHECK(handle->stageWrite(sensor, "value", scalar(static_cast<float>(time)), std::nullopt));
                }
            });
        auto started = execution->start(interfaces::Duration(3));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        CHECK(first(readSealed(*execution, *store, "/sensor", "value")) == 3.0f);
        execution->stop();
        producing.get();
        CHECK_EQ(handle->open({}).getError().code, interfaces::StatusCode::eStopped);
        auto afterStop = handle->write({ 9, std::nullopt, {} }, {});
        REQUIRE_FALSE(afterStop);
        CHECK_EQ(afterStop.getError().code, interfaces::StatusCode::eStopped);
        // A normal stop is not a failure of the run.
        CHECK(afterStop.getError().details.count(std::string(interfaces::details::g_kRunFailedDetail)) == 0);
        // Reads and staging need an open activation, which a stopped run has none of.
        CHECK_EQ(
            handle->read(sensor, "value", std::nullopt).getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(handle->stageWrite(sensor, "value", scalar(1), std::nullopt).getError().code,
                 interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(handle->stageStructure({ "/sensor" }, {}).getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(handle->waitForActivation({}).getValue().outcome, ActivationOutcome::eStopped);
        REQUIRE(execution->close(true));
        execution.reset();

        const auto gone = [](const auto& result)
        { return !result && result.getError().code == interfaces::StatusCode::ePreconditionFailed; };
        CHECK(gone(handle->open({})));
        CHECK(gone(handle->write({ 4, std::nullopt, {} }, {})));
        CHECK(gone(handle->waitForActivation({})));
        CHECK(gone(handle->read(sensor, "value", std::nullopt)));
        CHECK(gone(handle->stageWrite(sensor, "value", scalar(1), std::nullopt)));
        CHECK(gone(handle->stageStructure({ "/sensor" }, {})));
        CHECK(gone(handle->participantFailed("late")));
        CHECK(gone(handle->getBinding()));
        CHECK(handle->getCurrentTime() == 0);
        CHECK(handle->getEpoch() == 0);
        handle->close();
    }

    TEST_CASE("A remote participant's activation holds an input lease from its admission until its step write")
    {
        // A remote participant's activations run through an endpoint handle; its lease keeps a native participant from
        // stepping while the activation is open, so calls the remote participant makes meanwhile land before physics.
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("remote", false, 1, {}));
        auto bound = execution->bind(
            interfaces::SimulationViewContext{ "remote", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto handle = std::static_pointer_cast<EndpointHandle>(bound.getValue());
        const auto endpoint = handle->lockEndpoint();
        REQUIRE_UNARY(endpoint.get() != nullptr);
        REQUIRE(handle->open({}).getValue());
        std::atomic<int> activations{ 0 };
        std::atomic<int> leased{ 0 };
        auto stepping = std::async(
            std::launch::async,
            [&]
            {
                for (interfaces::Timestamp time = 0;; ++time)
                {
                    if (!handle->write({ time, std::nullopt, {} }, {}))
                    {
                        return;
                    }
                    auto reply = handle->waitForActivation({});
                    if (!reply || reply.getValue().outcome != interfaces::details::ActivationOutcome::eActivation)
                    {
                        return;
                    }
                    ++activations;
                    const bool atStart = endpoint->inputs.has_value();
                    std::this_thread::sleep_for(5ms);
                    if (atStart && endpoint->inputs.has_value())
                    {
                        ++leased;
                    }
                }
            });
        auto started = execution->start(interfaces::Duration(5));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        stepping.get();
        CHECK_GT(activations.load(), 1);
        CHECK_EQ(leased.load(), activations.load());
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Output slots follow the rational grid when activations skip or cross a boundary")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        REQUIRE(execution->create());
        CHECK_FALSE(execution->attach("producer", false, 1, {}, false, interfaces::RationalRate{ 0, 1 }));
        REQUIRE(execution->attach("producer", false, 1, {}, false, interfaces::RationalRate{ 90, 3 }));
        auto bound = execution->bind({ "producer", interfaces::RationalRate{ 120, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        auto binding = endpoint->getBinding();
        REQUIRE(binding);
        REQUIRE(binding.getValue().outputRate.has_value());
        CHECK(binding.getValue().outputRate->numerator == 30);
        CHECK(binding.getValue().outputRate->denominator == 1);
        const interfaces::Query sensor(std::string("/sensor"));
        const auto column = interfaces::details::StagedColumn{ { "/sensor" }, "value", scalar(2.0f), std::nullopt };
        REQUIRE(endpoint->write({ 0, {}, {} }, {}));
        REQUIRE(execution->start(interfaces::Duration(150'000'000)));
        for (const auto [time, due] : std::vector<std::pair<interfaces::Timestamp, bool>>{ { 0, true },
                                                                                           { 8'333'333, false },
                                                                                           { 16'666'667, false },
                                                                                           { 25'000'000, false },
                                                                                           { 33'333'333, true },
                                                                                           { 100'000'001, true },
                                                                                           { 133'333'332, false },
                                                                                           { 133'333'333, true } })
        {
            if (time)
            {
                REQUIRE(endpoint->write({ time, {}, {} }, {}));
            }
            auto reply = endpoint->waitForActivation({});
            REQUIRE(reply);
            REQUIRE_EQ(reply.getValue().time, time);
            CHECK(endpoint->getOutputTime() == (due ? std::optional{ time } : std::nullopt));
            auto written = endpoint->stageWrite(sensor, "value", scalar(1.0f), {});
            CHECK(static_cast<bool>(written) == due);
            if (!due)
            {
                REQUIRE_FALSE(written);
                CHECK_EQ(written.getError().code, interfaces::StatusCode::ePreconditionFailed);
                const auto edited = endpoint->stageStructure({ "/sensor" }, {});
                REQUIRE_FALSE(edited);
                CHECK_EQ(edited.getError().code, interfaces::StatusCode::ePreconditionFailed);
                const auto stepped = endpoint->write({ time + 1, {}, { column } }, {});
                REQUIRE_FALSE(stepped);
                CHECK_EQ(stepped.getError().code, interfaces::StatusCode::ePreconditionFailed);
                // The missing output slot is reported before the store rejects a column without an attribute.
                const auto invalid = interfaces::details::StagedColumn{ { "/sensor" }, "", scalar(2.0f), std::nullopt };
                const auto unchecked = endpoint->write({ time + 1, {}, { invalid } }, {});
                REQUIRE_FALSE(unchecked);
                CHECK_EQ(unchecked.getError().code, interfaces::StatusCode::ePreconditionFailed);
            }
        }
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("An initialization payload publishes for a participant with an output rate")
    {
        using interfaces::details::ActivationOutcome;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto reader = std::make_shared<InitializationReader>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("setup", false, 1, {}, true, interfaces::RationalRate{ 30, 1 }));
        REQUIRE(execution->attach("reader", reader, 2));
        auto bound = execution->bind({ "setup", interfaces::RationalRate{ 120, 1 } });
        REQUIRE(bound);
        auto setup = bound.getValue();
        const interfaces::details::StagedColumn column{ { "/setup" }, "value", scalar(4.0f), std::nullopt };
        auto setupRun = std::async(std::launch::async,
                                   [&]
                                   {
                                       REQUIRE(setup->open({}).getValue());
                                       auto initialization = setup->waitForActivation({});
                                       REQUIRE(initialization);
                                       CHECK_EQ(initialization.getValue().time, -1);
                                       // The initialization activation is not on the output grid, and publishes.
                                       CHECK(setup->getOutputTime() == std::optional<interfaces::Timestamp>(-1));
                                       REQUIRE(setup->write({ 0, std::nullopt, { column } }, {}));
                                       auto first = setup->waitForActivation({});
                                       REQUIRE(first);
                                       REQUIRE_EQ(first.getValue().outcome, ActivationOutcome::eActivation);
                                       CHECK_EQ(first.getValue().time, 0);
                                       CHECK(setup->getOutputTime() == std::optional<interfaces::Timestamp>(0));
                                   });
        REQUIRE(execution->start(std::nullopt));
        setupRun.get();
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(reader->seen == std::optional<float>(4.0f));
    }

    TEST_CASE("A reactive participant's payload between its output slots is refused and never published")
    {
        using interfaces::details::ActivationOutcome;
        using interfaces::details::StagedColumn;
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", std::make_shared<NativeCounter>(), 1));
        // A 35 ns output period over 10 ns producer publications: the first activation at or after each grid point
        // publishes, so the second output lands at 40, after its grid point.
        REQUIRE(execution->attach("consumer", true, 2, { "producer" }, false, interfaces::RationalRate{ 200'000'000, 7 }));
        auto bound = execution->bind(interfaces::SimulationViewContext{ "consumer" });
        REQUIRE(bound);
        auto consumer = bound.getValue();
        const StagedColumn sentinel{ { "/consumer" }, "value", scalar(-1.0f), std::nullopt };
        const StagedColumn invalid{ { "/consumer" }, "", scalar(-1.0f), std::nullopt };
        std::vector<std::pair<interfaces::Timestamp, bool>> seen;
        // The first step write declares the participant's initial progress.
        REQUIRE(consumer->write({ std::nullopt, std::nullopt, {} }, {}));
        auto consuming = std::async(
            std::launch::async,
            [&]
            {
                for (;;)
                {
                    auto reply = consumer->waitForActivation({});
                    if (!reply || reply.getValue().outcome != ActivationOutcome::eActivation)
                    {
                        return;
                    }
                    const auto time = reply.getValue().time;
                    const bool due = consumer->getOutputTime().has_value();
                    seen.emplace_back(time, due);
                    std::vector<StagedColumn> payload;
                    if (due)
                    {
                        payload.push_back({ { "/consumer" }, "value", scalar(static_cast<float>(time)), std::nullopt });
                    }
                    else
                    {
                        // Refused before the store checks a column, valid or not.
                        for (const auto& refusedColumn : { sentinel, invalid })
                        {
                            const auto refused = consumer->write({ std::nullopt, std::nullopt, { refusedColumn } }, {});
                            REQUIRE_FALSE(refused);
                            CHECK_EQ(refused.getError().code, interfaces::StatusCode::ePreconditionFailed);
                        }
                    }
                    // A refused payload leaves the activation open for another step write.
                    if (!consumer->write({ std::nullopt, std::nullopt, payload }, {}))
                    {
                        return;
                    }
                }
            });
        runFor(*execution, 65);
        // The last two activations were between output slots, so a staged sentinel would be the latest value.
        CHECK(first(readSealed(*execution, *store, "/consumer", "value")) == 40.0f);
        execution->stop();
        consuming.get();
        REQUIRE(execution->close(true));
        CHECK(seen ==
              std::vector<std::pair<interfaces::Timestamp, bool>>{
                  { 0, true }, { 10, false }, { 20, false }, { 30, false }, { 40, true }, { 50, false }, { 60, false } });
    }

    TEST_CASE("A step write's payload is staged only when the step write is accepted")
    {
        using interfaces::details::ActivationOutcome;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto bound = execution->bind(interfaces::SimulationViewContext{
            "producer", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto handle = bound.getValue();
        const auto column = [](float value) {
            return interfaces::details::StagedColumn{ { "/sensor" }, "value", scalar(value), std::nullopt };
        };
        const auto activationAt = [&](interfaces::Timestamp time)
        {
            auto reply = handle->waitForActivation({});
            REQUIRE(reply);
            REQUIRE_EQ(reply.getValue().outcome, ActivationOutcome::eActivation);
            CHECK_EQ(reply.getValue().time, time);
        };
        // An application participant's first step write has no activation to publish output with.
        CHECK_EQ(handle->write({ 0, std::nullopt, { column(0.0f) } }, {}).getError().code,
                 interfaces::StatusCode::eNotSupported);
        REQUIRE(handle->write({ 0, std::nullopt, {} }, {}));
        REQUIRE(execution->start(interfaces::Duration(10)));
        activationAt(0);

        // A rejected step write stages none of its payload, so a corrected attempt carries it again.
        CHECK_EQ(handle->write({ 0, std::nullopt, { column(1.0f) } }, {}).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        REQUIRE(handle->write({ 1, std::nullopt, { column(1.0f) } }, {}));
        activationAt(1);
        CHECK(first(handle->read(interfaces::Query(std::string("/sensor")), "value", std::nullopt)) == 1.0f);

        // A repeated column rejects the whole step write, which keeps the activation open.
        CHECK_EQ(handle->write({ 2, std::nullopt, { column(2.0f), column(3.0f) } }, {}).getError().code,
                 interfaces::StatusCode::eWriteConflict);
        // Another output time is not supported.
        auto later = column(2.0f);
        later.time = 5;
        CHECK_EQ(
            handle->write({ 2, std::nullopt, { later } }, {}).getError().code, interfaces::StatusCode::eNotSupported);
        REQUIRE(handle->write({ 2, std::nullopt, { column(2.0f) } }, {}));
        activationAt(2);
        CHECK(first(handle->read(interfaces::Query(std::string("/sensor")), "value", std::nullopt)) == 2.0f);

        execution->stop();
        CHECK_EQ(
            handle->write({ 3, std::nullopt, { column(3.0f) } }, {}).getError().code, interfaces::StatusCode::eStopped);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A step write's column keeps its query while it names the same paths")
    {
        using interfaces::details::ActivationOutcome;
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto bound = execution->bind(interfaces::SimulationViewContext{
            "producer", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto handle = bound.getValue();
        const auto column = [](std::vector<std::string> paths, std::vector<float> values, std::string attribute = "value")
        {
            return interfaces::details::StagedColumn{ std::move(paths), std::move(attribute),
                                                      interfaces::Values(array::Array(values)), std::nullopt };
        };
        const auto stepAt = [&](interfaces::Timestamp time, std::vector<interfaces::details::StagedColumn> written)
        {
            REQUIRE(handle->write({ time, std::nullopt, std::move(written) }, {}));
            auto reply = handle->waitForActivation({});
            REQUIRE(reply);
            REQUIRE_EQ(reply.getValue().outcome, ActivationOutcome::eActivation);
        };
        const auto valueAt = [&](const std::string& path, const std::string& attribute = "value")
        { return first(handle->read(interfaces::Query(path), attribute, std::nullopt)); };
        REQUIRE(handle->write({ 0, std::nullopt, {} }, {}));
        REQUIRE(execution->start(interfaces::Duration(10)));
        REQUIRE(handle->waitForActivation({}));

        stepAt(1, { column({ "/a", "/b" }, { 1.0f, 2.0f }) });
        stepAt(2, { column({ "/a", "/b" }, { 3.0f, 4.0f }) });
        CHECK(store->getFreshQueryCount() == 1);
        CHECK(valueAt("/a") == 3.0f);
        CHECK(valueAt("/b") == 4.0f);
        // Other paths, or the same in another order, take a new query, and each value still reaches its path.
        stepAt(3, { column({ "/b", "/a" }, { 5.0f, 6.0f }) });
        CHECK(store->getFreshQueryCount() == 2);
        CHECK(valueAt("/a") == 6.0f);
        CHECK(valueAt("/b") == 5.0f);
        stepAt(4, { column({ "/b", "/a" }, { 7.0f, 8.0f }) });
        CHECK(store->getFreshQueryCount() == 2);
        CHECK(valueAt("/a") == 8.0f);
        // Each column of a step write keeps its own query, including two of one attribute.
        const auto several = [&](float base)
        {
            return std::vector<interfaces::details::StagedColumn>{ column({ "/a", "/b" }, { base, base + 1 }),
                                                                   column({ "/c" }, { base + 2 }),
                                                                   column({ "/a" }, { base + 3 }, "other") };
        };
        stepAt(5, several(10.0f));
        CHECK(store->getFreshQueryCount() == 5);
        stepAt(6, several(20.0f));
        CHECK(store->getFreshQueryCount() == 5);
        CHECK(valueAt("/b") == 21.0f);
        CHECK(valueAt("/c") == 22.0f);
        CHECK(valueAt("/a", "other") == 23.0f);

        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Application participants with an initialization activation initialize in position order")
    {
        using interfaces::details::ActivationOutcome;
        using Handle = std::shared_ptr<interfaces::details::IExecutionEndpoint>;
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        // Application participants initialize before and after a native one.
        REQUIRE(execution->attach("setup", false, 2, {}, true));
        REQUIRE(execution->attach("counter", std::make_shared<Counter>(), 3));
        REQUIRE(execution->attach("late", false, 4, {}, true));
        REQUIRE(execution->attach("reader", false, 5, {}));
        const auto bindAt = [&](const std::string& identity) -> Handle
        {
            auto bound = execution->bind(interfaces::SimulationViewContext{
                identity, isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
            REQUIRE(bound);
            return bound.getValue();
        };
        auto setup = bindAt("setup");
        auto late = bindAt("late");
        auto reader = bindAt("reader");
        const interfaces::Query setupPrim(std::string("/setup"));
        const interfaces::Query counterPrim(std::string("/counter"));
        const interfaces::Query latePrim(std::string("/late"));

        // Until the first start reserves its ordinal, the endpoint does not open and its binding names none.
        CHECK_FALSE(setup->getBinding().getValue().initializationOrdinal.has_value());
        CHECK_FALSE(setup->open({ std::chrono::steady_clock::now() + 10ms }).getValue());
        CHECK(reader->open({}).getValue());
        CHECK_FALSE(reader->getBinding().getValue().initializationOrdinal.has_value());
        // Its first step write ends the initialization activation, so it waits for that activation first.
        CHECK_EQ(setup->write({ 0, std::nullopt, {} }, {}).getError().code, interfaces::StatusCode::ePreconditionFailed);

        const auto initialization = [](const Handle& handle)
        {
            REQUIRE(handle->open({}).getValue());
            auto reply = handle->waitForActivation({});
            REQUIRE(reply);
            REQUIRE_EQ(reply.getValue().outcome, ActivationOutcome::eActivation);
            CHECK_EQ(reply.getValue().time, -1);
            CHECK_EQ(handle->getCurrentTime(), -1);
            // Waiting again returns the open initialization.
            CHECK_EQ(handle->waitForActivation({}).getValue().time, -1);
        };
        const auto timeZero = [](const Handle& handle)
        {
            auto reply = handle->waitForActivation({});
            REQUIRE(reply);
            REQUIRE_EQ(reply.getValue().outcome, ActivationOutcome::eActivation);
            CHECK_EQ(reply.getValue().time, 0);
        };
        auto setupRun = std::async(std::launch::async,
                                   [&]
                                   {
                                       initialization(setup);
                                       // The native participant after it has not initialized yet.
                                       CHECK_FALSE(setup->read(counterPrim, "count", std::nullopt).hasValue());
                                       // Initialization output takes the initialization's time.
                                       CHECK_EQ(setup->stageWrite(setupPrim, "value", scalar(7.0f), 0).getError().code,
                                                interfaces::StatusCode::eNotSupported);
                                       REQUIRE(setup->stageWrite(setupPrim, "value", scalar(7.0f), std::nullopt));
                                       // The first time of its cadence is zero.
                                       CHECK_EQ(setup->write({ 5, std::nullopt, {} }, {}).getError().code,
                                                interfaces::StatusCode::eInvalidArgument);
                                       REQUIRE(setup->write({ 0, std::nullopt, {} }, {}));
                                       timeZero(setup);
                                       // Completing it lets the participants after it run at time zero.
                                       REQUIRE(setup->write({ 1, std::nullopt, {} }, {}));
                                   });
        auto lateRun = std::async(
            std::launch::async,
            [&]
            {
                initialization(late);
                // It reads what those before it wrote, application and native alike.
                CHECK(first(late->read(setupPrim, "value", std::nullopt)) == 7.0f);
                CHECK(first(late->read(counterPrim, "count", std::nullopt)) == -1.0f);
                // Its step write carries its output.
                REQUIRE(late->write({ 0, std::nullopt, { { { "/late" }, "value", scalar(8.0f), std::nullopt } } }, {}));
                timeZero(late);
                REQUIRE(late->write({ 1, std::nullopt, {} }, {}));
            });
        auto readerRun = std::async(std::launch::async,
                                    [&]
                                    {
                                        REQUIRE(reader->write({ 0, std::nullopt, {} }, {}));
                                        timeZero(reader);
                                        // Every initialization output precedes time zero.
                                        CHECK(first(reader->read(setupPrim, "value", std::nullopt)) == 7.0f);
                                        CHECK(first(reader->read(latePrim, "value", std::nullopt)) == 8.0f);
                                    });
        REQUIRE(execution->start(std::nullopt));
        setupRun.get();
        lateRun.get();
        readerRun.get();
        const auto setupOrdinal = setup->getBinding().getValue().initializationOrdinal;
        const auto lateOrdinal = late->getBinding().getValue().initializationOrdinal;
        REQUIRE(setupOrdinal.has_value());
        REQUIRE(lateOrdinal.has_value());
        // The native participant between them has the ordinal between theirs.
        CHECK_EQ(*lateOrdinal, *setupOrdinal + 2);
        CHECK(store->getTimeMapping()->timeZeroOrdinal > *lateOrdinal);
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A reactive participant initializes, and a native participant after it reads its initialization output")
    {
        using interfaces::details::ActivationOutcome;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto reader = std::make_shared<InitializationReader>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("setup", true, 1, {}, true));
        REQUIRE(execution->attach("reader", reader, 2));
        auto bound = execution->bind(interfaces::SimulationViewContext{ "setup" });
        REQUIRE(bound);
        auto setup = bound.getValue();
        // Output sent before the initialization activation opens is refused as early as a step write without it.
        const interfaces::details::StagedColumn early{ { "/setup" }, "value", scalar(1.0f), std::nullopt };
        CHECK_EQ(setup->write({ std::nullopt, std::nullopt, { early } }, {}).getError().code,
                 interfaces::StatusCode::ePreconditionFailed);
        auto setupRun = std::async(std::launch::async,
                                   [&]
                                   {
                                       REQUIRE(setup->open({}).getValue());
                                       auto initialization = setup->waitForActivation({});
                                       REQUIRE(initialization);
                                       CHECK_EQ(initialization.getValue().time, -1);
                                       REQUIRE(setup->stageWrite(interfaces::Query(std::string("/setup")), "value",
                                                                 scalar(4.0f), std::nullopt));
                                       REQUIRE(setup->write({ std::nullopt, std::nullopt, {} }, {}));
                                       // A reactive participant then activates at time zero.
                                       auto first = setup->waitForActivation({});
                                       REQUIRE(first);
                                       REQUIRE_EQ(first.getValue().outcome, ActivationOutcome::eActivation);
                                       CHECK_EQ(first.getValue().time, 0);
                                   });
        REQUIRE(execution->start(std::nullopt));
        setupRun.get();
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(reader->seen == std::optional<float>(4.0f));
    }

    TEST_CASE("Stopping while an initialization activation is open but not taken ends it")
    {
        using interfaces::details::ActivationOutcome;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("setup", false, 1, {}, true));
        auto bound = execution->bind(
            interfaces::SimulationViewContext{ "setup", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto setup = bound.getValue();
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(setup->open({}).getValue());
        // The dispatcher opens the initialization activation, with its input lease; the participant does not take it
        // before the stop.
        const auto until = std::chrono::steady_clock::now() + 5s;
        while (setup->getCurrentTime() != -1 && std::chrono::steady_clock::now() < until)
        {
            std::this_thread::sleep_for(1ms);
        }
        REQUIRE_EQ(setup->getCurrentTime(), -1);
        execution->stop();
        CHECK_EQ(setup->waitForActivation({}).getValue().outcome, ActivationOutcome::eStopped);
        // The input lease it held does not keep closing waiting.
        REQUIRE(execution->close(true));
    }

    TEST_CASE("An initialization activation's startup clock starts at its turn")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 50ms, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("setup", false, 1, {}, true));
        auto bound = execution->bind(
            interfaces::SimulationViewContext{ "setup", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto started = execution->start(interfaces::Duration(1));
        REQUIRE(started);
        // A participant that never takes its initialization activation fails the run at startup.
        auto reached = execution->waitForTarget(*started.getValue());
        REQUIRE_FALSE(reached);
        CHECK_EQ(reached.getError().code, interfaces::StatusCode::eTimeout);
        CHECK(reached.getError().details.at("phase") == interfaces::DetailValue(std::string("startup")));
        // Its endpoint opens to the run's failure.
        auto opened = bound.getValue()->open({});
        REQUIRE_FALSE(opened);
        CHECK(opened.getError().details.count(std::string(interfaces::details::g_kRunFailedDetail)) == 1);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("An activation wait ends with its budget, and closing the handle wakes it")
    {
        using interfaces::details::ActivationOutcome;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto bound = execution->bind(interfaces::SimulationViewContext{
            "producer", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto handle = bound.getValue();
        // The run has not started, so the first activation cannot open yet.
        REQUIRE(handle->write({ 0, std::nullopt, {} }, {}));
        const auto shortly = std::chrono::steady_clock::now() + 50ms;
        auto waited = handle->waitForActivation({ shortly });
        REQUIRE(waited);
        CHECK_EQ(waited.getValue().outcome, ActivationOutcome::eNotReady);
        CHECK(std::chrono::steady_clock::now() >= shortly);

        auto parked = std::async(std::launch::async, [&] { return handle->waitForActivation({}); });
        CHECK(parked.wait_for(100ms) == std::future_status::timeout);
        handle->close();
        REQUIRE(parked.wait_for(5s) == std::future_status::ready);
        CHECK_EQ(parked.get().getError().code, interfaces::StatusCode::eUnavailable);
        CHECK_EQ(handle->write({ 1, std::nullopt, {} }, {}).getError().code, interfaces::StatusCode::eUnavailable);
        CHECK_EQ(handle->getBinding().getError().code, interfaces::StatusCode::eUnavailable);
        handle->close();
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Endpoint handles reject an unsupported latency and report participant failures")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto bound = execution->bind(interfaces::SimulationViewContext{
            "producer", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto handle = bound.getValue();
        CHECK_EQ(handle->write({ 0, interfaces::Duration(1), {} }, {}).getError().code,
                 interfaces::StatusCode::eNotSupported);
        // A zero latency is the local execution's own, so it is accepted.
        REQUIRE(handle->write({ 0, interfaces::Duration(0), {} }, {}));
        REQUIRE(handle->participantFailed("sensor disconnected"));
        const auto failure = execution->getTerminalOutcome();
        REQUIRE(failure.has_value());
        REQUIRE_FALSE(failure->hasValue());
        CHECK_EQ(failure->getError().code, interfaces::StatusCode::eInternalError);
        CHECK(failure->getError().message.find("sensor disconnected") != std::string::npos);
        CHECK(failure->getError().message.find("producer") != std::string::npos);
        // Later calls see the run's failure, marked as the run's.
        const auto runFailed = [](const interfaces::Status& status)
        {
            const auto marker = status.details.find(std::string(interfaces::details::g_kRunFailedDetail));
            return marker != status.details.end() && marker->second == interfaces::DetailValue(true);
        };
        auto waited = handle->waitForActivation({});
        REQUIRE_FALSE(waited);
        CHECK_EQ(waited.getError().code, interfaces::StatusCode::eInternalError);
        CHECK(runFailed(waited.getError()));
        auto read = handle->read(interfaces::Query(std::string("/sensor")), "value", std::nullopt);
        REQUIRE_FALSE(read);
        CHECK_EQ(read.getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_FALSE(runFailed(read.getError()));
        auto opened = handle->open({});
        REQUIRE_FALSE(opened);
        CHECK_EQ(opened.getError().code, interfaces::StatusCode::eInternalError);
        CHECK(runFailed(opened.getError()));
        auto written = handle->write({ 1, std::nullopt, {} }, {});
        REQUIRE_FALSE(written);
        CHECK(runFailed(written.getError()));
        (void)execution->close(true);
    }
}
