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
#include "isaacsim/common/interfaces/Types.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace test;

TEST_SUITE("Orchestration.LocalExecution")
{
    TEST_CASE("Host-driven reactive participants coalesce simultaneous producers without querying cadence")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto firstProducer = std::make_shared<Recorder>("/first");
        auto secondProducer = std::make_shared<Recorder>("/second");
        auto consumer = std::make_shared<ReactiveViewRecorder>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("first", firstProducer, 1));
        REQUIRE(execution->attach("second", secondProducer, 2));
        REQUIRE(execution->attach("consumer", consumer, 3, true, { "first", "second" }));
        runFor(*execution, 25);
        REQUIRE(execution->close(true));

        CHECK(consumer->cadenceQueries == 0);
        CHECK(consumer->initializeCalls == 1);
        CHECK(consumer->closeCalls == 1);
        // Both producers publish at each time, including zero; each pair causes only one activation.
        REQUIRE(consumer->activations.size() == 3);
        for (size_t index = 0; index < consumer->activations.size(); ++index)
        {
            CHECK(consumer->activations[index].time == static_cast<interfaces::Timestamp>(index * 10));
            CHECK(consumer->activations[index].elapsed == (index == 0 ? 0ns : 10ns));
        }
    }

    TEST_CASE("Closing joins a host-driven reactive participant waiting for a trigger")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto consumer = std::make_shared<ReactiveViewRecorder>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("consumer", consumer, 1, true, {}));
        // Passing time zero completes the bootstrap; with no producers there can be no further activation.
        runFor(*execution, 25);
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(execution->close(true));
        REQUIRE(execution->close(true));

        CHECK(consumer->cadenceQueries == 0);
        CHECK(consumer->initializeCalls == 1);
        CHECK(consumer->closeCalls == 1);
        REQUIRE(consumer->activations.size() == 1);
        CHECK(consumer->activations[0].time == 0);
        CHECK(consumer->activations[0].elapsed == 0ns);
        CHECK_FALSE(store->isExclusive());
    }

    TEST_CASE("Opted-in native participants distinguish bootstrap and publish sparse reactive chains")
    {
        bool triggerAtZero = false;
        SUBCASE("Bare bootstrap")
        {
        }
        SUBCASE("Real event at time zero")
        {
            triggerAtZero = true;
        }
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto firstNative = std::make_shared<ReactiveNative>();
        firstNative->inputPath = "/sensor";
        firstNative->outputPath = "/first";
        auto secondNative = std::make_shared<ReactiveNative>();
        secondNative->inputPath = "/first";
        secondNative->outputPath = "/second";
        REQUIRE(execution->attach("first", firstNative, 2, true, { "producer" }));
        REQUIRE(execution->attach("second", secondNative, 3, true, { "first" }));
        auto bound =
            execution->bindEndpoint(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 1, 1 } });
        REQUIRE(bound);
        auto producing =
            std::async(std::launch::async,
                       [&]
                       {
                           for (interfaces::Timestamp time = 0;; time += 7)
                           {
                               auto active = execution->step(*bound.getValue(), time, std::nullopt);
                               if (!active || !active.getValue())
                               {
                                   return;
                               }
                               if ((triggerAtZero && time == 0) || time == 7 || time == 21)
                               {
                                   REQUIRE(execution->write(*bound.getValue(), std::string("/sensor"), "value",
                                                            scalar(static_cast<float>(time)), std::nullopt));
                               }
                           }
                       });
        runFor(*execution, 25);
        CHECK(first(readSealed(*execution, *store, "/second", "value")) == 21.0f);
        execution->stop();
        producing.get();
        REQUIRE(execution->close(true));
        for (const auto& participant : { firstNative, secondNative })
        {
            CHECK(participant->reactive);
            CHECK(participant->closed);
            REQUIRE(participant->activations.size() == 3);
            CHECK(participant->activations[0].time == 0);
            CHECK(participant->activations[0].elapsed == interfaces::Duration(0));
            CHECK(participant->activations[0].triggered == triggerAtZero);
            CHECK(participant->activations[1].time == 7);
            CHECK(participant->activations[1].elapsed == interfaces::Duration(7));
            CHECK(participant->activations[1].triggered);
            CHECK(participant->activations[2].time == 21);
            CHECK(participant->activations[2].elapsed == interfaces::Duration(14));
            CHECK(participant->activations[2].triggered);
        }
    }

    TEST_CASE("Native activations between output slots advance without triggering reactive consumers")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        const interfaces::RationalRate outputRate{ 25'000'000, 1 }; // One publication per four 10 ns steps.
        auto rejected = execution->attach("producer", std::make_shared<OwnerReader>(), 1, false, {}, outputRate);
        REQUIRE_FALSE(rejected);
        CHECK_EQ(rejected.getError().code, interfaces::StatusCode::eNotSupported);
        auto producer = std::make_shared<NativeCounter>();
        auto consumer = std::make_shared<ReactiveNative>();
        REQUIRE(execution->attach("producer", producer, 1, false, {}, outputRate));
        REQUIRE(execution->attach("consumer", consumer, 2, true, { "producer" }));
        runFor(*execution, 75);
        CHECK(first(readSealed(*execution, *store, "/counter", "count")) == 40.0f);
        execution->stop();
        REQUIRE(execution->close(true));
        REQUIRE_EQ(producer->activations.size(), 8);
        for (size_t i = 0; i < producer->activations.size(); ++i)
        {
            const auto& activation = producer->activations[i];
            CHECK_EQ(activation.time, static_cast<interfaces::Timestamp>(10 * i));
            CHECK_EQ(activation.publishesOutput, i % 4 == 0);
        }
        REQUIRE_EQ(consumer->activations.size(), 2);
        CHECK_EQ(consumer->activations[0].time, 0);
        CHECK(consumer->activations[0].triggered);
        CHECK_EQ(consumer->activations[1].time, 40);
        CHECK(consumer->activations[1].triggered);
    }

    TEST_CASE("A native participant reporting output between its output slots fails the run")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        auto producer = std::make_shared<NativeCounter>();
        producer->claimsSkippedOutput = true;
        REQUIRE(execution->attach("producer", producer, 1, false, {}, interfaces::RationalRate{ 25'000'000, 1 }));
        auto started = execution->start(interfaces::Duration(75));
        REQUIRE(started);
        CHECK_FALSE(execution->waitForTarget(*started.getValue()));
        const auto outcome = execution->getTerminalOutcome();
        REQUIRE(outcome.has_value());
        REQUIRE_FALSE(outcome->hasValue());
        CHECK(outcome->getError().message.find("outside its output schedule") != std::string::npos);
        // The time-zero output publishes; the activation after it is the first to report output off schedule.
        REQUIRE_EQ(producer->activations.size(), 2);
        CHECK_FALSE(producer->activations[1].publishesOutput);
        // The failed output, which may have written anything, is recorded before exclusive use ends; no seal covers it.
        const auto failed = producer->activations[1].outputOrdinal;
        const auto events = store->sealEvents();
        CHECK(std::find(events.begin(), events.end(), "native " + std::to_string(failed) + " without history") !=
              events.end());
        CHECK(std::none_of(events.begin(), events.end(),
                           [&](const std::string& event)
                           { return event.rfind("seal ", 0) == 0 && std::stoull(event.substr(5)) >= failed; }));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Every native activation at an output rate is recorded before a seal covers its output")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        auto producer = std::make_shared<NativeCounter>();
        REQUIRE(execution->attach("producer", producer, 1, false, {}, interfaces::RationalRate{ 25'000'000, 1 }));
        runFor(*execution, 75);
        execution->stop();
        REQUIRE(execution->close(true));
        std::vector<uint64_t> sealed;
        size_t natives = 0;
        for (const auto& event : store->sealEvents())
        {
            if (event.rfind("native ", 0) == 0)
            {
                ++natives;
                const auto ordinal = std::stoull(event.substr(7));
                CHECK(std::none_of(sealed.begin(), sealed.end(), [&](uint64_t seal) { return seal >= ordinal; }));
            }
            else
            {
                sealed.push_back(std::stoull(event.substr(5)));
            }
        }
        // The initialization and every activation, between output slots too.
        REQUIRE_EQ(producer->activations.size(), 8);
        CHECK_EQ(natives, producer->activations.size() + 1);
        CHECK_FALSE(sealed.empty());
    }

    TEST_CASE("Reactive attachment rejects ordinal capabilities without reserving the identity")
    {
        bool nativeStage = false;
        SUBCASE("OVStage store")
        {
            nativeStage = true;
        }
        SUBCASE("Data-only store")
        {
        }
        auto store = std::make_shared<FakeStore>();
        store->setNative(nativeStage);
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        auto native = std::make_shared<OwnerReader>();
        auto dual = std::make_shared<NativeCounter>();
        auto nativeResult = execution->attach("participant", native, 1, true, {});
        REQUIRE_FALSE(nativeResult);
        CHECK(nativeResult.getError().code == interfaces::StatusCode::eNotSupported);
        auto dualResult = execution->attach("participant", dual, 1, true, {});
        REQUIRE_FALSE(dualResult);
        CHECK(dualResult.getError().code == interfaces::StatusCode::eNotSupported);
        // Rejected attachments leave both the identity and position available for a supported mode.
        REQUIRE(execution->attach("participant", dual, 1));
        if (nativeStage)
        {
            REQUIRE(execution->attach("native", native, 2));
        }
        CHECK(dual->fallbackCalls == 0);
        CHECK(dual->activations.empty());
        CHECK_FALSE(store->isExclusive());
        REQUIRE(execution->close(true));
    }
}
