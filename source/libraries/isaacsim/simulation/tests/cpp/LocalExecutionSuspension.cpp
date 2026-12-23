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
#include "isaacsim/common/interfaces/details/IExecution.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

using namespace test;

TEST_SUITE("Orchestration.LocalExecution")
{
    TEST_CASE("Suspending and resuming before startup keeps the first activation at time zero")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto recorder = std::make_shared<Recorder>("/held");
        auto native = std::make_shared<NativeCounter>();
        REQUIRE(execution->create());
        SUBCASE("View participant")
        {
            REQUIRE(execution->attach("held", recorder, 1));
        }
        SUBCASE("Native participant")
        {
            store->setNative(true);
            REQUIRE(execution->attach("held", native, 1));
        }
        REQUIRE(execution->suspend("held"));
        REQUIRE(execution->resume("held"));
        CHECK_FALSE(execution->isSuspended("held").getValue());
        auto started = execution->start(interfaces::Duration{ 25 });
        REQUIRE(started);
        const auto completed = execution->waitForTarget(*started.getValue());
        execution->stop();
        REQUIRE(execution->close(true));
        REQUIRE(completed);
        CHECK(execution->getCurrentTime() == 25);
        if (store->getNativeStage())
        {
            REQUIRE(native->activations.size() == 3);
            for (size_t index = 0; index < native->activations.size(); ++index)
            {
                CHECK(native->activations[index].time == static_cast<interfaces::Timestamp>(index * 10));
                CHECK(native->activations[index].epoch == 0);
            }
        }
        else
        {
            CHECK(recorder->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20 });
            for (const auto& activation : recorder->activations)
            {
                CHECK(activation.epoch == 0);
            }
        }
    }

    TEST_CASE("A suspended participant holds its activations while the others keep running")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto held = std::make_shared<Recorder>("/held");
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("held", held, 1));
        REQUIRE(execution->attach("running", running, 2));
        // Suspended before the first start: it initializes, but its activation at time zero is held.
        REQUIRE(execution->suspend("held"));
        CHECK(execution->isSuspended("held").getValue());
        runFor(*execution, 35);
        CHECK(execution->getCurrentTime() == 35);
        CHECK(running->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30 });
        CHECK(held->activations.empty());

        // Resumed, its timeline starts after the sealed progress, at its own time zero.
        REQUIRE(execution->resume("held"));
        CHECK_FALSE(execution->isSuspended("held").getValue());
        runFor(*execution, 20);
        CHECK(running->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30, 40, 50 });
        REQUIRE(held->times() == std::vector<interfaces::Timestamp>{ 0, 10 });
        CHECK(held->activations[0].elapsed.count() == 0);
        CHECK(held->activations[0].epoch == 1);
        CHECK(held->activations[1].elapsed.count() == 10);
        CHECK(held->activations[1].epoch == 1);
        // Its output was published after the progress made without it.
        CHECK(errorCode(readSealed(*execution, *store, "/held", "time", 35)) == interfaces::StatusCode::eOutOfRange);
        CHECK(first(readSealed(*execution, *store, "/held", "time")) == 10.0f);
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A participant resumed after a suspension keeps a continuous timeline")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto held = std::make_shared<Recorder>("/held");
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("held", held, 1));
        REQUIRE(execution->attach("running", running, 2));
        runFor(*execution, 15);
        REQUIRE(execution->suspend("held"));
        // Suspending again has no effect.
        REQUIRE(execution->suspend("held"));
        runFor(*execution, 30);
        CHECK(running->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30, 40 });
        CHECK(held->times() == std::vector<interfaces::Timestamp>{ 0, 10 });
        REQUIRE(execution->resume("held"));
        // Resuming a participant that is not suspended has no effect.
        REQUIRE(execution->resume("held"));
        runFor(*execution, 20);
        CHECK(running->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30, 40, 50, 60 });
        REQUIRE(held->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30 });
        CHECK(held->activations[1].epoch == 0);
        CHECK(held->activations[2].epoch == 1);
        CHECK(held->activations[2].elapsed.count() == 10);
        CHECK(held->activations[3].elapsed.count() == 10);
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A participant resumed before simulation time passed it keeps its timeline")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto held = std::make_shared<Recorder>("/held");
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("held", held, 1));
        REQUIRE(execution->attach("running", running, 2));
        runFor(*execution, 5);
        REQUIRE(execution->suspend("held"));
        REQUIRE(execution->resume("held"));
        runFor(*execution, 20);
        CHECK(held->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20 });
        for (const auto& activation : held->activations)
        {
            CHECK(activation.epoch == 0);
        }
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A resumed native participant reads every input written while it was suspended")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        REQUIRE(execution->attach("running", running, 2));
        runFor(*execution, 15);
        REQUIRE(counter->activations.size() == 2);
        REQUIRE(execution->suspend("counter"));
        runFor(*execution, 40);
        CHECK(counter->activations.size() == 2);
        REQUIRE(execution->resume("counter"));
        runFor(*execution, 5);
        REQUIRE(counter->activations.size() == 3);
        const auto& before = counter->activations[1];
        const auto& after = counter->activations[2];
        CHECK(after.time == 20);
        CHECK(after.elapsed.count() == 10);
        CHECK(after.epoch == 1);
        CHECK(after.inputStartOrdinal == before.outputOrdinal + 1);
        // Four activations of the running participant were published while the counter was suspended.
        CHECK(after.inputOrdinal >= after.inputStartOrdinal + 4);
        CHECK(running->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30, 40, 50, 60 });
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A bounded run reaches its target while every participant is suspended")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto held = std::make_shared<Recorder>("/held");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("held", held, 1));
        runFor(*execution, 5);
        REQUIRE(execution->suspend("held"));
        runFor(*execution, 100);
        CHECK(execution->getCurrentTime() == 105);
        CHECK(held->times() == std::vector<interfaces::Timestamp>{ 0 });
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Only attached fixed-rate participants of a live simulation can be suspended")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        REQUIRE(execution->attach("consumer", true, 2, { "producer" }));
        CHECK(execution->suspend("missing").getError().code == interfaces::StatusCode::eNotFound);
        CHECK(execution->resume("missing").getError().code == interfaces::StatusCode::eNotFound);
        CHECK(execution->isSuspended("missing").getError().code == interfaces::StatusCode::eNotFound);
        CHECK(execution->suspend("consumer").getError().code == interfaces::StatusCode::eNotSupported);
        REQUIRE(execution->suspend("producer"));
        execution->stop();
        CHECK(execution->resume("producer").getError().code == interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A suspended application participant waits in step() and sees its own timeline")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("worker", false, 1, {}));
        REQUIRE(execution->attach("running", running, 2));
        auto bound = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "worker", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(bound);
        auto& worker = *bound.getValue();
        std::mutex mutex;
        std::vector<std::pair<interfaces::Timestamp, uint64_t>> seen;
        float input = 0.0f;
        REQUIRE(execution->writeInput(std::string("/input"), "value", scalar(1.0f), 0));
        auto working =
            std::async(std::launch::async,
                       [&]
                       {
                           for (interfaces::Timestamp time = 0;; time += 10)
                           {
                               auto active = execution->step(worker, time, std::nullopt);
                               if (!active || !active.getValue())
                               {
                                   return;
                               }
                               std::lock_guard<std::mutex> lock(mutex);
                               seen.emplace_back(worker.localTime.load(), worker.activationEpoch.load());
                               // An earlier time on the participant's timeline maps past the suspension,
                               // where the input written during it is the latest value.
                               if (time == 30)
                               {
                                   input = first(execution->read(worker, std::string("/input"), "value", time - 5));
                               }
                           }
                       });
        runFor(*execution, 15);
        REQUIRE(execution->suspend("worker"));
        REQUIRE(execution->writeInput(std::string("/input"), "value", scalar(2.0f), 40));
        runFor(*execution, 50);
        REQUIRE(execution->resume("worker"));
        runFor(*execution, 15);
        execution->stop();
        working.get();
        REQUIRE(execution->close(true));
        std::lock_guard<std::mutex> lock(mutex);
        REQUIRE(seen.size() >= 4);
        CHECK(seen[0] == std::pair<interfaces::Timestamp, uint64_t>{ 0, 0 });
        CHECK(seen[1] == std::pair<interfaces::Timestamp, uint64_t>{ 10, 0 });
        CHECK(seen[2] == std::pair<interfaces::Timestamp, uint64_t>{ 20, 1 });
        CHECK(seen[3] == std::pair<interfaces::Timestamp, uint64_t>{ 30, 1 });
        CHECK(input == 2.0f);
    }

    TEST_CASE("A participant resumed during its own activation keeps its timeline")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto gate = std::make_shared<Gate>();
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("gate", gate, 1));
        REQUIRE(execution->attach("running", running, 2));
        auto started = execution->start(interfaces::Duration(35));
        REQUIRE(started);
        gate->entered.get_future().wait();
        // The resumption is applied when the participant requests its next activation; nothing passed it meanwhile.
        REQUIRE(execution->suspend("gate"));
        REQUIRE(execution->resume("gate"));
        gate->released.set_value();
        REQUIRE(execution->waitForTarget(*started.getValue()));
        REQUIRE(gate->activations.size() == 4);
        for (const auto& activation : gate->activations)
        {
            CHECK(activation.epoch == 0);
        }
        CHECK(gate->activations[3].time == 30);
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Resumptions before a participant runs again share one timeline move")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto held = std::make_shared<Recorder>("/held");
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("held", held, 1));
        REQUIRE(execution->attach("running", running, 2));
        runFor(*execution, 15);
        REQUIRE(execution->suspend("held"));
        runFor(*execution, 30);
        // Resumed while paused: its activation moves, but suspending again holds it before it runs.
        REQUIRE(execution->resume("held"));
        REQUIRE(execution->suspend("held"));
        runFor(*execution, 30);
        REQUIRE(execution->resume("held"));
        runFor(*execution, 15);
        REQUIRE(held->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30 });
        CHECK(held->activations[2].epoch == 2);
        CHECK(held->activations[2].elapsed.count() == 10);
        CHECK(held->activations[3].epoch == 2);
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Reads and writes at explicit times follow every move of a participant's timeline")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("worker", false, 1, {}));
        REQUIRE(execution->attach("running", running, 2));
        auto bound = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "worker", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(bound);
        auto& worker = *bound.getValue();
        REQUIRE(execution->writeInput(std::string("/input"), "value", scalar(1.0f), 0));
        std::mutex mutex;
        std::vector<std::pair<interfaces::Timestamp, uint64_t>> seen;
        std::map<std::string, std::optional<interfaces::StatusCode>> outcomes;
        std::map<std::string, float> values;
        const auto record = [&](const std::string& name, const interfaces::Result<interfaces::Values>& read)
        {
            outcomes[name] = errorCode(read);
            if (read)
            {
                values[name] = first(read);
            }
        };
        auto working = std::async(
            std::launch::async,
            [&]
            {
                for (interfaces::Timestamp time = 0;; time += 10)
                {
                    auto active = execution->step(worker, time, std::nullopt);
                    if (!active || !active.getValue())
                    {
                        return;
                    }
                    std::lock_guard<std::mutex> lock(mutex);
                    seen.emplace_back(worker.localTime.load(), worker.activationEpoch.load());
                    const auto read = [&](interfaces::Timestamp at)
                    { return execution->read(worker, std::string("/input"), "value", at); };
                    if (time == 30)
                    {
                        // After the first move, an earlier time on the timeline maps past the first suspension.
                        record("after first move", read(25));
                        // Before the first move, the timeline is simulation time, where a newer value is retained.
                        record("before first move", read(5));
                        auto local = execution->write(worker, std::string("/output"), "local", scalar(1.0f), 30);
                        outcomes["write local"] = errorCode(local);
                        auto simulation = execution->write(
                            worker, std::string("/output"), "simulation", scalar(1.0f), worker.time.load());
                        outcomes["write simulation"] = errorCode(simulation);
                    }
                    if (time == 50)
                    {
                        record("after second move", read(45));
                        // Between the moves, the first move's offset applies, where a newer value is retained.
                        record("between moves", read(25));
                    }
                }
            });
        runFor(*execution, 15);
        REQUIRE(execution->suspend("worker"));
        REQUIRE(execution->writeInput(std::string("/input"), "value", scalar(2.0f), 40));
        runFor(*execution, 50);
        REQUIRE(execution->resume("worker"));
        runFor(*execution, 15);
        REQUIRE(execution->suspend("worker"));
        REQUIRE(execution->writeInput(std::string("/input"), "value", scalar(3.0f), 120));
        runFor(*execution, 60);
        REQUIRE(execution->resume("worker"));
        runFor(*execution, 15);
        execution->stop();
        working.get();
        REQUIRE(execution->close(true));
        std::lock_guard<std::mutex> lock(mutex);
        REQUIRE(seen.size() >= 6);
        CHECK(std::vector<std::pair<interfaces::Timestamp, uint64_t>>(seen.begin(), seen.begin() + 6) ==
              std::vector<std::pair<interfaces::Timestamp, uint64_t>>{
                  { 0, 0 }, { 10, 0 }, { 20, 1 }, { 30, 1 }, { 40, 2 }, { 50, 2 } });
        CHECK(outcomes["after first move"] == std::nullopt);
        CHECK(values["after first move"] == 2.0f);
        CHECK(outcomes["before first move"] == interfaces::StatusCode::eOutOfRange);
        CHECK(outcomes["write local"] == std::nullopt);
        CHECK(outcomes["write simulation"] == interfaces::StatusCode::eNotSupported);
        CHECK(outcomes["after second move"] == std::nullopt);
        CHECK(values["after second move"] == 3.0f);
        CHECK(outcomes["between moves"] == interfaces::StatusCode::eOutOfRange);
    }

    TEST_CASE("A reactive consumer of a suspended producer waits, then follows its resumed output")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto producer = std::make_shared<Recorder>("/produced");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        REQUIRE(execution->attach("consumer", true, 2, { "producer" }));
        auto bound = execution->bindEndpoint(interfaces::SimulationViewContext{ "consumer" });
        REQUIRE(bound);
        auto& consumer = *bound.getValue();
        std::mutex mutex;
        std::vector<float> seen;
        auto consuming =
            std::async(std::launch::async,
                       [&]
                       {
                           for (;;)
                           {
                               auto active = execution->step(consumer, std::nullopt, std::nullopt);
                               if (!active || !active.getValue())
                               {
                                   return;
                               }
                               auto read = execution->read(consumer, std::string("/produced"), "time", std::nullopt);
                               std::lock_guard<std::mutex> lock(mutex);
                               seen.push_back(read ? first(read) : -1.0f);
                           }
                       });
        runFor(*execution, 15);
        REQUIRE(execution->suspend("producer"));
        runFor(*execution, 30);
        {
            std::lock_guard<std::mutex> lock(mutex);
            CHECK(seen == std::vector<float>{ 0.0f, 10.0f });
        }
        REQUIRE(execution->resume("producer"));
        runFor(*execution, 15);
        CHECK_FALSE(execution->getTerminalOutcome().has_value());
        execution->stop();
        consuming.get();
        REQUIRE(execution->close(true));
        std::lock_guard<std::mutex> lock(mutex);
        // The producer's timeline continues at 20 and 30, each triggering the consumer once.
        CHECK(seen == std::vector<float>{ 0.0f, 10.0f, 20.0f, 30.0f });
    }

    TEST_CASE("Resuming a producer moves the epoch of the reactive participants it triggers, directly or in a chain")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto producer = std::make_shared<Recorder>("/produced");
        auto running = std::make_shared<Recorder>("/running");
        auto consumer = std::make_shared<ReactiveRelay>("/consumed");
        auto chained = std::make_shared<ReactiveViewRecorder>();
        auto unrelated = std::make_shared<ReactiveViewRecorder>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        REQUIRE(execution->attach("running", running, 2));
        REQUIRE(execution->attach("consumer", consumer, 3, true, { "producer" }));
        REQUIRE(execution->attach("chained", chained, 4, true, { "consumer" }));
        REQUIRE(execution->attach("unrelated", unrelated, 5, true, { "running" }));
        runFor(*execution, 15);
        // Suspended and resumed before simulation time passes its next activation: its timeline does not move.
        REQUIRE(execution->suspend("producer"));
        REQUIRE(execution->resume("producer"));
        runFor(*execution, 10);
        // While it is suspended, the running participant advances simulation time past its next activations.
        REQUIRE(execution->suspend("producer"));
        runFor(*execution, 30);
        REQUIRE(execution->resume("producer"));
        runFor(*execution, 20);
        execution->stop();
        REQUIRE(execution->close(true));

        REQUIRE(producer->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30, 40 });
        CHECK(producer->activations[2].epoch == 0);
        CHECK(producer->activations[3].epoch == 1);
        // The consumer and the participant it triggers activate at the producer's resumed output. Their first
        // activation after the suspension spans it, and its epoch increases with the producer's.
        for (const auto* activations : { &consumer->activations, &chained->activations })
        {
            REQUIRE(activations->size() == 5);
            for (size_t index = 0; index < activations->size(); ++index)
            {
                CAPTURE(index);
                CHECK((*activations)[index].epoch == (index < 3 ? 0u : 1u));
            }
            CHECK((*activations)[3].elapsed > 10ns);
            CHECK((*activations)[4].elapsed == 10ns);
        }
        // A reactive participant that the producer does not trigger keeps its epoch.
        REQUIRE_FALSE(unrelated->activations.empty());
        for (const auto& activation : unrelated->activations)
        {
            CHECK(activation.epoch == 0);
        }
    }

    TEST_CASE("Each producer move counts once in a reactive cycle and in a consumer that another producer also triggers")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto producer = std::make_shared<Recorder>("/produced");
        auto running = std::make_shared<Recorder>("/running");
        // `cycled` triggers `feedback`, whose writes trigger `cycled` again one nanosecond later.
        auto cycled = std::make_shared<ReactiveRelay>("/cycled");
        auto feedback = std::make_shared<ReactiveRelay>("/feedback");
        auto mixed = std::make_shared<ReactiveViewRecorder>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        REQUIRE(execution->attach("running", running, 2));
        REQUIRE(execution->attach("cycled", cycled, 3, true, { "producer", "feedback" }));
        REQUIRE(execution->attach("feedback", feedback, 4, true, { "cycled" }));
        REQUIRE(execution->attach("mixed", mixed, 5, true, { "producer", "running" }));
        runFor(*execution, 15);
        // Two suspensions, each long enough for simulation time to pass the producer's next activation.
        for (int suspension = 0; suspension < 2; ++suspension)
        {
            REQUIRE(execution->suspend("producer"));
            runFor(*execution, 30);
            REQUIRE(execution->resume("producer"));
            runFor(*execution, 15);
        }
        execution->stop();
        REQUIRE(execution->close(true));

        REQUIRE_FALSE(producer->activations.empty());
        CHECK(producer->activations.back().epoch == 2);
        for (const auto* activations : { &cycled->activations, &feedback->activations, &mixed->activations })
        {
            REQUIRE_FALSE(activations->empty());
            // Each move counts once: the epoch steps through 0, 1 and 2, and the cycle does not count it again.
            std::vector<uint64_t> epochs;
            for (const auto& activation : *activations)
            {
                if (epochs.empty() || epochs.back() != activation.epoch)
                {
                    epochs.push_back(activation.epoch);
                }
            }
            CHECK(epochs == std::vector<uint64_t>{ 0, 1, 2 });
        }
        // The cycle ran: `feedback`'s writes triggered `cycled` one nanosecond later.
        CHECK(std::any_of(cycled->activations.begin(), cycled->activations.end(),
                          [](const interfaces::ParticipantActivation& activation) { return activation.elapsed == 1ns; }));
        // The running producer triggered `mixed` during each suspension, before its epoch moved.
        const auto during = std::count_if(mixed->activations.begin(), mixed->activations.end(),
                                          [](const interfaces::ParticipantActivation& activation)
                                          { return activation.epoch == 0 && activation.time > 15; });
        CHECK(during > 0);
    }

    TEST_CASE("A consumer's epoch moves at its first activation triggered by the resumed producer's output")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto producer = std::make_shared<Recorder>("/produced");
        auto blocking = std::make_shared<BlockingWriter>(40);
        auto mixed = std::make_shared<ReactiveViewRecorder>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        REQUIRE(execution->attach("blocking", blocking, 2));
        REQUIRE(execution->attach("mixed", mixed, 3, true, { "producer", "blocking" }));
        runFor(*execution, 15);
        REQUIRE(execution->suspend("producer"));
        auto started = execution->start(interfaces::Duration(30));
        REQUIRE(started);
        // Resume while the other producer is inside its activation at 40: the producer's timeline moves to 41.
        REQUIRE(blocking->entered.get_future().wait_for(5s) == std::future_status::ready);
        REQUIRE(execution->resume("producer"));
        blocking->released.set_value();
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        REQUIRE(execution->close(true));

        const auto at = [&](interfaces::Timestamp time) -> const interfaces::ParticipantActivation*
        {
            for (const auto& activation : mixed->activations)
            {
                if (activation.time == time)
                {
                    return &activation;
                }
            }
            return nullptr;
        };
        // At 40 only the other producer triggered it, so nothing from the suspended producer has arrived.
        const auto* before = at(40);
        REQUIRE(before);
        CHECK(before->epoch == 0);
        // At 41 the resumed producer's output arrives, and the epoch moves with it.
        const auto* after = at(41);
        REQUIRE(after);
        CHECK(after->epoch == 1);
        CHECK(after->elapsed == 1ns);
    }

    TEST_CASE("A relay that publishes nothing passes a move on with its next publication, once")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto producer = std::make_shared<Recorder>("/produced");
        auto running = std::make_shared<Recorder>("/running");
        // Every nanosecond, so that it triggers downstream between the relay's activations.
        auto fast = std::make_shared<Recorder>("/fast", 1);
        auto relay = std::make_shared<ReactiveRelay>("/relayed", true);
        auto downstream = std::make_shared<ReactiveViewRecorder>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        REQUIRE(execution->attach("running", running, 2));
        REQUIRE(execution->attach("fast", fast, 3));
        REQUIRE(execution->attach("relay", relay, 4, true, { "producer", "running" }));
        REQUIRE(execution->attach("downstream", downstream, 5, true, { "relay", "fast" }));
        runFor(*execution, 15);
        REQUIRE(execution->suspend("producer"));
        runFor(*execution, 30);
        REQUIRE(execution->resume("producer"));
        runFor(*execution, 20);
        execution->stop();
        REQUIRE(execution->close(true));

        // The relay's first activation with the new epoch publishes nothing; its next one publishes.
        std::vector<interfaces::Timestamp> relayMoved;
        for (const auto& activation : relay->activations)
        {
            if (activation.epoch == 1)
            {
                relayMoved.push_back(activation.time);
            }
        }
        REQUIRE(relayMoved.size() >= 2);
        REQUIRE(relayMoved[1] > relayMoved[0] + 1);
        // Downstream runs on every nanosecond, including between the relay's two activations: the move reaches it with
        // the relay's next publication, not when the relay learns of it, and only once.
        bool between = false;
        bool changed = false;
        for (const auto& activation : downstream->activations)
        {
            CAPTURE(activation.time);
            CHECK(activation.epoch == (activation.time >= relayMoved[1] ? 1u : 0u));
            between = between || (activation.time > relayMoved[0] && activation.time < relayMoved[1]);
            changed = changed || activation.epoch == 1;
        }
        CHECK(between);
        CHECK(changed);
    }

    TEST_CASE("Moves of different producers add up, and a producer reached twice counts once")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto first = std::make_shared<Recorder>("/first");
        auto second = std::make_shared<Recorder>("/second");
        auto running = std::make_shared<Recorder>("/running");
        auto relay = std::make_shared<ReactiveRelay>("/relayed");
        auto consumer = std::make_shared<ReactiveViewRecorder>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("first", first, 1));
        REQUIRE(execution->attach("second", second, 2));
        REQUIRE(execution->attach("running", running, 3));
        REQUIRE(execution->attach("relay", relay, 4, true, { "first" }));
        // The consumer hears `first` directly and through the relay, and `second` directly.
        REQUIRE(execution->attach("consumer", consumer, 5, true, { "first", "relay", "second" }));
        runFor(*execution, 15);
        REQUIRE(execution->suspend("first"));
        REQUIRE(execution->suspend("second"));
        runFor(*execution, 30);
        REQUIRE(execution->resume("first"));
        REQUIRE(execution->resume("second"));
        runFor(*execution, 20);
        execution->stop();
        REQUIRE(execution->close(true));

        REQUIRE_FALSE(first->activations.empty());
        REQUIRE_FALSE(second->activations.empty());
        CHECK(first->activations.back().epoch == 1);
        CHECK(second->activations.back().epoch == 1);
        REQUIRE_FALSE(consumer->activations.empty());
        uint64_t previous = 0;
        for (const auto& activation : consumer->activations)
        {
            CAPTURE(activation.time);
            CHECK(activation.epoch >= previous);
            previous = activation.epoch;
        }
        // One move of each producer: two in all, however many paths bring them.
        CHECK(consumer->activations.back().epoch == 2);
    }

    TEST_CASE("A moved native producer moves the epoch of a native reactive consumer")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto producer = std::make_shared<NativeCounter>();
        auto running = std::make_shared<Recorder>("/running");
        auto follower = std::make_shared<ReactiveNative>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        REQUIRE(execution->attach("running", running, 2));
        REQUIRE(execution->attach("follower", follower, 3, true, { "producer" }));
        runFor(*execution, 15);
        REQUIRE(execution->suspend("producer"));
        runFor(*execution, 30);
        REQUIRE(execution->resume("producer"));
        runFor(*execution, 20);
        execution->stop();
        REQUIRE(execution->close(true));

        REQUIRE_FALSE(producer->activations.empty());
        CHECK(producer->activations.back().epoch == 1);
        // The follower's epoch changes at its first activation after the resume, and only there.
        bool moved = false;
        for (const auto& activation : follower->activations)
        {
            CAPTURE(activation.time);
            if (!moved && activation.epoch == 1)
            {
                moved = true;
                CHECK(activation.triggered);
                CHECK(activation.elapsed > 10ns);
            }
            CHECK(activation.epoch == (moved ? 1u : 0u));
        }
        CHECK(moved);
    }

    TEST_CASE("A reactive endpoint reads a moved producer's epoch in its activation replies")
    {
        using interfaces::details::ActivationOutcome;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto producer = std::make_shared<Recorder>("/produced");
        auto running = std::make_shared<Recorder>("/running");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        REQUIRE(execution->attach("running", running, 2));
        REQUIRE(execution->attach("consumer", true, 3, { "producer" }));
        auto bound = execution->bind(interfaces::SimulationViewContext{ "consumer" });
        REQUIRE(bound);
        auto handle = bound.getValue();
        REQUIRE(handle->open({}).getValue());
        struct Reply
        {
            interfaces::Timestamp time;
            uint64_t epoch;
            uint64_t handleEpoch;
        };
        std::vector<Reply> replies;
        auto consuming =
            std::async(std::launch::async,
                       [&]
                       {
                           for (;;)
                           {
                               if (!handle->write({ std::nullopt, std::nullopt, {} }, {}))
                               {
                                   return;
                               }
                               auto reply = handle->waitForActivation({});
                               if (!reply || reply.getValue().outcome != ActivationOutcome::eActivation)
                               {
                                   return;
                               }
                               replies.push_back({ reply.getValue().time, reply.getValue().epoch, handle->getEpoch() });
                           }
                       });
        runFor(*execution, 15);
        REQUIRE(execution->suspend("producer"));
        runFor(*execution, 30);
        REQUIRE(execution->resume("producer"));
        runFor(*execution, 20);
        execution->stop();
        consuming.get();
        REQUIRE(execution->close(true));

        // Before the suspension the producer triggered it at 0 and 10, with epoch 0.
        REQUIRE(replies.size() >= 2);
        CHECK(replies[0].time == 0);
        CHECK(replies[1].time == 10);
        // The reply and the handle agree; the epoch changes once, at the first activation after the suspension.
        bool moved = false;
        for (const auto& reply : replies)
        {
            CAPTURE(reply.time);
            CHECK(reply.epoch == reply.handleEpoch);
            if (!moved && reply.epoch == 1)
            {
                moved = true;
                CHECK(reply.time > 45);
            }
            CHECK(reply.epoch == (moved ? 1u : 0u));
        }
        CHECK(moved);
    }
}
