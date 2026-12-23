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
#include <isaacsim/simulation/details/PublicationGate.hpp>

#include <atomic>
#include <chrono> // IWYU pragma: keep
#include <condition_variable>
#include <cstddef>
#include <future>
#include <mutex>
#include <optional>
#include <utility>

using isaacsim::simulation::details::PublicationGate;
using namespace std::chrono_literals;

namespace
{
/** @brief Always unblock test workers before their future destructors join them. */
struct CloseBeforeJoin
{
    PublicationGate& gate;
    ~CloseBeforeJoin()
    {
        gate.close();
    }
};
} // namespace

TEST_SUITE("Orchestration.PublicationGate")
{
    TEST_CASE("publication waits for every active consumer including late first reads")
    {
        PublicationGate gate;
        std::atomic<int> value{ 3 };
        auto first = gate.acquireInput();
        auto second = gate.acquireInput();
        REQUIRE(first.has_value());
        REQUIRE(second.has_value());
        std::promise<void> entered;
        auto entry = entered.get_future();
        auto writer = std::async(std::launch::async,
                                 [&]
                                 {
                                     entered.set_value();
                                     auto publication = gate.acquirePublication();
                                     if (!publication)
                                     {
                                         return false;
                                     }
                                     value = 7;
                                     return true;
                                 });
        CloseBeforeJoin cleanup{ gate };
        REQUIRE(entry.wait_for(2s) == std::future_status::ready);
        CHECK(writer.wait_for(20ms) == std::future_status::timeout);
        first->release();
        CHECK(writer.wait_for(20ms) == std::future_status::timeout);
        // This consumer has not read the value until now: no eager copy exists.
        CHECK(value.load() == 3);
        second->release();
        REQUIRE(writer.wait_for(2s) == std::future_status::ready);
        CHECK(writer.get());
        CHECK(value.load() == 7);
    }

    TEST_CASE("publication excludes new input acquisition and close wakes blocked readers")
    {
        PublicationGate gate;
        auto publication = gate.acquirePublication();
        REQUIRE(publication.has_value());
        std::promise<void> entered;
        auto entry = entered.get_future();
        auto reader = std::async(std::launch::async,
                                 [&]
                                 {
                                     entered.set_value();
                                     return gate.acquireInput().has_value();
                                 });
        CloseBeforeJoin cleanup{ gate };
        REQUIRE(entry.wait_for(2s) == std::future_status::ready);
        CHECK(reader.wait_for(20ms) == std::future_status::timeout);
        gate.close(); // Must return even though the native-publication lease remains live.
        REQUIRE(reader.wait_for(2s) == std::future_status::ready);
        CHECK_FALSE(reader.get());
        publication->release();
        CHECK_FALSE(gate.acquireInput().has_value());
        CHECK_FALSE(gate.acquirePublication().has_value());
    }

    TEST_CASE("logical stop cancels queued publication without draining an activation")
    {
        PublicationGate gate;
        auto input = gate.acquireInput();
        REQUIRE(input.has_value());
        std::promise<void> entered;
        auto entry = entered.get_future();
        auto writer = std::async(std::launch::async,
                                 [&]
                                 {
                                     entered.set_value();
                                     return gate.acquirePublication().has_value();
                                 });
        CloseBeforeJoin cleanup{ gate };
        REQUIRE(entry.wait_for(2s) == std::future_status::ready);
        gate.close();
        gate.close();
        REQUIRE(writer.wait_for(2s) == std::future_status::ready);
        CHECK_FALSE(writer.get());
        input->release();
        input->release();
    }

    TEST_CASE("a closed gate still lets readers wait for a publication already in progress")
    {
        PublicationGate gate;
        auto publication = gate.acquirePublication();
        REQUIRE(publication.has_value());
        gate.close();
        CHECK_FALSE(gate.acquireInput().has_value());
        auto waiting = std::async(std::launch::async, [&] { gate.waitForPublication(); });
        CHECK(waiting.wait_for(50ms) == std::future_status::timeout);
        publication->release();
        REQUIRE(waiting.wait_for(2s) == std::future_status::ready);
        // With nothing publishing, waiting returns at once.
        gate.waitForPublication();
    }

    TEST_CASE("a wait that gives up takes no lease, and the gate tells it from a closed gate only by the wait")
    {
        PublicationGate gate;
        auto publication = gate.acquirePublication();
        REQUIRE(publication.has_value());
        // Waits until its condition holds or it was woken a set number of times.
        size_t wakes = 0;
        bool gaveUp = false;
        auto giveUp = [&](std::condition_variable& changed, std::unique_lock<std::mutex>& lock, const auto& ready)
        {
            const bool held = changed.wait_for(lock, 10ms, ready);
            ++wakes;
            gaveUp = !held;
            return held;
        };
        CHECK_FALSE(gate.acquireInput(giveUp).has_value());
        CHECK(gaveUp);
        CHECK_FALSE(gate.waitForPublication(giveUp));
        CHECK_EQ(wakes, 2u);
        publication->release();
        // The refused acquisitions counted no input: a publication is granted at once.
        CHECK(gate.tryAcquireInput().has_value());
        auto next = gate.acquirePublication();
        REQUIRE(next.has_value());
        next->release();
        auto input = gate.acquireInput(giveUp);
        CHECK(input.has_value());
        CHECK_FALSE(gaveUp);
        CHECK(gate.waitForPublication(giveUp));
        input.reset();
        gate.close();
        // A closed gate refuses at once, though the wait does not give up.
        CHECK_FALSE(gate.acquireInput(giveUp).has_value());
        CHECK_FALSE(gaveUp);
    }

    TEST_CASE("moving a lease preserves exactly one owner through gate teardown")
    {
        std::optional<PublicationGate::Lease> retained;
        {
            PublicationGate gate;
            auto input = gate.acquireInput();
            REQUIRE(input.has_value());
            retained.emplace(std::move(*input));
            input.reset();
            gate.close();
        }
        retained->release();
        retained->release();
        retained.reset();
    }

    TEST_CASE("assigning a lease releases the one it held and takes over the other")
    {
        PublicationGate gate;
        CloseBeforeJoin cleanup{ gate };
        auto first = gate.acquireInput();
        auto second = gate.acquireInput();
        REQUIRE(first.has_value());
        REQUIRE(second.has_value());
        *first = std::move(*second);
        // The moved-from lease holds nothing, so dropping it releases nothing.
        second.reset();
        auto publishing = std::async(std::launch::async, [&] { return gate.acquirePublication().has_value(); });
        CHECK(publishing.wait_for(20ms) == std::future_status::timeout);
        // The taken-over lease is the only input left.
        first.reset();
        REQUIRE(publishing.wait_for(2s) == std::future_status::ready);
        CHECK(publishing.get());
    }

    TEST_CASE("trying for an input lease takes one at once, unless publishing or closed")
    {
        PublicationGate gate;
        auto input = gate.tryAcquireInput();
        REQUIRE(input.has_value());
        // A tried lease counts like any other: publication waits for it.
        auto publishing = std::async(std::launch::async, [&] { return gate.acquirePublication(); });
        CHECK(publishing.wait_for(20ms) == std::future_status::timeout);
        input.reset();
        REQUIRE(publishing.wait_for(2s) == std::future_status::ready);
        auto publication = publishing.get();
        REQUIRE(publication.has_value());
        // While publishing, a try fails instead of waiting.
        CHECK_FALSE(gate.tryAcquireInput().has_value());
        publication.reset();
        CHECK(gate.tryAcquireInput().has_value());
        gate.close();
        CHECK_FALSE(gate.tryAcquireInput().has_value());
    }
}
