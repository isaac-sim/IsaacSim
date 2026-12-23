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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/simulation/details/ActivationWaits.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

namespace interfaces = isaacsim::common::interfaces;
namespace orchestration = isaacsim::simulation;
namespace execution = orchestration::details;

TEST_SUITE("Orchestration.ActivationWaits")
{
    TEST_CASE("Closing from a callback captures other outcomes before their owner is destroyed")
    {
        auto waits = std::make_unique<execution::ActivationWaits>();
        std::promise<void> entered;
        std::promise<void> released;
        auto release = released.get_future();
        bool ownerAlive = true;
        auto first = waits->add([]() -> std::optional<interfaces::Result<bool>> { return true; }, {},
                                [&](auto)
                                {
                                    entered.set_value();
                                    release.wait_for(std::chrono::seconds(10));
                                    waits->close(false, true);
                                    ownerAlive = false;
                                    waits.reset();
                                });
        REQUIRE(entered.get_future().wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        std::promise<interfaces::Result<bool>> completed;
        auto outcome = completed.get_future();
        std::atomic<int> probes{ 0 };
        auto second = waits->add(
            [&]() -> std::optional<interfaces::Result<bool>>
            {
                ++probes;
                CHECK(ownerAlive);
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eInternalError, "retained terminal outcome" });
            },
            {}, [&](auto result) { completed.set_value(std::move(result)); });
        released.set_value();
        REQUIRE(outcome.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        const auto result = outcome.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().message == "retained terminal outcome");
        CHECK(probes == 1);
        first->cancel();
        second->cancel();
    }

    TEST_CASE("Closing parked waits delivers a terminal timeout rather than retrying it")
    {
        execution::ActivationWaits waits;
        std::promise<interfaces::Result<bool>> result;
        auto future = result.get_future();
        // An empty probe result keeps the wait parked, so only close() can complete it.
        auto registration = waits.add([]() -> std::optional<interfaces::Result<bool>> { return std::nullopt; }, {},
                                      [&](auto value) { result.set_value(std::move(value)); });
        waits.close(interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eTimeout, "Participant made no progress" }));
        REQUIRE(future.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
        auto terminal = future.get();
        REQUIRE_FALSE(terminal);
        CHECK(terminal.getError().message == "Participant made no progress");
    }

    TEST_CASE("Cancelled replies still finish their probe once readiness changes")
    {
        execution::ActivationWaits waits;
        std::atomic<bool> ready{ false };
        std::promise<void> attempted;
        std::promise<void> finished;
        auto attemptedFuture = attempted.get_future();
        auto finishedFuture = finished.get_future();
        std::atomic<int> replies{ 0 };
        bool first = true;
        auto registration = waits.add(
            [&]() -> std::optional<interfaces::Result<bool>>
            {
                if (!ready)
                {
                    if (first)
                    {
                        first = false;
                        attempted.set_value();
                    }
                    return std::nullopt;
                }
                finished.set_value();
                return true;
            },
            {}, [&](auto) { ++replies; }, true);
        REQUIRE(attemptedFuture.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
        registration->cancel();
        ready = true;
        waits.notify();
        REQUIRE(finishedFuture.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
        waits.close();
        CHECK(replies == 0);
    }

    TEST_CASE("A wait with the longest budget still completes when its probe is ready")
    {
        // The budget's deadline is capped, so the dispatcher's timed wait still wakes on the probe's change.
        execution::ActivationWaits waits;
        std::atomic<bool> ready{ false };
        std::promise<interfaces::Result<bool>> completed;
        auto future = completed.get_future();
        auto registration = waits.add(
            [&]() -> std::optional<interfaces::Result<bool>>
            {
                if (!ready)
                {
                    return std::nullopt;
                }
                return interfaces::Result<bool>(true);
            },
            interfaces::Duration::max(), [&](auto result) { completed.set_value(std::move(result)); });
        CHECK(future.wait_for(std::chrono::milliseconds(50)) == std::future_status::timeout);
        ready = true;
        waits.notify();
        REQUIRE(future.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        CHECK(future.get().getValue());
    }

    TEST_CASE("An asynchronous operation timeout is delivered without waiting for registry closure")
    {
        execution::ActivationWaits waits;
        std::promise<interfaces::Result<bool>> completed;
        auto future = completed.get_future();
        auto registration = waits.add(
            []() -> std::optional<interfaces::Result<bool>> {
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eTimeout, "Runtime startup expired" });
            },
            {}, [&](auto result) { completed.set_value(std::move(result)); });
        REQUIRE(future.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
        auto result = future.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().message == "Runtime startup expired");
    }

    TEST_CASE("Cancelling an unready wait suppresses callback delivery")
    {
        execution::ActivationWaits waits;
        std::atomic<bool> ready{ false };
        std::atomic<int> replies{ 0 };
        auto registration = waits.add([&]() -> std::optional<interfaces::Result<bool>>
                                      { return ready ? std::optional<interfaces::Result<bool>>(true) : std::nullopt; },
                                      {}, [&](auto) { ++replies; });
        registration->cancel();
        ready = true;
        waits.notify();
        waits.close();
        CHECK(replies == 0);
    }

    TEST_CASE("A callback can release its own wait handle")
    {
        execution::ActivationWaits waits;
        std::atomic<bool> ready{ false };
        std::promise<void> completed;
        auto future = completed.get_future();
        std::shared_ptr<interfaces::IWaitHandle> registration;
        registration = waits.add([&]() -> std::optional<interfaces::Result<bool>>
                                 { return ready ? std::optional<interfaces::Result<bool>>(true) : std::nullopt; },
                                 {},
                                 [&](auto)
                                 {
                                     registration.reset();
                                     completed.set_value();
                                 });
        ready = true;
        waits.notify();
        REQUIRE(future.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
        waits.close();
    }

    TEST_CASE("A wait added after closing completes at once with the terminal outcome, without its probe")
    {
        execution::ActivationWaits waits;
        waits.close(interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eDataLoss, "closed run" }));
        bool probed = false;
        std::optional<interfaces::Result<bool>> delivered;
        auto registration = waits.add(
            [&]() -> std::optional<interfaces::Result<bool>>
            {
                probed = true;
                return true;
            },
            {}, [&](interfaces::Result<bool> result) { delivered.emplace(std::move(result)); });
        // Delivered on the caller's thread before add() returns.
        REQUIRE(delivered);
        REQUIRE_FALSE(*delivered);
        CHECK(delivered->getError().code == interfaces::StatusCode::eDataLoss);
        CHECK(delivered->getError().message == "closed run");
        CHECK_FALSE(probed);
    }

    TEST_CASE("A probe that throws completes its wait with the exception as an internal error")
    {
        execution::ActivationWaits waits;
        std::promise<interfaces::Result<bool>> completed;
        auto future = completed.get_future();
        auto registration =
            waits.add([]() -> std::optional<interfaces::Result<bool>> { throw std::runtime_error("probe broke"); }, {},
                      [&](interfaces::Result<bool> result) { completed.set_value(std::move(result)); });
        REQUIRE(future.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        const auto result = future.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eInternalError);
        CHECK(result.getError().message == "probe broke");
    }

    TEST_CASE("Closing with pending resolution probes a parked wait once more, then falls back to the terminal outcome")
    {
        execution::ActivationWaits waits;
        std::atomic<int> probes{ 0 };
        std::promise<void> parked;
        std::promise<interfaces::Result<bool>> completed;
        auto future = completed.get_future();
        auto registration = waits.add(
            [&]() -> std::optional<interfaces::Result<bool>>
            {
                if (++probes == 1)
                {
                    parked.set_value();
                }
                return std::nullopt;
            },
            {}, [&](interfaces::Result<bool> result) { completed.set_value(std::move(result)); });
        REQUIRE(parked.get_future().wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        waits.close(interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eDataLoss, "closing" }), true);
        REQUIRE(future.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        const auto result = future.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().message == "closing");
        CHECK(probes == 2);
    }

    TEST_CASE("A wait whose budget expires before its probe is ready completes with a timeout")
    {
        execution::ActivationWaits waits;
        std::promise<interfaces::Result<bool>> completed;
        auto future = completed.get_future();
        auto registration = waits.add([]() -> std::optional<interfaces::Result<bool>> { return std::nullopt; },
                                      interfaces::Duration(std::chrono::milliseconds(1)),
                                      [&](interfaces::Result<bool> result) { completed.set_value(std::move(result)); });
        REQUIRE(future.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        const auto result = future.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
        CHECK(result.getError().message == "Backend wait budget expired");
    }
}
