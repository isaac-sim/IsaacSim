// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/viewports/authoring/Inspection.hpp>
#include <isaacsim/viewports/authoring/Manipulation.hpp>

#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
namespace va = isaacsim::viewports::authoring;
namespace
{
class Backend final : public va::PoseBackend
{
public:
    int writes = 0;
    int restores = 0;
    int flushes = 0;
    int releases = 0;
    va::Pose captured{};
    va::CapturedPose capture(const std::string&) override
    {
        return { captured, nullptr };
    }
    void hold(const std::string&, const va::Pose&, const va::Activation&) override
    {
        ++writes;
    }
    void restore(const std::string&, const va::CapturedPose&, const va::Activation&) override
    {
        ++restores;
    }
    void flush(const va::Activation&) override
    {
        ++flushes;
    }
    void release(const std::string&) noexcept override
    {
        ++releases;
    }
};
/** @brief Backend that keeps no per-object caches, so it relies on the default release. */
class StatelessBackend final : public va::PoseBackend
{
public:
    int holds = 0;
    va::CapturedPose capture(const std::string&) override
    {
        return { {}, nullptr };
    }
    void hold(const std::string&, const va::Pose&, const va::Activation&) override
    {
        ++holds;
    }
    void restore(const std::string&, const va::CapturedPose&, const va::Activation&) override
    {
    }
    void flush(const va::Activation&) override
    {
    }
};
/** @brief Manually advanced monotonic clock for leases. */
struct ManualClock
{
    double now = 0;
    std::function<double()> read()
    {
        return [this] { return now; };
    }
};
}
TEST_SUITE("Authoring")
{
    TEST_CASE("Lease inspection expires ownership without publishing poses")
    {
        auto backend = std::make_shared<Backend>();
        ManualClock clock;
        va::LiveManipulation live(backend, 3.0, clock.read());
        live.apply("owner", { "begin", "body", "gesture", 0, std::nullopt }, { 1 });
        clock.now = 1;
        live.releaseExpired();
        CHECK(live.getHeld().size() == 1);
        CHECK(backend->writes == 1);
        CHECK(backend->flushes == 0);
        clock.now = 4;
        live.releaseExpired();
        CHECK(live.getHeld().empty());
        CHECK(backend->writes == 1);
        CHECK(backend->flushes == 0);
    }
    TEST_CASE("Native participant holds once per activation and expiration releases without restoring")
    {
        auto backend = std::make_shared<Backend>();
        ManualClock clock;
        va::LiveManipulation live(backend, 3.0, clock.read());
        va::GestureCommand command{ "begin", "opaque-object", "gesture", 0, std::nullopt };
        live.apply("owner", command, { 1 });
        clock.now = 0.1;
        live.tick({ 1 });
        CHECK(backend->writes == 1);
        clock.now = 0.2;
        live.tick({ 2 });
        clock.now = 0.3;
        live.tick({ 2 });
        CHECK(backend->writes == 2);
        command.action = "update";
        command.sequence = 1;
        command.pose = va::Pose{};
        command.pose->orientation = {};
        clock.now = 1;
        CHECK_THROWS_AS(live.apply("owner", command, { 3 }), std::invalid_argument);
        command.pose->orientation = { 0, 0, 0, 1 };
        CHECK_NOTHROW(live.apply("owner", command, { 3 }));
        CHECK_THROWS_AS(live.apply("other", command, { 3 }), std::invalid_argument);
        // The update at 1 second renewed the lease until 4 seconds.
        clock.now = 3.9;
        live.tick({ 4 });
        CHECK(live.getHeld().size() == 1);
        clock.now = 4;
        live.tick({ 5 });
        CHECK(live.getHeld().empty());
        CHECK(backend->restores == 0);
        command.action = "begin";
        clock.now = 5;
        CHECK_THROWS_AS(live.apply("owner", command, { 6 }), std::invalid_argument);
    }
    TEST_CASE("An invalid captured pose releases the object without holding it")
    {
        auto backend = std::make_shared<Backend>();
        backend->captured.orientation = {};
        va::LiveManipulation live(backend);
        CHECK_THROWS_AS(
            live.apply("owner", { "begin", "body", "gesture", 0, std::nullopt }, { 1 }), std::invalid_argument);
        CHECK(backend->releases == 1);
        CHECK(backend->writes == 0);
        CHECK(live.getHeld().empty());
    }
    TEST_CASE("Inspection deduplicates selections and rejects stale captures after replacement")
    {
        ManualClock clock;
        va::PropertyInspection cache(clock.read());
        CHECK(cache.request("first", { "cube", "ground" }, { "pose" }).wake);
        CHECK(cache.request("second", { "ground", "cube" }, { "pose" }).wake);
        auto demands = cache.collect();
        REQUIRE(demands.size() == 1);
        CHECK(demands[0].readers.size() == 2);
        clock.now = 0.1;
        CHECK_FALSE(cache.request("first", { "cube", "ground" }, { "pose" }, true).wake);
        cache.request("first", { "camera" }, {});
        cache.publish(demands[0], { { "state", "ready" }, { "time_ns", "1" } });
        clock.now = 0.2;
        CHECK(cache.request("first", { "camera" }, {}).snapshot->at("state") == "pending");
        CHECK(cache.request("second", { "cube", "ground" }, { "pose" }).snapshot->at("state") == "ready");
        // Demand renewed at 0.2 seconds lasts until 2.2 seconds.
        clock.now = 2.1;
        CHECK(cache.collect().size() == 2);
        clock.now = 2.2;
        CHECK(cache.collect().empty());
        cache.request("second", { "cube", "ground" }, { "pose" });
        cache.publish(demands[0], { { "state", "stale" } });
        CHECK(cache.request("second", { "cube", "ground" }, { "pose" }).snapshot->at("state") == "pending");
    }
    TEST_CASE("Inspection bounds owners and immutable snapshots survive a publication")
    {
        // A fixed clock: on the steady clock a pause of 2 seconds would expire the owners before the overflow check.
        ManualClock clock;
        va::PropertyInspection cache(clock.read());
        for (int i = 0; i < 32; ++i)
        {
            cache.request(std::to_string(i), { "cube" }, {});
        }
        CHECK_THROWS_AS(cache.request("overflow", { "cube" }, {}), std::invalid_argument);
        auto demand = cache.collect().at(0);
        cache.publish(demand, { { "value", 1 } });
        auto retained = cache.request("0", { "cube" }, {}).snapshot;
        cache.publish(demand, { { "value", 2 } });
        CHECK(retained->at("value") == 1);
        CHECK(cache.request("0", { "cube" }, {}).snapshot->at("value") == 2);
        CHECK(cache.request("0", {}, {}).snapshot->at("state") == "idle");
        CHECK_NOTHROW(cache.request("overflow", { "cube" }, {}));
    }
    TEST_CASE("validatePose rejects non-finite components and non-unit orientations and renormalizes the rest")
    {
        const auto nan = std::numeric_limits<float>::quiet_NaN();
        const auto infinity = std::numeric_limits<float>::infinity();
        CHECK_THROWS_AS(va::validatePose({ { nan, 0, 0 }, { 0, 0, 0, 1 } }), std::invalid_argument);
        CHECK_THROWS_AS(va::validatePose({ { 0, infinity, 0 }, { 0, 0, 0, 1 } }), std::invalid_argument);
        CHECK_THROWS_AS(va::validatePose({ { 0, 0, 0 }, { 0, 0, nan, 1 } }), std::invalid_argument);
        CHECK_THROWS_AS(va::validatePose({ { 0, 0, 0 }, { 0, 0, 0, 1.01f } }), std::invalid_argument);
        CHECK_THROWS_AS(va::validatePose({ { 0, 0, 0 }, { 0, 0, 0, 0 } }), std::invalid_argument);
        const auto pose = va::validatePose({ { 1, 2, 3 }, { 0, 0, 0, 1.0005f } });
        CHECK(pose.position == std::array<float, 3>{ 1, 2, 3 });
        CHECK(pose.orientation[3] == doctest::Approx(1.0f));
    }
    TEST_CASE("LiveManipulation rejects a missing backend and leases that are not finite and positive")
    {
        CHECK_THROWS_AS(va::LiveManipulation(nullptr), std::invalid_argument);
        for (double lease : { 0.0, -1.0, std::numeric_limits<double>::infinity(), std::nan("") })
        {
            CAPTURE(lease);
            CHECK_THROWS_AS(va::LiveManipulation(std::make_shared<Backend>(), lease), std::invalid_argument);
        }
    }
    TEST_CASE("LiveManipulation rejects malformed commands without renewing the lease or advancing the sequence")
    {
        auto backend = std::make_shared<Backend>();
        ManualClock clock;
        va::LiveManipulation live(backend, 3.0, clock.read());
        const va::GestureCommand begin{ "begin", "body", "gesture", 0, std::nullopt };
        live.apply("owner", begin, { 1 });
        auto update = begin;
        update.action = "update";
        update.sequence = 1;
        update.pose = va::Pose{};
        struct Case
        {
            const char* name;
            std::string owner;
            va::GestureCommand command;
        };
        auto with = [&](auto change)
        {
            auto command = update;
            change(command);
            return command;
        };
        const std::vector<Case> cases{
            { "unknown action", "owner", with([](auto& c) { c.action = "jump"; }) },
            { "empty owner", "", update },
            { "empty path", "owner", with([](auto& c) { c.path.clear(); }) },
            { "negative sequence", "owner", with([](auto& c) { c.sequence = -1; }) },
            { "empty gesture", "owner", with([](auto& c) { c.gesture.clear(); }) },
            { "update without pose", "owner", with([](auto& c) { c.pose.reset(); }) },
            { "invalid pose", "owner",
              with(
                  [](auto& c) {
                      c.pose->orientation = { 0, 0, 0, 2 };
                  }) },
            { "another owner", "other", update },
            { "another gesture", "owner", with([](auto& c) { c.gesture = "other"; }) },
            { "sequence that does not increase", "owner", with([](auto& c) { c.sequence = 0; }) },
            { "second begin of a held body", "owner",
              with(
                  [](auto& c) {
                      c = { "begin", "body", "next", 0, {} };
                  }) },
            { "reused gesture", "owner",
              with(
                  [](auto& c) {
                      c = { "begin", "other-body", "gesture", 0, {} };
                  }) },
        };
        // Reject at time 1: a rejected command that renewed the lease would move its expiry from 3 to 4 seconds.
        clock.now = 1;
        for (const auto& entry : cases)
        {
            CAPTURE(entry.name);
            CHECK_THROWS_AS(live.apply(entry.owner, entry.command, { 2 }), std::invalid_argument);
        }
        // A clock that returns a time that is not finite rejects the command too.
        clock.now = std::numeric_limits<double>::infinity();
        CHECK_THROWS_AS(live.apply("owner", update, { 2 }), std::invalid_argument);
        clock.now = 1;
        CHECK(backend->writes == 1);
        CHECK(live.getHeld() == std::vector<std::string>{ "body" });
        // The lease from the begin at time 0 still expires at 3 seconds.
        clock.now = 3;
        live.releaseExpired();
        CHECK(live.getHeld().empty());
        CHECK(backend->releases == 1);
    }
    TEST_CASE("LiveManipulation rejects a clock time that is not finite in releaseExpired and tick")
    {
        ManualClock clock;
        clock.now = std::nan("");
        va::LiveManipulation live(std::make_shared<Backend>(), 3.0, clock.read());
        CHECK_THROWS_AS(live.releaseExpired(), std::invalid_argument);
        clock.now = std::numeric_limits<double>::infinity();
        CHECK_THROWS_AS(live.tick({ 1 }), std::invalid_argument);
    }
    TEST_CASE("A backend without per-object caches ends a gesture through the default release")
    {
        auto backend = std::make_shared<StatelessBackend>();
        ManualClock clock;
        va::LiveManipulation live(backend, 3.0, clock.read());
        live.apply("owner", { "begin", "body", "gesture", 0, std::nullopt }, { 1 });
        live.apply("owner", { "end", "body", "gesture", 1, std::nullopt }, { 1 });
        CHECK(live.getHeld().empty());
        CHECK(backend->holds == 2);
    }
    TEST_CASE("Leases default to a steady clock")
    {
        auto backend = std::make_shared<Backend>();
        va::LiveManipulation live(backend, 3600.0);
        live.apply("owner", { "begin", "body", "gesture", 0, std::nullopt }, { 1 });
        live.tick({ 2 });
        CHECK(live.getHeld() == std::vector<std::string>{ "body" });
        va::PropertyInspection inspection;
        inspection.request("owner", { "cube" }, {});
        CHECK(inspection.collect().size() == 1);
    }
    template <typename Refresh, typename = void>
    struct AcceptsRefresh : std::false_type
    {
    };
    template <typename Refresh>
    struct AcceptsRefresh<
        Refresh, std::void_t<decltype(std::declval<va::PropertyInspection&>().request(
                     std::string(), std::vector<std::string>(), std::vector<std::string>(), std::declval<Refresh>()))>>
        : std::true_type
    {
    };
    TEST_CASE("Inspection request takes only a bool refresh, not a timestamp of the removed overload")
    {
        CHECK(AcceptsRefresh<bool>::value);
        CHECK(AcceptsRefresh<const bool&>::value);
        CHECK_FALSE(AcceptsRefresh<double>::value);
        CHECK_FALSE(AcceptsRefresh<int>::value);
    }
    TEST_CASE("Inspection rejects non-finite time and identifiers outside their limits")
    {
        ManualClock clock;
        va::PropertyInspection cache(clock.read());
        const std::string longIdentifier(1025, 'x');
        const std::string longName(257, 'n');
        clock.now = std::numeric_limits<double>::infinity();
        CHECK_THROWS_AS(cache.request("owner", { "cube" }, {}), std::invalid_argument);
        clock.now = std::nan("");
        CHECK_THROWS_AS(cache.collect(), std::invalid_argument);
        clock.now = 0;
        CHECK_THROWS_AS(cache.request("", { "cube" }, {}), std::invalid_argument);
        CHECK_THROWS_AS(cache.request(longIdentifier, { "cube" }, {}), std::invalid_argument);
        CHECK_THROWS_AS(cache.request("owner", std::vector<std::string>(33, "cube"), {}), std::invalid_argument);
        CHECK_THROWS_AS(cache.request("owner", { "cube" }, std::vector<std::string>(257, "pose")), std::invalid_argument);
        CHECK_THROWS_AS(cache.request("owner", { "" }, {}), std::invalid_argument);
        CHECK_THROWS_AS(cache.request("owner", { longIdentifier }, {}), std::invalid_argument);
        CHECK_THROWS_AS(cache.request("owner", { "cube" }, { "" }), std::invalid_argument);
        CHECK_THROWS_AS(cache.request("owner", { "cube" }, { longName }), std::invalid_argument);
        CHECK(cache.collect().empty());
        // The limits are inclusive.
        CHECK_NOTHROW(cache.request(std::string(1024, 'x'), std::vector<std::string>(32, std::string(1024, 'p')),
                                    std::vector<std::string>(256, std::string(256, 'n'))));
    }
}
