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
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/ActivationScope.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace interfaces = isaacsim::common::interfaces;
namespace ovstage = isaacsim::usd::ovstage;

namespace
{

/** @brief Run access that takes nothing; only its registration matters here. */
struct IdleRunAccess final : ovstage::IRunAccess
{
    interfaces::Result<void> writeInput(const interfaces::Query& /*paths*/,
                                        std::string_view /*attribute*/,
                                        const interfaces::Values& /*values*/,
                                        std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& /*writes*/,
                                             std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }

    interfaces::Result<ovstage::RunLease> acquire() override
    {
        return ovstage::RunLease(nullptr, false);
    }
};

/** @brief A stage with a run access registered through its world state; closes the stage. */
struct RegisteredStage
{
    /**
     * @param[in] activationOwner Simulation that marks its activations, as registerRunAccess() takes it.
     * @param[in] publication Where the simulation publishes, as registerRunAccess() takes it.
     */
    explicit RegisteredStage(const void* activationOwner = nullptr,
                             ovstage::RunPublication publication = ovstage::RunPublication::eStage)
        : stageId(ovstage::createStage())
    {
        ovstage::definePrim(stageId, "/World/A", "Xform");
        auto created = ovstage::WorldState::create(stageId);
        REQUIRE(created);
        state = std::move(created.getValue());
        auto registered = ovstage::registerRunAccess(*state, access, activationOwner, publication);
        REQUIRE(registered);
        registration = std::move(registered.getValue());
    }

    ~RegisteredStage()
    {
        registration.reset();
        state.reset();
        ovstage::closeStage(stageId);
    }

    RegisteredStage(const RegisteredStage&) = delete;
    RegisteredStage& operator=(const RegisteredStage&) = delete;

    /** @brief Write "mass" of `/World/A` at an ordinal and seal through it. */
    void publish(double mass, uint64_t ordinal)
    {
        REQUIRE(state->write(interfaces::Paths{ "/World/A" }, "mass",
                             interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ mass })), ordinal));
        REQUIRE(state->advanceWriteFloor(ordinal));
    }

    int64_t stageId;
    std::shared_ptr<IdleRunAccess> access = std::make_shared<IdleRunAccess>();
    std::unique_ptr<ovstage::WorldState> state;
    ovstage::RunAccessRegistration registration;
};

/** @brief The only number of a read. */
double numberOf(const interfaces::Result<interfaces::Values>& values)
{
    REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
    return std::get<isaacsim::common::array::Array>(values.getValue().getStorage())
        .flatten()
        .get<std::vector<double>>()
        .front();
}

/** @brief The status code of a failed read. */
template <class Value>
interfaces::StatusCode codeOf(const interfaces::Result<Value>& result)
{
    REQUIRE_FALSE(result.hasValue());
    return result.getError().code;
}

/** @brief The ordinal of a time and position through the segment that holds the time; no value for a negative time. */
std::optional<int64_t> ordinalOf(const std::vector<ovstage::RunTimeSegment>& mapping, ovstage::RunTimePoint point)
{
    if (point.time < 0)
    {
        return std::nullopt;
    }
    return ovstage::getSegmentOrdinal(ovstage::findRunSegment(mapping, point.time), point);
}

/** @brief A time mapping of one segment from time zero, or two with the second from @p growth. */
std::shared_ptr<const std::vector<ovstage::RunTimeSegment>> mappingOf(int64_t timeZeroOrdinal,
                                                                      uint32_t roleCount,
                                                                      std::optional<ovstage::RunTimeSegment> growth = {})
{
    auto mapping = std::make_shared<std::vector<ovstage::RunTimeSegment>>();
    mapping->push_back({ 0, timeZeroOrdinal, roleCount });
    if (growth)
    {
        mapping->push_back(*growth);
    }
    return mapping;
}

/** @brief Number of waits that passed through recordingHook(). */
size_t g_hookCalls = 0;

void recordingHook(void* state, void (*wait)(void* state))
{
    ++g_hookCalls;
    wait(state);
}

void otherHook(void* state, void (*wait)(void* state))
{
    wait(state);
}

/** @brief Breaks the hook contract by returning without running the wait. */
void skippingHook(void* /*state*/, void (* /*wait*/)(void* /*state*/))
{
}

/** @brief Installs a hook for one test and removes it, also on a failed check. */
struct HookGuard
{
    explicit HookGuard(ovstage::BlockingWaitHook hook) : m_hook(hook)
    {
        g_hookCalls = 0;
        REQUIRE(ovstage::exchangeBlockingWaitHook(nullptr, hook));
    }
    ~HookGuard()
    {
        ovstage::exchangeBlockingWaitHook(m_hook, nullptr);
    }
    HookGuard(const HookGuard&) = delete;
    HookGuard& operator=(const HookGuard&) = delete;

private:
    ovstage::BlockingWaitHook m_hook;
};

} // namespace

TEST_SUITE("Run access")
{
    TEST_CASE("Activation scopes mark their thread with their owner and kind, nest, and end with the scope")
    {
        const int owner = 0;
        const int other = 0;
        CHECK_FALSE(ovstage::findActivationOf(&owner));
        {
            const ovstage::ActivationScope outer(1, &owner, ovstage::ActivationKind::eShared);
            CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eShared);
            CHECK_FALSE(ovstage::findActivationOf(&other));
            {
                const ovstage::ActivationScope inner(2, &other, ovstage::ActivationKind::eShared);
                const ovstage::ActivationScope nested(1, &owner, ovstage::ActivationKind::eExclusive);
                CHECK_EQ(ovstage::findActivationOf(&other), ovstage::ActivationKind::eShared);
                // The innermost activation of an owner is reported.
                CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eExclusive);
            }
            // The inner scopes' ends leave the outer scope's mark.
            CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eShared);
            CHECK_FALSE(ovstage::findActivationOf(&other));
            // The mark belongs to this thread only.
            std::optional<ovstage::ActivationKind> elsewhere = ovstage::ActivationKind::eShared;
            std::thread([&] { elsewhere = ovstage::findActivationOf(&owner); }).join();
            CHECK_FALSE(elsewhere);
        }
        CHECK_FALSE(ovstage::findActivationOf(&owner));
        // No mark matches a null owner.
        const ovstage::ActivationScope unowned(1, nullptr, ovstage::ActivationKind::eExclusive);
        CHECK_FALSE(ovstage::findActivationOf(nullptr));
    }

    TEST_CASE("A scope destroyed on another thread removes no mark there, and leaves its own thread's mark")
    {
        const int owner = 0;
        std::unique_ptr<ovstage::ActivationScope> scope;
        std::thread([&]
                    { scope = std::make_unique<ovstage::ActivationScope>(1, &owner, ovstage::ActivationKind::eShared); })
            .join();
        const ovstage::ActivationScope own(1, &owner, ovstage::ActivationKind::eExclusive);
        scope.reset();
        CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eExclusive);
    }

    TEST_CASE("A marked activation lasts until its token expires, and a new mark of the owner replaces it")
    {
        const int owner = 0;
        auto first = std::make_shared<const char>('\0');
        ovstage::markActivation(1, &owner, first);
        CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eShared);
        first.reset();
        CHECK_FALSE(ovstage::findActivationOf(&owner));

        auto second = std::make_shared<const char>('\0');
        auto third = std::make_shared<const char>('\0');
        ovstage::markActivation(1, &owner, second);
        ovstage::markActivation(1, &owner, third);
        // The second mark is gone, so its token's expiry leaves the third.
        second.reset();
        CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eShared);
        {
            // A scope keeps its mark when the owner is marked again, and is reported while innermost.
            const ovstage::ActivationScope scope(1, &owner, ovstage::ActivationKind::eExclusive);
            auto fourth = std::make_shared<const char>('\0');
            ovstage::markActivation(1, &owner, fourth);
            CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eShared);
            fourth.reset();
            CHECK_EQ(ovstage::findActivationOf(&owner), ovstage::ActivationKind::eExclusive);
        }
        // The third mark was replaced by the fourth, which expired.
        CHECK_FALSE(ovstage::findActivationOf(&owner));
        third.reset();
    }

    TEST_CASE("A run access lookup reports the registered access and only its owner's activations on that stage")
    {
        const int owner = 0;
        const int other = 0;
        RegisteredStage stage(&owner);
        auto found = ovstage::lookupRunAccess(stage.stageId);
        CHECK(found.access == stage.access);
        CHECK_FALSE(found.activation);
        {
            // Another owner's activation, and the owner's activation over another stage, do not count.
            const ovstage::ActivationScope otherOwner(stage.stageId, &other, ovstage::ActivationKind::eExclusive);
            const ovstage::ActivationScope otherStage(stage.stageId + 1, &owner, ovstage::ActivationKind::eShared);
            CHECK_FALSE(ovstage::lookupRunAccess(stage.stageId).activation);
            const ovstage::ActivationScope own(stage.stageId, &owner, ovstage::ActivationKind::eShared);
            CHECK_EQ(ovstage::lookupRunAccess(stage.stageId).activation, ovstage::ActivationKind::eShared);
        }
        // The access is found in any state of the simulation, unlike findRunInput().
        CHECK(ovstage::findRunInput(stage.stageId) == nullptr);
        // Nothing for a negative id, a stage without a simulation, or once the registration ends.
        CHECK_FALSE(ovstage::lookupRunAccess(-1).access);
        stage.registration.reset();
        const ovstage::ActivationScope own(stage.stageId, &owner, ovstage::ActivationKind::eShared);
        found = ovstage::lookupRunAccess(stage.stageId);
        CHECK_FALSE(found.access);
        CHECK_FALSE(found.activation);
    }

    TEST_CASE("A run access registered without an activation owner matches no activation")
    {
        RegisteredStage stage;
        const ovstage::ActivationScope unowned(stage.stageId, nullptr, ovstage::ActivationKind::eExclusive);
        const auto found = ovstage::lookupRunAccess(stage.stageId);
        CHECK(found.access == stage.access);
        CHECK_FALSE(found.activation);
    }

    TEST_CASE("A stage has physics outputs while any owner that set them is attached")
    {
        const int64_t stageId = 7'000'001;
        const int64_t other = 7'000'002;
        int first = 0;
        int second = 0;
        CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
        ovstage::details::setPhysicsOutputs(stageId, &first, true);
        CHECK(ovstage::details::hasPhysicsOutputs(stageId));
        CHECK_FALSE(ovstage::details::hasPhysicsOutputs(other));
        // Owners count once each: setting an owner again does not need a second release.
        ovstage::details::setPhysicsOutputs(stageId, &first, true);
        ovstage::details::setPhysicsOutputs(stageId, &second, true);
        ovstage::details::setPhysicsOutputs(stageId, &first, false);
        CHECK(ovstage::details::hasPhysicsOutputs(stageId));
        ovstage::details::setPhysicsOutputs(stageId, &second, false);
        CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
        // Releasing an owner that set nothing changes nothing.
        ovstage::details::setPhysicsOutputs(stageId, &second, false);
        CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
    }

    TEST_CASE("A registered run access takes writes only while its owner runs")
    {
        RegisteredStage stage;
        // Only its owner's exclusive use routes writes to it.
        CHECK(ovstage::findRunInput(stage.stageId) == nullptr);
        CHECK_EQ(ovstage::runInputId(stage.stageId), 0u);
        REQUIRE(stage.state->beginExclusiveUse());
        CHECK(ovstage::findRunInput(stage.stageId) == stage.access);
        CHECK_NE(ovstage::runInputId(stage.stageId), 0u);
        stage.state->endExclusiveUse();
        CHECK(ovstage::findRunInput(stage.stageId) == nullptr);
        // Neither lookup finds anything on a stage that is not open.
        CHECK(ovstage::findRunInput(-1) == nullptr);
        CHECK_EQ(ovstage::runInputId(-1), 0u);
        // A reset registration no longer takes writes, even during its owner's exclusive use.
        stage.registration.reset();
        REQUIRE(stage.state->beginExclusiveUse());
        CHECK(ovstage::findRunInput(stage.stageId) == nullptr);
        stage.state->endExclusiveUse();
    }

    TEST_CASE("A blocking wait runs through the installed hook, or directly without one")
    {
        int waits = 0;
        SUBCASE("without a hook")
        {
            g_hookCalls = 0;
            CHECK_EQ(ovstage::blockingWait([&] { return ++waits; }), 1);
            CHECK_EQ(g_hookCalls, 0u);
        }
        SUBCASE("with a hook")
        {
            const HookGuard guard(&recordingHook);
            CHECK_EQ(ovstage::blockingWait([&] { return ++waits; }), 1);
            ovstage::blockingWait([&] { ++waits; });
            CHECK_EQ(waits, 2);
            CHECK_EQ(g_hookCalls, 2u);
            // A failure of the wait reaches the caller, after the hook returns.
            CHECK_THROWS_AS(
                ovstage::blockingWait([]() -> int { throw std::runtime_error("wait failed"); }), std::runtime_error);
            CHECK_EQ(g_hookCalls, 3u);
            // Another module's hook neither replaces this one nor removes it.
            CHECK_FALSE(ovstage::exchangeBlockingWaitHook(nullptr, &otherHook));
            CHECK_FALSE(ovstage::exchangeBlockingWaitHook(&otherHook, nullptr));
            ovstage::blockingWait([&] { ++waits; });
            CHECK_EQ(g_hookCalls, 4u);
        }
        SUBCASE("with a hook that skips the wait")
        {
            const HookGuard guard(&skippingHook);
            CHECK_THROWS_AS(ovstage::blockingWait([&] { ++waits; }), std::logic_error);
            CHECK_EQ(waits, 0);
        }
    }

    TEST_CASE("Published reads serve the sealed state, at a time through the recorded mapping, with publication times")
    {
        const int owner = 0;
        RegisteredStage stage(&owner);
        const interfaces::Query world(std::string("/World/A"));
        const uint64_t initial = stage.state->getWriteFloor().getValue() + 1;
        stage.publish(1.0, initial);
        // Before the run fixes its mapping, only the latest state reads, published before any time.
        std::vector<interfaces::Timestamp> times{ 99 };
        CHECK_EQ(numberOf(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt, &times)), 1.0);
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 0 });
        CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, world, "mass", 0)), interfaces::StatusCode::eOutOfRange);
        const interfaces::Query root(std::string("/__sp"));
        CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, root, "__sp:roleCount", std::nullopt)),
                 interfaces::StatusCode::eOutOfRange);
        auto table = ovstage::readPublishedAttributes(stage.stageId, world, { "mass" }, std::nullopt);
        REQUIRE(table);
        CHECK_EQ(table.getValue().time, 0);

        // Two positions per nanosecond from the ordinal after the initial world: time t ends at initial + 2t + 2.
        REQUIRE(stage.registration.recordTimeMapping(mappingOf(static_cast<int64_t>(initial) + 1, 2)));
        stage.publish(2.0, initial + 2);
        stage.publish(3.0, initial + 4);
        CHECK_EQ(numberOf(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt, &times)), 3.0);
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 1 });
        CHECK_EQ(numberOf(ovstage::readPublished(stage.stageId, world, "mass", 1, &times)), 3.0);
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 1 });
        // The stage keeps only the latest value, so an earlier time is no longer retained; a later one is not sealed.
        CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, world, "mass", 0)), interfaces::StatusCode::eOutOfRange);
        CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, world, "mass", 2)), interfaces::StatusCode::eOutOfRange);
        CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, world, "mass", -1)), interfaces::StatusCode::eOutOfRange);
        table = ovstage::readPublishedAttributes(stage.stageId, world, { "mass" }, std::nullopt);
        REQUIRE(table);
        CHECK_EQ(table.getValue().time, 1);
        CHECK_EQ(table.getValue().paths, std::vector<std::string>{ "/World/A" });
        REQUIRE(table.getValue().columns.size() == 1);
        REQUIRE(table.getValue().columns.front().rows.front().has_value());
        CHECK_EQ(table.getValue().columns.front().rows.front()->flatten().get<std::vector<double>>().front(), 3.0);
        table = ovstage::readPublishedAttributes(stage.stageId, world, { "mass" }, 1);
        REQUIRE(table);
        CHECK_EQ(table.getValue().time, 1);
        CHECK_EQ(codeOf(ovstage::readPublishedAttributes(stage.stageId, world, { "mass" }, 2)),
                 interfaces::StatusCode::eOutOfRange);

        // The progression values of `/__sp` are the first segment's, published before time zero.
        times = { 99 };
        auto zero = ovstage::readPublished(stage.stageId, root, "__sp:timeZeroOrdinal", std::nullopt, &times);
        REQUIRE(zero);
        CHECK_EQ(std::get<isaacsim::common::array::Array>(zero.getValue().getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ static_cast<int64_t>(initial) + 1 });
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 0 });
        auto roles = ovstage::readPublished(stage.stageId, root, "__sp:roleCount", std::nullopt);
        REQUIRE(roles);
        CHECK_EQ(std::get<isaacsim::common::array::Array>(roles.getValue().getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ 2 });
        const auto other = ovstage::readPublished(stage.stageId, root, "__sp:runState", std::nullopt);
        REQUIRE_FALSE(other);
        CHECK_EQ(interfaces::details::getAbsence(other.getError()), interfaces::details::Absence::eAttribute);

        // A mapping that grew at time 2 to three positions decodes the ordinals past it with the new segment, from its
        // first ordinal on, and still maps the times before it with the first segment.
        const auto grown = static_cast<int64_t>(initial) + 5;
        REQUIRE(stage.registration.recordTimeMapping(
            mappingOf(static_cast<int64_t>(initial) + 1, 2, ovstage::RunTimeSegment{ 2, grown, 3 })));
        stage.publish(3.5, static_cast<uint64_t>(grown));
        CHECK_EQ(numberOf(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt, &times)), 3.5);
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 2 });
        table = ovstage::readPublishedAttributes(stage.stageId, world, {}, std::nullopt);
        REQUIRE(table);
        CHECK_EQ(table.getValue().time, 2);
        CHECK(ovstage::readPublished(stage.stageId, world, "usd-path", 1));
        CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, world, "mass", 1)), interfaces::StatusCode::eOutOfRange);
        stage.publish(4.0, static_cast<uint64_t>(grown) + 3 + 2);
        CHECK_EQ(numberOf(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt, &times)), 4.0);
        CHECK_EQ(times, std::vector<interfaces::Timestamp>{ 3 });
        CHECK_EQ(numberOf(ovstage::readPublished(stage.stageId, world, "mass", 3)), 4.0);
        roles = ovstage::readPublished(stage.stageId, root, "__sp:roleCount", std::nullopt);
        REQUIRE(roles);
        CHECK_EQ(std::get<isaacsim::common::array::Array>(roles.getValue().getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ 2 });
    }

    TEST_CASE("A time mapping is checked before it is recorded, and maps times and ordinals both ways")
    {
        using Mapping = std::vector<ovstage::RunTimeSegment>;
        const auto invalid = [](const Mapping& mapping)
        { return codeOf(ovstage::checkTimeMapping(mapping)) == interfaces::StatusCode::eInvalidArgument; };
        CHECK(invalid({}));
        CHECK(invalid({ { 1, 2, 1 } })); // the first segment starts after time zero
        CHECK(invalid({ { 0, 1, 1 } })); // the initial world would be ordinal zero
        CHECK(invalid({ { 0, std::numeric_limits<int64_t>::max(), 3 } })); // the first cycle does not fit 64 bits
        CHECK(invalid({ { 0, 2, 0 } })); // no position
        CHECK(invalid({ { 0, 2, 2 }, { 0, 2, 3 } })); // the second segment starts no later
        CHECK(invalid({ { 0, 2, 2 }, { 5, 13, 3 } })); // the first reaches ordinal 12 at time 5
        CHECK(invalid({ { 0, 2, 2 }, { 5, 12, 0 } }));
        CHECK(invalid({ { 0, 2, 2 }, { std::numeric_limits<int64_t>::max(), 12, 3 } })); // beyond 64 bits
        const Mapping grown{ { 0, 2, 2 }, { 5, 12, 3 } };
        REQUIRE(ovstage::checkTimeMapping(grown));

        // Times and positions map to ordinals, segment by segment, and back.
        CHECK_EQ(ordinalOf(grown, { 0, 0 }), 2);
        CHECK_EQ(ovstage::getRunCycleEnd(grown, 4), 11);
        CHECK_EQ(ordinalOf(grown, { 5, 0 }), 12);
        CHECK_EQ(ovstage::getRunCycleEnd(grown, 6), 17);
        CHECK_FALSE(ordinalOf(grown, { -1, 0 }));
        CHECK_FALSE(ovstage::getRunCycleEnd(grown, -1));
        CHECK_FALSE(ordinalOf(grown, { 4, 2 })); // the first segment has two positions
        CHECK_FALSE(ovstage::getRunCycleEnd(grown, std::numeric_limits<int64_t>::max()));
        CHECK_FALSE(ovstage::getRunTimePoint(grown, 1)); // the initial world
        const auto first = ovstage::getRunTimePoint(grown, 11);
        REQUIRE(first);
        CHECK_EQ(first->time, 4);
        CHECK_EQ(first->position, 1u);
        const auto atGrowth = ovstage::getRunTimePoint(grown, 12);
        REQUIRE(atGrowth);
        CHECK_EQ(atGrowth->time, 5);
        CHECK_EQ(atGrowth->position, 0u);

        // A registration records only a valid mapping.
        const int owner = 0;
        RegisteredStage stage(&owner);
        const interfaces::Query root(std::string("/__sp"));
        CHECK_EQ(codeOf(stage.registration.recordTimeMapping(nullptr)), interfaces::StatusCode::eInvalidArgument);
        for (const auto& refused : { Mapping{}, Mapping{ { 0, 2, 0 } }, Mapping{ { 3, 2, 1 } } })
        {
            CHECK_EQ(codeOf(stage.registration.recordTimeMapping(std::make_shared<const Mapping>(refused))),
                     interfaces::StatusCode::eInvalidArgument);
            CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, root, "__sp:roleCount", std::nullopt)),
                     interfaces::StatusCode::eOutOfRange);
        }
        REQUIRE(stage.registration.recordTimeMapping(std::make_shared<const Mapping>(grown)));
        const auto zero = ovstage::readPublished(stage.stageId, root, "__sp:timeZeroOrdinal", std::nullopt);
        REQUIRE(zero);
        CHECK_EQ(std::get<isaacsim::common::array::Array>(zero.getValue().getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ 2 });
        // A progression read finds the registration once; without one, it is the caller's to serve.
        CHECK(ovstage::readProgression(stage.stageId, root, "__sp:roleCount", std::nullopt));
        CHECK_FALSE(
            ovstage::readProgression(stage.stageId, interfaces::Query(std::string("/World/A")), "mass", std::nullopt));
        stage.registration.reset();
        CHECK_FALSE(ovstage::readProgression(stage.stageId, root, "__sp:roleCount", std::nullopt));
    }

    TEST_CASE("Published reads are refused without a simulation and on a native participant's thread")
    {
        const int owner = 0;
        RegisteredStage stage(&owner);
        const interfaces::Query world(std::string("/World/A"));
        stage.publish(1.0, stage.state->getWriteFloor().getValue() + 1);
        REQUIRE(stage.registration.recordTimeMapping(
            mappingOf(static_cast<int64_t>(stage.state->getWriteFloor().getValue()), 1)));
        {
            // A participant's shared activation excludes publication, so it reads.
            const ovstage::ActivationScope shared(stage.stageId, &owner, ovstage::ActivationKind::eShared);
            CHECK_EQ(numberOf(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt)), 1.0);
        }
        {
            // A native participant holds the stage's exclusive use during its call, but the progression values hold.
            const ovstage::ActivationScope exclusive(stage.stageId, &owner, ovstage::ActivationKind::eExclusive);
            CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt)),
                     interfaces::StatusCode::ePreconditionFailed);
            CHECK_EQ(codeOf(ovstage::readPublishedAttributes(stage.stageId, world, { "mass" }, std::nullopt)),
                     interfaces::StatusCode::ePreconditionFailed);
            CHECK(ovstage::readPublished(
                stage.stageId, interfaces::Query(std::string("/__sp")), "__sp:roleCount", std::nullopt));
        }
        {
            // Another simulation's native call does not count.
            const int stale = 0;
            const ovstage::ActivationScope exclusive(stage.stageId, &stale, ovstage::ActivationKind::eExclusive);
            CHECK(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt));
        }
        stage.registration.reset();
        CHECK_EQ(codeOf(ovstage::readPublished(stage.stageId, world, "mass", std::nullopt)),
                 interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(codeOf(ovstage::readPublished(
                     stage.stageId, interfaces::Query(std::string("/__sp")), "__sp:roleCount", std::nullopt)),
                 interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(codeOf(ovstage::readPublishedAttributes(stage.stageId, world, { "mass" }, std::nullopt)),
                 interfaces::StatusCode::ePreconditionFailed);
        // Recording through an ended registration is refused.
        CHECK_EQ(
            codeOf(stage.registration.recordTimeMapping(mappingOf(2, 1))), interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(codeOf(ovstage::readPublished(-1, world, "mass", std::nullopt)),
                 interfaces::StatusCode::ePreconditionFailed);
    }

    TEST_CASE("A stage whose simulation publishes elsewhere answers only untimed reads of its structure")
    {
        const int owner = 0;
        RegisteredStage stage(&owner, ovstage::RunPublication::eElsewhere);
        stage.publish(1.0, stage.state->getWriteFloor().getValue() + 1);
        REQUIRE(stage.registration.recordTimeMapping(mappingOf(2, 1)));
        const interfaces::Query world(std::string("/World/A"));
        const auto type = ovstage::readPublished(stage.stageId, world, "usd-prim-type", std::nullopt);
        REQUIRE_MESSAGE(type.hasValue(), (type ? std::string() : type.getError().message));
        CHECK_EQ(std::get<interfaces::Values::StringList>(type.getValue().getStorage()),
                 interfaces::Values::StringList{ "Xform" });
        {
            // Structure is not versioned, so even a native participant's call reads it.
            const ovstage::ActivationScope exclusive(stage.stageId, &owner, ovstage::ActivationKind::eExclusive);
            CHECK(ovstage::readPublished(stage.stageId, world, "usd-path", std::nullopt));
        }
        std::vector<interfaces::Timestamp> times;
        for (const auto& refused : { ovstage::readPublished(stage.stageId, world, "mass", std::nullopt),
                                     ovstage::readPublished(stage.stageId, world, "usd-prim-type", 0),
                                     ovstage::readPublished(stage.stageId, world, "usd-prim-type", std::nullopt, &times),
                                     ovstage::readPublished(stage.stageId, interfaces::Query(std::string("/__sp")),
                                                            "__sp:roleCount", std::nullopt) })
        {
            CHECK_EQ(codeOf(refused), interfaces::StatusCode::ePreconditionFailed);
            CHECK_NE(refused.getError().message.find("RemoteContext"), std::string::npos);
        }
        CHECK_EQ(codeOf(ovstage::readPublishedAttributes(stage.stageId, world, { "usd-path" }, std::nullopt)),
                 interfaces::StatusCode::ePreconditionFailed);
    }

    TEST_CASE("Ending a registration waits for the published reads in progress, then refuses new ones")
    {
        const int owner = 0;
        RegisteredStage stage(&owner);
        const interfaces::Query world(std::string("/World/A"));
        stage.publish(1.0, stage.state->getWriteFloor().getValue() + 1);
        // Readers race the end of the registration and the destruction of its world state: each read either
        // completes from the world state or is refused, never reads a destroyed one.
        std::atomic<bool> stop{ false };
        std::atomic<int> served{ 0 };
        std::atomic<int> refused{ 0 };
        std::vector<std::thread> readers;
        for (int index = 0; index < 4; ++index)
        {
            readers.emplace_back(
                [&]
                {
                    while (!stop.load())
                    {
                        const auto read = ovstage::readPublished(stage.stageId, world, "mass", std::nullopt);
                        if (read)
                        {
                            ++served;
                        }
                        else
                        {
                            CHECK_EQ(read.getError().code, interfaces::StatusCode::ePreconditionFailed);
                            ++refused;
                        }
                    }
                });
        }
        while (served.load() < 8 && refused.load() == 0)
        {
            std::this_thread::yield();
        }
        REQUIRE_EQ(refused.load(), 0);
        // Destroying the world state ends its registration first.
        stage.state.reset();
        const int before = refused.load();
        while (refused.load() < before + 8)
        {
            std::this_thread::yield();
        }
        stop = true;
        for (auto& reader : readers)
        {
            reader.join();
        }
        CHECK_FALSE(ovstage::lookupRunAccess(stage.stageId).access);
    }

    TEST_CASE("The segment math agrees with a walk over every time and position of random grown mappings")
    {
        std::mt19937 random(20261127);
        for (int trial = 0; trial < 200; ++trial)
        {
            // A first segment, then growth segments, each starting where the one before it reaches its first time.
            std::vector<ovstage::RunTimeSegment> mapping{ { 0, 2 + static_cast<int64_t>(random() % 5),
                                                            1 + static_cast<uint32_t>(random() % 4) } };
            const int growths = static_cast<int>(random() % 3);
            for (int growth = 0; growth < growths; ++growth)
            {
                const auto& previous = mapping.back();
                const interfaces::Timestamp start = previous.firstTime + 1 + static_cast<int64_t>(random() % 4);
                mapping.push_back({ start, previous.firstOrdinal + (start - previous.firstTime) * previous.roleCount,
                                    1 + static_cast<uint32_t>(random() % 4) });
            }
            REQUIRE(ovstage::checkTimeMapping(mapping));
            // Walk times and positions in order: ordinals are consecutive from the first segment's.
            int64_t expected = mapping.front().firstOrdinal;
            for (interfaces::Timestamp time = 0; time < mapping.back().firstTime + 4; ++time)
            {
                // The segment that governs a time is the last that starts at or before it.
                const auto* segment = &mapping.front();
                for (const auto& candidate : mapping)
                {
                    if (candidate.firstTime <= time)
                    {
                        segment = &candidate;
                    }
                }
                CHECK_EQ(ovstage::findRunSegment(mapping, time).firstTime, segment->firstTime);
                for (uint32_t position = 0; position < segment->roleCount; ++position)
                {
                    CHECK_EQ(ordinalOf(mapping, { time, position }), expected);
                    const auto point = ovstage::getRunTimePoint(mapping, expected);
                    REQUIRE(point);
                    CHECK_EQ(point->time, time);
                    CHECK_EQ(point->position, position);
                    ++expected;
                }
                CHECK_EQ(ovstage::getRunCycleEnd(mapping, time), expected - 1);
                CHECK_FALSE(ordinalOf(mapping, { time, segment->roleCount }));
            }
            CHECK_FALSE(ovstage::getRunTimePoint(mapping, mapping.front().firstOrdinal - 1));
        }
    }

    TEST_CASE("The structure watermark is above the write floor exactly while a tracked structural write is unsealed")
    {
        RegisteredStage stage;
        ovstage::definePrim(stage.stageId, "/World/B", "Xform");
        ovstage::definePrim(stage.stageId, "/World/T", "");
        auto& state = *stage.state;
        const auto current = [&]()
        {
            // A kept value answers the read, so it only selects the state.
            std::optional<ovstage::details::PublishedState> found;
            REQUIRE(ovstage::details::readPublished(
                stage.stageId, interfaces::Query(std::vector<std::string>{ "/World/B" }), "usd-prim-type", std::nullopt,
                found,
                [](const ovstage::details::PublishedState&)
                { return std::optional<interfaces::Values>(interfaces::Values::StringList{}); }));
            REQUIRE(found.has_value());
            CHECK_EQ(found->ordinal, found->floor);
            CHECK_EQ(found->floor, state.getWriteFloor().getValue());
            return *found;
        };
        // Authoring raises it to its own ordinal, which it seals.
        const auto authored = current();
        CHECK_EQ(authored.structureWatermark, authored.floor);
        const auto seal = [&](uint64_t ordinal)
        {
            REQUIRE(state.advanceWriteFloor(ordinal));
            const auto sealed = current();
            CHECK_EQ(sealed.floor, ordinal);
            CHECK_LE(sealed.structureWatermark, sealed.floor);
        };
        const auto unsealed = [&](uint64_t ordinal)
        {
            const auto found = current();
            CHECK_EQ(found.structureWatermark, ordinal);
            CHECK_LT(found.floor, ordinal);
        };
        // A value write leaves it.
        auto next = state.getWriteFloor().getValue() + 1;
        REQUIRE(state.write(interfaces::Paths{ "/World/A" }, "mass",
                            interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ 1.0 })), next));
        CHECK_LE(current().structureWatermark, next - 1);
        seal(next);
        // A write of a prim's applied schemas raises it before it reaches the stage, which may refuse the write, so it
        // stays raised until a later seal; clones and removals raise it until their seal. A write of a prim's type is
        // refused before anything reaches the stage, as its stored value type is the stage's own.
        interfaces::Values type(interfaces::Values::StringList{ "Scope" });
        type.setTypeName("token");
        ++next;
        CHECK_FALSE(state.write(interfaces::Paths{ "/World/T" }, "usd-prim-type", type, next));
        CHECK_LE(current().structureWatermark, next - 1);
        for (const auto* column : { "usd-schemas", "usd-metadata:apiSchemas" })
        {
            CAPTURE(column);
            static_cast<void>(state.write(
                interfaces::Paths{ "/World/A" }, column,
                interfaces::Values(interfaces::Values::NestedStringList{ { "PhysicsRigidBodyAPI" } }), next));
            unsealed(next);
            seal(next);
            ++next;
        }
        REQUIRE(state.clone("/World/A", { "/World/C" }, next));
        unsealed(next);
        seal(next);
        ++next;
        REQUIRE(state.removePrims({ "/World/C" }, next));
        unsealed(next);
        seal(next);
        // Reported foreign output raises it, unless it wrote no scene input or only continued the transform journal
        // with the range history intact: a rewrite of existing values may rewrite a prim's type or applied schemas too.
        using isaacsim::common::ovstage::ForeignWriteKind;
        for (const auto kind :
             { ForeignWriteKind::eExistingValues, ForeignWriteKind::eStructure, ForeignWriteKind::eRecreatedValues,
               ForeignWriteKind::eNoSceneInput, ForeignWriteKind::eContinuedTransformJournal })
        {
            for (const bool withoutRangeHistory : { false, true })
            {
                CAPTURE(static_cast<int>(kind));
                CAPTURE(withoutRangeHistory);
                ++next;
                state.recordForeignWrites(next, withoutRangeHistory, kind);
                if (withoutRangeHistory ||
                    (kind != ForeignWriteKind::eNoSceneInput && kind != ForeignWriteKind::eContinuedTransformJournal))
                {
                    unsealed(next);
                }
                else
                {
                    CHECK_LE(current().structureWatermark, next - 1);
                }
                seal(next);
            }
        }
        // An exclusive publication that fails keeps it raised over its ordinal until a later seal passes it.
        ++next;
        CHECK_FALSE(state.publishExclusive(
            [](uint64_t) -> interfaces::Result<void> {
                return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "failed", {} });
            }));
        unsealed(next);
        seal(next);
        // Authoring a schema seals its own ordinal, past which the watermark stays.
        REQUIRE(ovstage::applyApi(stage.stageId, "/World/B", "PhysicsRigidBodyAPI"));
        const auto applied = current();
        CHECK_EQ(applied.structureWatermark, applied.floor);
        CHECK_GT(applied.floor, next);
    }

    TEST_CASE("A reported published read reads as readPublished(), or answers with a value kept for its state")
    {
        RegisteredStage stage;
        const auto initial = stage.state->getWriteFloor().getValue();
        REQUIRE(stage.registration.recordTimeMapping(mappingOf(static_cast<int64_t>(initial) + 1, 2)));
        stage.publish(2.0, initial + 2);
        stage.publish(3.0, initial + 4);
        const interfaces::Query world(std::vector<std::string>{ "/World/A" });
        const auto same = [](const interfaces::Result<interfaces::Values>& reported,
                             const interfaces::Result<interfaces::Values>& read)
        {
            REQUIRE_EQ(reported.hasValue(), read.hasValue());
            if (!read)
            {
                CHECK_EQ(reported.getError().code, read.getError().code);
                CHECK_EQ(reported.getError().message, read.getError().message);
                CHECK_EQ(reported.getError().details, read.getError().details);
                return;
            }
            const auto& got = reported.getValue().getStorage();
            const auto& expected = read.getValue().getStorage();
            REQUIRE_EQ(got.index(), expected.index());
            CHECK_EQ(reported.getValue().getTypeName(), read.getValue().getTypeName());
            if (const auto* numbers = std::get_if<isaacsim::common::array::Array>(&expected))
            {
                CHECK_EQ(std::get<isaacsim::common::array::Array>(got).flatten().get<std::vector<double>>(),
                         numbers->flatten().get<std::vector<double>>());
            }
            else if (const auto* types = std::get_if<interfaces::Values::StringList>(&expected))
            {
                CHECK_EQ(std::get<interfaces::Values::StringList>(got), *types);
            }
            else
            {
                CHECK_EQ(std::get<interfaces::Values::NestedStringList>(got),
                         std::get<interfaces::Values::NestedStringList>(expected));
            }
        };
        for (const auto time : { std::optional<interfaces::Timestamp>(), std::optional<interfaces::Timestamp>(1),
                                 std::optional<interfaces::Timestamp>(0), std::optional<interfaces::Timestamp>(5) })
        {
            CAPTURE(time.value_or(-1));
            for (const auto* attribute : { "mass", "nope", "usd-prim-type", "usd-schemas" })
            {
                CAPTURE(attribute);
                std::optional<ovstage::details::PublishedState> state;
                std::optional<ovstage::details::PublishedState> selected;
                const auto reported = ovstage::details::readPublished(stage.stageId, world, attribute, time, state,
                                                                      [&](const ovstage::details::PublishedState& found)
                                                                      {
                                                                          selected = found;
                                                                          return std::optional<interfaces::Values>();
                                                                      });
                same(reported, ovstage::readPublished(stage.stageId, world, attribute, time));
                // A time beyond the published state reads nothing; any other read reports the state it selected.
                REQUIRE_EQ(state.has_value(), selected.has_value());
                if (state)
                {
                    CHECK_EQ(state->ordinal, selected->ordinal);
                    CHECK_EQ(state->floor, selected->floor);
                    CHECK_EQ(state->structureWatermark, selected->structureWatermark);
                    CHECK_EQ(state->ordinal,
                             time == std::optional<interfaces::Timestamp>(1) || !time ? initial + 4 : initial + 2);
                    // A value kept for the selected state is the read's result.
                    std::optional<ovstage::details::PublishedState> answered;
                    const auto kept = ovstage::details::readPublished(
                        stage.stageId, world, attribute, time, answered,
                        [](const ovstage::details::PublishedState&)
                        { return std::optional<interfaces::Values>(interfaces::Values::StringList{ "kept" }); });
                    REQUIRE(kept);
                    CHECK_EQ(std::get<interfaces::Values::StringList>(kept.getValue().getStorage()),
                             interfaces::Values::StringList{ "kept" });
                    REQUIRE(answered.has_value());
                    CHECK_EQ(answered->ordinal, state->ordinal);
                }
            }
        }
        // A progression value and a simulation that publishes elsewhere read no published state, and keep nothing.
        bool consulted = false;
        const auto consult = [&](const ovstage::details::PublishedState&)
        {
            consulted = true;
            return std::optional<interfaces::Values>(interfaces::Values::StringList{ "kept" });
        };
        std::optional<ovstage::details::PublishedState> state;
        REQUIRE(ovstage::details::readPublished(
            stage.stageId, interfaces::Query(std::string("/__sp")), "__sp:roleCount", std::nullopt, state, consult));
        CHECK_FALSE(state.has_value());
        RegisteredStage elsewhere(nullptr, ovstage::RunPublication::eElsewhere);
        const auto structure =
            ovstage::details::readPublished(elsewhere.stageId, interfaces::Query(std::vector<std::string>{ "/World/A" }),
                                            "usd-prim-type", std::nullopt, state, consult);
        REQUIRE(structure);
        const auto* types = std::get_if<interfaces::Values::StringList>(&structure.getValue().getStorage());
        REQUIRE(types);
        CHECK_NE(*types, interfaces::Values::StringList{ "kept" });
        CHECK_FALSE(state.has_value());
        CHECK_FALSE(consulted);
    }
    TEST_CASE("A published read with exact ordinals reports where each row was stored, and refuses as readPublished()")
    {
        const int owner = 0;
        RegisteredStage stage(&owner);
        ovstage::definePrim(stage.stageId, "/World/B", "Xform");
        const interfaces::Query both(std::vector<std::string>{ "/World/A", "/World/B" });
        const auto mass = [](double value)
        { return interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ value })); };
        const auto written = stage.state->getWriteFloor().getValue() + 1;
        REQUIRE(stage.state->write(interfaces::Paths{ "/World/A" }, "mass", mass(1.0), written));
        REQUIRE(stage.state->write(interfaces::Paths{ "/World/B" }, "mass", mass(2.0), written));
        // Seals that say only WorldState objects wrote, as a run's are, keep each row's ordinal exact.
        const auto worldStateOnly = ovstage::SealedWrites::eWorldStateOnly;
        REQUIRE(stage.state->advanceWriteFloor(written, worldStateOnly));
        const auto rewritten = written + 1;
        REQUIRE(stage.state->write(interfaces::Paths{ "/World/B" }, "mass", mass(3.0), rewritten));
        REQUIRE(stage.state->advanceWriteFloor(rewritten, worldStateOnly));
        std::vector<uint64_t> ordinals{ 99 };
        uint64_t state = 0;
        auto read = ovstage::details::readPublished(stage.stageId, both, "mass", ordinals, state);
        REQUIRE_MESSAGE(read, (read ? std::string() : read.getError().message));
        CHECK_EQ(
            std::get<isaacsim::common::array::Array>(read.getValue().getStorage()).flatten().get<std::vector<double>>(),
            std::vector<double>{ 1.0, 3.0 });
        CHECK_EQ(ordinals, std::vector<uint64_t>{ written, rewritten });
        CHECK_EQ(state, rewritten);
        // The stage keeps only the latest value, so a row written and not yet sealed fails the read, as
        // readPublished().
        REQUIRE(stage.state->write(interfaces::Paths{ "/World/A" }, "mass", mass(4.0), rewritten + 1));
        CHECK_EQ(codeOf(ovstage::details::readPublished(stage.stageId, both, "mass", ordinals, state)),
                 codeOf(ovstage::readPublished(stage.stageId, both, "mass", std::nullopt)));
        REQUIRE(stage.state->advanceWriteFloor(rewritten + 1, worldStateOnly));
        // Once seals that may cover any writer move the stage's history past B's row, it reports an upper bound, never
        // the ordinal it was stored at.
        uint64_t floor = rewritten + 1;
        for (int seal = 0; seal < 8; ++seal)
        {
            stage.publish(static_cast<double>(seal), ++floor);
        }
        read = ovstage::details::readPublished(stage.stageId, both, "mass", ordinals, state);
        REQUIRE(read);
        CHECK_EQ(state, floor);
        REQUIRE_EQ(ordinals.size(), 2);
        CHECK_EQ(ordinals.front(), floor);
        CHECK_NE(ordinals.back(), rewritten);
        // Failures are readPublished()'s.
        CHECK_EQ(codeOf(ovstage::details::readPublished(
                     stage.stageId, interfaces::Query(std::string("/World/C")), "mass", ordinals, state)),
                 codeOf(ovstage::readPublished(
                     stage.stageId, interfaces::Query(std::string("/World/C")), "mass", std::nullopt)));
        {
            const ovstage::ActivationScope exclusive(stage.stageId, &owner, ovstage::ActivationKind::eExclusive);
            CHECK_EQ(codeOf(ovstage::details::readPublished(stage.stageId, both, "mass", ordinals, state)),
                     interfaces::StatusCode::ePreconditionFailed);
        }
        RegisteredStage elsewhere(nullptr, ovstage::RunPublication::eElsewhere);
        CHECK_EQ(codeOf(ovstage::details::readPublished(
                     elsewhere.stageId, interfaces::Query(std::string("/World/A")), "usd-prim-type", ordinals, state)),
                 interfaces::StatusCode::ePreconditionFailed);
        stage.registration.reset();
        CHECK_EQ(codeOf(ovstage::details::readPublished(stage.stageId, both, "mass", ordinals, state)),
                 interfaces::StatusCode::ePreconditionFailed);
    }
}
