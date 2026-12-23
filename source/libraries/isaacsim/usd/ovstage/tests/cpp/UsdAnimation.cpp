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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/UsdAnimation.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{
namespace interfaces = isaacsim::common::interfaces;
namespace native = isaacsim::common::ovstage;
namespace ovstage = isaacsim::usd::ovstage;
namespace array = isaacsim::common::array;

/** @brief Stage whose translation animates from x = 0 at time code 48 to x = 10 at time code 72. */
constexpr char g_kAnimatedHeader[] = "#usda 1.0\n";
constexpr char g_kAnimatedBody[] = R"usda(def Xform "Animated"
{
    double3 xformOp:translate.timeSamples = { 48: (0, 0, 0), 72: (10, 0, 0) }
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";

/** @brief Owns a populated animation stage and its ordinal access for a test. */
class AnimationStage
{
public:
    /**
     * @brief Imports the animated stage with the given root-layer metadata.
     * @param[in] metadata Root-layer metadata entries, without the enclosing parentheses.
     */
    explicit AnimationStage(const std::string& metadata = "timeCodesPerSecond = 24")
        : m_id(ovstage::importStageFromString(std::string(g_kAnimatedHeader) + "(" + metadata + ")\n" + g_kAnimatedBody))
    {
        REQUIRE(m_id >= 0);
        auto created = ovstage::WorldState::create(m_id);
        if (!created)
        {
            ovstage::closeStage(m_id);
        }
        REQUIRE(created);
        m_state = std::move(created.getValue());
    }
    ~AnimationStage()
    {
        m_state.reset();
        ovstage::closeStage(m_id);
    }
    AnimationStage(const AnimationStage&) = delete;
    AnimationStage& operator=(const AnimationStage&) = delete;

    int64_t id() const
    {
        return m_id;
    }
    ovstage::WorldState& state() const
    {
        return *m_state;
    }
    float x(uint64_t ordinal) const
    {
        auto value = m_state->read(interfaces::Paths{ "/Animated" }, "xformOp:translate", ordinal);
        REQUIRE(value);
        return std::get<array::Array>(value.getValue().getStorage())
            .reshape({ 3 })
            .toDtype(array::Dtype::Float32())
            .get<std::vector<float>>()[0];
    }

    /**
     * @brief Initializes a participant at the next ordinal and seals it.
     * @param[in] animation Participant to initialize.
     * @return The initialization's output ordinal.
     */
    uint64_t initialize(native::IOrdinalParticipant& animation) const
    {
        const auto input = m_state->getWriteFloor().getValue();
        REQUIRE(animation.initializeNative(initialization(input)));
        REQUIRE(m_state->advanceWriteFloor(input + 1));
        return input + 1;
    }

    native::NativeInitialization initialization(uint64_t input) const
    {
        return { { ovstage::getStagePtr(m_id), m_id }, input, input + 1 };
    }

private:
    int64_t m_id;
    std::unique_ptr<ovstage::WorldState> m_state;
};

std::shared_ptr<ovstage::UsdAnimation> make(interfaces::RationalRate rate, std::optional<double> start = std::nullopt)
{
    auto created = ovstage::makeUsdAnimation({ rate, start });
    REQUIRE(created);
    return std::move(created.getValue());
}
} // namespace

TEST_SUITE("USD animation participant")
{
    TEST_CASE("rejects invalid rates and non-finite starts")
    {
        CHECK(ovstage::makeUsdAnimation({ { 0, 1 } }).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(ovstage::makeUsdAnimation({ { 60, 0 } }).getError().code == interfaces::StatusCode::eInvalidArgument);
        for (const double start : { std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
                                    std::numeric_limits<double>::quiet_NaN() })
        {
            CHECK(ovstage::makeUsdAnimation({ { 60, 1 }, start }).getError().code ==
                  interfaces::StatusCode::eInvalidArgument);
        }
        CHECK(ovstage::makeUsdAnimation().getValue()->getNextActivationTime().getValue() == 0);
    }

    TEST_CASE("samples activation time and enforces its single-use lifecycle")
    {
        AnimationStage stage;
        auto animation = make({ 10, 1 }, 2.0);
        const auto input = stage.state().getWriteFloor().getValue();
        CHECK(animation->executeNative({}).getError().code == interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(animation->initializeNative(stage.initialization(input)));
        REQUIRE(stage.state().advanceWriteFloor(input + 1));
        CHECK(stage.x(input + 1) == doctest::Approx(0));
        CHECK(animation->initializeNative(stage.initialization(input)).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);

        REQUIRE(animation->executeNative({ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        // Population writes the sample without range history, which a host records for renderers of the stage.
        CHECK(animation->lastOutputWroteWithoutRangeHistory());
        REQUIRE(stage.state().advanceWriteFloor(input + 2));
        CHECK(stage.x(input + 2) == doctest::Approx(0));
        REQUIRE(animation->executeNative(
            { input + 3, input + 2, input + 3, 100'000'000, interfaces::Duration{ 100'000'000 } }));
        REQUIRE(stage.state().advanceWriteFloor(input + 3));
        CHECK(stage.x(input + 3) == doctest::Approx(1));
        CHECK(animation->getNextActivationTime().getValue() == 200'000'000);
        REQUIRE(animation->close());
        CHECK(animation->executeNative({}).getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(animation->initializeNative(stage.initialization(input)).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(animation->close());
    }

    TEST_CASE("A host's publication ordinals keep attributes the samples do not change exact")
    {
        AnimationStage stage;
        auto animation = make({ 10, 1 }, 2.0);
        // Records each output and seals only it, as a simulation's stage store does.
        const auto host = [&](uint64_t output, bool withoutRangeHistory)
        {
            stage.state().recordForeignWrites(output, withoutRangeHistory, native::ForeignWriteKind::eStructure);
            REQUIRE(stage.state().advanceWriteFloor(output, ovstage::SealedWrites::eWorldStateOnly));
        };
        const auto input = stage.state().getWriteFloor().getValue();
        REQUIRE(animation->initializeNative(stage.initialization(input)));
        host(input + 1, true);
        const auto written = input + 2;
        REQUIRE(stage.state().write(interfaces::Paths{ "/Animated" }, "mass",
                                    interfaces::Values(array::Array(std::vector<double>{ 1.0 })), written));
        REQUIRE(stage.state().advanceWriteFloor(written, ovstage::SealedWrites::eWorldStateOnly));
        uint64_t sampled = written;
        for (const interfaces::Timestamp time : { 0, 100'000'000 })
        {
            ++sampled;
            REQUIRE(animation->executeNative({ sampled, sampled - 1, sampled, time, interfaces::Duration{ time } }));
            host(sampled, animation->lastOutputWroteWithoutRangeHistory());
        }
        CHECK(stage.x(sampled) == doctest::Approx(1));
        std::vector<uint64_t> ordinals;
        // An attribute no sample changed stays exact: OVStage reports no change of its column since the write.
        REQUIRE(
            stage.state().read(interfaces::Query(std::vector<std::string>{ "/Animated" }), "mass", sampled, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ written });
        // Samples are reported as written without range history; the animated value reports the newest sample.
        REQUIRE(stage.state().read(
            interfaces::Query(std::vector<std::string>{ "/Animated" }), "xformOp:translate", sampled, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ sampled });
    }

    TEST_CASE("A host's publication ordinals bound a value at a sample once another prim changes its attribute")
    {
        AnimationStage stage;
        ovstage::definePrim(stage.id(), "/A", "Xform");
        ovstage::definePrim(stage.id(), "/B", "Xform");
        auto animation = make({ 10, 1 }, 2.0);
        const auto mass = [&](const std::string& path, uint64_t ordinal)
        {
            REQUIRE(stage.state().write(interfaces::Paths{ path }, "mass",
                                        interfaces::Values(array::Array(std::vector<double>{ 1.0 })), ordinal));
            REQUIRE(stage.state().advanceWriteFloor(ordinal, ovstage::SealedWrites::eWorldStateOnly));
        };
        const auto ordinalOfA = [&](uint64_t ordinal)
        {
            std::vector<uint64_t> ordinals;
            REQUIRE(stage.state().read(interfaces::Query(std::vector<std::string>{ "/A" }), "mass", ordinal, &ordinals));
            return ordinals.front();
        };
        const auto input = stage.state().getWriteFloor().getValue();
        REQUIRE(animation->initializeNative(stage.initialization(input)));
        stage.state().recordForeignWrites(input + 1, true, native::ForeignWriteKind::eStructure);
        REQUIRE(stage.state().advanceWriteFloor(input + 1, ovstage::SealedWrites::eWorldStateOnly));
        const auto written = input + 2;
        mass("/A", written);
        // A sample, which may write any value without range history, as a simulation's stage store records it.
        const auto sampled = written + 1;
        REQUIRE(animation->executeNative({ sampled, written, sampled, 0, interfaces::Duration{ 0 } }));
        stage.state().recordForeignWrites(
            sampled, animation->lastOutputWroteWithoutRangeHistory(), native::ForeignWriteKind::eStructure);
        REQUIRE(stage.state().advanceWriteFloor(sampled, ovstage::SealedWrites::eWorldStateOnly));
        // OVStage reports no change of the column since A's write, so A stays exact.
        CHECK(ordinalOfA(sampled) == written);
        // Once B's value of the attribute changes, the sample may have written A's too.
        const auto later = sampled + 1;
        mass("/B", later);
        CHECK(ordinalOfA(later) == sampled);
    }

    TEST_CASE("starts at the stage's authored start unless the start is configured")
    {
        SUBCASE("authored start and rate")
        {
            // startTimeCode 60 at 24 time codes per second starts at 2.5 s, halfway through the animation.
            AnimationStage stage("startTimeCode = 60\ntimeCodesPerSecond = 24");
            auto animation = make({ 10, 1 });
            CHECK(stage.x(stage.initialize(*animation)) == doctest::Approx(5));
        }
        SUBCASE("configured start overrides the authored one")
        {
            AnimationStage stage("startTimeCode = 60\ntimeCodesPerSecond = 24");
            auto animation = make({ 10, 1 }, 3.0);
            CHECK(stage.x(stage.initialize(*animation)) == doctest::Approx(10));
        }
        SUBCASE("unauthored timing starts at zero")
        {
            // Time code 0 precedes the first sample, which holds.
            AnimationStage stage("");
            auto animation = make({ 10, 1 });
            CHECK(stage.x(stage.initialize(*animation)) == doctest::Approx(0));
        }
        SUBCASE("a rate that is not positive starts at zero")
        {
            AnimationStage stage("startTimeCode = 60\ntimeCodesPerSecond = 0");
            auto animation = make({ 10, 1 });
            CHECK(stage.x(stage.initialize(*animation)) == doctest::Approx(0));
        }
    }
}
