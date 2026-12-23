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

/**
 * @file
 * @brief Tests the parts of SensorParticipant that need no sensor library: the output publisher, and how
 * SensorParticipant::create() checks its providers and owns them.
 *
 * The sensor integration tests run the participant with a real physics provider.
 */

#include "../../src/Common.hpp"
#include "../../src/OutputStream.hpp"
#include "../../src/SensorOutputPublisher.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/sensors/integration/testing/ImuStage.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovsensors/ovsensors_provider.h>
#include <ovsensors/ovsensors_types.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{
namespace
{

using namespace isaacsim::sensors::integration::testing;
namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
using isaacsim::common::ovstage::NativeActivation;
using isaacsim::common::ovstage::NativeInitialization;
using isaacsim::usd::ovstage::WorldState;
using outputs::details::g_kFrameEndTimeAttribute;
using outputs::details::g_kFrameIdAttribute;
using outputs::details::g_kFrameStartTimeAttribute;
using outputs::details::g_kFrameValidAttribute;

/** The contexts of the fake providers that their destroy function destroyed, in destruction order. */
std::vector<ovsensors_provider_context_t*> g_destroyed;

/** Reports an ovsensors major version that no build has, so ovsensors refuses the provider before any other slot. */
void unsupportedVersion(const ovsensors_provider_context_t* /*context*/, uint32_t* major, uint32_t* minor, uint32_t* patch)
{
    if (major)
    {
        *major = OVSENSORS_VERSION_MAJOR + 1000;
    }
    if (minor)
    {
        *minor = 0;
    }
    if (patch)
    {
        *patch = 0;
    }
}

/** The dispatch table of every fake provider: only its version slot, which ovsensors queries first. */
ovsensors_provider_vtable_t makeUnsupportedVtable()
{
    ovsensors_provider_vtable_t vtable{};
    vtable.get_api_version = &unsupportedVersion;
    return vtable;
}

const ovsensors_provider_vtable_t g_kUnsupportedVtable = makeUnsupportedVtable();

/** Distinct contexts for the fake providers, which ovsensors requires before it reads any slot. */
std::array<char, 8> g_contexts{};

/** The context of fake provider ``index``. */
ovsensors_provider_context_t* contextOf(size_t index)
{
    return reinterpret_cast<ovsensors_provider_context_t*>(&g_contexts.at(index));
}

/**
 * A fake provider over context ``index`` that records its destruction in g_destroyed; ``withTable`` false gives it no
 * dispatch table.
 */
SensorParticipant::ProviderHandle fakeProvider(size_t index, bool withTable = true)
{
    return SensorParticipant::ProviderHandle(
        SensorParticipant::Provider{ { withTable ? &g_kUnsupportedVtable : nullptr, contextOf(index) },
                                     [](ovsensors_provider_t provider) { g_destroyed.push_back(provider.context); } });
}

/** Fake providers under tokens "a" (context 0), "b" (context 1) and "c" (context 2), and those of ``more``. */
SensorParticipant::Providers fakeProviders(std::vector<std::pair<std::string, SensorParticipant::ProviderHandle>> more = {})
{
    SensorParticipant::Providers providers;
    providers.emplace("b", fakeProvider(1));
    providers.emplace("a", fakeProvider(0));
    providers.emplace("c", fakeProvider(2));
    for (auto& [token, provider] : more)
    {
        providers.emplace(token, std::move(provider));
    }
    return providers;
}

/** The contexts of fakeProviders() in reverse token order, as the participant destroys them. */
std::vector<ovsensors_provider_context_t*> reverseTokenOrder()
{
    return { contextOf(2), contextOf(1), contextOf(0) };
}

/** A context that serves nothing: create() only keeps it to resolve outputs, which these tests never reach. */
class EmptyContext final : public interfaces::IContext
{
};

/** The RenderVars an IMU's product selects: all three outputs the scene authors. */
std::vector<OutputVariable> imuVariables(const std::string& product)
{
    return { { "SpecificForce", varOf(product, "SpecificForce") },
             { "AngularVelocity", varOf(product, "AngularVelocity") },
             { "Orientation", varOf(product, "Orientation") } };
}

/** Prepare sensor ``sensor``'s update and store it, as the participant does for one sensor. */
interfaces::Result<void> publishNow(SensorOutputPublisher& publisher,
                                    size_t sensor,
                                    WorldState& state,
                                    const NativeActivation& activation,
                                    const ovsensors_frame_t* frame)
{
    std::vector<AttributeWrite> writes;
    if (auto prepared = publisher.prepare(
            sensor, frame, nullptr, writes, std::chrono::steady_clock::now() + std::chrono::seconds(1));
        !prepared)
    {
        return prepared;
    }
    return writeMergedAttributes(state, writes, activation.outputOrdinal);
}

} // namespace

TEST_CASE("the output publisher refuses what it cannot publish and invalidates a failed sensor")
{
    SensorOutputPublisher publisher;
    const ovx_string_t member{ g_kImus[0].data(), g_kImus[0].size() };
    const ovx_string_t product{ g_kProductPaths[0].data(), g_kProductPaths[0].size() };
    const std::vector<OutputVariable> variables = imuVariables(g_kProductPaths[0]);
    CHECK_FALSE(publisher.addSensor(0, ovsensors_descriptor_t{}, variables).hasValue()); // no member prims
    ovsensors_descriptor_t descriptor{};
    descriptor.product = product;
    descriptor.sources = &member;
    descriptor.source_count = 1;
    // A product that selects no RenderVar selects no output, and one value per RenderVar fits only one sensor prim.
    auto selectsNothing = publisher.addSensor(0, descriptor, {});
    REQUIRE_FALSE(selectsNothing.hasValue());
    CHECK(selectsNothing.getError().message.find("selects no outputs") != std::string::npos);
    const ovx_string_t two[] = { member, member };
    ovsensors_descriptor_t crowded = descriptor;
    crowded.sources = two;
    crowded.source_count = 2;
    auto several = publisher.addSensor(0, crowded, variables);
    REQUIRE_FALSE(several.hasValue());
    CHECK(several.getError().message.find("exactly one sensor prim") != std::string::npos);
    REQUIRE(publisher.addSensor(0, descriptor, variables).hasValue());

    Stage stage;
    const uint64_t first = stage.initialFloor + 2;
    stage.seal(first);
    const NativeActivation now = activation(first, first + 1, 5 * g_kDtNs, g_kDtNs);

    auto unknown = publishNow(publisher, 7, *stage.state, now, nullptr);
    REQUIRE_FALSE(unknown.hasValue());
    CHECK(unknown.getError().message.find("not added") != std::string::npos);

    // A sensor that failed its step invalidates the frame of every RenderVar its product selects.
    REQUIRE(publishNow(publisher, 0, *stage.state, now, nullptr).hasValue());
    stage.seal(first + 1);
    for (const char* source : { "SpecificForce", "AngularVelocity", "Orientation" })
    {
        const FrameRead failed = stage.frame(g_kProductPaths[0], source, first + 1);
        CHECK_FALSE(failed.ok);
        CHECK(failed.frameId == 0);
    }

    // A frame with no output that a RenderVar names invalidates that RenderVar's frame; one whose output is invalid
    // invalidates it too, without mapping anything.
    ovsensors_frame_t frame{};
    frame.frame_end_time = 0.25;
    const uint64_t second = first + 2;
    stage.seal(second);
    REQUIRE(
        publishNow(publisher, 0, *stage.state, activation(second, second + 1, 6 * g_kDtNs, g_kDtNs), &frame).hasValue());
    stage.seal(second + 1);
    const FrameRead missing = stage.frame(g_kProductPaths[0], "SpecificForce", second + 1);
    CHECK_FALSE(missing.ok);
    CHECK(missing.frameId == 1);
    ovsensors_output_t output{};
    output.name = ovx_string_t{ "SpecificForce", 13 };
    output.validity = OVSENSORS_OUTPUT_INVALID;
    output.handle = 1;
    frame.outputs = &output;
    frame.output_count = 1;
    const uint64_t third = second + 2;
    stage.seal(third);
    REQUIRE(publishNow(publisher, 0, *stage.state, activation(third, third + 1, 7 * g_kDtNs, g_kDtNs), &frame).hasValue());
    stage.seal(third + 1);
    const FrameRead invalid = stage.frame(g_kProductPaths[0], "SpecificForce", third + 1);
    CHECK_FALSE(invalid.ok);
    CHECK(invalid.frameId == 2);

    publisher.releaseSensors();
    CHECK_FALSE(publishNow(publisher, 0, *stage.state, now, nullptr).hasValue());
}

TEST_CASE("a frame whose capture interval is not a time in nanoseconds invalidates every RenderVar and says why")
{
    SensorOutputPublisher publisher;
    const ovx_string_t member{ g_kImus[0].data(), g_kImus[0].size() };
    ovsensors_descriptor_t descriptor{};
    descriptor.sources = &member;
    descriptor.source_count = 1;
    REQUIRE(publisher.addSensor(0, descriptor, imuVariables(g_kProductPaths[0])).hasValue());

    // The output is valid, but the frame's times cannot be published, so nothing is mapped.
    ovsensors_output_t force{};
    force.name = ovx_string_t{ "SpecificForce", 13 };
    force.validity = OVSENSORS_OUTPUT_VALID;
    force.handle = 1;
    // Times that are not finite, and finite times past the range of int64 nanoseconds, about 9.22e9 seconds.
    for (const auto& [start, end] : { std::pair<double, double>{ 0.0, std::nan("") },
                                      std::pair<double, double>{ 0.0, std::numeric_limits<double>::infinity() },
                                      std::pair<double, double>{ -1e300, 0.0 }, std::pair<double, double>{ 0.0, 1e10 },
                                      std::pair<double, double>{ -1e10, 0.0 } })
    {
        INFO(start << ", " << end);
        ovsensors_frame_t frame{};
        frame.frame_start_time = start;
        frame.frame_end_time = end;
        frame.outputs = &force;
        frame.output_count = 1;
        std::vector<AttributeWrite> writes;
        std::vector<std::string> unreadable;
        REQUIRE(publisher
                    .prepare(0, &frame, nullptr, writes, std::chrono::steady_clock::now() + std::chrono::seconds(1),
                             &unreadable)
                    .hasValue());
        REQUIRE(unreadable.size() == 1);
        CHECK(unreadable.front().find("capture interval") != std::string::npos);
        CHECK(publisher.frameState(0) == SensorFrameState::eCurrent);
        std::set<std::string> invalidated;
        for (const AttributeWrite& write : writes)
        {
            if (write.attribute == g_kFrameValidAttribute)
            {
                invalidated.insert(write.paths.begin(), write.paths.end());
            }
            CHECK(write.attribute != g_kFrameEndTimeAttribute);
        }
        CHECK(invalidated.size() == 3);
    }

    // Times just inside that range convert: the frame publishes, here an invalid output, which maps nothing.
    force.validity = OVSENSORS_OUTPUT_INVALID;
    ovsensors_frame_t frame{};
    frame.frame_start_time = -9.2e9;
    frame.frame_end_time = 9.2e9;
    frame.outputs = &force;
    frame.output_count = 1;
    std::vector<AttributeWrite> writes;
    std::vector<std::string> unreadable;
    REQUIRE(publisher
                .prepare(
                    0, &frame, nullptr, writes, std::chrono::steady_clock::now() + std::chrono::seconds(1), &unreadable)
                .hasValue());
    for (const std::string& reason : unreadable)
    {
        CHECK(reason.find("capture interval") == std::string::npos);
    }
    CHECK_FALSE(writes.empty());
}

TEST_CASE("a frame with two outputs of one name invalidates the RenderVar that names it, without mapping either")
{
    SensorOutputPublisher publisher;
    const ovx_string_t member{ g_kImus[0].data(), g_kImus[0].size() };
    ovsensors_descriptor_t descriptor{};
    descriptor.sources = &member;
    descriptor.source_count = 1;
    const std::string variable = varOf(g_kProductPaths[0], "SpecificForce");
    REQUIRE(publisher.addSensor(0, descriptor, { { "SpecificForce", variable } }).hasValue());

    std::array<ovsensors_output_t, 2> outputs{};
    for (ovsensors_output_t& output : outputs)
    {
        output.name = ovx_string_t{ "SpecificForce", 13 };
        output.validity = OVSENSORS_OUTPUT_VALID;
        output.handle = 1;
    }
    ovsensors_frame_t frame{};
    frame.frame_end_time = 0.25;
    frame.outputs = outputs.data();
    frame.output_count = outputs.size();
    // Without an ovsensors instance, mapping either output would fail the call.
    std::vector<AttributeWrite> writes;
    std::vector<std::string> unreadable;
    auto prepared = publisher.prepare(
        0, &frame, nullptr, writes, std::chrono::steady_clock::now() + std::chrono::seconds(1), &unreadable);
    REQUIRE_MESSAGE(prepared.hasValue(), prepared.getError().message);
    REQUIRE(unreadable.size() == 1);
    CHECK(unreadable.front().find("two outputs named SpecificForce") != std::string::npos);
    std::set<std::string> invalidated;
    for (const AttributeWrite& write : writes)
    {
        if (write.attribute == g_kFrameValidAttribute)
        {
            // The RenderVar is marked invalid: the valid attribute is written false, not merely written.
            const auto* flag = std::get_if<isaacsim::common::array::Array>(&write.values.getStorage());
            REQUIRE(flag != nullptr);
            CHECK(flag->flatten().get<std::vector<double>>() == std::vector<double>{ 0.0 });
            invalidated.insert(write.paths.begin(), write.paths.end());
        }
    }
    CHECK(invalidated == std::set<std::string>{ variable });
}

TEST_CASE("a RenderVar its provider does not produce is invalid, and its sensor reports it once, naming the provider")
{
    // One output per RenderVar, as a renderer produces them; this renderer produces LdrColor but no NormalSD.
    SensorOutputPublisher publisher;
    const ovx_string_t member{ g_kImus[0].data(), g_kImus[0].size() };
    ovsensors_descriptor_t descriptor{};
    descriptor.sources = &member;
    descriptor.source_count = 1;
    constexpr char providerName[] = "lite.gl";
    descriptor.provider_name = ovx_string_t{ providerName, sizeof(providerName) - 1 };
    const std::vector<OutputVariable> variables{ { "LdrColor", "/LdrColor" }, { "NormalSD", "/NormalSD" } };
    REQUIRE(publisher.addSensor(0, descriptor, variables).hasValue());

    // LdrColor is invalid in this frame, so nothing is mapped.
    ovsensors_output_t color{};
    color.name = ovx_string_t{ "LdrColor", 8 };
    color.validity = OVSENSORS_OUTPUT_INVALID;
    color.handle = 1;
    ovsensors_frame_t frame{};
    frame.outputs = &color;
    frame.output_count = 1;
    const auto prepare = [&](std::vector<std::string>& unreadable)
    {
        std::vector<AttributeWrite> writes;
        REQUIRE(publisher
                    .prepare(0, &frame, nullptr, writes, std::chrono::steady_clock::now() + std::chrono::seconds(1),
                             &unreadable)
                    .hasValue());
        return writes;
    };
    std::vector<std::string> unreadable;
    CHECK_FALSE(prepare(unreadable).empty()); // both RenderVars are invalidated
    REQUIRE(unreadable.size() == 1);
    const std::string& reason = unreadable.front();
    CHECK(reason.find("RenderVar /NormalSD") != std::string::npos);
    CHECK(reason.find("the provider lite.gl does not produce it") != std::string::npos);
    CHECK(reason.find("no output named NormalSD") != std::string::npos);
    CHECK(reason.find("its outputs are: LdrColor") != std::string::npos);

    // The sensor logs the reason once, however many frames repeat it, a new reason when one appears, and again after it
    // is forgotten.
    LogOnce logged;
    CHECK(logged.first("/Product", reason));
    std::vector<std::string> again;
    prepare(again);
    CHECK(again == unreadable);
    CHECK_FALSE(logged.first("/Product", again.front()));
    CHECK(logged.first("/Product", "output lidar: the producer has not finished it"));
    CHECK(logged.first("/Other", reason));
    logged.keep({ "/Product" });
    CHECK(logged.first("/Other", reason));
    logged.forget("/Product");
    CHECK(logged.first("/Product", reason));

    // Past the bound, further reasons are not logged.
    for (size_t index = 1; index < g_kMaxReportedReasons; ++index)
    {
        CHECK(logged.first("/Product", "reason " + std::to_string(index)));
    }
    CHECK_FALSE(logged.first("/Product", "one too many"));
}

TEST_CASE("a sensor's frame state follows its transitions, and rollback restores it")
{
    SensorOutputPublisher publisher;
    std::vector<ovx_string_t> members;
    std::vector<ovx_string_t> products;
    for (size_t index = 0; index < 2; ++index)
    {
        members.push_back({ g_kImus[index].data(), g_kImus[index].size() });
        products.push_back({ g_kProductPaths[index].data(), g_kProductPaths[index].size() });
    }
    for (size_t index = 0; index < 2; ++index)
    {
        ovsensors_descriptor_t descriptor{};
        descriptor.product = products[index];
        descriptor.sources = &members[index];
        descriptor.source_count = 1;
        REQUIRE(publisher.addSensor(index, descriptor, imuVariables(g_kProductPaths[index])).hasValue());
    }
    CHECK_FALSE(publisher.frameState(7));
    CHECK(publisher.frameState(0) == SensorFrameState::eNone);
    std::vector<AttributeWrite> writes;

    // A hold of a sensor with no frame writes nothing.
    REQUIRE(publisher.hold(0, writes).hasValue());
    CHECK(writes.empty());
    CHECK(publisher.frameState(0) == SensorFrameState::eNone);

    // A failed sensor's invalidation is its current frame.
    REQUIRE(publisher.prepare(0, nullptr, nullptr, writes, {}).hasValue());
    CHECK_FALSE(writes.empty());
    CHECK(publisher.frameState(0) == SensorFrameState::eCurrent);
    writes.clear();
    REQUIRE(publisher.hold(0, writes).hasValue());
    CHECK(writes.empty());

    // A reset makes a current frame stale and leaves a sensor with no frame as it is.
    publisher.markReset();
    CHECK(publisher.frameState(0) == SensorFrameState::eStale);
    CHECK(publisher.frameState(1) == SensorFrameState::eNone);

    // A rolled-back hold leaves the frame stale; a stored one invalidates it, once.
    publisher.checkpoint();
    REQUIRE(publisher.hold(0, writes).hasValue());
    CHECK_FALSE(writes.empty());
    CHECK(publisher.frameState(0) == SensorFrameState::eCurrent);
    publisher.rollback();
    CHECK(publisher.frameState(0) == SensorFrameState::eStale);
    writes.clear();
    REQUIRE(publisher.hold(0, writes).hasValue());
    CHECK_FALSE(writes.empty());
    CHECK(publisher.frameState(0) == SensorFrameState::eCurrent);
    writes.clear();
    REQUIRE(publisher.hold(0, writes).hasValue());
    CHECK(writes.empty());

    // An explicit invalidation is current too.
    publisher.markReset();
    REQUIRE(publisher.invalidate(0, writes).hasValue());
    CHECK(publisher.frameState(0) == SensorFrameState::eCurrent);
    CHECK_FALSE(publisher.hold(7, writes).hasValue());
}

TEST_CASE("a rolled-back activation leaves the publication state as the stage has it")
{
    SensorOutputPublisher publisher;
    const ovx_string_t member{ g_kImus[0].data(), g_kImus[0].size() };
    ovsensors_descriptor_t descriptor{};
    descriptor.product = ovx_string_t{ g_kProductPaths[0].data(), g_kProductPaths[0].size() };
    descriptor.sources = &member;
    descriptor.source_count = 1;
    REQUIRE(publisher.addSensor(0, descriptor, imuVariables(g_kProductPaths[0])).hasValue());
    Stage stage;
    const uint64_t first = stage.initialFloor + 2;
    stage.seal(first);
    const NativeActivation now = activation(first, first + 1, g_kDtNs, g_kDtNs);

    // An activation whose writes are not stored takes no frame identity.
    publisher.checkpoint();
    std::vector<AttributeWrite> discarded;
    REQUIRE(publisher.prepare(0, nullptr, nullptr, discarded, {}).hasValue());
    publisher.rollback();
    publisher.checkpoint();
    REQUIRE(publishNow(publisher, 0, *stage.state, now, nullptr).hasValue());
    stage.seal(first + 1);
    CHECK(stage.read(varOf(g_kProductPaths[0], "SpecificForce"), g_kFrameIdAttribute, first + 1) ==
          std::vector<double>{ 0 });
}

TEST_CASE("a write the stage refuses leaves the activation's other writes unpublished")
{
    Stage stage;
    const uint64_t input = stage.initialFloor + 2;
    const uint64_t output = input + 1;
    stage.seal(input);
    const auto timeOf = [](interfaces::Timestamp time)
    { return interfaces::Values(array::Array(std::vector<interfaces::Timestamp>{ time })); };
    const std::string attribute = g_kFrameEndTimeAttribute;
    const std::string path = varOf(g_kProductPaths[0], "SpecificForce");

    // The second write names a prim the stage does not have, so none of them is stored, not even the first.
    std::vector<AttributeWrite> writes;
    writes.push_back({ { path }, attribute, timeOf(500'000'000) });
    writes.push_back({ { "/Render/Missing/SpecificForce" }, g_kFrameStartTimeAttribute, timeOf(250'000'000) });
    auto refused = writeMergedAttributes(*stage.state, writes, output);
    REQUIRE_FALSE(refused.hasValue());

    // Nothing was stored at the ordinal, so the sensors' own writes can still go there, and the stage holds them.
    writes.pop_back();
    REQUIRE(writeMergedAttributes(*stage.state, writes, output).hasValue());
    stage.seal(output);
    CHECK(stage.read(path, g_kFrameEndTimeAttribute, output) == std::vector<double>{ 500'000'000 });
}

TEST_CASE("two writes to the same prim in one activation are refused")
{
    Stage stage;
    const uint64_t input = stage.initialFloor + 2;
    const uint64_t output = input + 1;
    stage.seal(input);
    const auto timeOf = [](interfaces::Timestamp time)
    { return interfaces::Values(array::Array(std::vector<interfaces::Timestamp>{ time })); };
    const std::string attribute = g_kFrameEndTimeAttribute;
    const std::string path = varOf(g_kProductPaths[0], "SpecificForce");

    // Both writes name the same RenderVar, so the later would replace the earlier at the same ordinal.
    std::vector<AttributeWrite> writes;
    writes.push_back({ { path }, attribute, timeOf(500'000'000) });
    writes.push_back({ { path }, attribute, timeOf(750'000'000) });
    auto refused = writeMergedAttributes(*stage.state, writes, output);
    REQUIRE_FALSE(refused.hasValue());
    CHECK(refused.getError().code == interfaces::StatusCode::eInvalidArgument);
    CHECK(refused.getError().message.find("more than once") != std::string::npos);

    // Nothing was stored, so a single write still goes to the ordinal.
    writes.pop_back();
    REQUIRE(writeMergedAttributes(*stage.state, writes, output).hasValue());
    stage.seal(output);
    CHECK(stage.read(path, g_kFrameEndTimeAttribute, output) == std::vector<double>{ 500'000'000 });
}

TEST_CASE("create refuses providers it cannot run, and destroys the providers, last token first")
{
    const std::shared_ptr<interfaces::IContext> context = std::make_shared<EmptyContext>();
    const interfaces::RationalRate rate{ 60, 1 };
    const auto refused = [&](std::shared_ptr<interfaces::IContext> on, interfaces::RationalRate at, std::string name,
                             SensorParticipant::Providers providers, const std::string& message)
    {
        CAPTURE(message);
        g_destroyed.clear();
        std::vector<ovsensors_provider_context_t*> expected;
        for (auto provider = providers.rbegin(); provider != providers.rend(); ++provider)
        {
            if (provider->second.holds())
            {
                expected.push_back(provider->second.get()->bundle.context);
            }
        }
        auto created = SensorParticipant::create(std::move(on), at, std::move(name), std::move(providers));
        REQUIRE_FALSE(created.hasValue());
        CHECK(created.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK_MESSAGE(created.getError().message.find(message) != std::string::npos, created.getError().message);
        // The participant owned them from the call, so a refusal destroys each once, the last token first.
        CHECK(g_destroyed == expected);
    };

    refused(nullptr, rate, "test", fakeProviders(), "context");
    refused(context, rate, "", fakeProviders(), "name");
    refused(context, interfaces::RationalRate{ 0, 1 }, "test", fakeProviders(), "test: ");
    const std::vector<void (*)(SensorParticipant::Options&)> limits{
        [](SensorParticipant::Options& options) { options.deadline = interfaces::Duration::zero(); },
        [](SensorParticipant::Options& options) { options.deadline = interfaces::Duration(-1); },
        [](SensorParticipant::Options& options) { options.firstStepDeadline = interfaces::Duration::zero(); },
        [](SensorParticipant::Options& options) { options.waitLimit = interfaces::Duration(-1); },
        [](SensorParticipant::Options& options) { options.closeWait = interfaces::Duration(-1); },
        [](SensorParticipant::Options& options) { options.destructorWindow = interfaces::Duration(-1); },
    };
    for (const auto& limit : limits)
    {
        SensorParticipant::Options options;
        limit(options);
        auto created = SensorParticipant::create(context, rate, "test", fakeProviders(), options);
        REQUIRE_FALSE(created.hasValue());
        CHECK(created.getError().message.find("the deadlines must be positive") != std::string::npos);
    }
    refused(context, rate, "test", {}, "no providers");
    auto emptyToken = fakeProviders();
    emptyToken.emplace("", fakeProvider(3));
    refused(context, rate, "test", std::move(emptyToken), "a provider token is empty");
    auto emptyHandle = fakeProviders();
    emptyHandle.emplace("d", SensorParticipant::ProviderHandle());
    refused(context, rate, "test", std::move(emptyHandle), "the handle of the provider d is empty");
    auto noTable = fakeProviders();
    noTable["b"] = fakeProvider(1, false);
    refused(context, rate, "test", std::move(noTable), "the provider b has no dispatch table");

    // One provider under two tokens is refused before anything else is checked, and destroyed once.
    const std::vector<std::pair<std::shared_ptr<interfaces::IContext>, std::string>> callers{ { context, "test" },
                                                                                              { context, "" },
                                                                                              { nullptr, "test" } };
    for (const auto& [on, name] : callers)
    {
        CAPTURE(name);
        CAPTURE(on != nullptr);
        g_destroyed.clear();
        auto repeated = fakeProviders();
        repeated.emplace("d", fakeProvider(0)); // the provider of "a" again
        repeated.emplace("e", fakeProvider(1)); // the provider of "b" again
        auto created = SensorParticipant::create(on, rate, name, std::move(repeated));
        REQUIRE_FALSE(created.hasValue());
        CHECK(created.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK_MESSAGE(created.getError().message.find(
                          "one provider is passed under more than one token (a and d, b and e)") != std::string::npos,
                      created.getError().message);
        CHECK(g_destroyed == reverseTokenOrder());
    }

    // The context identifies the provider even when its dispatch table and cleanup callback differ.
    g_destroyed.clear();
    {
        SensorParticipant::Providers noTables;
        noTables.emplace("a", fakeProvider(0, false));
        noTables.emplace("b", SensorParticipant::ProviderHandle(
                                  { { &g_kUnsupportedVtable, contextOf(0) }, [](ovsensors_provider_t) {
                                       CHECK_MESSAGE(false, "the second destroy callback must never run");
                                   } }));
        auto created = SensorParticipant::create(context, rate, "test", std::move(noTables));
        REQUIRE_FALSE(created.hasValue());
        CHECK_MESSAGE(created.getError().message.find("one provider is passed under more than one token (a and b)") !=
                          std::string::npos,
                      created.getError().message);
        CHECK(g_destroyed == std::vector<ovsensors_provider_context_t*>{ contextOf(0) });
    }

    // If the first handle borrows the context, a later owner supplies its cleanup callback.
    g_destroyed.clear();
    {
        auto repeated = fakeProviders();
        (void)repeated["a"].release();
        repeated["a"] = SensorParticipant::ProviderHandle({ { &g_kUnsupportedVtable, contextOf(0) }, nullptr });
        repeated.emplace("d", fakeProvider(0));
        auto created = SensorParticipant::create(context, rate, "test", std::move(repeated));
        REQUIRE_FALSE(created.hasValue());
        CHECK(created.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(g_destroyed == reverseTokenOrder());
    }

    // Two providers may serve the same schemas; create does not compare their claims.
    g_destroyed.clear();
    {
        auto created = SensorParticipant::create(context, rate, "test", fakeProviders());
        CHECK_MESSAGE(created.hasValue(), created.getError().message);
        CHECK(g_destroyed.empty());
    }
}

TEST_CASE("a created participant that is never initialized destroys its providers, last token first")
{
    g_destroyed.clear();
    {
        auto created = SensorParticipant::create(
            std::make_shared<EmptyContext>(), interfaces::RationalRate{ 60, 1 }, "test", fakeProviders());
        REQUIRE_MESSAGE(created.hasValue(), created.getError().message);
        CHECK(g_destroyed.empty());
    }
    CHECK(g_destroyed == reverseTokenOrder());
}

TEST_CASE("a participant created without a rate has no fixed-rate schedule, for a reactive attachment")
{
    auto reactive = SensorParticipant::create(std::make_shared<EmptyContext>(), std::nullopt, "test", fakeProviders());
    REQUIRE_MESSAGE(reactive.hasValue(), reactive.getError().message);
    // A host asks for the next activation only of a fixed-rate attachment, which the participant then fails.
    const auto next = reactive.getValue()->getNextActivationTime();
    REQUIRE_FALSE(next.hasValue());
    CHECK(next.getError().code == interfaces::StatusCode::ePreconditionFailed);
    CHECK_MESSAGE(next.getError().message.find("reactively") != std::string::npos, next.getError().message);
    auto timed = SensorParticipant::create(
        std::make_shared<EmptyContext>(), interfaces::RationalRate{ 60, 1 }, "test", fakeProviders());
    REQUIRE_MESSAGE(timed.hasValue(), timed.getError().message);
    const auto first = timed.getValue()->getNextActivationTime();
    REQUIRE(first.hasValue());
    CHECK(first.getValue() == 0);
}

TEST_CASE("a first initialization that fails before ovsensors takes and destroys the providers")
{
    g_destroyed.clear();
    auto created = SensorParticipant::create(
        std::make_shared<EmptyContext>(), interfaces::RationalRate{ 60, 1 }, "test", fakeProviders());
    REQUIRE_MESSAGE(created.hasValue(), created.getError().message);
    NativeInitialization initialization;
    initialization.stage = { nullptr, 987654 }; // no such stage, so the participant cannot open its world state
    initialization.inputOrdinal = 0;
    initialization.outputOrdinal = 1;
    REQUIRE_FALSE(created.getValue()->initializeNative(initialization).hasValue());
    CHECK(g_destroyed == reverseTokenOrder());

    g_destroyed.clear();
    auto again = created.getValue()->initializeNative(initialization);
    REQUIRE_FALSE(again.hasValue());
    CHECK(again.getError().code == interfaces::StatusCode::ePreconditionFailed);
    created.getValue().reset();
    CHECK(g_destroyed.empty());
}

TEST_CASE("an initialization whose output ordinal is not after its input ordinal is refused and keeps the providers")
{
    Stage stage;
    g_destroyed.clear();
    auto created = SensorParticipant::create(
        std::make_shared<EmptyContext>(), interfaces::RationalRate{ 60, 1 }, "test", fakeProviders());
    REQUIRE_MESSAGE(created.hasValue(), created.getError().message);
    NativeInitialization initialization = stage.initialization();
    for (const auto& [input, output] : { std::pair<uint64_t, uint64_t>{ 5, 5 }, { 5, 4 }, { 5, 0 } })
    {
        initialization.inputOrdinal = input;
        initialization.outputOrdinal = output;
        auto refused = created.getValue()->initializeNative(initialization);
        REQUIRE_FALSE(refused.hasValue());
        CHECK(refused.getError().code == interfaces::StatusCode::eInvalidArgument);
    }
    CHECK(g_destroyed.empty());

    // The refusals did not use the providers: a valid initialization still takes them, and ovsensors refuses them.
    auto initialized = created.getValue()->initializeNative(stage.initialization());
    REQUIRE_FALSE(initialized.hasValue());
    CHECK_MESSAGE(initialized.getError().message.find("API version mismatch") != std::string::npos,
                  initialized.getError().message);
    CHECK(g_destroyed == reverseTokenOrder());
}

TEST_CASE("the first initialization takes the providers, and a later one fails without destroying any again")
{
    Stage stage;
    g_destroyed.clear();
    auto created = SensorParticipant::create(
        std::make_shared<EmptyContext>(), interfaces::RationalRate{ 60, 1 }, "test", fakeProviders());
    REQUIRE_MESSAGE(created.hasValue(), created.getError().message);
    const NativeInitialization initialization = stage.initialization();
    // The fake providers report an ovsensors version that no build has, so ovsensors refuses them when the participant
    // creates its instance; the participant owns them by then and destroys each once.
    auto initialized = created.getValue()->initializeNative(initialization);
    REQUIRE_FALSE(initialized.hasValue());
    // The version refusal, not a refusal of two providers sharing one context, which the distinct contexts prevent.
    CHECK_MESSAGE(initialized.getError().message.find("API version mismatch") != std::string::npos,
                  initialized.getError().message);
    CHECK(g_destroyed == reverseTokenOrder());

    g_destroyed.clear();
    auto again = created.getValue()->initializeNative(initialization);
    REQUIRE_FALSE(again.hasValue());
    CHECK(again.getError().code == interfaces::StatusCode::ePreconditionFailed);
    CHECK_MESSAGE(again.getError().message.find("test: the providers were used by an earlier initialization") !=
                      std::string::npos,
                  again.getError().message);
    created.getValue().reset();
    CHECK(g_destroyed.empty());
}


TEST_CASE("every ovsensors status of every call has one outcome")
{
    // One letter per outcome: Done, Refuse, Transient, Invalidate, Count, NeedsReset, Wait, retrY, Fatal.
    const std::string letters = "DRTICNWYF";
    const std::array<ovsensors_api_status_t, 12> statuses{
        OVSENSORS_API_SUCCESS,          OVSENSORS_API_ERROR,          OVSENSORS_API_TIMEOUT,
        OVSENSORS_API_INVALID_ARGUMENT, OVSENSORS_API_INVALID_HANDLE, OVSENSORS_API_BUSY,
        OVSENSORS_API_NOT_SUPPORTED,    OVSENSORS_API_OUT_OF_MEMORY,  OVSENSORS_API_OP_FAILED,
        OVSENSORS_API_RESET_REQUIRED,   OVSENSORS_API_NOT_ATTACHED,   OVSENSORS_API_INTERNAL,
    };
    const std::vector<std::pair<Call, std::string>> table{
        { Call::eCreateSensor, "DFFRFTRFTNFF" },    { Call::eStep, "DFFFFFFFFNFF" },
        { Call::eFetch, "DFWFFFFFCFFF" },           { Call::eMap, "DFIFFIIFINFF" },
        { Call::eUnmap, "DFFFDYFYYYFY" },           { Call::eRelease, "DFFFDYFYYYFY" },
        { Call::eReset, "DFWFFWFFNFFF" },           { Call::eDestroySensor, "DFFFDYFYYYFY" },
        { Call::eDestroyInstance, "DFFFDWFYYYFY" },
    };
    for (const auto& [call, outcomes] : table)
    {
        for (size_t index = 0; index < statuses.size(); ++index)
        {
            CAPTURE(static_cast<int>(call));
            CAPTURE(statusName(statuses[index]));
            CHECK(letters[static_cast<size_t>(policy(call, statuses[index]))] == outcomes[index]);
        }
    }
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
