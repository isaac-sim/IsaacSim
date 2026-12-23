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
 * @brief Tests the channel copies and the current-frame publication of one stream.
 *
 * The stream tests store what OutputStream prepares through usd::ovstage::writeMergedAttributes() into a real stage and
 * read it back as a consumer does.
 */

#include "../../src/OutputStream.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/sensors/outputs/OutputFrames.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>
#include <isaacsim/usd/ovstage/MergedWrites.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{
namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
namespace ovstage = isaacsim::usd::ovstage;
using Kind = array::Dtype::Kind;
using outputs::OutputFieldStatus;
using outputs::OutputFrameStatus;
using outputs::readOutputFrames;
using outputs::details::g_kFrameEndTimeAttribute;
using outputs::details::g_kFrameIdAttribute;
using outputs::details::g_kFrameSchemaVersionAttribute;
using outputs::details::g_kFrameStartTimeAttribute;
using outputs::details::g_kFrameValidAttribute;
using outputs::details::g_kMissingDimension;
using outputs::details::g_kOutputPrefix;
using outputs::details::g_kOutputSchemaVersion;
using outputs::details::g_kShapeSuffix;
using outputs::details::g_kValueSuffix;
using outputs::details::outputAttribute;

constexpr char g_kVar[] = "/Render/Sensor/Scan";

/** A CPU DLPack tensor that owns its data, shape, and strides. */
template <typename T>
struct Tensor
{
    Tensor(std::vector<T> values, std::vector<int64_t> dimensions, DLDataType type, std::vector<int64_t> stride = {})
        : data(std::move(values)), shape(std::move(dimensions)), strides(std::move(stride))
    {
        dl.data = data.data();
        dl.device = { kDLCPU, 0 };
        dl.ndim = static_cast<int32_t>(shape.size());
        dl.dtype = type;
        dl.shape = shape.data();
        dl.strides = strides.empty() ? nullptr : strides.data();
        dl.byte_offset = 0;
    }
    Tensor(const Tensor&) = delete;
    Tensor& operator=(const Tensor&) = delete;

    std::vector<T> data;
    std::vector<int64_t> shape;
    std::vector<int64_t> strides;
    DLTensor dl{};
};

constexpr DLDataType g_kFloat32{ kDLFloat, 32, 1 };
constexpr DLDataType g_kInt32{ kDLInt, 32, 1 };
constexpr DLDataType g_kInt16{ kDLInt, 16, 1 };
constexpr DLDataType g_kUInt8{ kDLUInt, 8, 1 };
constexpr DLDataType g_kUInt16{ kDLUInt, 16, 1 };
constexpr DLDataType g_kUInt32{ kDLUInt, 32, 1 };
constexpr DLDataType g_kUInt64{ kDLUInt, 64, 1 };

/** The USDA of the product /Render/Sensor, with one RenderVar per name and the `sourceName` given for it. */
std::string productStage(const std::vector<std::pair<std::string, std::string>>& vars)
{
    std::string text = "#usda 1.0\ndef Scope \"Render\" {\n    def RenderProduct \"Sensor\" {\n";
    for (const auto& [name, source] : vars)
    {
        text +=
            "        def RenderVar \"" + name + "\" {\n            string sourceName = \"" + source + "\"\n        }\n";
    }
    return text + "    }\n}\n";
}

/** A stage of RenderVars, by default g_kVar of the AOV `Scan`, and the activations that publish to them. */
class Stage
{
public:
    explicit Stage(const std::string& text = productStage({ { "Scan", "Scan" } }))
        : m_id(ovstage::importStageFromString(text))
    {
        REQUIRE(m_id >= 0);
        auto created = ovstage::WorldState::create(m_id);
        REQUIRE(created.hasValue());
        state = std::move(created.getValue());
        ordinal = state->getWriteFloor().getValue();
    }
    ~Stage()
    {
        state.reset();
        ovstage::closeStage(m_id);
    }
    Stage(const Stage&) = delete;
    Stage& operator=(const Stage&) = delete;

    /** Publish ``frame`` through ``stream`` as one activation, and seal it. Returns whether it became current. */
    bool publish(OutputStream& stream, const ProviderFrame& frame)
    {
        std::vector<usd::ovstage::AttributeWrite> writes;
        const bool published = stream.publish(frame, writes);
        _store(writes);
        return published;
    }

    /** Publish each frame through its stream in one activation, and seal it. Returns whether all became current. */
    bool publish(const std::vector<std::pair<OutputStream*, ProviderFrame>>& frames)
    {
        std::vector<usd::ovstage::AttributeWrite> writes;
        bool published = true;
        for (const auto& [stream, frame] : frames)
        {
            published = stream->publish(frame, writes) && published;
        }
        _store(writes);
        return published;
    }

    /** Invalidate ``stream`` as one activation, and seal it. */
    void invalidate(OutputStream& stream)
    {
        std::vector<usd::ovstage::AttributeWrite> writes;
        stream.invalidate(writes);
        _store(writes);
    }

    /** The current value of ``attribute``, or no value if the RenderVar has none. */
    std::optional<array::Array> read(const std::string& attribute) const
    {
        auto read = state->read(interfaces::Query(std::vector<std::string>{ g_kVar }), attribute, ordinal);
        if (!read)
        {
            REQUIRE_MESSAGE(interfaces::details::isAbsent(read.getError()), read.getError().message);
            return std::nullopt;
        }
        return std::get<array::Array>(read.getValue().getStorage());
    }

    /** Write ``values`` to ``attribute`` of the RenderVar as one activation, and seal it. */
    void write(const std::string& attribute, interfaces::Values values)
    {
        ++ordinal;
        auto written =
            state->write(interfaces::Query(std::vector<std::string>{ g_kVar }), attribute, std::move(values), ordinal);
        REQUIRE_MESSAGE(written.hasValue(), written.getError().message);
        REQUIRE(state->advanceWriteFloor(ordinal).hasValue());
    }

    /** Resume ``stream`` from what the stage holds, as the publisher does when it adds a sensor. */
    bool resume(OutputStream& stream) const
    {
        auto resumed = stream.resume(*state, ordinal);
        REQUIRE_MESSAGE(resumed.hasValue(), resumed.getError().message);
        return resumed.getValue();
    }

    /** The current value of ``attribute``, as float64 values. */
    std::vector<double> numbers(const std::string& attribute) const
    {
        const auto values = read(attribute);
        REQUIRE_MESSAGE(values, attribute << " is absent");
        return values->flatten().toDtype(array::Dtype(Kind::eFloat64)).get<std::vector<double>>();
    }

    std::unique_ptr<ovstage::WorldState> state;
    uint64_t ordinal = 0;
    std::set<std::string> written; // every attribute the activations wrote

private:
    void _store(const std::vector<usd::ovstage::AttributeWrite>& writes)
    {
        for (const auto& write : writes)
        {
            written.insert(write.attribute);
        }
        ++ordinal;
        auto written = usd::ovstage::writeMergedAttributes(*state, writes, ordinal);
        REQUIRE_MESSAGE(written.hasValue(), written.getError().message);
        REQUIRE(state->advanceWriteFloor(ordinal).hasValue());
    }

    int64_t m_id;
};

/** The stage's sealed state as IData, for readOutputFrames(): single and multi-attribute reads. */
class StageData final : public interfaces::IData
{
public:
    using interfaces::IData::read;
    using interfaces::IData::write;

    explicit StageData(const Stage& stage) : m_stage(stage)
    {
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> /*time*/) const override
    {
        return m_stage.state->read(paths, attribute, m_stage.ordinal);
    }

    interfaces::Result<void> write(const interfaces::Query& /*paths*/,
                                   std::string_view /*attribute*/,
                                   interfaces::Values /*values*/,
                                   std::optional<interfaces::Timestamp> /*time*/) override
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotSupported, "writes", {} });
    }

    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) const override
    {
        auto read = m_stage.state->readTable(paths, attributes, m_stage.ordinal);
        if (read)
        {
            read.getValue().time = time.value_or(0);
        }
        return read;
    }

private:
    const Stage& m_stage;
};

std::string field(const char* name, const char* suffix)
{
    return outputAttribute("Scan", name, suffix);
}

std::vector<double> missing()
{
    return { static_cast<double>(g_kMissingDimension) };
}

/**
 * The channels of a composite AOV shaped like a point cloud, with ``points`` delivered points and a capacity of four.
 * No provider contract names ``Scan``, so every field is optional.
 */
struct Scan
{
    explicit Scan(int32_t points, bool wideFlags = false)
        : wideFlags(wideFlags),
          counts({ points }, { 1 }, g_kInt32),
          flags({ 0x40, 0x40, 0x40, 0 }, { 4 }, g_kUInt8),
          flags32({ 0x40, 0x40, 0x40, 0 }, { 4 }, g_kUInt32),
          coordinates({ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 }, { 3, 4 }, g_kFloat32),
          frameId({ 40 }, { 1 }, g_kUInt64),
          position({ 0.5f, 1.5f, 2.5f }, { 3 }, g_kFloat32),
          frameOfReference({ 1 }, { 1 }, g_kUInt16),
          narrow({ -3, 4 }, { 2 }, g_kInt16)
    {
    }

    /** Copy every channel, as the publisher does under a mapping. */
    std::vector<ProviderField> channels(bool withCoordinates = true, bool withFrameId = true) const
    {
        std::vector<ProviderField> result{ copyProviderField(counts.dl, "Counts", false),
                                           copyProviderField(wideFlags ? flags32.dl : flags.dl, "Flags", false) };
        if (withCoordinates)
        {
            result.push_back(copyProviderField(coordinates.dl, "Coordinates", false));
        }
        if (withFrameId)
        {
            result.push_back(copyProviderField(frameId.dl, "frameId", true));
        }
        result.push_back(copyProviderField(position.dl, "frameStartPosM", true));
        result.push_back(copyProviderField(frameOfReference.dl, "frameOfReference", true));
        result.push_back(copyProviderField(narrow.dl, "narrow", false));
        return result;
    }

    bool wideFlags; // whether Flags is published as uint32 instead of uint8
    Tensor<int32_t> counts;
    Tensor<uint8_t> flags;
    Tensor<uint32_t> flags32;
    Tensor<float> coordinates;
    Tensor<uint64_t> frameId;
    Tensor<float> position;
    Tensor<uint16_t> frameOfReference;
    Tensor<int16_t> narrow;
};

ProviderFrame frameOf(const std::vector<ProviderField>& channels,
                      interfaces::Timestamp start = 1'000'000'000,
                      interfaces::Timestamp end = 1'100'000'000)
{
    ProviderFrame frame;
    frame.startTime = start;
    frame.endTime = end;
    for (const ProviderField& channel : channels)
    {
        frame.fields.push_back(&channel);
    }
    return frame;
}

} // namespace

TEST_CASE("channels are copied in logical order, with lanes as a trailing dimension and uint16 widened")
{
    // A [2, 3] float32 view of a [3, 2] buffer: strides make it the transpose.
    const Tensor<float> transposed({ 1, 2, 3, 4, 5, 6 }, { 2, 3 }, g_kFloat32, { 1, 2 });
    const ProviderField copied = copyProviderField(transposed.dl, "t", false);
    REQUIRE(copied.values);
    CHECK(copied.shape == std::vector<int64_t>{ 2, 3 });
    CHECK(copied.values->get<std::vector<float>>() == std::vector<float>{ 1, 3, 5, 2, 4, 6 });

    const Tensor<float> vectors({ 1, 2, 3, 4, 5, 6 }, { 2 }, { kDLFloat, 32, 3 });
    const ProviderField lanes = copyProviderField(vectors.dl, "v", false);
    REQUIRE(lanes.values);
    CHECK(lanes.shape == std::vector<int64_t>{ 2, 3 });
    CHECK(lanes.values->get<std::vector<float>>() == std::vector<float>{ 1, 2, 3, 4, 5, 6 });

    const Tensor<uint16_t> wide({ 65535, 7 }, { 2 }, g_kUInt16);
    const ProviderField widened = copyProviderField(wide.dl, "w", true);
    REQUIRE(widened.values);
    CHECK(widened.values->dtype().kind() == Kind::eUInt32);
    CHECK(widened.values->get<std::vector<uint32_t>>() == std::vector<uint32_t>{ 65535, 7 });

    const Tensor<float> none({}, { 0, 3 }, g_kFloat32);
    const ProviderField empty = copyProviderField(none.dl, "e", false);
    REQUIRE(empty.values);
    CHECK(empty.shape == std::vector<int64_t>{ 0, 3 });
    CHECK(empty.values->size() == 0);
    CHECK(empty.values->dtype().kind() == Kind::eFloat32);

    const Tensor<int16_t> narrow({ 1 }, { 1 }, g_kInt16);
    const ProviderField unsupported = copyProviderField(narrow.dl, "n", false);
    CHECK_FALSE(unsupported.values);
    CHECK(unsupported.unsupported.find("element type") != std::string::npos);

    Tensor<float> device({ 1 }, { 1 }, g_kFloat32);
    device.dl.device = { kDLCUDA, 0 };
    const ProviderField gpu = copyProviderField(device.dl, "g", false);
    CHECK_FALSE(gpu.values);
    CHECK(gpu.unsupported.find("CPU") != std::string::npos);

    // A unit dimension may have any stride; one that overflows once counted in scalars is refused, not wrapped.
    for (const int64_t stride : { std::numeric_limits<int64_t>::max() / 2, std::numeric_limits<int64_t>::min() / 2 })
    {
        const Tensor<float> unit({ 1, 2, 3, 4 }, { 1, 1 }, { kDLFloat, 32, 4 }, { stride, 1 });
        const ProviderField huge = copyProviderField(unit.dl, "s", false);
        CHECK_FALSE(huge.values);
        CHECK(huge.unsupported.find("strides overflow") != std::string::npos);
    }
}

TEST_CASE("a strided vector-lane channel is copied in logical order, and invalid or unreadable channels are refused")
{
    // Every other three-lane vector of a buffer of four: a stride of 2 vectors becomes one of 6 scalars.
    const Tensor<float> strided({ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 }, { 2 }, { kDLFloat, 32, 3 }, { 2 });
    const ProviderField lanes = copyProviderField(strided.dl, "v", false);
    REQUIRE_MESSAGE(lanes.values, lanes.unsupported);
    CHECK(lanes.shape == std::vector<int64_t>{ 2, 3 });
    CHECK(lanes.values->get<std::vector<float>>() == std::vector<float>{ 1, 2, 3, 7, 8, 9 });

    // Each refusal leaves the channel without values and says why.
    const auto refused = [](const DLTensor& tensor, const std::string& reason)
    {
        CAPTURE(reason);
        const ProviderField channel = copyProviderField(tensor, "r", false);
        CHECK_FALSE(channel.values);
        CHECK_MESSAGE(channel.unsupported.find(reason) != std::string::npos, channel.unsupported);
    };
    Tensor<float> layout({ 1 }, { 1 }, g_kFloat32);
    layout.dl.ndim = -1;
    refused(layout.dl, "layout is invalid");
    layout.dl.ndim = 1;
    layout.dl.shape = nullptr;
    refused(layout.dl, "layout is invalid");
    layout.dl.shape = layout.shape.data();
    layout.dl.dtype.lanes = 0;
    refused(layout.dl, "layout is invalid");

    const Tensor<float> negative({ 1 }, { 1, -1 }, g_kFloat32);
    refused(negative.dl, "dimensions are negative or overflow");
    const int64_t half = std::numeric_limits<int64_t>::max() / 2 + 1;
    const Tensor<float> overflowing({ 1 }, { half, 2 }, g_kFloat32);
    refused(overflowing.dl, "dimensions are negative or overflow");
    // The elements fit, but not once each counts its four lanes.
    const Tensor<float> manyLanes({ 1 }, { half / 2 }, { kDLFloat, 32, 4 });
    refused(manyLanes.dl, "its dimensions overflow");

    // A channel whose data the array copy refuses, here a non-empty tensor without data.
    Tensor<float> noData({ 1, 2 }, { 2 }, g_kFloat32);
    noData.dl.data = nullptr;
    refused(noData.dl, "it cannot be copied");
}

TEST_CASE("a composite AOV publishes every field, clears omitted ones, and keeps its attributes when invalid")
{
    Stage stage;
    OutputStream stream(g_kVar, "Scan");
    const Scan cloud(3);

    // Frame 0: every field. The int16 field is optional and excluded; uint16 is widened.
    {
        const auto channels = cloud.channels();
        REQUIRE(stage.publish(stream, frameOf(channels)));
    }
    CHECK(stage.numbers(g_kFrameSchemaVersionAttribute) == std::vector<double>{ g_kOutputSchemaVersion });
    CHECK(stage.numbers(g_kFrameValidAttribute) == std::vector<double>{ 1 });
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 0 });
    CHECK(stage.numbers(g_kFrameStartTimeAttribute) == std::vector<double>{ 1'000'000'000 });
    CHECK(stage.numbers(g_kFrameEndTimeAttribute) == std::vector<double>{ 1'100'000'000 });
    CHECK(stage.numbers(field("Counts", g_kValueSuffix)) == std::vector<double>{ 3 });
    CHECK(stage.numbers(field("Counts", g_kShapeSuffix)) == std::vector<double>{ 1 });
    CHECK(stage.numbers(field("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 4 });
    CHECK(stage.numbers(field("Coordinates", g_kValueSuffix)).size() == 12);
    CHECK(stage.read(field("Coordinates", g_kValueSuffix))->dtype().kind() == Kind::eFloat32);
    // A scalar parameter is a native scalar, without a shape; a tuple parameter keeps its dimensions in a shape.
    CHECK(stage.read(field("frameId", g_kValueSuffix))->dtype().kind() == Kind::eUInt64);
    CHECK(stage.numbers(field("frameId", g_kValueSuffix)) == std::vector<double>{ 40 });
    CHECK_FALSE(stage.read(field("frameId", g_kShapeSuffix)));
    CHECK(stage.numbers(field("frameStartPosM", g_kShapeSuffix)) == std::vector<double>{ 3 });
    CHECK(stage.read(field("frameOfReference", g_kValueSuffix))->dtype().kind() == Kind::eUInt32);
    CHECK_FALSE(stage.read(field("narrow", g_kValueSuffix)));

    // Frame 1: Coordinates is omitted, so the tensor is marked missing.
    {
        const auto channels = cloud.channels(false, true);
        REQUIRE(stage.publish(stream, frameOf(channels, 2'000'000'000, 2'000'000'000)));
    }
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 1 });
    CHECK(stage.numbers(g_kFrameEndTimeAttribute) == std::vector<double>{ 2'000'000'000 });
    CHECK(stage.numbers(field("Coordinates", g_kShapeSuffix)) == missing());
    CHECK(stage.numbers(field("Coordinates", g_kValueSuffix)).empty());
    CHECK(stage.numbers(field("frameId", g_kValueSuffix)) == std::vector<double>{ 40 });

    // Frame 2 has two fields named Counts, so it invalidates the stream: tensors are marked missing, attributes stay,
    // and parameters keep their values.
    {
        auto channels = cloud.channels();
        channels.push_back(copyProviderField(cloud.counts.dl, "Counts", true));
        CHECK_FALSE(stage.publish(stream, frameOf(channels, 3'000'000'000, 3'000'000'000)));
    }
    CHECK(stage.numbers(g_kFrameValidAttribute) == std::vector<double>{ 0 });
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 2 });
    CHECK(stage.numbers(g_kFrameEndTimeAttribute) == std::vector<double>{ 2'000'000'000 });
    for (const char* tensor : { "Counts", "Flags", "Coordinates", "frameStartPosM" })
    {
        INFO(tensor);
        CHECK(stage.numbers(field(tensor, g_kShapeSuffix)) == missing());
        CHECK(stage.numbers(field(tensor, g_kValueSuffix)).empty());
    }
    CHECK(stage.numbers(field("frameOfReference", g_kValueSuffix)) == std::vector<double>{ 1 });

    // Frame 3 is valid again and restores every field.
    {
        const auto channels = cloud.channels();
        REQUIRE(stage.publish(stream, frameOf(channels, 4'000'000'000, 4'100'000'000)));
    }
    CHECK(stage.numbers(g_kFrameValidAttribute) == std::vector<double>{ 1 });
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 3 });
    CHECK(stage.numbers(field("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 4 });
    CHECK(stage.numbers(field("frameId", g_kValueSuffix)) == std::vector<double>{ 40 });

    // A valid empty point cloud is distinct from missing data.
    const Tensor<float> noPoints({}, { 3, 0 }, g_kFloat32);
    {
        auto channels = cloud.channels();
        channels[2] = copyProviderField(noPoints.dl, "Coordinates", false);
        REQUIRE(stage.publish(stream, frameOf(channels, 5'000'000'000, 5'000'000'000)));
    }
    CHECK(stage.numbers(field("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 0 });
    CHECK(stage.numbers(field("Coordinates", g_kValueSuffix)).empty());

    // An explicit invalidation, as a reset makes, advances the frame identity.
    stage.invalidate(stream);
    CHECK(stage.numbers(g_kFrameValidAttribute) == std::vector<double>{ 0 });
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 5 });
}

TEST_CASE("a frame that a stream publishes reads back through readOutputFrames with every field in its shape")
{
    Stage stage;
    OutputStream stream(g_kVar, "Scan");
    const Scan cloud(3);
    const StageData data(stage);
    const std::vector<std::string> fields{ "Counts", "Coordinates", "frameId", "frameStartPosM", "Absent" };
    const interfaces::Query renderVar(std::vector<std::string>{ g_kVar });
    {
        const auto channels = cloud.channels();
        REQUIRE(stage.publish(stream, frameOf(channels, 1'000'000'000, 1'100'000'000)));
    }
    auto read = readOutputFrames(data, renderVar, fields);
    REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
    REQUIRE_EQ(read.getValue().frames.size(), 1u);
    const auto& frame = read.getValue().frames.front();
    CHECK_EQ(frame.status, OutputFrameStatus::eValid);
    CHECK_EQ(frame.frameId, std::optional<uint64_t>(0));
    CHECK_EQ(frame.startTime, 1'000'000'000);
    CHECK_EQ(frame.endTime, 1'100'000'000);
    REQUIRE(frame.field("Coordinates"));
    CHECK_EQ(frame.field("Coordinates")->shape(), array::Shape({ 3, 4 }));
    CHECK_EQ(frame.field("Coordinates")->flatten().get<std::vector<float>>(), cloud.coordinates.data);
    REQUIRE(frame.field("Counts"));
    CHECK_EQ(frame.field("Counts")->get<std::vector<int32_t>>(), std::vector<int32_t>{ 3 });
    // A scalar parameter reads as stored; a tuple parameter in its shape.
    REQUIRE(frame.field("frameId"));
    CHECK_EQ(frame.field("frameId")->get<std::vector<uint64_t>>(), std::vector<uint64_t>{ 40 });
    REQUIRE(frame.field("frameStartPosM"));
    CHECK_EQ(frame.field("frameStartPosM")->get<std::vector<float>>(), cloud.position.data);
    CHECK_EQ(frame.fields.back().status, OutputFieldStatus::eNotHeld);

    // The next frame omits Coordinates, which then reads as missing.
    {
        const auto channels = cloud.channels(false, true);
        REQUIRE(stage.publish(stream, frameOf(channels, 2'000'000'000, 2'000'000'000)));
    }
    read = readOutputFrames(data, renderVar, fields);
    REQUIRE(read.hasValue());
    CHECK_EQ(read.getValue().frames.front().frameId, std::optional<uint64_t>(1));
    CHECK_EQ(read.getValue().frames.front().fields[1].status, OutputFieldStatus::eMissing);

    // An invalidated stream reads as an invalid frame that names its publication.
    stage.invalidate(stream);
    read = readOutputFrames(data, renderVar, fields);
    REQUIRE(read.hasValue());
    CHECK_EQ(read.getValue().frames.front().status, OutputFrameStatus::eInvalid);
    CHECK_EQ(read.getValue().frames.front().frameId, std::optional<uint64_t>(2));
}

TEST_CASE("simple outputs of three element types publish in one activation and read together, each by its AOV")
{
    // Three RenderVars of one product, each selecting an AOV of its own element type and shape.
    Stage stage(productStage(
        { { "LdrColor", "LdrColor" }, { "Depth", "DistanceToImagePlaneSD" }, { "Force", "SpecificForce" } }));
    const std::vector<std::string> vars{ "/Render/Sensor/LdrColor", "/Render/Sensor/Depth", "/Render/Sensor/Force" };
    const Tensor<uint8_t> color({ 1, 2, 3, 4, 5, 6, 7, 8 }, { 1, 2, 4 }, g_kUInt8);
    const Tensor<float> depth({ 1.5F, 2.5F }, { 1, 2, 1 }, g_kFloat32);
    const Tensor<float> force({ 0.5F, -0.25F, 9.81F }, { 3 }, g_kFloat32);
    const std::vector<ProviderField> colorField{ copyProviderField(color.dl, "LdrColor", false) };
    const std::vector<ProviderField> depthField{ copyProviderField(depth.dl, "DistanceToImagePlaneSD", false) };
    const std::vector<ProviderField> forceField{ copyProviderField(force.dl, "SpecificForce", false) };
    OutputStream colorStream(vars[0], "LdrColor");
    OutputStream depthStream(vars[1], "DistanceToImagePlaneSD");
    OutputStream forceStream(vars[2], "SpecificForce");
    const StageData data(stage);
    for (int step = 1; step <= 2; ++step)
    {
        INFO("step " << step);
        const interfaces::Timestamp end = step * 1'000'000'000LL;
        std::vector<std::pair<OutputStream*, ProviderFrame>> frames{ { &colorStream, frameOf(colorField, end, end) },
                                                                     { &depthStream, frameOf(depthField, end, end) },
                                                                     { &forceStream, frameOf(forceField, end, end) } };
        for (auto& published : frames)
        {
            published.second.simple = true;
        }
        REQUIRE(stage.publish(frames));
        auto read = readOutputFrames(data, interfaces::Query(vars));
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& current = read.getValue().frames;
        REQUIRE_EQ(current.size(), 3u);
        for (const auto& frame : current)
        {
            INFO(frame.path << " " << frame.error);
            CHECK_EQ(frame.status, OutputFrameStatus::eValid);
            CHECK_EQ(frame.frameId, std::optional<uint64_t>(step - 1));
            CHECK_EQ(frame.endTime, end);
            REQUIRE(frame.field(""));
        }
        const auto* image = current[0].field("");
        CHECK_EQ(image->dtype().kind(), Kind::eUInt8);
        CHECK_EQ(image->shape(), array::Shape({ 1, 2, 4 }));
        CHECK_EQ(image->flatten().get<std::vector<uint8_t>>(), color.data);
        const auto* distance = current[1].field("");
        CHECK_EQ(distance->dtype().kind(), Kind::eFloat32);
        CHECK_EQ(distance->shape(), array::Shape({ 1, 2, 1 }));
        CHECK_EQ(distance->flatten().get<std::vector<float>>(), depth.data);
        const auto* specificForce = current[2].field("");
        CHECK_EQ(specificForce->dtype().kind(), Kind::eFloat32);
        CHECK_EQ(specificForce->shape(), array::Shape({ 3 }));
        CHECK_EQ(specificForce->get<std::vector<float>>(), force.data);
    }
}

TEST_CASE(
    "a frame that changes a field's type, repeats a field, has an unsupported simple-output field, or has a "
    "disordered interval is invalid, and an unsupported composite field is left out")
{
    Stage stage;
    OutputStream stream(g_kVar, "Scan");
    const Scan cloud(3);
    {
        const auto channels = cloud.channels();
        REQUIRE(stage.publish(stream, frameOf(channels)));
    }

    // Flags changes from uint8 to uint32.
    const Scan wider(3, true);
    {
        const auto channels = wider.channels();
        CHECK_FALSE(stage.publish(stream, frameOf(channels)));
    }
    // A tensor and a parameter share a name.
    {
        auto channels = cloud.channels();
        channels.push_back(copyProviderField(cloud.counts.dl, "Counts", true));
        CHECK_FALSE(stage.publish(stream, frameOf(channels)));
    }
    // A composite field of a type native storage cannot hold is left out, and the frame stays valid; the tensor it
    // published before is marked missing.
    {
        auto channels = cloud.channels();
        channels[0] = copyProviderField(cloud.narrow.dl, "Counts", false);
        CHECK(stage.publish(stream, frameOf(channels)));
        CHECK(stage.numbers(field("Counts", g_kShapeSuffix)) == missing());
    }
    // The capture interval ends before it starts.
    {
        const auto channels = cloud.channels();
        CHECK_FALSE(stage.publish(stream, frameOf(channels, 2'000'000'000, 1'000'000'000)));
    }
    CHECK(stage.numbers(g_kFrameValidAttribute) == std::vector<double>{ 0 });
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 4 });
    // The field of a simple output is the whole output, so a type native storage cannot hold makes its frame invalid.
    {
        OutputStream simple("/Render/Sensor/Scan", "SpecificForce");
        const std::vector<ProviderField> channels{ copyProviderField(cloud.narrow.dl, "SpecificForce", false) };
        ProviderFrame frame = frameOf(channels);
        frame.simple = true;
        CHECK_FALSE(stage.publish(simple, frame));
    }
    // Flags kept its stored type, so a frame with uint8 Flags is valid again.
    {
        const auto channels = cloud.channels();
        CHECK(stage.publish(stream, frameOf(channels)));
    }
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 5 });
    // A scalar parameter cannot be marked missing, so a frame that omits one it published before is invalid, and the
    // parameter keeps its attribute.
    {
        const auto channels = cloud.channels(true, false);
        CHECK_FALSE(stage.publish(stream, frameOf(channels)));
    }
    CHECK(stage.numbers(field("frameId", g_kValueSuffix)) == std::vector<double>{ 40 });
}

TEST_CASE("a point cloud publishes every channel at its capacity, with the count beside it")
{
    // Coordinates and Flags hold a capacity of four points, of which Counts says how many are delivered. Readers slice
    // by Counts[0]; the stream publishes every channel as delivered.
    const auto attribute = [](const char* name, const char* suffix)
    { return outputAttribute("PointCloud", name, suffix); };

    SUBCASE("untrimmed")
    {
        Stage stage;
        OutputStream stream(g_kVar, "PointCloud");
        const Scan scan(2);
        const auto channels = scan.channels();
        REQUIRE(stage.publish(stream, frameOf(channels)));
        CHECK(stage.numbers(attribute("Coordinates", g_kValueSuffix)) ==
              std::vector<double>{ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 });
        CHECK(stage.numbers(attribute("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 4 });
        CHECK(stage.numbers(attribute("Flags", g_kValueSuffix)) == std::vector<double>{ 0x40, 0x40, 0x40, 0 });
        CHECK(stage.numbers(attribute("Flags", g_kShapeSuffix)) == std::vector<double>{ 4 });
        CHECK(stage.numbers(attribute("Counts", g_kValueSuffix)) == std::vector<double>{ 2 });

        // A frame that delivers no point keeps the capacity, with a count of zero.
        const Scan none(0);
        const auto empty = none.channels();
        REQUIRE(stage.publish(stream, frameOf(empty)));
        CHECK(stage.numbers(attribute("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 4 });
        CHECK(stage.numbers(attribute("Counts", g_kValueSuffix)) == std::vector<double>{ 0 });
    }
    SUBCASE("a point cloud with no capacity is valid and empty")
    {
        Stage stage;
        OutputStream stream(g_kVar, "PointCloud");
        const Tensor<int32_t> counts({ 0 }, { 1 }, g_kInt32);
        const Tensor<uint8_t> flags({}, { 0 }, g_kUInt8);
        const Tensor<float> coordinates({}, { 3, 0 }, g_kFloat32);
        const std::vector<ProviderField> channels{ copyProviderField(counts.dl, "Counts", false),
                                                   copyProviderField(flags.dl, "Flags", false),
                                                   copyProviderField(coordinates.dl, "Coordinates", false) };
        REQUIRE(stage.publish(stream, frameOf(channels)));
        CHECK(stage.numbers(attribute("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 0 });
        CHECK(stage.numbers(attribute("Flags", g_kShapeSuffix)) == std::vector<double>{ 0 });
        CHECK(stage.numbers(attribute("Counts", g_kValueSuffix)) == std::vector<double>{ 0 });
    }
    SUBCASE("channels without a count, with a count past their capacity, or of different capacities are published")
    {
        // The provider marks whether a frame is valid; the stream does not second-guess its counts.
        const Scan past(5);
        const Tensor<float> intensity({ 1, 2, 3 }, { 3 }, g_kFloat32);
        auto mixed = past.channels();
        mixed.push_back(copyProviderField(intensity.dl, "Intensity", false));
        auto uncounted = past.channels();
        uncounted.erase(uncounted.begin()); // Counts
        for (const auto* channels : { &mixed, &uncounted })
        {
            Stage stage;
            OutputStream stream(g_kVar, "PointCloud");
            REQUIRE(stage.publish(stream, frameOf(*channels)));
            CHECK(stage.numbers(attribute("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 4 });
        }
    }
}

TEST_CASE("point-first channels and a Wpm lidar's point-first coordinates publish as delivered")
{
    const auto attribute = [](const char* name, const char* suffix)
    { return outputAttribute("PointCloud", name, suffix); };
    const Tensor<int32_t> counts({ 2 }, { 1 }, g_kInt32);
    SUBCASE("a Wpm lidar's [capacity, 3] coordinates, beside its tile count")
    {
        // Points (1,2,3), (4,5,6) delivered of four slots, and a Core lidar's point-first ObjectId and HitNormal.
        const Tensor<float> coordinates({ 1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0 }, { 4, 3 }, g_kFloat32);
        const Tensor<uint32_t> objects({ 1, 1, 1, 1, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0 }, { 4, 4 }, g_kUInt32);
        const Tensor<float> normals({ 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0 }, { 4, 3 }, g_kFloat32);
        const Tensor<uint32_t> tiles({ 1 }, { 1 }, g_kUInt32);
        const Tensor<uint64_t> tileCounts({ 2, 0 }, { 2 }, g_kUInt64);
        const std::vector<ProviderField> channels{ copyProviderField(coordinates.dl, "Coordinates", false),
                                                   copyProviderField(objects.dl, "ObjectId", false),
                                                   copyProviderField(normals.dl, "HitNormal", false),
                                                   copyProviderField(tileCounts.dl, "TilePointCounts", false),
                                                   copyProviderField(tiles.dl, "tileCount", true),
                                                   copyProviderField(counts.dl, "Counts", false) };
        Stage stage;
        OutputStream stream(g_kVar, "PointCloud");
        REQUIRE(stage.publish(stream, frameOf(channels)));
        CHECK(stage.numbers(attribute("Coordinates", g_kValueSuffix)) ==
              std::vector<double>{ 1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0 });
        CHECK(stage.numbers(attribute("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 4, 3 });
        CHECK(stage.numbers(attribute("ObjectId", g_kShapeSuffix)) == std::vector<double>{ 4, 4 });
        CHECK(stage.numbers(attribute("HitNormal", g_kShapeSuffix)) == std::vector<double>{ 4, 3 });
        CHECK(stage.numbers(attribute("TilePointCounts", g_kShapeSuffix)) == std::vector<double>{ 2 });
        CHECK(stage.numbers(attribute("tileCount", g_kValueSuffix)) == std::vector<double>{ 1 });
    }
    SUBCASE("a square [3, 3] field keeps its layout with or without the Wpm tile count")
    {
        const Tensor<float> coordinates({ 1, 2, 3, 4, 5, 6, 7, 8, 9 }, { 3, 3 }, g_kFloat32);
        const Tensor<uint32_t> tiles({ 1 }, { 1 }, g_kUInt32);
        for (const bool wpm : { false, true })
        {
            std::vector<ProviderField> channels{ copyProviderField(coordinates.dl, "Coordinates", false),
                                                 copyProviderField(counts.dl, "Counts", false) };
            if (wpm)
            {
                channels.push_back(copyProviderField(tiles.dl, "tileCount", true));
            }
            Stage stage;
            OutputStream stream(g_kVar, "PointCloud");
            REQUIRE(stage.publish(stream, frameOf(channels)));
            CHECK(stage.numbers(attribute("Coordinates", g_kValueSuffix)) ==
                  std::vector<double>{ 1, 2, 3, 4, 5, 6, 7, 8, 9 });
            CHECK(stage.numbers(attribute("Coordinates", g_kShapeSuffix)) == std::vector<double>{ 3, 3 });
        }
    }
}

TEST_CASE("a bounding-box table publishes every row of its capacity, with its valid count")
{
    // id and extent hold a capacity of three rows, of which valid_count says how many OVRTX filled. Readers slice by
    // valid_count; the stream publishes every row as delivered.
    const auto attribute = [](const char* name, const char* suffix)
    { return outputAttribute("SemanticBoundingBox2DTight", name, suffix); };
    const Tensor<uint32_t> id({ 1, 0, 0, 0, 2, 0, 0, 0, 9, 9, 9, 9 }, { 3, 4 }, g_kUInt32);
    const Tensor<uint32_t> semantic({ 5, 0, 0, 0, 6, 0, 0, 0, 9, 9, 9, 9 }, { 3, 4 }, g_kUInt32);
    const Tensor<int32_t> extent({ 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 9 }, { 3, 2, 2 }, g_kInt32);
    const auto channels = [&](const Tensor<uint32_t>& count)
    {
        return std::vector<ProviderField>{
            copyProviderField(id.dl, "id", false),
            copyProviderField(semantic.dl, "semantic_id", false),
            copyProviderField(extent.dl, "extent", false),
            copyProviderField(count.dl, "valid_count", false),
        };
    };

    Stage stage;
    OutputStream stream(g_kVar, "SemanticBoundingBox2DTight");
    for (const uint32_t valid : { 2U, 0U, 4U })
    {
        const Tensor<uint32_t> count({ valid }, { 1 }, g_kUInt32);
        const auto fields = channels(count);
        REQUIRE(stage.publish(stream, frameOf(fields)));
        CHECK(stage.numbers(attribute("id", g_kValueSuffix)) == std::vector<double>{ 1, 0, 0, 0, 2, 0, 0, 0, 9, 9, 9, 9 });
        CHECK(stage.numbers(attribute("id", g_kShapeSuffix)) == std::vector<double>{ 3, 4 });
        CHECK(stage.numbers(attribute("semantic_id", g_kShapeSuffix)) == std::vector<double>{ 3, 4 });
        CHECK(stage.numbers(attribute("extent", g_kShapeSuffix)) == std::vector<double>{ 3, 2, 2 });
        CHECK(stage.numbers(attribute("valid_count", g_kValueSuffix)) ==
              std::vector<double>{ static_cast<double>(valid) });
    }
}

TEST_CASE("a field whose type or form changes is invalid while it differs, and its attributes stay")
{
    Stage stage;
    OutputStream stream(g_kVar, "Scan");
    const Scan cloud(3);
    const Scan wider(3, true);
    {
        const auto channels = cloud.channels();
        REQUIRE(stage.publish(stream, frameOf(channels)));
    }
    // Flags changes from uint8 to uint32: every frame is invalid while it differs, and Flags keeps its uint8 attribute.
    for (int frame = 0; frame < 2; ++frame)
    {
        const auto channels = wider.channels();
        CHECK_FALSE(stage.publish(stream, frameOf(channels)));
    }
    CHECK(stage.read(field("Flags", g_kValueSuffix))->dtype().kind() == Kind::eUInt8);
    CHECK(stage.numbers(field("Flags", g_kShapeSuffix)) == missing());

    // A parameter stored as an array stays one when a frame holds one element.
    const Tensor<float> three({ 1, 2, 3 }, { 3 }, g_kFloat32);
    const Tensor<float> one({ 4 }, { 1 }, g_kFloat32);
    auto withParameter = [&](const DLTensor& parameter)
    {
        auto channels = cloud.channels();
        channels.push_back(copyProviderField(parameter, "returns", true));
        return channels;
    };
    {
        const auto channels = withParameter(three.dl);
        REQUIRE(stage.publish(stream, frameOf(channels)));
    }
    {
        const auto channels = withParameter(one.dl);
        REQUIRE(stage.publish(stream, frameOf(channels)));
    }
    CHECK(stage.numbers(field("returns", g_kValueSuffix)) == std::vector<double>{ 4 });
    CHECK(stage.numbers(field("returns", g_kShapeSuffix)) == std::vector<double>{ 1 });

    // A parameter stored as a scalar that becomes an array is invalid while it is an array.
    OutputStream other(g_kVar, "Other");
    {
        const std::vector<ProviderField> channels{ copyProviderField(one.dl, "returns", true) };
        REQUIRE(stage.publish(other, frameOf(channels)));
    }
    CHECK_FALSE(stage.read(outputAttribute("Other", "returns", g_kShapeSuffix)));
    {
        const std::vector<ProviderField> channels{ copyProviderField(three.dl, "returns", true) };
        CHECK_FALSE(stage.publish(other, frameOf(channels)));
        CHECK_FALSE(stage.publish(other, frameOf(channels)));
    }
    CHECK(stage.numbers(outputAttribute("Other", "returns", g_kValueSuffix)) == std::vector<double>{ 4 });
}

TEST_CASE("a composite output that omits a tensor it published before is valid and marks the tensor missing")
{
    Stage stage;
    const Tensor<double> vector({ 1.0, 2.0, 3.0 }, { 3 }, { kDLFloat, 64, 1 });
    const Tensor<double> quaternion({ 1.0, 0.0, 0.0, 0.0 }, { 4 }, { kDLFloat, 64, 1 });
    std::vector<ProviderField> imu{ copyProviderField(vector.dl, "SpecificForce", false),
                                    copyProviderField(vector.dl, "AngularVelocity", false),
                                    copyProviderField(quaternion.dl, "Orientation", false),
                                    copyProviderField(vector.dl, "CoordinateAcceleration", false) };
    OutputStream stream(g_kVar, "imu");
    REQUIRE(stage.publish(stream, frameOf(imu)));
    imu.pop_back();
    CHECK(stage.publish(stream, frameOf(imu)));
    CHECK(stage.numbers(outputAttribute("imu", "CoordinateAcceleration", g_kShapeSuffix)) == missing());
    CHECK(stage.numbers(outputAttribute("imu", "Orientation", g_kShapeSuffix)) == std::vector<double>{ 4 });

    const Tensor<double> dofs({ 0.1, 0.2 }, { 2 }, { kDLFloat, 64, 1 });
    const std::vector<ProviderField> joints{ copyProviderField(dofs.dl, "Positions", false),
                                             copyProviderField(dofs.dl, "Velocities", false) };
    OutputStream jointStream("/Render/Sensor/Joints", "joint_state");
    ovstage::definePrim(stage.state->getStageId(), "/Render/Sensor/Joints", "RenderVar");
    stage.ordinal = stage.state->getWriteFloor().getValue(); // authoring the prim sealed an ordinal
    CHECK(stage.publish(jointStream, frameOf(joints)));
}

TEST_CASE("two fields that share a name are invalid even when the first one cannot be published")
{
    Stage stage;
    OutputStream stream(g_kVar, "Scan");
    const Scan cloud(3);
    auto channels = cloud.channels();
    // The int16 field cannot be stored, but its name still collides with the parameter of the same name.
    channels.push_back(copyProviderField(cloud.position.dl, "narrow", true));
    CHECK_FALSE(stage.publish(stream, frameOf(channels)));
}

TEST_CASE("a stream marks the arrays of an earlier run that it does not store missing, and keeps its scalars")
{
    Stage stage;
    const Scan cloud(3);
    {
        OutputStream earlier(g_kVar, "Scan");
        const auto channels = cloud.channels();
        REQUIRE(stage.publish(earlier, frameOf(channels)));
    }
    const auto left = stage.state->listAttributes(g_kVar, g_kOutputPrefix, stage.ordinal);
    REQUIRE(left.hasValue());

    // A later stream of another AOV on the same RenderVar: its first frame is valid and removes nothing.
    OutputStream later(g_kVar, "SpecificForce");
    CHECK(stage.resume(later));
    const Tensor<double> force({ 0.5, -0.25, 9.81 }, { 3 }, { kDLFloat, 64, 1 });
    const std::vector<ProviderField> channels{ copyProviderField(force.dl, "SpecificForce", false) };
    ProviderFrame frame = frameOf(channels);
    frame.simple = true;
    REQUIRE(stage.publish(later, frame));
    CHECK(stage.numbers("sensor:output:SpecificForce:value") == std::vector<double>{ 0.5, -0.25, 9.81 });
    CHECK(stage.state->listAttributes(g_kVar, g_kOutputPrefix, stage.ordinal).getValue().size() ==
          left.getValue().size() + 2);
    // The earlier arrays read as missing; the earlier scalar parameters keep their values.
    CHECK(stage.numbers(field("Coordinates", g_kShapeSuffix)) == missing());
    CHECK(stage.numbers(field("Coordinates", g_kValueSuffix)).empty());
    CHECK(stage.numbers(field("frameStartPosM", g_kShapeSuffix)) == missing());
    CHECK(stage.numbers(field("frameId", g_kValueSuffix)) == std::vector<double>{ 40 });
}

TEST_CASE("a stream stores over the attributes of an earlier run that have its layout, and is invalid otherwise")
{
    Stage stage;
    const Tensor<double> force({ 0.5, -0.25, 9.81 }, { 3 }, { kDLFloat, 64, 1 });
    const std::vector<ProviderField> channels{ copyProviderField(force.dl, "SpecificForce", false) };
    ProviderFrame frame = frameOf(channels);
    frame.simple = true;
    {
        OutputStream earlier(g_kVar, "SpecificForce");
        REQUIRE(stage.publish(earlier, frame));
    }

    // The same AOV with the same layout: the first frame is valid and stores over the earlier attributes.
    {
        OutputStream later(g_kVar, "SpecificForce");
        CHECK(stage.resume(later));
        REQUIRE(stage.publish(later, frame));
        CHECK(stage.numbers("sensor:output:SpecificForce:value") == std::vector<double>{ 0.5, -0.25, 9.81 });
    }

    // A stored type that differs: every frame is invalid, because the stage keeps the stored type until it is reset.
    const Tensor<float> narrow({ 0.5f, -0.25f, 9.81f }, { 3 }, g_kFloat32);
    const std::vector<ProviderField> narrowChannels{ copyProviderField(narrow.dl, "SpecificForce", false) };
    ProviderFrame narrowFrame = frameOf(narrowChannels);
    narrowFrame.simple = true;
    OutputStream retyped(g_kVar, "SpecificForce");
    CHECK(stage.resume(retyped));
    CHECK_FALSE(stage.publish(retyped, narrowFrame));
    CHECK_FALSE(stage.publish(retyped, narrowFrame));
    CHECK(stage.read("sensor:output:SpecificForce:value")->dtype().kind() == Kind::eFloat64);
    CHECK(stage.numbers("sensor:output:SpecificForce:shape") == missing());

    // An earlier attribute that holds no numbers has an unknown type, and is not stored over.
    Stage text;
    text.write(outputAttribute("SpecificForce", "", g_kValueSuffix),
               interfaces::Values(interfaces::Values::StringList{ "unknown" }));
    OutputStream unknown(g_kVar, "SpecificForce");
    CHECK_FALSE(text.resume(unknown));
    CHECK_FALSE(text.publish(unknown, frame));
    CHECK_FALSE(text.publish(unknown, frame));
}

TEST_CASE("a simple output omits the field component, and a stream resumes its frame identity")
{
    Stage stage;
    // A RenderVar that holds no frame has no earlier frame to resume; one whose frameId is 41 continues at 42.
    OutputStream fresh(g_kVar, "SpecificForce");
    CHECK_FALSE(stage.resume(fresh));
    stage.write(g_kFrameIdAttribute, interfaces::Values(array::Array(std::vector<uint64_t>{ 41 })));
    OutputStream stream(g_kVar, "SpecificForce");
    CHECK(stage.resume(stream));
    const Tensor<double> force({ 0.5, -0.25, 9.81 }, { 3 }, { kDLFloat, 64, 1 });
    const std::vector<ProviderField> channels{ copyProviderField(force.dl, "SpecificForce", false) };
    ProviderFrame frame = frameOf(channels);
    frame.simple = true;
    REQUIRE(stage.publish(stream, frame));
    CHECK(stage.numbers(g_kFrameIdAttribute) == std::vector<double>{ 42 });
    CHECK(stage.numbers("sensor:output:SpecificForce:value") == std::vector<double>{ 0.5, -0.25, 9.81 });
    CHECK(stage.numbers("sensor:output:SpecificForce:shape") == std::vector<double>{ 3 });
}

TEST_CASE("every attribute a stream writes is a name renderers do not take for scene input")
{
    // A renderer redraws for each scene input that changes, so an output under any other name would count as a scene
    // edit at every frame.
    Stage stage;
    const Scan cloud(3);
    {
        OutputStream earlier(g_kVar, "Scan");
        const auto channels = cloud.channels();
        REQUIRE(stage.publish(earlier, frameOf(channels)));
        const auto omitted = cloud.channels(false, true);
        REQUIRE(stage.publish(earlier, frameOf(omitted)));
    }

    // A later stream of a simple output settles the earlier run's attributes, publishes, refuses a frame and is
    // invalidated.
    OutputStream later(g_kVar, "SpecificForce");
    CHECK(stage.resume(later));
    const Tensor<double> force({ 0.5, -0.25, 9.81 }, { 3 }, { kDLFloat, 64, 1 });
    const std::vector<ProviderField> channels{ copyProviderField(force.dl, "SpecificForce", false) };
    ProviderFrame frame = frameOf(channels);
    frame.simple = true;
    REQUIRE(stage.publish(later, frame));
    ProviderFrame disordered = frameOf(channels, 2'000'000'000, 1'000'000'000);
    disordered.simple = true;
    CHECK_FALSE(stage.publish(later, disordered));
    stage.invalidate(later);

    // Every kind of name was written: the frame attributes, and value and shape attributes of both AOVs.
    for (const std::string& attribute :
         { std::string(g_kFrameSchemaVersionAttribute), std::string(g_kFrameValidAttribute),
           std::string(g_kFrameIdAttribute), std::string(g_kFrameStartTimeAttribute),
           std::string(g_kFrameEndTimeAttribute), outputAttribute("SpecificForce", "", g_kValueSuffix),
           field("Coordinates", g_kShapeSuffix) })
    {
        CHECK(stage.written.count(attribute) == 1);
    }
    for (const std::string& name : stage.written)
    {
        INFO(name);
        CHECK(common::ovstage::isNonSceneStoredName(name));
    }
}


namespace
{

/** The fields of one RenderVar's frame, with values that differ for each RenderVar and each frame. */
struct Distinct
{
    Distinct(int var, int frame, int64_t points)
        : counts({ 100 * frame + var }, { 1 }, g_kInt32),
          values(sequence(3, 1000.0f * static_cast<float>(frame) + 10.0f * static_cast<float>(var)), { 3 }, g_kFloat32),
          coordinates(sequence(static_cast<size_t>(3 * points),
                               1000.0f * static_cast<float>(frame) + 100.0f * static_cast<float>(var)),
                      { 3, points },
                      g_kFloat32)
    {
    }

    std::vector<ProviderField> channels() const
    {
        return { copyProviderField(counts.dl, "Counts", false), copyProviderField(values.dl, "Values", false),
                 copyProviderField(coordinates.dl, "Coordinates", false) };
    }

    /** The values of ``tensor`` as float64, as a reader gets them. */
    template <typename T>
    static std::vector<double> numbers(const Tensor<T>& tensor)
    {
        return std::vector<double>(tensor.data.begin(), tensor.data.end());
    }

    static std::vector<float> sequence(size_t count, float first)
    {
        std::vector<float> result(count);
        for (size_t index = 0; index < count; ++index)
        {
            result[index] = first + static_cast<float>(index);
        }
        return result;
    }

    Tensor<int32_t> counts;
    Tensor<float> values;
    Tensor<float> coordinates;
};

} // namespace

TEST_CASE("writes of one attribute merge across RenderVars with the same row layout, and stay separate otherwise")
{
    // The stored values are the same whatever rows the write merges.
    size_t maxMergedRowBytes = usd::ovstage::g_kDefaultMaxMergedRowBytes;
    SUBCASE("default limit")
    {
        maxMergedRowBytes = usd::ovstage::g_kDefaultMaxMergedRowBytes;
    }
    SUBCASE("nothing merged")
    {
        maxMergedRowBytes = 0;
    }
    SUBCASE("rows of up to 16 bytes merged")
    {
        maxMergedRowBytes = 16;
    }
    SUBCASE("every row merged")
    {
        maxMergedRowBytes = std::numeric_limits<size_t>::max();
    }
    Stage stage;
    // Four RenderVars: the first two have point clouds of the same size, the third a larger one, and the fourth a
    // smaller one, so some rows of each attribute share a layout and others do not.
    const std::vector<std::string> paths{ g_kVar, "/Render/Sensor/B", "/Render/Sensor/C", "/Render/Sensor/D" };
    const std::vector<int64_t> points{ 4, 4, 7, 2 };
    for (size_t var = 1; var < paths.size(); ++var)
    {
        ovstage::definePrim(stage.state->getStageId(), paths[var], "RenderVar");
    }
    stage.ordinal = stage.state->getWriteFloor().getValue(); // authoring the prims sealed ordinals
    std::vector<OutputStream> streams;
    for (const std::string& path : paths)
    {
        streams.emplace_back(path, "Scan");
    }
    const auto store = [&](const std::vector<usd::ovstage::AttributeWrite>& writes)
    {
        ++stage.ordinal;
        auto written = usd::ovstage::writeMergedAttributes(*stage.state, writes, stage.ordinal, maxMergedRowBytes);
        REQUIRE_MESSAGE(written.hasValue(), written.getError().message);
        REQUIRE(stage.state->advanceWriteFloor(stage.ordinal).hasValue());
    };
    const auto read = [&](const std::string& path, const std::string& attribute)
    {
        auto values = stage.state->read(interfaces::Query(std::vector<std::string>{ path }), attribute, stage.ordinal);
        REQUIRE_MESSAGE(values.hasValue(), path << " " << attribute << ": " << values.getError().message);
        return std::get<array::Array>(values.getValue().getStorage())
            .flatten()
            .toDtype(array::Dtype(Kind::eFloat64))
            .get<std::vector<double>>();
    };
    // The end of frame ``frame`` of the RenderVar ``var``, distinct for each RenderVar.
    const auto endOf = [](int64_t frame, size_t var)
    { return frame * 1'000'000'000 + 100'000'000 * static_cast<interfaces::Timestamp>(var); };
    // Every field of the RenderVar ``var`` holds the values of ``fields``.
    const auto checkPublished = [&](size_t var, const Distinct& fields, interfaces::Timestamp endTime)
    {
        INFO(paths[var]);
        CHECK(read(paths[var], g_kFrameValidAttribute) == std::vector<double>{ 1 });
        CHECK(read(paths[var], g_kFrameEndTimeAttribute) == std::vector<double>{ static_cast<double>(endTime) });
        CHECK(read(paths[var], field("Counts", g_kValueSuffix)) == Distinct::numbers(fields.counts));
        CHECK(read(paths[var], field("Counts", g_kShapeSuffix)) == std::vector<double>{ 1 });
        CHECK(read(paths[var], field("Values", g_kValueSuffix)) == Distinct::numbers(fields.values));
        CHECK(read(paths[var], field("Values", g_kShapeSuffix)) == std::vector<double>{ 3 });
        CHECK(read(paths[var], field("Coordinates", g_kValueSuffix)) == Distinct::numbers(fields.coordinates));
        CHECK(read(paths[var], field("Coordinates", g_kShapeSuffix)) ==
              std::vector<double>{ 3, static_cast<double>(points[var]) });
    };

    // Frame 0: every RenderVar publishes its own values in one activation.
    std::vector<std::unique_ptr<Distinct>> first;
    std::vector<std::vector<ProviderField>> firstChannels;
    std::vector<usd::ovstage::AttributeWrite> writes;
    for (size_t var = 0; var < paths.size(); ++var)
    {
        first.push_back(std::make_unique<Distinct>(static_cast<int>(var), 0, points[var]));
        firstChannels.push_back(first.back()->channels());
    }
    for (size_t var = 0; var < paths.size(); ++var)
    {
        REQUIRE(streams[var].publish(frameOf(firstChannels[var], 1'000'000'000, endOf(1, var)), writes));
    }
    store(writes);
    for (size_t var = 0; var < paths.size(); ++var)
    {
        checkPublished(var, *first[var], endOf(1, var));
        CHECK(read(paths[var], g_kFrameIdAttribute) == std::vector<double>{ 0 });
    }

    // Frame 1: the first and third RenderVars are invalidated, so their empty rows merge, between the new values of
    // the other two.
    std::vector<std::unique_ptr<Distinct>> second;
    std::vector<std::vector<ProviderField>> secondChannels;
    for (size_t var = 0; var < paths.size(); ++var)
    {
        second.push_back(std::make_unique<Distinct>(static_cast<int>(var), 1, points[var]));
        secondChannels.push_back(second.back()->channels());
    }
    writes.clear();
    for (size_t var = 0; var < paths.size(); ++var)
    {
        if (var % 2 == 0)
        {
            streams[var].invalidate(writes);
        }
        else
        {
            REQUIRE(streams[var].publish(frameOf(secondChannels[var], 2'000'000'000, endOf(2, var)), writes));
        }
    }
    store(writes);
    for (size_t var = 0; var < paths.size(); ++var)
    {
        INFO(paths[var]);
        CHECK(read(paths[var], g_kFrameIdAttribute) == std::vector<double>{ 1 });
        if (var % 2 == 1)
        {
            checkPublished(var, *second[var], endOf(2, var));
            continue;
        }
        CHECK(read(paths[var], g_kFrameValidAttribute) == std::vector<double>{ 0 });
        for (const char* name : { "Counts", "Values", "Coordinates" })
        {
            CHECK(read(paths[var], field(name, g_kValueSuffix)).empty());
            CHECK(read(paths[var], field(name, g_kShapeSuffix)) == missing());
        }
    }
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
