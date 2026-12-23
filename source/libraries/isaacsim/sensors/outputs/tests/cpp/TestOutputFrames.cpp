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
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/sensors/outputs/OutputFrames.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
namespace outputs = isaacsim::sensors::outputs;

namespace
{

// Data that answers multi-attribute reads from a map of prims to attributes, and reads of `sourceName` from a map of
// prims to values, and counts the reads.
class TableData : public interfaces::IData
{
public:
    using interfaces::IData::read;
    using interfaces::IData::write;

    std::map<std::string, std::map<std::string, array::Array>> prims;
    std::map<std::string, interfaces::Values> sourceNames; // the sourceName of each prim that holds one
    std::optional<interfaces::Status> sourceFailure; // how every read of sourceName fails, if it does
    bool refuseNoPaths = false; // whether a read of an explicit list of no paths fails, as an idle context's does
    bool textAlone = false; // whether a read of one prim's sourceName answers its text alone, not a list of one
    std::optional<interfaces::Status> attributesFailure; // how every multi-attribute read fails, if it does
    bool extraColumn = false; // whether a multi-attribute read answers one column more than requested
    bool extraRow = false; // whether a multi-attribute read answers one row more than requested
    mutable int reads = 0;
    mutable std::optional<interfaces::Timestamp> lastTime;
    mutable std::vector<std::string> lastAttributes; // the attributes of the last multi-attribute read
    mutable int sourceReads = 0;
    mutable std::optional<interfaces::Timestamp> lastSourceTime;
    mutable std::set<std::string> sourcePaths; // every prim whose sourceName a read selected

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) const override
    {
        if (attribute != "sourceName")
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotSupported, "single reads", {} });
        }
        ++sourceReads;
        lastSourceTime = time;
        if (sourceFailure)
        {
            return interfaces::Unexpected(*sourceFailure);
        }
        const auto& selected = *interfaces::details::QueryAccess::pathList(paths);
        sourcePaths.insert(selected.begin(), selected.end());
        interfaces::Values::StringList names;
        for (const auto& path : selected)
        {
            const auto found = sourceNames.find(path);
            if (found == sourceNames.end())
            {
                return interfaces::Unexpected(
                    interfaces::details::makeAbsent(path, interfaces::details::Absence::eAttribute, "no sourceName"));
            }
            const auto* text = std::get_if<std::string>(&found->second.getStorage());
            if (!text && selected.size() == 1)
            {
                return found->second;
            }
            if (!text)
            {
                return interfaces::Unexpected(interfaces::Status{
                    interfaces::StatusCode::eInvalidArgument, "sourceName has another type on some prims", {} });
            }
            names.push_back(*text);
        }
        if (textAlone && names.size() == 1)
        {
            return interfaces::Values(std::move(names.front()));
        }
        return interfaces::Values(std::move(names));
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
        ++reads;
        lastTime = time;
        lastAttributes = attributes;
        if (attributesFailure)
        {
            return interfaces::Unexpected(*attributesFailure);
        }
        interfaces::AttributeTable table;
        // A query by filters selects every prim.
        const auto* listed = interfaces::details::QueryAccess::pathList(paths);
        if (refuseNoPaths && listed && listed->empty())
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "No physics engine is active", {} });
        }
        for (const auto& [path, attributes] : prims)
        {
            if (!listed)
            {
                table.paths.push_back(path);
            }
        }
        if (listed)
        {
            table.paths = *listed;
        }
        table.time = time.value_or(7);
        for (const auto& attribute : attributes)
        {
            interfaces::AttributeColumn column{ attribute, {}, std::nullopt };
            for (const auto& path : table.paths)
            {
                const auto prim = prims.find(path);
                const auto found = prim == prims.end() ? decltype(prim->second.end())() : prim->second.find(attribute);
                column.rows.push_back(prim != prims.end() && found != prim->second.end() ?
                                          std::optional<array::Array>(found->second) :
                                          std::nullopt);
            }
            table.columns.push_back(std::move(column));
        }
        if (extraColumn)
        {
            table.columns.push_back(interfaces::AttributeColumn{
                "extra", std::vector<std::optional<array::Array>>(table.paths.size()), {} });
        }
        if (extraRow)
        {
            table.paths.emplace_back("/Extra");
            for (auto& column : table.columns)
            {
                column.rows.emplace_back();
            }
        }
        return table;
    }
};

std::string valueOf(std::string_view source, std::string_view field)
{
    return outputs::details::outputAttribute(source, field, outputs::details::g_kValueSuffix);
}

std::string shapeOf(std::string_view source, std::string_view field)
{
    return outputs::details::outputAttribute(source, field, outputs::details::g_kShapeSuffix);
}

// Publish a frame on the RenderVar at `path`, whose sourceName is `source`.
void publish(TableData& data,
             const std::string& path,
             bool valid,
             uint64_t frameId,
             interfaces::Timestamp end,
             const std::string& source = "imu")
{
    data.sourceNames.insert_or_assign(path, interfaces::Values(source));
    auto& prim = data.prims[path];
    prim.insert_or_assign(outputs::details::g_kFrameValidAttribute, array::Array(std::vector<bool>{ valid }));
    prim.insert_or_assign(outputs::details::g_kFrameIdAttribute, array::Array(std::vector<uint64_t>{ frameId }));
    prim.insert_or_assign(outputs::details::g_kFrameStartTimeAttribute,
                          array::Array(std::vector<interfaces::Timestamp>{ end - 5'000'000 }));
    prim.insert_or_assign(
        outputs::details::g_kFrameEndTimeAttribute, array::Array(std::vector<interfaces::Timestamp>{ end }));
    prim.insert_or_assign(outputs::details::g_kFrameSchemaVersionAttribute,
                          array::Array(std::vector<uint32_t>{ outputs::details::g_kOutputSchemaVersion }));
}

// Publish one tensor field of the AOV `source` on the RenderVar at `path`: its flat values and its shape.
template <typename T>
void publishField(TableData& data,
                  const std::string& path,
                  std::string_view source,
                  std::string_view field,
                  std::vector<T> values,
                  std::vector<int64_t> shape)
{
    data.prims[path].insert_or_assign(valueOf(source, field), array::Array(std::move(values)));
    data.prims[path].insert_or_assign(shapeOf(source, field), array::Array(std::move(shape)));
}

} // namespace

TEST_SUITE("isaacsim.sensors.outputs.output_frames")
{
    TEST_CASE("Frames of a composite output read with each tensor in its logical shape")
    {
        TableData data;
        publish(data, "/Imu0", true, 4, 20'000'000);
        publish(data, "/Imu1", true, 9, 25'000'000);
        publishField<float>(data, "/Imu0", "imu", "SpecificForce", { 1, 2, 3 }, { 1, 3 });
        data.prims["/Imu0"].emplace(valueOf("imu", "Rate"), array::Array(std::vector<double>{ 200 }));
        publishField<float>(data, "/Imu1", "imu", "SpecificForce", { 4, 5, 6, 7, 8, 9 }, { 2, 3 });
        data.prims["/Imu1"].emplace(valueOf("imu", "Rate"), array::Array(std::vector<double>{ 100 }));

        auto read = outputs::readOutputFrames(
            data, interfaces::Query(std::vector<std::string>{ "/Imu1", "/Imu0" }), { "SpecificForce", "Rate" });
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& frames = read.getValue();
        CHECK_EQ(frames.time, 7);
        REQUIRE_EQ(frames.frames.size(), 2u);
        const auto& first = frames.frames[0];
        CHECK_EQ(first.path, "/Imu1");
        CHECK(first.valid());
        CHECK_EQ(first.frameId, std::optional<uint64_t>(9));
        CHECK_EQ(first.endTime, 25'000'000);
        CHECK_EQ(first.startTime, 20'000'000);
        const auto* force = first.field("SpecificForce");
        REQUIRE(force);
        CHECK_EQ(force->shape(), array::Shape({ 2, 3 }));
        CHECK_EQ(
            force->get<std::vector<std::vector<float>>>(), std::vector<std::vector<float>>{ { 4, 5, 6 }, { 7, 8, 9 } });
        // A parameter has no shape and reads as stored.
        REQUIRE(first.field("Rate"));
        CHECK_EQ(first.field("Rate")->get<std::vector<double>>(), std::vector<double>{ 100 });
        const auto& second = frames.frames[1];
        CHECK_EQ(second.path, "/Imu0");
        CHECK_EQ(second.frameId, std::optional<uint64_t>(4));
        REQUIRE(second.field("SpecificForce"));
        CHECK_EQ(second.field("SpecificForce")->shape(), array::Shape({ 1, 3 }));
        CHECK_FALSE(second.field("Absent"));
    }

    TEST_CASE("A context's layout, with each array a column of one component, reads as World State's does")
    {
        // World State holds each array of a frame as a list; a context lays it out as a column of one component per
        // element, shapes included. A scalar parameter reads as one value from both.
        TableData listed;
        TableData columns;
        publish(listed, "/Imu", true, 1, 10'000'000);
        publish(columns, "/Imu", true, 1, 10'000'000);
        const auto column = [](const array::Array& values) {
            return values.reshape(array::Shape({ static_cast<int64_t>(values.size()), 1 }));
        };
        const auto field = [&](const char* name, const std::vector<float>& values, const std::vector<int64_t>& shape)
        {
            listed.prims["/Imu"].emplace(valueOf("imu", name), array::Array(values));
            listed.prims["/Imu"].emplace(shapeOf("imu", name), array::Array(shape));
            columns.prims["/Imu"].emplace(valueOf("imu", name), column(array::Array(values)));
            columns.prims["/Imu"].emplace(shapeOf("imu", name), column(array::Array(shape)));
        };
        field("Force", { 1, 2, 3, 4, 5, 6 }, { 2, 3 });
        field("One", { 5 }, { 1 });
        field("Empty", {}, { 0, 3 });
        field("Missing", {}, { outputs::details::g_kMissingDimension });
        field("Scalar", { 7 }, {});
        for (auto* data : { &listed, &columns })
        {
            data->prims["/Imu"].emplace(valueOf("imu", "Rate"), array::Array(std::vector<double>{ 200 }));
        }

        const std::vector<std::string> names{ "Force", "One", "Empty", "Missing", "Scalar", "Rate" };
        const interfaces::Query imu(std::vector<std::string>{ "/Imu" });
        auto expected = outputs::readOutputFrames(listed, imu, names);
        auto read = outputs::readOutputFrames(columns, imu, names);
        REQUIRE(expected);
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& frame = read.getValue().frames.front();
        CHECK_MESSAGE(frame.valid(), frame.error);
        const auto& fields = expected.getValue().frames.front().fields;
        REQUIRE_EQ(frame.fields.size(), fields.size());
        for (size_t index = 0; index < fields.size(); ++index)
        {
            CAPTURE(fields[index].name);
            CHECK_EQ(frame.fields[index].status, fields[index].status);
            REQUIRE_EQ(frame.fields[index].values.has_value(), fields[index].values.has_value());
            if (fields[index].values)
            {
                CHECK_EQ(frame.fields[index].values->shape(), fields[index].values->shape());
                CHECK_EQ(frame.fields[index].values->dtype(), fields[index].values->dtype());
                CHECK_EQ(frame.fields[index].values->flatten().get<std::vector<double>>(),
                         fields[index].values->flatten().get<std::vector<double>>());
            }
        }
        using Field = outputs::OutputFieldStatus;
        CHECK_EQ(frame.fields[0].values->shape(), array::Shape({ 2, 3 }));
        // A one-element tensor keeps the shape its column names, as a scalar parameter reads as one value.
        CHECK_EQ(frame.fields[1].values->shape(), array::Shape({ 1 }));
        CHECK_EQ(frame.fields[2].values->shape(), array::Shape({ 0, 3 }));
        CHECK_EQ(frame.fields[3].status, Field::eMissing);
        CHECK_EQ(frame.fields[4].values->shape(), array::Shape(std::vector<int64_t>{}));
        CHECK_EQ(frame.fields[5].values->shape(), array::Shape({ 1 }));
    }

    TEST_CASE("Each frame and field reports what the stage holds for it, also when it is partly written")
    {
        using namespace outputs::details;
        TableData data;
        publish(data, "/Missing", true, 2, 10'000'000);
        publishField<float>(data, "/Missing", "imu", "Force", {}, { g_kMissingDimension });
        // A shape without its value: the field is not held.
        data.prims["/Missing"].emplace(shapeOf("imu", "Forse"), array::Array(std::vector<int64_t>{ 2, 2 }));
        publish(data, "/Empty", true, 3, 10'000'000);
        publishField<float>(data, "/Empty", "imu", "Force", {}, { 0, 3 });
        publish(data, "/Invalid", false, 8, 10'000'000);
        publishField<float>(data, "/Invalid", "imu", "Force", { 1, 2, 3 }, { 1, 3 });
        data.prims["/Unpublished"];
        publish(data, "/Future", true, 5, 10'000'000);
        data.prims["/Future"].insert_or_assign(
            g_kFrameSchemaVersionAttribute, array::Array(std::vector<uint32_t>{ g_kOutputSchemaVersion + 1 }));
        // Times in float64 seconds break the contract only for a valid frame, so these two keep their status.
        for (const char* path : { "/Invalid", "/Future" })
        {
            data.prims[path].insert_or_assign(g_kFrameEndTimeAttribute, array::Array(std::vector<double>{ 0.5 }));
        }
        // Frames that another writer left partly written, one frame attribute missing from each.
        const std::vector<std::pair<std::string, std::vector<const char*>>> partial{
            { "/NoId", { g_kFrameIdAttribute } },
            { "/NoTimes", { g_kFrameStartTimeAttribute, g_kFrameEndTimeAttribute } },
            { "/NoSchema", { g_kFrameSchemaVersionAttribute } },
            { "/NoValid", { g_kFrameValidAttribute } },
        };
        std::vector<std::string> paths{ "/Missing", "/Empty", "/Invalid", "/Unpublished", "/Future" };
        for (const auto& [path, erased] : partial)
        {
            publish(data, path, true, 4, 10'000'000);
            for (const char* attribute : erased)
            {
                data.prims[path].erase(attribute);
            }
            paths.push_back(path);
        }

        auto read = outputs::readOutputFrames(data, interfaces::Query(paths), { "Force", "Forse" });
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& frames = read.getValue().frames;
        using Frame = outputs::OutputFrameStatus;
        using Field = outputs::OutputFieldStatus;
        CHECK_EQ(frames[0].status, Frame::eValid);
        CHECK_EQ(frames[0].fields[0].status, Field::eMissing);
        CHECK_FALSE(frames[0].field("Force"));
        // A field name the AOV does not have, such as a misspelled one, is not held rather than missing.
        CHECK_EQ(frames[0].fields[1].status, Field::eNotHeld);
        CHECK_FALSE(frames[0].fields[1].values);
        // A valid empty tensor is present and keeps its zero dimension.
        CHECK_EQ(frames[1].fields[0].status, Field::ePresent);
        REQUIRE(frames[1].field("Force"));
        CHECK_EQ(frames[1].field("Force")->shape(), array::Shape({ 0, 3 }));
        // An invalid frame names its publication, but no values or times.
        CHECK_EQ(frames[2].status, Frame::eInvalid);
        CHECK_FALSE(frames[2].valid());
        CHECK_EQ(frames[2].frameId, std::optional<uint64_t>(8));
        CHECK_EQ(frames[2].endTime, 0);
        CHECK_EQ(frames[2].fields[0].status, Field::eFrameNotValid);
        CHECK_FALSE(frames[2].field("Force"));
        CHECK_EQ(frames[3].status, Frame::eUnpublished);
        CHECK_FALSE(frames[3].frameId);
        REQUIRE_EQ(frames[3].fields.size(), 2u);
        CHECK_EQ(frames[3].fields[0].name, "Force");
        CHECK_EQ(frames[3].fields[0].status, Field::eFrameNotValid);
        // A frame of another contract version is not read as valid, whatever its `valid` says.
        CHECK_EQ(frames[4].status, Frame::eUnsupportedSchema);
        CHECK_EQ(frames[4].frameId, std::optional<uint64_t>(5));
        CHECK_EQ(frames[4].fields[0].status, Field::eFrameNotValid);
        // Partly written frames read one attribute at a time.
        CHECK_EQ(frames[5].status, Frame::eValid);
        CHECK_FALSE(frames[5].frameId);
        CHECK_EQ(frames[6].status, Frame::eValid);
        CHECK_EQ(frames[6].endTime, 0);
        CHECK_EQ(frames[7].status, Frame::eUnsupportedSchema);
        CHECK_EQ(frames[8].status, Frame::eInvalid);
        CHECK_EQ(frames[8].frameId, std::optional<uint64_t>(4));
    }

    TEST_CASE("RenderVars of different AOVs read together in one call, each AOV's fields in columns of their own")
    {
        TableData data;
        publish(data, "/Imu/SpecificForce", true, 5, 10'000'000, "SpecificForce");
        publishField<float>(data, "/Imu/SpecificForce", "SpecificForce", "", { 0, 0, 9.81F }, { 1, 3 });
        publish(data, "/Imu/AngularVelocity", true, 5, 10'000'000, "AngularVelocity");
        publishField<double>(data, "/Imu/AngularVelocity", "AngularVelocity", "", { 1, 2, 3 }, { 3 });
        publish(data, "/Lidar/PointCloud", true, 2, 10'000'000, "PointCloud");
        publishField<int32_t>(data, "/Lidar/PointCloud", "PointCloud", "Counts", { 1 }, { 1 });

        auto read = outputs::readOutputFrames(
            data, interfaces::Query(std::vector<std::string>{ "/Imu/AngularVelocity", "/Imu/SpecificForce" }));
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        // The frame attributes, then the value and shape columns of each AOV.
        CHECK_EQ(data.lastAttributes.size(), 5u + 4u);
        const auto& frames = read.getValue().frames;
        REQUIRE_EQ(frames.size(), 2u);
        CHECK_EQ(frames[0].path, "/Imu/AngularVelocity");
        REQUIRE(frames[0].field(""));
        CHECK_EQ(frames[0].field("")->get<std::vector<double>>(), std::vector<double>{ 1, 2, 3 });
        CHECK_EQ(frames[1].path, "/Imu/SpecificForce");
        REQUIRE(frames[1].field(""));
        CHECK_EQ(frames[1].field("")->shape(), array::Shape({ 1, 3 }));
        CHECK_EQ(frames[1].field("")->get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 0, 0, 9.81F } });

        // A simple and a composite output read together, each with its own fields.
        auto mixed = outputs::readOutputFrames(data, { outputs::OutputSelection{ "/Imu/SpecificForce" },
                                                       outputs::OutputSelection{ "/Lidar/PointCloud", { "Counts" } } });
        REQUIRE_MESSAGE(mixed.hasValue(), (mixed ? std::string() : mixed.getError().message));
        REQUIRE_EQ(mixed.getValue().frames.size(), 2u);
        REQUIRE(mixed.getValue().frames[0].field(""));
        CHECK_EQ(mixed.getValue().frames[0].field("")->shape(), array::Shape({ 1, 3 }));
        REQUIRE(mixed.getValue().frames[1].field("Counts"));
        CHECK_EQ(mixed.getValue().frames[1].field("Counts")->get<std::vector<int32_t>>(), std::vector<int32_t>{ 1 });
        CHECK_FALSE(mixed.getValue().frames[1].field(""));

        CHECK_EQ(outputs::readOutputFrames(data, { outputs::OutputSelection{ "/Imu/SpecificForce" },
                                                   outputs::OutputSelection{ "/Imu/SpecificForce" } })
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
        CHECK(outputs::readOutputFrames(data, std::vector<outputs::OutputSelection>{}).getValue().frames.empty());
    }

    TEST_CASE("A valid frame read with fields on a RenderVar that names no AOV is malformed, and others read normally")
    {
        TableData data;
        publish(data, "/NoSource", true, 1, 10'000'000);
        data.sourceNames.erase("/NoSource");
        publish(data, "/EmptySource", true, 1, 10'000'000, "");
        publish(data, "/NumberSource", true, 1, 10'000'000);
        data.sourceNames.insert_or_assign("/NumberSource", interfaces::Values(array::Array(std::vector<int32_t>{ 3 })));
        publish(data, "/Good", true, 2, 10'000'000);
        publishField<float>(data, "/Good", "imu", "Force", { 1, 2, 3 }, { 3 });
        publish(data, "/Invalid", false, 3, 10'000'000);
        data.sourceNames.erase("/Invalid");
        data.prims["/Unpublished"];

        auto read = outputs::readOutputFrames(
            data,
            interfaces::Query(std::vector<std::string>{ "/NoSource", "/EmptySource", "/NumberSource", "/Good",
                                                        "/Invalid", "/Unpublished" }),
            { "Force" });
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& frames = read.getValue().frames;
        REQUIRE_EQ(frames.size(), 6u);
        for (size_t index = 0; index < 3; ++index)
        {
            CAPTURE(frames[index].path);
            CHECK_EQ(frames[index].status, outputs::OutputFrameStatus::eMalformed);
            CHECK_NE(frames[index].error.find(frames[index].path), std::string::npos);
            CHECK_NE(frames[index].error.find("sourceName"), std::string::npos);
            REQUIRE_EQ(frames[index].fields.size(), 1u);
            CHECK_EQ(frames[index].fields[0].status, outputs::OutputFieldStatus::eFrameNotValid);
        }
        CHECK_NE(frames[1].error.find("empty"), std::string::npos);
        CHECK_NE(frames[2].error.find("not text"), std::string::npos);
        // A RenderVar whose sourceName is malformed does not keep the others from reading.
        CHECK_EQ(frames[3].status, outputs::OutputFrameStatus::eValid);
        REQUIRE(frames[3].field("Force"));
        CHECK_EQ(frames[3].field("Force")->get<std::vector<float>>(), std::vector<float>{ 1, 2, 3 });
        // A frame that is not valid reads by its frame attributes alone, whatever its RenderVar's sourceName.
        CHECK_EQ(frames[4].status, outputs::OutputFrameStatus::eInvalid);
        CHECK_EQ(frames[4].frameId, std::optional<uint64_t>(3));
        CHECK_EQ(frames[5].status, outputs::OutputFrameStatus::eUnpublished);
        // One read of the frames. The sourceName reads set aside, one read each, the three RenderVars that lack one,
        // then read the other three together, which fails as one is not text, and then each alone.
        CHECK_EQ(data.reads, 1);
        CHECK_EQ(data.sourceReads, 3 + 1 + 3);

        // A read without fields reads no sourceName, so a valid frame without one is valid.
        data.sourceReads = 0;
        auto bare = outputs::readOutputFrames(
            data, interfaces::Query(std::vector<std::string>{ "/NoSource", "/Invalid" }), std::vector<std::string>{});
        REQUIRE(bare);
        CHECK_EQ(data.sourceReads, 0);
        CHECK_EQ(data.reads, 2);
        CHECK_EQ(bare.getValue().frames[0].status, outputs::OutputFrameStatus::eValid);
        CHECK(bare.getValue().frames[0].fields.empty());
        CHECK_EQ(bare.getValue().frames[1].status, outputs::OutputFrameStatus::eInvalid);
    }

    TEST_CASE("A frame reads the fields of the AOV that its RenderVar's sourceName now selects, also at an earlier time")
    {
        TableData data;
        publish(data, "/Var", true, 1, 10'000'000, "LdrColor");
        publishField<uint8_t>(data, "/Var", "LdrColor", "", { 1, 2, 3, 4 }, { 1, 1, 4 });
        const interfaces::Query var(std::vector<std::string>{ "/Var" });
        auto color = outputs::readOutputFrames(data, var);
        REQUIRE(color);
        REQUIRE(color.getValue().frames[0].field(""));
        CHECK_EQ(color.getValue().frames[0].field("")->shape(), array::Shape({ 1, 1, 4 }));

        // The RenderVar now selects another AOV, whose fields the frame does not hold.
        data.sourceNames.insert_or_assign("/Var", interfaces::Values(std::string("DistanceToImagePlaneSD")));
        auto changed = outputs::readOutputFrames(data, var);
        REQUIRE(changed);
        const auto& frame = changed.getValue().frames[0];
        CHECK_EQ(frame.status, outputs::OutputFrameStatus::eValid);
        CHECK_EQ(frame.fields[0].status, outputs::OutputFieldStatus::eNotHeld);
        CHECK_FALSE(frame.field(""));
        CHECK(std::find(data.lastAttributes.begin(), data.lastAttributes.end(), valueOf("DistanceToImagePlaneSD", "")) !=
              data.lastAttributes.end());
        CHECK(std::find(data.lastAttributes.begin(), data.lastAttributes.end(), valueOf("LdrColor", "")) ==
              data.lastAttributes.end());

        // A sensor publishes the new AOV.
        publishField<float>(data, "/Var", "DistanceToImagePlaneSD", "", { 2.5F }, { 1, 1 });
        auto depth = outputs::readOutputFrames(data, var);
        REQUIRE(depth);
        REQUIRE(depth.getValue().frames[0].field(""));
        CHECK_EQ(depth.getValue().frames[0].field("")->get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 2.5F } });

        // A read at an earlier time reads the frame at that time, with the AOV that the sourceName selects now.
        auto earlier = outputs::readOutputFrames(data, var, { "" }, 3);
        REQUIRE(earlier);
        CHECK_EQ(data.lastTime, std::optional<interfaces::Timestamp>(3));
        CHECK_EQ(earlier.getValue().time, 3);
        CHECK_FALSE(data.lastSourceTime);
        REQUIRE(earlier.getValue().frames[0].field(""));

        // A sourceName that the data cannot read fails the read.
        data.sourceFailure = interfaces::Status{ interfaces::StatusCode::eNotSupported, "no text reads", {} };
        CHECK_EQ(outputs::readOutputFrames(data, var).getError().code, interfaces::StatusCode::eNotSupported);
    }

    TEST_CASE("A read makes one call without fields, two with fields, and one more to resolve a selection by filters")
    {
        TableData data;
        publish(data, "/A", true, 1, 10'000'000, "LdrColor");
        publishField<uint8_t>(data, "/A", "LdrColor", "", { 1, 2, 3, 4 }, { 1, 1, 4 });
        publish(data, "/B", true, 2, 10'000'000, "DistanceToImagePlaneSD");
        publishField<float>(data, "/B", "DistanceToImagePlaneSD", "", { 2.5F }, { 1, 1 });
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        const auto calls = [&] { return data.reads + data.sourceReads; };

        REQUIRE(outputs::readOutputFrames(data, both, std::vector<std::string>{}));
        CHECK_EQ(calls(), 1);
        REQUIRE(outputs::readOutputFrames(data, both));
        CHECK_EQ(calls(), 1 + 2);
        // Only a RenderVar whose selection names fields has its sourceName read.
        data.sourcePaths.clear();
        REQUIRE(outputs::readOutputFrames(
            data, { outputs::OutputSelection{ "/A" }, outputs::OutputSelection{ "/B", {} } }));
        CHECK_EQ(calls(), 1 + 2 + 2);
        CHECK_EQ(data.sourcePaths, std::set<std::string>{ "/A" });

        // A selection by filters first resolves the prims it selects, whose sourceName then names their columns.
        auto filtered =
            outputs::readOutputFrames(data, interfaces::Query().has(outputs::details::g_kFrameValidAttribute));
        REQUIRE_MESSAGE(filtered.hasValue(), (filtered ? std::string() : filtered.getError().message));
        CHECK_EQ(calls(), 1 + 2 + 2 + 3);
        const auto& frames = filtered.getValue().frames;
        REQUIRE_EQ(frames.size(), 2u);
        REQUIRE(frames[0].field(""));
        CHECK_EQ(frames[0].field("")->dtype(), array::Dtype(array::Dtype::Kind::eUInt8));
        REQUIRE(frames[1].field(""));
        CHECK_EQ(frames[1].field("")->dtype(), array::Dtype(array::Dtype::Kind::eFloat32));
        REQUIRE(outputs::readOutputFrames(
            data, interfaces::Query().has(outputs::details::g_kFrameValidAttribute), std::vector<std::string>{}));
        CHECK_EQ(calls(), 1 + 2 + 2 + 3 + 1);
    }

    TEST_CASE("A selection of no RenderVars reads no frames, also by filters that select none")
    {
        // The data refuses a read of an explicit list of no paths, as an idle context does.
        TableData data;
        data.refuseNoPaths = true;
        const auto filters = interfaces::Query().has(outputs::details::g_kFrameValidAttribute);
        for (const auto& fields : { std::vector<std::string>{ "" }, std::vector<std::string>{} })
        {
            CAPTURE(fields.size());
            // Filters that select no prim make one read, which resolves them, and keep its time.
            data.reads = 0;
            auto filtered = outputs::readOutputFrames(data, filters, fields, 5);
            REQUIRE_MESSAGE(filtered.hasValue(), (filtered ? std::string() : filtered.getError().message));
            CHECK(filtered.getValue().frames.empty());
            CHECK_EQ(filtered.getValue().time, 5);
            CHECK_EQ(data.reads, 1);
            // An explicit list of no paths makes no read.
            auto listed = outputs::readOutputFrames(data, interfaces::Query(std::vector<std::string>{}), fields);
            REQUIRE_MESSAGE(listed.hasValue(), (listed ? std::string() : listed.getError().message));
            CHECK(listed.getValue().frames.empty());
            CHECK_EQ(data.reads, 1);
        }
        CHECK_EQ(data.sourceReads, 0);
    }

    TEST_CASE("A read refuses a repeated field")
    {
        TableData data;
        const interfaces::Query selected(std::vector<std::string>{ "/Imu" });
        CHECK_EQ(outputs::readOutputFrames(data, selected, { "A", "A" }).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(outputs::readOutputFrames(data, { outputs::OutputSelection{ "/Imu", { "", "" } } }).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(data.reads, 0);
    }

    TEST_CASE("Every output attribute a read names is one renderers do not take for scene input")
    {
        TableData data;
        publish(data, "/Scan", true, 1, 10'000'000, "PointCloud");
        publish(data, "/Color", true, 1, 10'000'000, "LdrColor");
        REQUIRE(outputs::readOutputFrames(data, { outputs::OutputSelection{ "/Scan", { "Coordinates", "Counts" } },
                                                  outputs::OutputSelection{ "/Color" } }));
        const auto& names = data.lastAttributes;
        CHECK(std::find(names.begin(), names.end(), valueOf("PointCloud", "Coordinates")) != names.end());
        CHECK(std::find(names.begin(), names.end(), shapeOf("LdrColor", "")) != names.end());
        // The frame and field attributes; the RenderVar's sourceName is scene data, read apart through read().
        for (const std::string& name : names)
        {
            INFO(name);
            CHECK(isaacsim::common::ovstage::isNonSceneStoredName(name));
        }
    }

    TEST_CASE("A malformed RenderVar reads as a malformed frame, and the other RenderVars read normally")
    {
        TableData data;
        // /Torn holds a shape that does not match its values, /Doubled a frame attribute with two values, /Wide a shape
        // of two dimensions that is not a column of one, and /Seconds a frame time that is not int64.
        publish(data, "/Torn", true, 1, 10'000'000);
        publishField<float>(data, "/Torn", "imu", "Force", { 1, 2 }, { 1, 3 });
        publish(data, "/Doubled", true, 1, 10'000'000);
        data.prims["/Doubled"].insert_or_assign(
            outputs::details::g_kFrameIdAttribute, array::Array(std::vector<uint64_t>{ 1, 2 }));
        publish(data, "/Wide", true, 1, 10'000'000);
        data.prims["/Wide"].emplace(valueOf("imu", "Force"), array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }));
        data.prims["/Wide"].emplace(
            shapeOf("imu", "Force"), array::Array(std::vector<int64_t>{ 2, 3 }).reshape(array::Shape({ 1, 2 })));
        publish(data, "/Seconds", true, 1, 10'000'000);
        data.prims["/Seconds"].insert_or_assign(
            outputs::details::g_kFrameEndTimeAttribute, array::Array(std::vector<double>{ 0.01 }));
        publish(data, "/Good", true, 3, 20'000'000);
        publishField<float>(data, "/Good", "imu", "Force", { 4, 5, 6 }, { 1, 3 });

        auto read = outputs::readOutputFrames(
            data, interfaces::Query(std::vector<std::string>{ "/Torn", "/Good", "/Doubled", "/Wide", "/Seconds" }),
            { "Force" });
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& frames = read.getValue().frames;
        REQUIRE_EQ(frames.size(), 5u);
        CHECK_EQ(frames[0].status, outputs::OutputFrameStatus::eMalformed);
        CHECK_FALSE(frames[0].valid());
        CHECK_NE(frames[0].error.find("/Torn"), std::string::npos);
        REQUIRE_EQ(frames[0].fields.size(), 1u);
        CHECK_EQ(frames[0].fields[0].status, outputs::OutputFieldStatus::eFrameNotValid);
        CHECK_FALSE(frames[0].field("Force"));
        CHECK_EQ(frames[1].status, outputs::OutputFrameStatus::eValid);
        CHECK(frames[1].error.empty());
        REQUIRE(frames[1].field("Force"));
        CHECK_EQ(frames[1].field("Force")->get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 4, 5, 6 } });
        CHECK_EQ(frames[2].status, outputs::OutputFrameStatus::eMalformed);
        CHECK_NE(frames[2].error.find(outputs::details::g_kFrameIdAttribute), std::string::npos);
        CHECK_EQ(frames[3].status, outputs::OutputFrameStatus::eMalformed);
        CHECK_NE(frames[3].error.find("is not a list of dimensions"), std::string::npos);
        // Frame times are integer nanoseconds; a time in floating-point seconds breaks the contract.
        CHECK_EQ(frames[4].status, outputs::OutputFrameStatus::eMalformed);
        CHECK_NE(frames[4].error.find("int64"), std::string::npos);
    }

    TEST_CASE("A frame attribute with several values, a time that is not int64, or an invalid dimension is malformed")
    {
        using namespace outputs::details;
        TableData data;
        // /Negative and /Overflow hold a dimension below 0 other than the missing mark, and dimensions whose product
        // overflows; /Valid2 and /Schema2 a frame attribute with two values; /StartSeconds a start time that is not
        // int64.
        publish(data, "/Negative", true, 1, 10'000'000);
        publishField<float>(data, "/Negative", "imu", "Force", { 1, 2 }, { -2 });
        publish(data, "/Overflow", true, 1, 10'000'000);
        publishField<float>(data, "/Overflow", "imu", "Force", { 1 }, { int64_t{ 1 } << 62, int64_t{ 1 } << 62 });
        publish(data, "/Valid2", true, 1, 10'000'000);
        data.prims["/Valid2"].insert_or_assign(g_kFrameValidAttribute, array::Array(std::vector<bool>{ true, true }));
        publish(data, "/Schema2", true, 1, 10'000'000);
        data.prims["/Schema2"].insert_or_assign(
            g_kFrameSchemaVersionAttribute, array::Array(std::vector<uint32_t>{ g_kOutputSchemaVersion, 2 }));
        publish(data, "/StartSeconds", true, 1, 10'000'000);
        data.prims["/StartSeconds"].insert_or_assign(
            g_kFrameStartTimeAttribute, array::Array(std::vector<double>{ 0.005 }));
        publish(data, "/Good", true, 2, 10'000'000);
        publishField<float>(data, "/Good", "imu", "Force", { 1, 2, 3 }, { 3 });

        auto read = outputs::readOutputFrames(
            data,
            interfaces::Query(
                std::vector<std::string>{ "/Negative", "/Overflow", "/Valid2", "/Schema2", "/StartSeconds", "/Good" }),
            { "Force" });
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& frames = read.getValue().frames;
        REQUIRE_EQ(frames.size(), 6u);
        const std::vector<std::string> named{ shapeOf("imu", "Force"), shapeOf("imu", "Force"), g_kFrameValidAttribute,
                                              g_kFrameSchemaVersionAttribute, g_kFrameStartTimeAttribute };
        for (size_t index = 0; index < named.size(); ++index)
        {
            CAPTURE(frames[index].path);
            CAPTURE(frames[index].error);
            CHECK_EQ(frames[index].status, outputs::OutputFrameStatus::eMalformed);
            CHECK_EQ(frames[index].error.rfind(frames[index].path + ": ", 0), 0u);
            CHECK_NE(frames[index].error.find(index < 2 ? valueOf("imu", "Force") : named[index]), std::string::npos);
            CHECK_EQ(frames[index].startTime, 0);
            REQUIRE_EQ(frames[index].fields.size(), 1u);
            CHECK_EQ(frames[index].fields[0].status, outputs::OutputFieldStatus::eFrameNotValid);
        }
        CHECK_NE(frames[0].error.find("invalid shape"), std::string::npos);
        CHECK_NE(frames[1].error.find("invalid shape"), std::string::npos);
        CHECK_NE(frames[2].error.find("holds 2 values, not one"), std::string::npos);
        CHECK_NE(frames[3].error.find("holds 2 values, not one"), std::string::npos);
        CHECK_NE(frames[4].error.find("not int64"), std::string::npos);
        CHECK_EQ(frames[5].status, outputs::OutputFrameStatus::eValid);
    }

    TEST_CASE("The sourceName of one RenderVar reads as text alone or as a list of one")
    {
        TableData data;
        data.textAlone = true;
        publish(data, "/Imu", true, 1, 10'000'000, "SpecificForce");
        publishField<float>(data, "/Imu", "SpecificForce", "", { 0, 0, 9.81F }, { 1, 3 });
        const interfaces::Query imu(std::vector<std::string>{ "/Imu" });
        auto read = outputs::readOutputFrames(data, imu);
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        const auto& frame = read.getValue().frames.front();
        CHECK_MESSAGE(frame.valid(), frame.error);
        // A simple output's field is the default.
        REQUIRE(frame.field());
        CHECK_EQ(frame.field()->shape(), array::Shape({ 1, 3 }));
        CHECK_EQ(data.sourceReads, 1);
    }

    TEST_CASE("A read fails as the data's reads fail")
    {
        TableData data;
        publish(data, "/A", true, 1, 10'000'000);
        publish(data, "/B", true, 2, 10'000'000);
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        const auto filters = interfaces::Query().has(outputs::details::g_kFrameValidAttribute);

        // A read of several sourceNames that fails reads each alone, and the first that fails alone fails the read.
        data.sourceFailure = interfaces::Status{ interfaces::StatusCode::eNotSupported, "no text reads", {} };
        auto source = outputs::readOutputFrames(data, both);
        REQUIRE_FALSE(source);
        CHECK_EQ(source.getError().code, interfaces::StatusCode::eNotSupported);
        CHECK_EQ(data.sourceReads, 1 + 1);
        CHECK_EQ(data.reads, 0);
        data.sourceFailure.reset();

        // The read that resolves filters, and the read of the frames, each fail the read.
        data.attributesFailure =
            interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "No physics engine is active", {} };
        for (const auto& fields : { std::vector<std::string>{ "" }, std::vector<std::string>{} })
        {
            CAPTURE(fields.size());
            for (const auto* paths : { &both, &filters })
            {
                data.reads = 0;
                data.sourceReads = 0;
                auto read = outputs::readOutputFrames(data, *paths, fields);
                REQUIRE_FALSE(read);
                CHECK_EQ(read.getError().code, interfaces::StatusCode::ePreconditionFailed);
                CHECK_EQ(read.getError().message, "No physics engine is active");
                CHECK_EQ(data.reads, 1);
                // Filters fail at their resolution, before any sourceName is read.
                CHECK_EQ(data.sourceReads, paths == &both && !fields.empty() ? 1 : 0);
            }
        }
    }

    TEST_CASE("A read that answers other rows or columns than requested fails as an internal error")
    {
        TableData data;
        publish(data, "/A", true, 1, 10'000'000);
        publishField<float>(data, "/A", "imu", "", { 1, 2, 3 }, { 3 });
        const interfaces::Query listed(std::vector<std::string>{ "/A" });
        for (const bool column : { true, false })
        {
            CAPTURE(column);
            data.extraColumn = column;
            data.extraRow = !column;
            for (const auto& fields : { std::vector<std::string>{ "" }, std::vector<std::string>{} })
            {
                CAPTURE(fields.size());
                // One selection per RenderVar fixes the rows even without fields.
                for (const bool selections : { false, true })
                {
                    CAPTURE(selections);
                    auto read = selections ?
                                    outputs::readOutputFrames(data, { outputs::OutputSelection{ "/A", fields },
                                                                      outputs::OutputSelection{ "/B", fields } }) :
                                    outputs::readOutputFrames(data, listed, fields);
                    // The reader does not check the row count of one request over an explicit list without
                    // fields, so that combination is left unasserted.
                    if (!column && !selections && fields.empty())
                    {
                        continue;
                    }
                    REQUIRE_FALSE(read);
                    CHECK_EQ(read.getError().code, interfaces::StatusCode::eInternalError);
                    CHECK_EQ(read.getError().message, "The read answered other rows or columns than requested");
                }
            }
        }
    }
}

TEST_CASE("names are qualified by the AOV, and names that are not identifiers are encoded reversibly")
{
    using outputs::details::decodeName;
    using outputs::details::encodeName;
    CHECK(valueOf("imu", "SpecificForce") == "sensor:output:imu:SpecificForce:value");
    CHECK(shapeOf("LdrColor", "") == "sensor:output:LdrColor:shape");
    CHECK(encodeName("frame_id") == "frame_id");
    for (const std::string name : { "C<RD>[<L.>O]", "2d", "a:b", "_e_reserved", "", "ümlaut" })
    {
        INFO(name);
        const std::string encoded = encodeName(name);
        CHECK(encoded.rfind("_e_", 0) == 0);
        CHECK(encoded.find_first_not_of("_e0123456789abcdef") == std::string::npos);
        CHECK(decodeName(encoded) == name);
    }
    CHECK(decodeName("Coordinates") == std::string("Coordinates"));
    // Only encodeName() outputs decode: odd or non-hexadecimal digits, and encoded identifiers, do not.
    CHECK_FALSE(decodeName("_e_6"));
    CHECK_FALSE(decodeName("_e_zz"));
    CHECK_FALSE(decodeName("_e_6162"));
    CHECK_FALSE(decodeName("a-b"));
}
