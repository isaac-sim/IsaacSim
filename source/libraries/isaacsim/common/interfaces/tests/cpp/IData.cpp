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
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

using namespace isaacsim::common::interfaces;

namespace
{

// Records the arguments of the last call to check how the declarations resolve.
class RecordingData : public IData
{
public:
    using IData::read;
    using IData::write;
    mutable std::optional<Timestamp> lastTime;
    mutable std::string lastAttribute;

    Result<Values> read(const Query& paths,
                        std::string_view attribute,
                        std::optional<Timestamp> time = std::nullopt) const override
    {
        lastAttribute = std::string(attribute);
        lastTime = time;
        const auto* list = details::QueryAccess::pathList(paths);
        return Values(Values::StringList(list ? list->size() : 1, "value"));
    }

    Result<void> write(const Query& /*paths*/,
                       std::string_view attribute,
                       Values values,
                       std::optional<Timestamp> time = std::nullopt) override
    {
        lastAttribute = std::string(attribute);
        lastTime = time;
        if (values.getBatchSize() != 1)
        {
            return Unexpected(Status{ StatusCode::eInvalidArgument, "value count mismatch" });
        }
        return {};
    }
};

} // namespace

TEST_SUITE("IData")
{
    TEST_CASE("concrete and common calls resolve Query, Paths, literals and initializer lists")
    {
        RecordingData data;
        const IData& base = data;
        CHECK(data.read("/A", "value").getValue().getBatchSize() == 1);
        CHECK(data.read(std::string("/A"), "value").getValue().getBatchSize() == 1);
        CHECK(data.read({ "/B", "/A", "/B" }, "value").getValue().getBatchSize() == 3);
        CHECK(data.read({}, "value").getValue().getBatchSize() == 0);
        CHECK(base.read(PrimPaths({}), "value").getValue().getBatchSize() == 0);
        CHECK(base.read(Query(), "value").getValue().getBatchSize() == 1);
        CHECK(data.write(PrimPaths({ "/A" }), "value", Values("text")));
    }

    TEST_CASE("readAttributes is not supported unless an implementation provides it, and a table finds its columns")
    {
        RecordingData data;
        const IData& interface = data;
        const auto unsupported = interface.readAttributes(Query(), { "a", "b" });
        REQUIRE_FALSE(unsupported.hasValue());
        CHECK_EQ(unsupported.getError().code, StatusCode::eNotSupported);

        AttributeTable table;
        table.paths = { "/A", "/B" };
        table.columns.push_back({ "a", { std::nullopt, std::nullopt }, std::nullopt });
        REQUIRE(table.find("a") != nullptr);
        CHECK_EQ(table.find("a")->rows.size(), 2);
        CHECK(table.find("b") == nullptr);
    }

    TEST_CASE("dense reads pack one snapshot in request order and report missing or incompatible rows")
    {
        using isaacsim::common::array::Array;
        using isaacsim::common::array::Shape;
        class SnapshotData : public RecordingData
        {
        public:
            AttributeTable table;
            mutable size_t reads = 0;
            Result<AttributeTable> readAttributes(const Query&,
                                                  const std::vector<std::string>&,
                                                  std::optional<Timestamp> time = std::nullopt) const override
            {
                ++reads;
                lastTime = time;
                return table;
            }
        } data;
        data.table.paths = { "/B", "/A" };
        data.table.columns = { { "mass", { Array(2.0), Array(1.0) }, "double" },
                               { "v", { Array(std::vector<float>{ 1, 2 }), Array(std::vector<float>{ 3, 4 }) }, {} } };
        const auto read = [&] { return data.readBatch(Query(data.table.paths), { "mass", "v" }, 42); };
        const auto result = read();
        REQUIRE(result);
        REQUIRE_EQ(result.getValue().size(), 2);
        CHECK_EQ(data.reads, 1);
        CHECK_EQ(data.lastTime, std::optional<Timestamp>(42));
        // The default returns one numeric array per attribute.
        const auto& mass = std::get<Array>(result.getValue()[0].getStorage());
        const auto& v = std::get<Array>(result.getValue()[1].getStorage());
        CHECK_EQ(mass.shape(), Shape({ 2 }));
        CHECK_EQ(v.shape(), Shape({ 2, 2 }));
        data.table.columns[0].rows[0]->set(7.0);
        CHECK_EQ(mass.at(0).item<double>(), 2.0);
        CHECK_EQ(v.at(1).at(0).item<float>(), 3.0f);

        data.table.columns[1].rows[1] = std::nullopt;
        const auto absent = read();
        REQUIRE_FALSE(absent);
        CHECK(details::isAbsent(absent.getError()));
        CHECK_EQ(std::get<std::string>(absent.getError().details.at("path")), "/A");
        data.table.columns[1].rows[1] = Array(std::vector<float>{ 1 });
        CHECK(details::isIncompatibleRows(read().getError()));
        data.table.columns[1].rows[1] = Array(std::vector<double>{ 1, 2 });
        CHECK(details::isIncompatibleRows(read().getError()));
        data.table.columns[1].rows.clear();
        CHECK_EQ(read().getError().code, StatusCode::eInternalError);
        data.table.columns[1].rows = { Array(std::vector<float>{ 1, 2 }), Array(std::vector<float>{ 3, 4 }) };
        REQUIRE(read());
        // A provider that answers for other paths or attributes than requested fails the read.
        const Query requested(std::vector<std::string>{ "/B", "/A" });
        data.table.paths = { "/A", "/B" };
        CHECK_EQ(data.readBatch(requested, { "mass", "v" }).getError().code, StatusCode::eInternalError);
        data.table.paths = { "/B", "/A" };
        data.table.columns[0].attribute = "weight";
        CHECK_EQ(data.readBatch(requested, { "mass", "v" }).getError().code, StatusCode::eInternalError);
        data.table.columns[0].attribute = "mass";
        CHECK_EQ(data.readBatch(requested, { "mass", "v", "w" }).getError().code, StatusCode::eInternalError);
        CHECK_EQ(data.readBatch(requested, { "mass" }).getError().code, StatusCode::eInternalError);

        const auto reads = data.reads;
        CHECK_EQ(data.readBatch(Query("/A"), {}).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(data.readBatch(Query("/A"), { "a", "a" }).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(data.readBatch(Query({ "/A", "/A" }), { "a" }).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(data.readBatch(Query(), { "a" }).getError().code, StatusCode::eNotSupported);
        CHECK_EQ(data.reads, reads);
    }

    TEST_CASE("read defaults to the current context and accepts an explicit time")
    {
        RecordingData data;
        const IData& interface = data;

        const Result<Values> now = interface.read("/World", "radius");
        REQUIRE(now.hasValue());
        CHECK_EQ(now.getValue().getBatchSize(), 1);
        CHECK_EQ(data.lastAttribute, "radius");
        CHECK_FALSE(data.lastTime.has_value());

        const Result<Values> list = interface.read(std::vector<std::string>{ "/a", "/b", "/a" }, "radius", 42);
        REQUIRE(list.hasValue());
        CHECK_EQ(list.getValue().getBatchSize(), 3);
        CHECK_EQ(data.lastTime, std::optional<Timestamp>(42));
    }

    TEST_CASE("write defaults to the next input position and propagates failures")
    {
        RecordingData data;
        IData& interface = data;

        CHECK(interface.write("/World", "radius", { "1" }).hasValue());
        CHECK_FALSE(data.lastTime.has_value());

        const Result<void> failure = interface.write("/World", "radius", Values(Values::StringList{}), 7);
        REQUIRE_FALSE(failure.hasValue());
        CHECK_EQ(failure.getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(data.lastTime, std::optional<Timestamp>(7));
    }

    TEST_CASE("default batch refusals permit separate calls, and the marker keeps other details")
    {
        RecordingData data;
        IData& interface = data;
        const auto read = interface.readAttributes(Query("/A"), { "a" });
        REQUIRE_FALSE(read);
        CHECK(details::allowsScalarFallback(read.getError()));
        const auto write = interface.writeBatch({ { Query("/A"), "a", Values(Values::StringList{ "1" }) } });
        REQUIRE_FALSE(write);
        CHECK_EQ(write.getError().code, StatusCode::eNotSupported);
        CHECK(details::allowsScalarFallback(write.getError()));

        Status status{ StatusCode::eNotFound, "missing", { { "path", std::string("/A") } } };
        CHECK_FALSE(details::allowsScalarFallback(status));
        status.details[details::g_kScalarFallbackDetail] = false;
        CHECK_FALSE(details::allowsScalarFallback(status));
        const auto marked = details::allowScalarFallback(status);
        CHECK(details::allowsScalarFallback(marked));
        CHECK_EQ(marked.code, StatusCode::eNotFound);
        CHECK_EQ(std::get<std::string>(marked.details.at("path")), "/A");
    }

    TEST_CASE("resolveColumns keeps order and repeats, counts negatives from the end and names a bad index")
    {
        const auto resolved = details::resolveColumns({ 2, -1, 0, 2, -3 }, 3);
        REQUIRE(resolved);
        CHECK_EQ(resolved.getValue(), std::vector<int64_t>{ 2, 2, 0, 2, 0 });
        CHECK(details::resolveColumns({}, 0).getValue().empty());
        for (const int64_t bad : { int64_t{ 3 }, int64_t{ -4 } })
        {
            const auto failure = details::resolveColumns({ 0, bad }, 3);
            REQUIRE_FALSE(failure);
            CHECK_EQ(failure.getError().code, StatusCode::eOutOfRange);
            CHECK_EQ(std::get<int64_t>(failure.getError().details.at("column_index")), bad);
        }
    }

    TEST_CASE("the default readColumns gathers axis one of every row and keeps trailing axes")
    {
        using isaacsim::common::array::Array;
        using isaacsim::common::array::Shape;
        class FieldData : public RecordingData
        {
        public:
            using IData::read;
            Array field{ 0.f };
            Result<Values> read(const Query& paths,
                                std::string_view attribute,
                                std::optional<Timestamp> time = std::nullopt) const override
            {
                lastAttribute = std::string(attribute);
                lastTime = time;
                if (attribute == "names")
                {
                    return RecordingData::read(paths, attribute, time);
                }
                return Values(field);
            }
        } data;
        // Three rows of four members, each a (value, row * 10 + member) pair.
        std::vector<float> cells;
        for (int row = 0; row < 3; ++row)
        {
            for (int member = 0; member < 4; ++member)
            {
                cells.push_back(static_cast<float>(row));
                cells.push_back(static_cast<float>(row * 10 + member));
            }
        }
        data.field = Array(cells).reshape(Shape({ 3, 4, 2 }));
        const IData& interface = data;
        const auto selected = interface.readColumns(Query({ "/A", "/B", "/C" }), "pairs", { 3, -4, 3 }, 9);
        REQUIRE(selected);
        CHECK_EQ(data.lastTime, std::optional<Timestamp>(9));
        const auto& values = std::get<Array>(selected.getValue().getStorage());
        REQUIRE_EQ(values.shape(), Shape({ 3, 3, 2 }));
        const auto flat = values.flatten().get<std::vector<float>>();
        const std::vector<float> expected{ 0, 3, 0, 0, 0, 3, 1, 13, 1, 10, 1, 13, 2, 23, 2, 20, 2, 23 };
        CHECK_EQ(flat, expected);

        const auto none = interface.readColumns(Query({ "/A", "/B", "/C" }), "pairs", {});
        REQUIRE(none);
        CHECK_EQ(std::get<Array>(none.getValue().getStorage()).shape(), Shape({ 3, 0, 2 }));

        const auto outside = interface.readColumns(Query({ "/A", "/B", "/C" }), "pairs", { 0, 4 });
        REQUIRE_FALSE(outside);
        CHECK_EQ(outside.getError().code, StatusCode::eOutOfRange);
        CHECK_EQ(std::get<int64_t>(outside.getError().details.at("column_index")), 4);

        data.field = Array(std::vector<float>{ 1, 2, 3 });
        CHECK_EQ(interface.readColumns(Query("/A"), "flat", { 0 }).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(interface.readColumns(Query("/A"), "names", { 0 }).getError().code, StatusCode::eInvalidArgument);
    }
}
