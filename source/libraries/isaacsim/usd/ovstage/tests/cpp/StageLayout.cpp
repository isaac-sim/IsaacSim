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
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/StageLayout.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <ostream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace ovstage = isaacsim::usd::ovstage;

namespace
{

constexpr const char* g_kStage = R"(#usda 1.0
def Xform "A"
{
    float weight = 1
    float[] weights = [4, 5, 6]
    double3 offset = (4, 5, 6)
    float2[] pairs = [(5, 6), (7, 8)]
    matrix4d frame = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (1, 2, 3, 1))
    int count = 7
    token label = "a"
    string note = "first"
    float[] empty = []
    float3[] extent = [(-1, -1, -1), (1, 1, 1)]
}
def Xform "B"
{
    float weight = 2
    float[] weights = [1, 2, 3]
    double3 offset = (1, 2, 3)
    float2[] pairs = [(1, 2), (3, 4)]
    matrix4d frame = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (4, 5, 6, 1))
    int count = 4
    token label = "b"
    string note = "second"
    float[] empty = []
    float3[] extent = [(-2, -2, -2), (2, 2, 2)]
}
)";

/** @brief The shape and the numbers, as doubles, of numeric values; the strings of text values. */
struct Layout
{
    std::vector<int64_t> shape;
    std::vector<double> numbers;
    std::vector<std::string> text;

    bool operator==(const Layout& other) const
    {
        return shape == other.shape && numbers == other.numbers && text == other.text;
    }
};

std::ostream& operator<<(std::ostream& stream, const Layout& layout)
{
    stream << "shape(";
    for (const auto extent : layout.shape)
    {
        stream << extent << ",";
    }
    return stream << ") " << layout.numbers.size() << " numbers, " << layout.text.size() << " strings";
}

Layout describe(const array::Array& numbers)
{
    return Layout{ numbers.shape().shape(),
                   numbers.flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>(),
                   {} };
}

Layout describe(const ovstage::AttributeValues& values)
{
    if (const auto* numbers = std::get_if<array::Array>(&values))
    {
        return describe(*numbers);
    }
    return Layout{ {}, {}, std::get<std::vector<std::string>>(values) };
}

Layout describe(const interfaces::Values& values)
{
    if (const auto* numbers = std::get_if<array::Array>(&values.getStorage()))
    {
        return describe(*numbers);
    }
    return Layout{ {}, {}, std::get<interfaces::Values::StringList>(values.getStorage()) };
}

} // namespace

TEST_SUITE("Stage layout")
{
    TEST_CASE("World State values laid out for the stage equal a stage read, for every kind of value and selection")
    {
        const auto stageId = ovstage::importStageFromString(g_kStage);
        auto created = ovstage::WorldState::create(stageId);
        REQUIRE(created);
        const auto& state = *created.getValue();
        const auto floor = state.getWriteFloor();
        REQUIRE(floor);
        for (const std::vector<std::string> paths :
             { std::vector<std::string>{ "/B" }, std::vector<std::string>{ "/A", "/B" },
               std::vector<std::string>{ "/B", "/A", "/B" } })
        {
            for (const std::string attribute :
                 { "weight", "weights", "offset", "pairs", "frame", "count", "label", "empty", "extent" })
            {
                CAPTURE(attribute);
                CAPTURE(paths.size());
                auto published = state.read(interfaces::Query(paths), attribute, floor.getValue());
                REQUIRE(published);
                const auto stage = describe(ovstage::getPrimAttributeValues(stageId, paths, attribute));
                CHECK_EQ(describe(ovstage::toStageLayout(published.getValue())), stage);
                // One prim's row, as a table holds it, lays out as the stage's value of that prim.
                if (const auto* numbers = std::get_if<array::Array>(&published.getValue().getStorage()))
                {
                    const auto first = describe(ovstage::getPrimAttributeValues(stageId, { paths.front() }, attribute));
                    auto row = ovstage::toStageLayout(numbers->at(0), published.getValue().getTypeName());
                    auto expected = first;
                    expected.shape.erase(expected.shape.begin());
                    CHECK_EQ(describe(row), expected);
                    // A table of the published rows lays out each row the same way.
                    interfaces::AttributeTable table;
                    table.paths = paths;
                    table.columns.push_back({ attribute, {}, published.getValue().getTypeName() });
                    for (int64_t index = 0; index < static_cast<int64_t>(paths.size()); ++index)
                    {
                        table.columns.front().rows.emplace_back(numbers->at(index));
                    }
                    table.columns.front().rows.emplace_back(std::nullopt);
                    const auto laidOut = ovstage::toStageLayout(table);
                    CHECK_EQ(describe(*laidOut.columns.front().rows.front()), expected);
                    CHECK_FALSE(laidOut.columns.front().rows.back());
                }
            }
        }
        created.getValue().reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("Untyped World State values keep their layout, so a populated string's identifiers differ from a stage read")
    {
        // A populated `string` value is stored as a dictionary identifier, which World State does not name. Untyped
        // values keep the World State layout (one number per prim) because toStageLayout() cannot tell a scalar from a
        // one-element array without a type; a stage read of the same value has a trailing axis of one.
        const auto stageId = ovstage::importStageFromString(g_kStage);
        auto created = ovstage::WorldState::create(stageId);
        REQUIRE(created);
        const auto& state = *created.getValue();
        const auto floor = state.getWriteFloor();
        REQUIRE(floor);
        const std::vector<std::string> paths{ "/A", "/B" };
        auto published = state.read(interfaces::Query(paths), "note", floor.getValue());
        REQUIRE(published);
        CHECK_FALSE(published.getValue().getTypeName());
        const auto stage = describe(ovstage::getPrimAttributeValues(stageId, paths, "note"));
        auto laidOut = describe(ovstage::toStageLayout(published.getValue()));
        CHECK_EQ(laidOut.shape, std::vector<int64_t>{ 2 });
        CHECK_EQ(stage.shape, (std::vector<int64_t>{ 2, 1 }));
        CHECK_EQ(laidOut.numbers, stage.numbers);
        created.getValue().reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("A numeric type with one value per prim names its component count, and other types none")
    {
        for (const auto& [name, components] : std::vector<std::pair<std::string, int64_t>>{
                 { "float", 1 }, { "double3", 3 }, { "color3f", 3 }, { "quatf", 4 }, { "matrix4d", 16 } })
        {
            CAPTURE(name);
            CHECK_EQ(ovstage::valueComponents(name), std::optional<int64_t>(components));
        }
        for (const auto* name : { "float3[]", "float3_array", "token", "string", "no-such-type" })
        {
            CAPTURE(name);
            CHECK_FALSE(ovstage::valueComponents(name).has_value());
        }
    }

    TEST_CASE("A read's result is laid out for the stage when it succeeded, and its failure is kept")
    {
        const auto typed = [](std::vector<float> numbers)
        {
            const auto count = static_cast<int64_t>(numbers.size());
            interfaces::Values values(array::Array(std::move(numbers)));
            values.setTypeName("float");
            CHECK_EQ(std::get<array::Array>(values.getStorage()).shape().shape(), std::vector<int64_t>{ count });
            return values;
        };
        const auto shapeOf = [](const interfaces::Values& values)
        { return std::get<array::Array>(values.getStorage()).shape().shape(); };
        const std::vector<int64_t> stageShape{ 2, 1 };

        CHECK_EQ(shapeOf(ovstage::toStageLayout(interfaces::Result<interfaces::Values>(typed({ 1.f, 2.f }))).getValue()),
                 stageShape);
        interfaces::AttributeTable table;
        table.paths = { "/A" };
        table.columns.push_back(
            interfaces::AttributeColumn{ "weights", { array::Array(std::vector<float>{ 1.f, 2.f }) }, "float[]" });
        const auto laidOut = ovstage::toStageLayout(interfaces::Result<interfaces::AttributeTable>(std::move(table)));
        CHECK_EQ(laidOut.getValue().columns.at(0).rows.at(0)->shape().shape(), stageShape);

        const interfaces::Status failure{ interfaces::StatusCode::eOutOfRange, "gone", {} };
        CHECK_EQ(
            ovstage::toStageLayout(interfaces::Result<interfaces::Values>(interfaces::Unexpected(failure))).getError().message,
            "gone");
        CHECK_EQ(ovstage::toStageLayout(interfaces::Result<interfaces::AttributeTable>(interfaces::Unexpected(failure)))
                     .getError()
                     .code,
                 interfaces::StatusCode::eOutOfRange);
    }
}
