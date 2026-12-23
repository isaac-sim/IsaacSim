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

#include "../../src/details/UsdHelpers.hpp"
#include "../../src/details/WorldStateNative.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

namespace
{

/** @brief Prims that author the string names Isaac's schemas declare, an undeclared string, and a float under one. */
constexpr const char* g_kStage = R"usd(#usda 1.0
def Xform "Robot" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "robot"
    string isaac:namespace = ""
    string isaac:version = "1"
    string[] isaac:changelog = ["a", "bb"]
    custom string label = "custom"
    custom string[] notes = ["n"]
    token kind = "part"
}
def Xform "Empty" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "second"
    string[] isaac:changelog = []
}
def Xform "Blank" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string[] isaac:changelog = [""]
}
def Xform "Ragged" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string[] isaac:changelog = ["", "x", "yyy"]
}
def Xform "WrongRank"
{
    string isaac:changelog = "scalar"
}
def IsaacContactSensor "Contact"
{
    string omni:sensor:modelName = "MyContact"
}
def Xform "Imu" (
    prepend apiSchemas = ["IsaacImuSensorAPI"]
)
{
    string omni:sensor:modelName = "MyImu"
}
def OmniLidar "Lidar" (
    prepend apiSchemas = ["OmniSensorGenericLidarCoreAPI"]
)
{
    string omni:sensor:modelName = "MyLidar"
}
def Xform "Number"
{
    float isaac:version = 1.5
}
)usd";

/** @brief Prims whose `isaac:description` populates as dictionary ids, and prims without it. */
constexpr const char* g_kGroupStage = R"usd(#usda 1.0
def Xform "First" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "first"
}
def Xform "Second" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "second"
}
def Xform "Fresh"
{
}
def Xform "Fresh2"
{
}
def Xform "Third" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "third"
}
)usd";

/** @brief Read scalar text, failing the test when the result is not scalar text. */
std::vector<std::string> scalars(int64_t stageId, const std::vector<std::string>& paths, const std::string& name)
{
    const auto values = getPrimAttributeValues(stageId, paths, name);
    REQUIRE_UNARY(std::holds_alternative<std::vector<std::string>>(values));
    return std::get<std::vector<std::string>>(values);
}

/** @brief Read text arrays, failing the test when the result is not text arrays. */
std::vector<std::vector<std::string>> arrays(int64_t stageId, const std::vector<std::string>& paths, const std::string& name)
{
    const auto values = getPrimAttributeValues(stageId, paths, name);
    REQUIRE_UNARY(std::holds_alternative<std::vector<std::vector<std::string>>>(values));
    return std::get<std::vector<std::vector<std::string>>>(values);
}

/** @brief The native semantic and row count of each group a raw read of an attribute returns, in order. */
std::vector<std::pair<ovstage_attribute_semantic_t, size_t>> nativeGroups(int64_t stageId,
                                                                          const std::vector<std::string>& paths,
                                                                          const std::string& name)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    const details::NativePathQuery query(instance, paths, std::nothrow);
    REQUIRE(query.valid());
    const auto token = details::internToken(instance, name);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    details::RetainedRead read(instance);
    details::complete(instance, ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot()),
                      "Read native groups", true);
    std::vector<std::pair<ovstage_attribute_semantic_t, size_t>> groups;
    // native column: the test checks the physical groups
    while (const auto* group = read.next())
    {
        groups.emplace_back(group->semantic, static_cast<size_t>(group->prims.count));
    }
    return groups;
}

/** @brief Intern a string in a stage's dictionary and return its id. */
uint64_t intern(int64_t stageId, const std::string& text)
{
    return details::internToken(static_cast<ovstage_instance_t*>(getStagePtr(stageId)), text).raw_id;
}

/** @brief One id per path as a `uint64` column write. */
array::Array ids(const std::vector<uint64_t>& values)
{
    return array::Array(values).reshape(array::Shape{ static_cast<int64_t>(values.size()), int64_t{ 1 } });
}

/** @brief The status code a call throws, as an interfaces::Status or a StatusError, or no value. */
template <typename Call>
std::optional<interfaces::StatusCode> thrownCode(Call call, std::string* message = nullptr)
{
    try
    {
        call();
    }
    catch (const interfaces::StatusError& error)
    {
        if (message)
        {
            *message = error.getStatus().message;
        }
        return error.getStatus().code;
    }
    catch (const interfaces::Status& status)
    {
        if (message)
        {
            *message = status.message;
        }
        return status.code;
    }
    return std::nullopt;
}

/** @brief A stage with world-state access, sealing each write at the next ordinal. */
struct Fixture
{
    explicit Fixture(const char* usd = g_kStage) : stageId(importStageFromString(usd))
    {
        REQUIRE(stageId >= 0);
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        state = std::move(created.getValue());
        floor = state->getWriteFloor().getValue();
    }

    ~Fixture()
    {
        state.reset();
        closeStage(stageId);
    }

    Fixture(const Fixture&) = delete;
    Fixture& operator=(const Fixture&) = delete;

    interfaces::Result<void> publish(const std::vector<std::string>& paths,
                                     const std::string& attribute,
                                     const interfaces::Values& values)
    {
        const auto ordinal = floor + 1;
        auto written = state->write(interfaces::Query(paths), attribute, values, ordinal);
        if (written)
        {
            REQUIRE(state->advanceWriteFloor(ordinal).hasValue());
            floor = ordinal;
        }
        return written;
    }

    interfaces::Result<interfaces::Values> read(const std::vector<std::string>& paths,
                                                const std::string& attribute,
                                                std::vector<uint64_t>* ordinals = nullptr) const
    {
        return state->read(interfaces::Query(paths), attribute, floor, ordinals);
    }

    int64_t stageId;
    std::unique_ptr<WorldState> state;
    uint64_t floor = 0;
};

/** @brief The scalar text of a World State read, failing the test when it is not scalar text named `string`. */
std::vector<std::string> worldText(const interfaces::Result<interfaces::Values>& values)
{
    REQUIRE_MESSAGE(values.hasValue(), (values.hasValue() ? std::string() : values.getError().message));
    REQUIRE_EQ(values.getValue().getTypeName().value_or(""), "string");
    const auto* text = std::get_if<interfaces::Values::StringList>(&values.getValue().getStorage());
    REQUIRE(text);
    return *text;
}

/**
 * @brief Write ids, text and ids again to a declared name, stopped and through World State, and report each outcome
 * and the stored layout after them.
 */
std::vector<std::string> writeOutcomes(bool readFirst)
{
    Fixture fixture;
    std::vector<std::string> outcomes;
    const std::vector<std::string> robot{ "/Robot" };
    if (readFirst)
    {
        CHECK_EQ(scalars(fixture.stageId, robot, "isaac:version"), std::vector<std::string>{ "1" });
        CHECK_EQ(worldText(fixture.read(robot, "isaac:version")), std::vector<std::string>{ "1" });
    }
    const auto two = intern(fixture.stageId, "2");
    // The stage path, as a stopped context writes.
    fixture.state.reset();
    outcomes.push_back(std::to_string(setPrimAttributeValues(fixture.stageId, robot, "isaac:version", ids({ two }))[0]));
    try
    {
        setPrimAttributeValues(fixture.stageId, robot, "isaac:version", std::vector<std::string>{ "text" });
        outcomes.push_back("text accepted");
    }
    catch (const std::invalid_argument& error)
    {
        outcomes.push_back(error.what());
    }
    outcomes.push_back(std::to_string(setPrimAttributeValues(fixture.stageId, robot, "isaac:version", ids({ two }))[0]));
    // The World State path, through its layout cache, as a paused context writes.
    auto created = WorldState::create(fixture.stageId);
    REQUIRE(created.hasValue());
    fixture.state = std::move(created.getValue());
    fixture.floor = fixture.state->getWriteFloor().getValue();
    if (readFirst)
    {
        CHECK_EQ(worldText(fixture.read(robot, "isaac:version")), std::vector<std::string>{ "2" });
    }
    for (const auto& values :
         { interfaces::Values(ids({ two })), interfaces::Values(interfaces::Values::StringList{ "text" }),
           interfaces::Values(ids({ two })) })
    {
        const auto written = fixture.publish(robot, "isaac:version", values);
        outcomes.push_back(written ? "accepted" : written.getError().message);
    }
    outcomes.push_back(getStoredPrimAttributeTypeName(fixture.stageId, "/Robot", "isaac:version"));
    const auto groups = nativeGroups(fixture.stageId, robot, "isaac:version");
    REQUIRE_EQ(groups.size(), 1);
    outcomes.push_back(std::to_string(static_cast<int>(groups.front().first)));
    outcomes.push_back(std::to_string(hasPrimAttributeValue(fixture.stageId, "/Robot", "isaac:version-type")));
    return outcomes;
}

} // namespace

TEST_SUITE("isaacsim.usd.ovstage.declared_strings")
{
    TEST_CASE("A stage read presents declared string names as text, and keeps other strings as ids")
    {
        const int64_t stageId = importStageFromString(g_kStage);
        REQUIRE(stageId >= 0);

        CHECK_EQ(scalars(stageId, { "/Robot", "/Empty" }, "isaac:description"),
                 std::vector<std::string>{ "robot", "second" });
        CHECK_EQ(scalars(stageId, { "/Robot" }, "isaac:namespace"), std::vector<std::string>{ "" });
        CHECK_EQ(scalars(stageId, { "/Contact", "/Imu" }, "omni:sensor:modelName"),
                 std::vector<std::string>{ "MyContact", "MyImu" });
        CHECK_EQ(arrays(stageId, { "/Robot", "/Empty", "/Blank", "/Ragged" }, "isaac:changelog"),
                 std::vector<std::vector<std::string>>{ { "a", "bb" }, {}, { "" }, { "", "x", "yyy" } });

        // An undeclared string keeps its population layout: dictionary ids.
        const auto label = getPrimAttributeValues(stageId, { "/Robot" }, "label");
        REQUIRE_UNARY(std::holds_alternative<array::Array>(label));
        CHECK_EQ(std::get<array::Array>(label).dtype(), array::Dtype::UInt64());
        // A declared name populated in the other rank stays ids: the declared rank applies to id rows.
        const auto wrongRank = getPrimAttributeValues(stageId, { "/WrongRank" }, "isaac:changelog");
        REQUIRE_UNARY(std::holds_alternative<array::Array>(wrongRank));

        closeStage(stageId);
    }

    TEST_CASE("The type query names declared strings as text, and writers' type query names the stored layout")
    {
        const int64_t stageId = importStageFromString(g_kStage);
        REQUIRE(stageId >= 0);
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Robot", "isaac:description"), "string");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Robot", "isaac:changelog"), "string[]");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Lidar", "omni:sensor:modelName"), "string");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Robot", "label"), "uint64");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/WrongRank", "isaac:changelog"), "uint64");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Number", "isaac:version"), "float");
        CHECK_EQ(getStoredPrimAttributeTypeName(stageId, "/Robot", "isaac:description"), "uint64");
        CHECK_EQ(getStoredPrimAttributeTypeName(stageId, "/Robot", "isaac:changelog"), "uint64[]");
        CHECK_EQ(getStoredPrimAttributeTypeName(stageId, "/Number", "isaac:version"), "float");
        closeStage(stageId);
    }

    TEST_CASE("Byte string and dictionary id groups of a declared name read as one string, in either order")
    {
        const int64_t stageId = importStageFromString(g_kGroupStage);
        REQUIRE(stageId >= 0);
        for (const auto& [path, text] : { std::pair{ "/Fresh", "fresh" }, std::pair{ "/Fresh2", "fresh2" } })
        {
            REQUIRE_UNARY(createPrimAttribute(stageId, path, "isaac:description", "string"));
            REQUIRE_UNARY(
                setPrimAttributeValues(stageId, { path }, "isaac:description", std::vector<std::string>{ text }).front());
        }

        // The fixture holds what the read must join: a byte group of two rows and id groups, in path order. OVStage
        // gives each id row its own group when one read mixes layouts.
        using Groups = std::vector<std::pair<ovstage_attribute_semantic_t, size_t>>;
        const std::vector<std::string> bytesFirst{ "/Fresh", "/Fresh2", "/First", "/Second", "/Third" };
        const std::vector<std::string> idsFirst{ "/Third", "/Second", "/First", "/Fresh2", "/Fresh" };
        const Groups bytesGroups{ { OVSTAGE_SEMANTIC_STRING, 2 },
                                  { OVSTAGE_SEMANTIC_NONE, 1 },
                                  { OVSTAGE_SEMANTIC_NONE, 1 },
                                  { OVSTAGE_SEMANTIC_NONE, 1 } };
        const Groups idsGroups{ { OVSTAGE_SEMANTIC_NONE, 1 },
                                { OVSTAGE_SEMANTIC_NONE, 1 },
                                { OVSTAGE_SEMANTIC_NONE, 1 },
                                { OVSTAGE_SEMANTIC_STRING, 2 } };
        REQUIRE_EQ(nativeGroups(stageId, bytesFirst, "isaac:description"), bytesGroups);
        REQUIRE_EQ(nativeGroups(stageId, idsFirst, "isaac:description"), idsGroups);

        CHECK_EQ(scalars(stageId, bytesFirst, "isaac:description"),
                 std::vector<std::string>{ "fresh", "fresh2", "first", "second", "third" });
        CHECK_EQ(scalars(stageId, idsFirst, "isaac:description"),
                 std::vector<std::string>{ "third", "second", "first", "fresh2", "fresh" });
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Fresh", "isaac:description"), "string");
        closeStage(stageId);
    }

    TEST_CASE("A declared name beside a number is refused as different types, without row details")
    {
        const int64_t stageId = importStageFromString(g_kStage);
        REQUIRE(stageId >= 0);
        try
        {
            getPrimAttributeValues(stageId, { "/Robot", "/Number" }, "isaac:version");
            FAIL("a declared string beside a float was read");
        }
        catch (const interfaces::StatusError& error)
        {
            CHECK_EQ(error.getStatus().code, interfaces::StatusCode::eInvalidArgument);
            CHECK_EQ(error.getStatus().details.count("incompatible_rows"), 0);
        }
        closeStage(stageId);
    }

    TEST_CASE("A string and a token under a declared name, on prims without its schema, read as the first defined")
    {
        // Population names a column by its first definition, so the second prim's value takes the first one's type.
        for (const bool stringFirst : { true, false })
        {
            CAPTURE(stringFirst);
            const std::string first = stringFirst ? "string" : "token";
            const std::string second = stringFirst ? "token" : "string";
            const std::string usd = "#usda 1.0\ndef Xform \"A\"\n{\n    custom " + first +
                                    " isaac:description = \"a\"\n}\ndef Xform \"B\"\n{\n    custom " + second +
                                    " isaac:description = \"b\"\n}\n";
            const int64_t stageId = importStageFromString(usd);
            REQUIRE(stageId >= 0);
            for (const auto& order : { std::vector<std::string>{ "/A", "/B" }, std::vector<std::string>{ "/B", "/A" } })
            {
                CAPTURE(order.front());
                const auto expected =
                    order.front() == "/A" ? std::vector<std::string>{ "a", "b" } : std::vector<std::string>{ "b", "a" };
                CHECK_EQ(scalars(stageId, order, "isaac:description"), expected);
            }
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/B", "isaac:description"), first);
            closeStage(stageId);
        }
    }

    TEST_CASE("Relationship targets and a token array under one name are refused as different types")
    {
        // Relationship targets have no presented type name, so they join a token array only in the same layout and
        // semantic, as before.
        const int64_t stageId = importStageFromString(R"usd(#usda 1.0
def Xform "Robot"
{
}
def Xform "A"
{
    rel target = </Robot>
}
def Xform "B"
{
    custom token[] target = ["x", "y"]
}
)usd");
        REQUIRE(stageId >= 0);
        for (const auto& order : { std::vector<std::string>{ "/A", "/B" }, std::vector<std::string>{ "/B", "/A" } })
        {
            CAPTURE(order.front());
            CHECK_EQ(thrownCode([&] { getPrimAttributeValues(stageId, order, "target"); }),
                     interfaces::StatusCode::eInvalidArgument);
        }
        closeStage(stageId);
    }

    TEST_CASE("A declared string id that names nothing is refused; id zero reads as empty text")
    {
        const int64_t stageId = importStageFromString(g_kStage);
        REQUIRE(stageId >= 0);
        const uint64_t unmapped = intern(stageId, "a1:last") + 1000;
        REQUIRE_UNARY(setPrimAttributeValues(stageId, { "/Robot" }, "isaac:version", ids({ unmapped })).front());
        std::string message;
        CHECK_EQ(thrownCode([&] { getPrimAttributeValues(stageId, { "/Robot" }, "isaac:version"); }, &message),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_NE(message.find("not a string id"), std::string::npos);

        REQUIRE_UNARY(setPrimAttributeValues(stageId, { "/Robot" }, "isaac:version", ids({ 0 })).front());
        CHECK_EQ(scalars(stageId, { "/Robot" }, "isaac:version"), std::vector<std::string>{ "" });

        // An undeclared id column keeps the number, whatever it holds.
        REQUIRE_UNARY(setPrimAttributeValues(stageId, { "/Robot" }, "label", ids({ unmapped })).front());
        const auto label = getPrimAttributeValues(stageId, { "/Robot" }, "label");
        REQUIRE_UNARY(std::holds_alternative<array::Array>(label));
        CHECK_EQ(std::get<array::Array>(label).reshape(array::Shape{ 1 }).get<std::vector<uint64_t>>(),
                 std::vector<uint64_t>{ unmapped });
        closeStage(stageId);
    }

    TEST_CASE("World State reads present declared strings on every read kind, and tables refuse them as tokens")
    {
        Fixture fixture;
        const std::vector<std::string> robots{ "/Robot", "/Empty" };
        CHECK_EQ(worldText(fixture.read(robots, "isaac:description")), std::vector<std::string>{ "robot", "second" });
        CHECK_EQ(worldText(fixture.read({ "/Contact", "/Lidar" }, "omni:sensor:modelName")),
                 std::vector<std::string>{ "MyContact", "MyLidar" });
        const auto changelog = fixture.read(robots, "isaac:changelog");
        REQUIRE(changelog.hasValue());
        CHECK_EQ(changelog.getValue().getTypeName().value_or(""), "string_array");
        CHECK_EQ(std::get<interfaces::Values::NestedStringList>(changelog.getValue().getStorage()),
                 interfaces::Values::NestedStringList{ { "a", "bb" }, {} });
        const auto label = fixture.read({ "/Robot" }, "label");
        REQUIRE(label.hasValue());
        CHECK_UNARY(std::holds_alternative<array::Array>(label.getValue().getStorage()));
        CHECK_FALSE(label.getValue().getTypeName().has_value());

        // Timestamped, changed since and change reads.
        const auto before = fixture.floor;
        REQUIRE(fixture.publish(
            { "/Robot" }, "isaac:description", interfaces::Values(ids({ intern(fixture.stageId, "new") }))));
        std::vector<uint64_t> ordinals;
        CHECK_EQ(
            worldText(fixture.read({ "/Robot" }, "isaac:description", &ordinals)), std::vector<std::string>{ "new" });
        CHECK_EQ(ordinals, std::vector<uint64_t>{ fixture.floor });
        const auto changed = fixture.state->readAttributes(robots, { "isaac:description" }, fixture.floor, before);
        REQUIRE(changed.hasValue());
        CHECK_EQ(changed.getValue().front().paths, std::vector<std::string>{ "/Robot" });
        CHECK_EQ(worldText(changed.getValue().front().values), std::vector<std::string>{ "new" });
        const auto rows =
            fixture.state->readAttributes(robots, { "isaac:description", "isaac:changelog" }, fixture.floor);
        REQUIRE(rows.hasValue());
        CHECK_EQ(worldText(rows.getValue()[0].values), std::vector<std::string>{ "new", "second" });
        const auto changes =
            fixture.state->readChanges(before, fixture.floor, {}, std::vector<std::string>{ "isaac:description" });
        REQUIRE(changes.hasValue());
        REQUIRE_EQ(changes.getValue().size(), 1);
        CHECK_EQ(worldText(changes.getValue().front().values), std::vector<std::string>{ "new" });

        // Tables and arrays refuse text; the current-table fast path declines rather than copy ids.
        const auto table =
            fixture.state->readAttributeArrays(interfaces::Query(robots), { "isaac:description" }, fixture.floor);
        REQUIRE_FALSE(table.hasValue());
        CHECK_EQ(table.getError().code, interfaces::StatusCode::eNotSupported);
        CHECK_FALSE(fixture.state->readCurrentColumns({ "/Robot" }, { "isaac:description" }).has_value());
        const auto labels = fixture.state->readCurrentColumns({ "/Robot" }, { "label" });
        REQUIRE(labels.has_value());
        CHECK_UNARY(labels->columns.front().rows.front().has_value());
        CHECK_UNARY(fixture.state
                        ->readAttributeArrays(
                            interfaces::Query(std::vector<std::string>{ "/Robot" }), { "label" }, fixture.floor)
                        .hasValue());
    }

    TEST_CASE("A declared name beside a number fails a World State read without row details")
    {
        Fixture fixture;
        const auto mixed = fixture.read({ "/Robot", "/Number" }, "isaac:version");
        REQUIRE_FALSE(mixed.hasValue());
        CHECK_EQ(mixed.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(mixed.getError().details.count("incompatible_rows"), 0);
    }

    TEST_CASE("Writes after a declared-name read behave as without one, and the stored column stays ids")
    {
        const auto withRead = writeOutcomes(true);
        const auto withoutRead = writeOutcomes(false);
        CHECK_EQ(withRead, withoutRead);
        REQUIRE_EQ(withRead.size(), 9);
        CHECK_EQ(withRead[0], "1");
        CHECK_NE(withRead[1].find("does not hold text"), std::string::npos);
        CHECK_EQ(withRead[2], "1");
        CHECK_EQ(withRead[3], "accepted");
        CHECK_NE(withRead[4], "accepted");
        CHECK_EQ(withRead[5], "accepted");
        CHECK_EQ(withRead[6], "uint64");
        CHECK_EQ(withRead[7], std::to_string(static_cast<int>(OVSTAGE_SEMANTIC_NONE)));
        CHECK_EQ(withRead[8], "0");
    }

    TEST_CASE("Reading declared names interns no more than reading undeclared strings")
    {
        // Each read interns what any read of its layout does; a declared name adds nothing. Dictionary ids continue
        // across stages, so the reads are measured by how many ids they take.
        const auto idsTaken = [](const std::string& scalar, const std::string& array)
        {
            Fixture fixture;
            const auto before = intern(fixture.stageId, "a1:interned:before:" + scalar);
            CHECK_UNARY(fixture.read({ "/Robot" }, scalar).hasValue());
            CHECK_UNARY(fixture.read({ "/Robot" }, array).hasValue());
            getPrimAttributeValues(fixture.stageId, { "/Robot" }, scalar);
            getPrimAttributeValues(fixture.stageId, { "/Robot" }, array);
            return intern(fixture.stageId, "a1:interned:after:" + scalar) - before;
        };
        CHECK_EQ(idsTaken("isaac:description", "isaac:changelog"), idsTaken("label", "notes"));
    }
}
