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

// Internal native read helpers; the module does not export them. NameTable.cpp is compiled into this test binary by
// its own test.
#include "../../src/details/NameTable.hpp"
#include "../../src/details/WorldStateNative.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/AppliedSchemas.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{
/**
 * @brief Test seam that WorldState befriends: a readCurrentColumns() with the structure that counts the columns it
 * copies, and one through a native selection of its own.
 */
struct CurrentColumnsAccess
{
    static std::optional<CurrentTable> read(const WorldState& state,
                                            const std::vector<std::string>& paths,
                                            const std::vector<std::string>& attributes,
                                            size_t& copiedColumns)
    {
        return state._readCurrentColumns(paths, attributes, true, true, &copiedColumns);
    }

    static std::optional<CurrentTable> readUncached(const WorldState& state,
                                                    const std::vector<std::string>& paths,
                                                    const std::vector<std::string>& attributes)
    {
        return state._readCurrentColumns(paths, attributes, true, false, nullptr);
    }
};
} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim

namespace
{

/** @brief A USD value type and two values of it, written to /A and /B. */
struct Sample
{
    std::string type;
    std::string first;
    std::string second;
};

/** @brief Every numeric USD value type, with values; `string` is stored as dictionary ids, which read as numbers. */
std::vector<Sample> samples()
{
    std::vector<Sample> result{
        { "bool", "1", "0" },
        { "uchar", "3", "250" },
        { "int", "-3", "7" },
        { "uint", "3", "4000000000" },
        { "int64", "-9000000000", "5" },
        // Above 2^53, so a conversion through double would change it.
        { "uint64", "18446744073709551615", "9007199254740993" },
        { "half", "0.5", "-2.25" },
        { "float", "1.5", "-0.25" },
        { "double", "1.25", "3.5" },
        { "timecode", "12", "13.5" },
        { "string", "\"abc\"", "\"de\"" },
        { "matrix2d", "((1, 2), (3, 4))", "((5, 6), (7, 8))" },
        { "matrix3d", "((1, 2, 3), (4, 5, 6), (7, 8, 9))", "((1, 0, 0), (0, 1, 0), (0, 0, 1))" },
        { "matrix4d", "((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (1, 2, 3, 1))",
          "((2, 0, 0, 0), (0, 2, 0, 0), (0, 0, 2, 0), (4, 5, 6, 1))" },
        { "frame4d", "((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (1, 2, 3, 1))",
          "((2, 0, 0, 0), (0, 2, 0, 0), (0, 0, 2, 0), (4, 5, 6, 1))" },
    };
    const auto tuple = [](int count, double base)
    {
        std::string text = "(";
        for (int index = 0; index < count; ++index)
        {
            text += (index ? ", " : "") + std::to_string(base + index);
        }
        return text + ")";
    };
    for (const int count : { 2, 3, 4 })
    {
        const auto suffix = std::to_string(count);
        result.push_back({ "int" + suffix, tuple(count, 1), tuple(count, -4) });
        for (const char* kind : { "half", "float", "double" })
        {
            result.push_back({ kind + suffix, tuple(count, 0.5), tuple(count, -1.5) });
        }
    }
    for (const char letter : { 'h', 'f', 'd' })
    {
        result.push_back({ std::string("quat") + letter, "(1, 0, 0, 0)", "(0.5, 0.5, 0.5, 0.5)" });
        for (const auto& [role, count] : std::vector<std::pair<std::string, int>>{ { "point3", 3 },
                                                                                   { "vector3", 3 },
                                                                                   { "normal3", 3 },
                                                                                   { "color3", 3 },
                                                                                   { "color4", 4 },
                                                                                   { "texCoord2", 2 },
                                                                                   { "texCoord3", 3 } })
        {
            result.push_back({ role + letter, tuple(count, 0.25), tuple(count, 2.5) });
        }
    }
    return result;
}

/**
 * @brief Stage with /A and /B holding every type fixed (`s_`), as ragged arrays (`a_`), as arrays of one length
 * (`q_`) and as empty arrays (`e_`); /C holding none of them; Cubes /Cube and /Box with pinned extents; text,
 * tokens and assets; and a column that only some prims hold.
 */
struct Fixture
{
    Fixture()
    {
        std::string a, b;
        for (const auto& sample : samples())
        {
            const auto& type = sample.type;
            a += "    custom " + type + " s_" + type + " = " + sample.first + "\n";
            b += "    custom " + type + " s_" + type + " = " + sample.second + "\n";
            a += "    custom " + type + "[] a_" + type + " = [" + sample.first + ", " + sample.second + "]\n";
            b += "    custom " + type + "[] a_" + type + " = [" + sample.second + ", " + sample.first + ", " +
                 sample.first + "]\n";
            a += "    custom " + type + "[] q_" + type + " = [" + sample.first + ", " + sample.second + "]\n";
            b += "    custom " + type + "[] q_" + type + " = [" + sample.second + ", " + sample.first + "]\n";
            a += "    custom " + type + "[] e_" + type + " = []\n";
            b += "    custom " + type + "[] e_" + type + " = []\n";
            numeric.push_back("s_" + type);
            numeric.push_back("a_" + type);
            numeric.push_back("q_" + type);
            numeric.push_back("e_" + type);
        }
        const std::string text =
            "#usda 1.0\n"
            "def \"A\"\n{\n" +
            a + "    custom token kind = \"left\"\n    custom asset model = @./a.usd@\n}\n" + "def \"B\"\n{\n" + b +
            "    custom token kind = \"right\"\n    custom float sparse = 4\n}\n"
            "def \"C\"\n{\n    custom float sparse = 5\n}\n"
            "def Cube \"Cube\"\n{\n    float3[] extent = [(-1, -1, -1), (1, 1, 1)]\n}\n"
            "def Cube \"Box\"\n{\n    float3[] extent = [(-2, -1, -3), (2, 1, 3)]\n}\n";
        stageId = importStageFromString(text);
        REQUIRE(stageId >= 0);
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        state = std::move(created.getValue());
    }

    ~Fixture()
    {
        state.reset();
        closeStage(stageId);
    }

    int64_t stageId = -1;
    std::unique_ptr<WorldState> state;
    std::vector<std::string> numeric;
};

/** @brief The row a stage read of the prim alone gives, as its first row, or no value for a prim without a value. */
std::optional<array::Array> readAlone(int64_t stageId, const std::string& path, const std::string& attribute)
{
    if (!hasPrimAttributeValue(stageId, path, attribute))
    {
        return std::nullopt;
    }
    const auto values = getPrimAttributeValues(stageId, { path }, attribute);
    const auto* numbers = std::get_if<array::Array>(&values);
    REQUIRE_MESSAGE(numbers, attribute);
    return numbers->at(0);
}

/** @brief The type name a stage lookup of the prim's attribute gives, empty for a prim without a value. */
std::string typeAlone(int64_t stageId, const std::string& path, const std::string& attribute)
{
    try
    {
        return getPrimAttributeTypeName(stageId, path, attribute);
    }
    catch (const isaacsim::common::exceptions::AttributeNameError&)
    {
        return {};
    }
}

/** @brief Whether two rows have the same element type, shape and bytes. */
bool sameRow(const array::Array& left, const array::Array& right)
{
    if (!(left.dtype() == right.dtype()) || left.shape() != right.shape())
    {
        return false;
    }
    const auto a = left.contiguous();
    const auto b = right.contiguous();
    return a.nbytes() == b.nbytes() && std::memcmp(a.data(), b.data(), a.nbytes()) == 0;
}

/** @brief Checks that each row and type name equals what a stage read and lookup of the prim alone give. */
void checkAgainstStageReads(int64_t stageId,
                            const std::vector<std::string>& paths,
                            const std::vector<std::string>& attributes,
                            const CurrentTable& table)
{
    const auto& columns = table.columns;
    REQUIRE_EQ(columns.size(), attributes.size());
    for (size_t column = 0; column < attributes.size(); ++column)
    {
        const auto& read = columns[column];
        CHECK_EQ(read.attribute, attributes[column]);
        REQUIRE_EQ(read.rows.size(), paths.size());
        REQUIRE_EQ(read.typeNames.size(), paths.size());
        for (size_t row = 0; row < paths.size(); ++row)
        {
            INFO(attributes[column], " at ", paths[row]);
            const auto expected = readAlone(stageId, paths[row], attributes[column]);
            REQUIRE_EQ(read.rows[row].has_value(), expected.has_value());
            if (expected)
            {
                CHECK_EQ(read.rows[row]->shape(), expected->shape());
                CHECK_EQ(read.rows[row]->dtype(), expected->dtype());
                CHECK_UNARY(sameRow(*read.rows[row], *expected));
            }
            CHECK_EQ(read.typeNames[row], typeAlone(stageId, paths[row], attributes[column]));
        }
    }
    // The prims' structure is read only for a column with an empty row, and is what the getters give each prim.
    const bool emptyRow = std::any_of(
        columns.begin(), columns.end(),
        [](const CurrentColumn& column)
        { return std::any_of(column.rows.begin(), column.rows.end(), [](const auto& row) { return !row; }); });
    CHECK_UNARY(emptyRow || !table.structure);
    if (table.structure)
    {
        REQUIRE_EQ(table.structure->types.size(), paths.size());
        REQUIRE_EQ(table.structure->applied.size(), paths.size());
        for (size_t row = 0; row < paths.size(); ++row)
        {
            INFO(paths[row]);
            CHECK_EQ(table.structure->types[row], getTypeName(stageId, paths[row]));
            CHECK_EQ(table.structure->applied[row], getAppliedSchemas(stageId, paths[row]));
        }
    }
}

/** @brief Whether two tables have the same columns, rows, type names and prims' structure. */
bool sameTable(const CurrentTable& left, const CurrentTable& right)
{
    if (left.columns.size() != right.columns.size())
    {
        return false;
    }
    for (size_t column = 0; column < left.columns.size(); ++column)
    {
        const auto& a = left.columns[column];
        const auto& b = right.columns[column];
        if (a.attribute != b.attribute || a.typeNames != b.typeNames || a.rows.size() != b.rows.size())
        {
            return false;
        }
        for (size_t row = 0; row < a.rows.size(); ++row)
        {
            if (a.rows[row].has_value() != b.rows[row].has_value() ||
                (a.rows[row] && !sameRow(*a.rows[row], *b.rows[row])))
            {
                return false;
            }
        }
    }
    if (left.structure.has_value() != right.structure.has_value())
    {
        return false;
    }
    return !left.structure ||
           (left.structure->types == right.structure->types && left.structure->applied == right.structure->applied);
}

/**
 * @brief Counts a stage's native reads and path queries while it lives, by wrapping the stage's native calls.
 * @details One object at a time; the stage must outlive it.
 */
class NativeCalls
{
public:
    explicit NativeCalls(int64_t stageId) : m_instance(static_cast<ovstage_instance_t*>(getStagePtr(stageId)))
    {
        REQUIRE(m_instance);
        s_native = m_instance->data_plane.vtable;
        s_reads = 0;
        s_queries = 0;
        s_releases = 0;
        m_counting = *s_native;
        m_counting.read_attributes = [](ovstage_data_plane_context_t* context, ovstage_query_handle_t query,
                                        const ovx_token_t* attributes, size_t count, ovstage_ordinal_range_t range,
                                        ovstage_read_handle_t* read)
        {
            ++s_reads;
            return s_native->read_attributes(context, query, attributes, count, range, read);
        };
        m_counting.query_from_path_list =
            [](ovstage_data_plane_context_t* context, ovx_primpath_list_t list, ovstage_query_handle_t* query)
        {
            ++s_queries;
            return s_native->query_from_path_list(context, list, query);
        };
        m_counting.release_query = [](ovstage_data_plane_context_t* context, ovstage_query_handle_t query)
        {
            ++s_releases;
            return s_native->release_query(context, query);
        };
        m_instance->data_plane.vtable = &m_counting;
    }

    ~NativeCalls()
    {
        if (m_instance)
        {
            m_instance->data_plane.vtable = s_native;
        }
    }

    /** @brief Leave the stage's native calls as they are, for a stage that closed. */
    void forget()
    {
        m_instance = nullptr;
    }

    NativeCalls(const NativeCalls&) = delete;
    NativeCalls& operator=(const NativeCalls&) = delete;

    /** @brief Native reads since the last reset(). */
    size_t reads() const
    {
        return s_reads;
    }

    /** @brief Native path queries created since the last reset(). */
    size_t queries() const
    {
        return s_queries;
    }

    /** @brief Native queries released since the last reset(). */
    size_t releases() const
    {
        return s_releases;
    }

    /** @brief Restart the counts. */
    void reset()
    {
        s_reads = 0;
        s_queries = 0;
        s_releases = 0;
    }

private:
    static inline const ovstage_data_plane_vtable_t* s_native = nullptr;
    static inline size_t s_reads = 0;
    static inline size_t s_queries = 0;
    static inline size_t s_releases = 0;
    ovstage_instance_t* m_instance;
    ovstage_data_plane_vtable_t m_counting{};
};

/** @brief The schema names of one prim's row in a column of a native read group. */
struct SchemaRow
{
    /** @brief Whether the column is `usd-schemas`, rather than `usd-metadata:apiSchemas`. */
    bool registered = false;
    std::vector<ovx_token_t> tokens;
};

/**
 * @brief Reads a prim's two applied-schema columns alone, in one native read, as getAppliedSchemas() reads them.
 * @param[in] stageId Stage.
 * @param[in] path The prim.
 * @param[in] authoredFirst Ask for `usd-metadata:apiSchemas` before `usd-schemas`.
 * @return For each native group that holds a row of the prim, its rows in column order.
 */
std::vector<std::vector<SchemaRow>> readSchemaGroups(int64_t stageId, const std::string& path, bool authoredFirst)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    auto* dictionary = ovstage_get_path_dictionary(instance);
    details::NameTable names;
    const details::NativePathQuery query(instance, names, { path });
    const auto registered = names.token(dictionary, "usd-schemas");
    std::array<ovx_token_t, 2> tokens{ registered, names.token(dictionary, "usd-metadata:apiSchemas") };
    if (authoredFirst)
    {
        std::swap(tokens[0], tokens[1]);
    }
    details::RetainedRead read(instance);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    details::complete(
        instance,
        ovstage_read_attributes(instance, query.handle(), tokens.data(), tokens.size(), range, read.getHandleSlot()),
        "Read applied schemas", true);
    std::vector<std::vector<SchemaRow>> groups;
    while (const auto* group = read.nextGroup())
    {
        std::vector<SchemaRow> rows;
        for (size_t column = 0; column < group->column_count; ++column)
        {
            const auto view = isaacsim::common::ovstage::readColumnView(*group, group->columns[column]);
            SchemaRow row{ view.attribute.raw_id == registered.raw_id, {} };
            if (isaacsim::common::ovstage::forEachAppliedSchema(
                    view, 0, [&](ovx_token_t token) { row.tokens.push_back(token); }))
            {
                rows.push_back(std::move(row));
            }
        }
        if (!rows.empty())
        {
            groups.push_back(std::move(rows));
        }
    }
    return groups;
}

/** @brief Writes one float per path natively at an ordinal, without sealing it. */
void writeNatively(int64_t stageId, const std::vector<std::string>& paths, const std::string& name, uint64_t ordinal)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::vector<ovx_string_t> strings;
    for (const auto& path : paths)
    {
        strings.push_back({ path.data(), path.size() });
    }
    ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
    REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, strings.data(), strings.size(), &list).status ==
            OVX_API_SUCCESS);
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    REQUIRE(ovstage_query_from_path_list(instance, list, &query) == OVSTAGE_OK);
    std::vector<float> values(paths.size(), 10.f);
    int64_t shape = static_cast<int64_t>(values.size());
    DLTensor tensor{};
    tensor.data = values.data();
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = { kDLFloat, 32, 1 };
    tensor.shape = &shape;
    ovstage_write_data_t data{};
    data.tensors = &tensor;
    data.tensor_count = 1;
    const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { name.data(), name.size() } };
    const auto written = ovstage_write_attribute(instance, query, attribute, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT);
    REQUIRE(written.status == OVSTAGE_OK);
    ovstage_wait_op(instance, written.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
    ovstage_release_op(instance, written.op_index);
    const auto released = ovstage_release_query(instance, query);
    ovstage_wait_op(instance, released.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
    ovstage_release_op(instance, released.op_index);
    path_dictionary_release_path_list_reference(dictionary, list);
}

} // namespace

TEST_SUITE("isaacsim.usd.ovstage.tests")
{
    TEST_CASE("Current columns lay out every stored type as a stage read of each prim alone")
    {
        Fixture fixture;
        for (const auto& paths :
             std::vector<std::vector<std::string>>{ { "/A", "/B" }, { "/B", "/A" }, { "/A" }, { "/C", "/B", "/A" } })
        {
            auto columns = fixture.state->readCurrentColumns(paths, fixture.numeric, true);
            REQUIRE(columns.has_value());
            checkAgainstStageReads(fixture.stageId, paths, fixture.numeric, *columns);
        }
        // A pinned extent reads as the float3[] points its value reads as; a sparse column leaves its holes.
        const std::vector<std::string> paths{ "/Box", "/A", "/Cube", "/C", "/B" };
        const std::vector<std::string> attributes{ "extent", "sparse", "s_float" };
        auto columns = fixture.state->readCurrentColumns(paths, attributes, true);
        REQUIRE(columns.has_value());
        checkAgainstStageReads(fixture.stageId, paths, attributes, *columns);
        CHECK_EQ(columns->columns.front().rows[0]->shape(), array::Shape({ 2, 3 }));
        CHECK_EQ(columns->columns.front().typeNames[0], "float3[]");
        CHECK_FALSE(columns->columns[1].rows[0].has_value());
        // Rows are copies: a later write leaves them as read, and they outlive the stage.
        REQUIRE(
            setPrimAttributeValues(fixture.stageId, { "/B" }, "sparse", array::Array(std::vector<float>{ 9.f })).front());
        CHECK_EQ(columns->columns[1].rows[4]->get<std::vector<float>>(), std::vector<float>{ 4.f });
        auto row = columns->columns[1].rows[3];
        fixture.state.reset();
        closeStage(fixture.stageId);
        fixture.stageId = -1;
        CHECK_EQ(row->get<std::vector<float>>(), std::vector<float>{ 5.f });
    }

    TEST_CASE("Current columns of many prims in a shuffled order equal stage reads of each prim alone")
    {
        // Seeded: prims hold ragged arrays, empty arrays and scalars on random subsets.
        std::mt19937 random(20261201);
        std::string text = "#usda 1.0\n";
        std::vector<std::string> paths;
        for (int index = 0; index < 1100; ++index)
        {
            const auto name = "P" + std::to_string(index);
            paths.push_back("/" + name);
            text += "def \"" + name + "\"\n{\n";
            if (random() % 10 < 7)
            {
                text += "    custom float3[] samples = [";
                const auto length = random() % 4;
                for (unsigned element = 0; element < length; ++element)
                {
                    text += (element ? ", (" : "(") + std::to_string(index) + ", " + std::to_string(element) + ", 1)";
                }
                text += "]\n";
            }
            if (random() % 2)
            {
                text += "    custom int flag = " + std::to_string(index) + "\n";
            }
            text += "}\n";
        }
        const auto stageId = importStageFromString(text);
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            std::shuffle(paths.begin(), paths.end(), random);
            const std::vector<std::string> attributes{ "samples", "flag" };
            auto columns = state->readCurrentColumns(paths, attributes, true);
            REQUIRE(columns.has_value());
            REQUIRE(columns->structure.has_value());
            checkAgainstStageReads(stageId, paths, attributes, *columns);
        }
        closeStage(stageId);
    }

    TEST_CASE("Current columns decline what a stage read of each prim does not give as stored numbers")
    {
        Fixture fixture;
        auto& state = *fixture.state;
        const auto declines = [&](const std::vector<std::string>& paths, const std::vector<std::string>& attributes)
        { return !state.readCurrentColumns(paths, attributes, true).has_value(); };
        // A plain request is served, so each decline below comes from its one difference.
        CHECK_FALSE(declines({ "/A", "/B" }, { "s_float", "sparse" }));
        // Text, tokens and assets, alone or with a numeric column.
        CHECK_UNARY(declines({ "/A", "/B" }, { "kind" }));
        CHECK_UNARY(declines({ "/A", "/B" }, { "s_float", "kind" }));
        CHECK_UNARY(declines({ "/A" }, { "model" }));
        // Selections a stage read refuses or that hold no prim.
        CHECK_UNARY(declines({ "/A", "/Missing" }, { "s_float" }));
        CHECK_UNARY(declines({ "/", "/A" }, { "s_float" }));
        CHECK_UNARY(declines({ "/A", "/A" }, { "s_float" }));
        CHECK_UNARY(declines({ "/A.s_float" }, { "s_float" }));
        CHECK_UNARY(declines({ "/A{variant=x}" }, { "s_float" }));
        CHECK_UNARY(declines({ "A" }, { "s_float" }));
        CHECK_UNARY(declines({}, { "s_float" }));
        CHECK_UNARY(declines({ "/A" }, {}));
        // Names a stage read takes elsewhere, or that name other names.
        CHECK_UNARY(declines({ "/A" }, { "s_float", "s_float" }));
        CHECK_UNARY(declines({ "/A" }, { "" }));
        CHECK_UNARY(declines({ "/A" }, { "usd-prim-type" }));
        CHECK_UNARY(declines({ "/A" }, { "s_*" }));
        // A name and its type record name.
        CHECK_UNARY(declines({ "/A" }, { "s_float", "s_float-type" }));
        // A prim that declares the type without a value reads as that type, unlike a prim without the attribute; a
        // declaration with a value reads as the value.
        for (const auto* path : { "/A", "/C" })
        {
            REQUIRE(createPrimAttribute(fixture.stageId, path, "declared", "float"));
        }
        REQUIRE(
            setPrimAttributeValues(fixture.stageId, { "/A" }, "declared", array::Array(std::vector<float>{ 1.f })).front());
        CHECK_UNARY(declines({ "/A", "/C" }, { "declared" }));
        CHECK_UNARY(declines({ "/C" }, { "declared" }));
        CHECK_FALSE(declines({ "/A", "/B" }, { "declared" }));
        REQUIRE(
            setPrimAttributeValues(fixture.stageId, { "/C" }, "declared", array::Array(std::vector<float>{ 2.f })).front());
        auto declared = state.readCurrentColumns({ "/A", "/C" }, { "declared" }, true);
        REQUIRE(declared.has_value());
        checkAgainstStageReads(fixture.stageId, { "/A", "/C" }, { "declared" }, *declared);
        // A name that holds several arrays per prim on any prim of the stage, whose native column holds sequence
        // tokens.
        auto floor = state.getWriteFloor().getValue();
        REQUIRE(state
                    .write("/B", "image",
                           interfaces::Values(interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }) }),
                           floor + 1)
                    .hasValue());
        REQUIRE(state.advanceWriteFloor(floor + 1).hasValue());
        CHECK_UNARY(declines({ "/A", "/B" }, { "image" }));
        CHECK_UNARY(declines({ "/A" }, { "s_float", "image" }));
        CHECK_FALSE(declines({ "/A" }, { "s_float" }));
    }

    TEST_CASE("Current columns read the latest sealed values and decline an unsealed change of a selected attribute")
    {
        Fixture fixture;
        auto& state = *fixture.state;
        // An idle write is read at once.
        REQUIRE(
            setPrimAttributeValues(fixture.stageId, { "/C" }, "sparse", array::Array(std::vector<float>{ 6.f })).front());
        auto current = state.readCurrentColumns({ "/C" }, { "sparse" }, true);
        REQUIRE(current.has_value());
        CHECK_EQ(current->columns.front().rows[0]->get<std::vector<float>>(), std::vector<float>{ 6.f });
        // A native write that is not sealed yet fails the native read of its attribute where it wrote, but not of
        // other attributes or prims.
        const auto ordinal = state.getWriteFloor().getValue() + 1;
        writeNatively(fixture.stageId, { "/B", "/C" }, "sparse", ordinal);
        CHECK_FALSE(state.readCurrentColumns({ "/B", "/C" }, { "sparse" }, true).has_value());
        CHECK_FALSE(state.readCurrentColumns({ "/A", "/B" }, { "s_float", "sparse" }, true).has_value());
        CHECK_UNARY(state.readCurrentColumns({ "/A", "/B" }, { "s_float" }, true).has_value());
        CHECK_UNARY(state.readCurrentColumns({ "/A" }, { "s_float", "sparse" }, true).has_value());
        REQUIRE(state.advanceWriteFloor(ordinal).hasValue());
        current = state.readCurrentColumns({ "/B", "/C" }, { "sparse" }, true);
        REQUIRE(current.has_value());
        checkAgainstStageReads(fixture.stageId, { "/B", "/C" }, { "sparse" }, *current);
        CHECK_EQ(current->columns.front().rows[0]->get<std::vector<float>>(), std::vector<float>{ 10.f });
    }

    TEST_CASE("An unsealed change of a selected prim's applied schemas declines only a table that reads the structure")
    {
        const auto stageId = importStageFromString(
            "#usda 1.0\ndef Xform \"A\"\n{\n    custom float v = 1\n}\n"
            "def Xform \"B\" (prepend apiSchemas = [\"MadeUpAPI\"])\n{\n"
            "    custom float v = 2\n}\ndef Xform \"C\"\n{\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            const auto next = state->getWriteFloor().getValue() + 1;
            REQUIRE(state
                        ->write(std::vector<std::string>{ "/B" }, "usd-metadata:apiSchemas",
                                interfaces::Values(interfaces::Values::NestedStringList{ { "OtherAPI" } }), next)
                        .hasValue());
            const std::vector<std::string> dense{ "/A", "/B" };
            const std::vector<std::string> sparse{ "/A", "/B", "/C" };
            NativeCalls calls(stageId);
            // Every prim holds a value: the structure is not read, so its change does not decline the table.
            const auto full = state->readCurrentColumns(dense, { "v" }, true);
            REQUIRE(full.has_value());
            CHECK_EQ(calls.reads(), 1);
            CHECK_FALSE(full->structure.has_value());
            checkAgainstStageReads(stageId, dense, { "v" }, *full);
            // A prim without a value is read alone to confirm it; the structure's read then fails on the change, which
            // declines the table; a caller that does not ask for the structure is served.
            calls.reset();
            CHECK_FALSE(state->readCurrentColumns(sparse, { "v" }, true).has_value());
            CHECK_EQ(calls.reads(), 3);
            const auto unstructured = state->readCurrentColumns(sparse, { "v" });
            REQUIRE(unstructured.has_value());
            checkAgainstStageReads(stageId, sparse, { "v" }, *unstructured);
            // Sealed, both are served, with the schemas written.
            REQUIRE(state->advanceWriteFloor(next).hasValue());
            REQUIRE(state->readCurrentColumns(dense, { "v" }, true).has_value());
            const auto structured = state->readCurrentColumns(sparse, { "v" }, true);
            REQUIRE(structured.has_value());
            REQUIRE(structured->structure.has_value());
            checkAgainstStageReads(stageId, sparse, { "v" }, *structured);
            const auto& applied = structured->structure->applied[1];
            CHECK_NE(std::find(applied.begin(), applied.end(), "OtherAPI"), applied.end());
        }
        closeStage(stageId);
    }

    TEST_CASE("A removed attribute and a removed and redefined prim read as stage reads of each prim give them")
    {
        Fixture fixture;
        auto& state = *fixture.state;
        REQUIRE(removePrimAttribute(fixture.stageId, "/B", "sparse"));
        const std::vector<std::string> paths{ "/A", "/B", "/C" };
        auto columns = state.readCurrentColumns(paths, { "sparse" }, true);
        REQUIRE(columns.has_value());
        checkAgainstStageReads(fixture.stageId, paths, { "sparse" }, *columns);
        CHECK_FALSE(columns->columns.front().rows[1].has_value());
        REQUIRE(removePrim(fixture.stageId, "/C"));
        CHECK_FALSE(state.readCurrentColumns(paths, { "sparse" }, true).has_value());
        definePrim(fixture.stageId, "/C", "Xform");
        columns = state.readCurrentColumns(paths, { "sparse", "s_float" }, true);
        REQUIRE(columns.has_value());
        checkAgainstStageReads(fixture.stageId, paths, { "sparse", "s_float" }, *columns);
        CHECK_FALSE(columns->columns.front().rows[2].has_value());
    }

    TEST_CASE("Current columns give a present prim's empty array row that the native read leaves out beside other layouts")
    {
        // /P7, a Cube, authors displayColor as half[], which population stores as an empty color3f[]; /R7, a Cube, as
        // double3[], stored as a color3f[] of one element. /P1 and /P10 hold a color3f[], /P5 a vector3d[], /FS a
        // float and /CS a color3f; /X holds no displayColor.
        const auto stageId = importStageFromString(
            "#usda 1.0\n"
            "def Cube \"P7\"\n{\n    half[] primvars:displayColor = [0.5, 0.25]\n}\n"
            "def Cube \"R7\"\n{\n    double3[] primvars:displayColor = [(1, 2, 3)]\n}\n"
            "def Xform \"P1\"\n{\n    color3f[] primvars:displayColor = [(1, 2, 3)]\n}\n"
            "def Xform \"P5\"\n{\n    vector3d[] primvars:displayColor = [(4, 5, 6), (7, 8, 9)]\n}\n"
            "def Xform \"P10\"\n{\n    color3f[] primvars:displayColor = [(0, 1, 0), (1, 0, 1)]\n}\n"
            "def Xform \"FS\"\n{\n    float primvars:displayColor = 1\n}\n"
            "def Xform \"CS\"\n{\n    color3f primvars:displayColor = (1, 2, 3)\n}\n"
            "def Xform \"X\"\n{\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            const std::vector<std::string> attributes{ "primvars:displayColor" };
            // Served or declined, never different from a stage read; these are served, as the stage reads give them.
            for (const auto& paths : std::vector<std::vector<std::string>>{
                     { "/P7", "/P1", "/P10" }, { "/P7" }, { "/P1", "/P5", "/P10" }, { "/P7", "/X" }, { "/X", "/P1", "/P5" } })
            {
                INFO(paths.front(), " ", paths.back());
                const auto table = state->readCurrentColumns(paths, attributes, true);
                REQUIRE(table.has_value());
                checkAgainstStageReads(stageId, paths, attributes, *table);
            }
            // The native read leaves /P7's row out beside another layout, as it does beside a scalar or a one-element
            // array; the read gives the row or declines.
            for (const auto& paths : std::vector<std::vector<std::string>>{ { "/P7", "/P1", "/P5" },
                                                                            { "/P10", "/P7", "/P5" },
                                                                            { "/P7", "/P5" },
                                                                            { "/P5", "/P7" },
                                                                            { "/P7", "/FS" },
                                                                            { "/P7", "/CS" },
                                                                            { "/P7", "/R7", "/FS" },
                                                                            { "/P7", "/X", "/FS" } })
            {
                INFO(paths.front(), " ", paths.back());
                const auto table = state->readCurrentColumns(paths, attributes, true);
                if (table)
                {
                    checkAgainstStageReads(stageId, paths, attributes, *table);
                }
                CHECK_FALSE(table.has_value());
            }
        }
        closeStage(stageId);
    }

    TEST_CASE("Current columns give the empty row that the native read leaves out beside empty arrays of other layouts")
    {
        const auto stageId = importStageFromString(
            "#usda 1.0\n"
            "def Cube \"P7\"\n{\n    half[] primvars:displayColor = [0.5, 0.25]\n}\n"
            "def Xform \"E1\"\n{\n    float[] primvars:displayColor = []\n}\n"
            "def Xform \"ED\"\n{\n    double[] primvars:displayColor = []\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            const std::vector<std::string> paths{ "/P7", "/E1", "/ED" };
            const auto table = state->readCurrentColumns(paths, { "primvars:displayColor" }, true);
            if (table)
            {
                checkAgainstStageReads(stageId, paths, { "primvars:displayColor" }, *table);
            }
            CHECK_FALSE(table.has_value());
        }
        closeStage(stageId);
    }

    TEST_CASE("Current columns give the empty row that the native read leaves out beside two layouts of another name")
    {
        // /PI and /SA store `scales` in two layouts (a half[] population turns into an empty array of each), /FS a
        // float.
        const auto stageId = importStageFromString(
            "#usda 1.0\n"
            "def PointInstancer \"PI\"\n{\n    half[] scales = [0.5, 0.25]\n}\n"
            "def SkelAnimation \"SA\"\n{\n    half[] scales = [0.5, 0.25]\n}\n"
            "def Xform \"FS\"\n{\n    custom float scales = 1\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            const std::vector<std::string> paths{ "/PI", "/SA", "/FS" };
            const auto table = state->readCurrentColumns(paths, { "scales" }, true);
            if (table)
            {
                checkAgainstStageReads(stageId, paths, { "scales" }, *table);
            }
            CHECK_FALSE(table.has_value());
        }
        closeStage(stageId);
    }

    TEST_CASE("Current columns share one native query among the sparse columns that miss the same prims")
    {
        Fixture fixture;
        // /C holds none of the fixture's columns: every column reads /C alone, through one query for all of them.
        NativeCalls calls(fixture.stageId);
        const std::vector<std::string> paths{ "/A", "/B", "/C" };
        const auto table = details::CurrentColumnsAccess::readUncached(*fixture.state, paths, fixture.numeric);
        REQUIRE(table.has_value());
        CHECK_GT(fixture.numeric.size(), 200u);
        CHECK_EQ(calls.queries(), 2u);
        CHECK_EQ(calls.reads(), 1 + fixture.numeric.size() + 1);
        checkAgainstStageReads(fixture.stageId, paths, fixture.numeric, *table);
        // Every column missing the whole selection reads it again through the selection's own query.
        calls.reset();
        const std::vector<std::string> only{ "/C" };
        const auto none = details::CurrentColumnsAccess::readUncached(*fixture.state, only, { "sparse", "s_float" });
        REQUIRE(none.has_value());
        CHECK_EQ(calls.queries(), 1u);
    }

    TEST_CASE("Current columns serve a column that only some prims hold, in several layouts")
    {
        // Float on /A, double on /B, none on /C: the prim without a value is read alone and found to hold none.
        const auto stageId = importStageFromString(
            "#usda 1.0\ndef Xform \"A\"\n{\n    custom float v = 1\n}\n"
            "def Xform \"B\"\n{\n    custom double v = 2\n}\ndef Xform \"C\"\n{\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            const std::vector<std::string> paths{ "/A", "/B", "/C" };
            const auto table = state->readCurrentColumns(paths, { "v" }, true);
            REQUIRE(table.has_value());
            checkAgainstStageReads(stageId, paths, { "v" }, *table);
            CHECK_FALSE(table->columns.front().rows[2].has_value());
        }
        closeStage(stageId);
    }

    TEST_CASE("Current columns tell the prims that exist from the values' own read, and read a full table once")
    {
        // Seeded: prims are removed, redefined, defined and written between reads of random selections, forward and
        // reversed; each read declines exactly when a selected prim is missing.
        std::string text = "#usda 1.0\n";
        std::vector<std::string> pool;
        for (int index = 0; index < 12; ++index)
        {
            pool.push_back("/P" + std::to_string(index));
            if (index < 8)
            {
                text += "def Xform \"P" + std::to_string(index) +
                        "\"\n{\n    custom float v = " + std::to_string(index) + "\n}\n";
            }
        }
        const auto stageId = importStageFromString(text);
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            NativeCalls calls(stageId);
            std::mt19937 random(20261202);
            size_t served = 0;
            size_t declined = 0;
            size_t sparse = 0;
            for (int step = 0; step < 300; ++step)
            {
                const auto& path = pool[random() % pool.size()];
                const bool exists = isPrimValid(stageId, path);
                switch (random() % 3)
                {
                case 0:
                    if (exists)
                    {
                        REQUIRE(removePrim(stageId, path));
                    }
                    break;
                case 1:
                    if (!exists)
                    {
                        definePrim(stageId, path, "Xform");
                    }
                    break;
                default:
                    if (exists)
                    {
                        // A redefined prim holds no `v` until it is created.
                        createPrimAttribute(stageId, path, "v", "float");
                        REQUIRE(setPrimAttributeValues(stageId, { path }, "v",
                                                       array::Array(std::vector<float>{ static_cast<float>(step) }))
                                    .front());
                    }
                    break;
                }
                // One to four prims, in a random order.
                auto selection = pool;
                std::shuffle(selection.begin(), selection.end(), random);
                selection.resize(1 + random() % 4);
                const bool allPresent = std::all_of(selection.begin(), selection.end(),
                                                    [&](const std::string& prim) { return isPrimValid(stageId, prim); });
                calls.reset();
                const auto table = state->readCurrentColumns(selection, { "v" }, true);
                const auto reads = calls.reads();
                INFO("step ", step);
                REQUIRE_EQ(table.has_value(), allPresent);
                if (!table)
                {
                    // The values' read tells the missing prim; nothing else is read.
                    CHECK_EQ(reads, 1);
                    ++declined;
                    continue;
                }
                ++served;
                // One read gives values and prims; a column with an empty row adds a read of those prims alone and one
                // of the prims' structure.
                const auto& rows = table->columns.front().rows;
                const bool full = std::all_of(rows.begin(), rows.end(), [](const auto& row) { return row.has_value(); });
                CHECK_EQ(reads, full ? 1 : 3);
                sparse += full ? 0 : 1;
                checkAgainstStageReads(stageId, selection, { "v" }, *table);
                // A caller that does not ask for the structure skips its read.
                calls.reset();
                const auto unstructured = state->readCurrentColumns(selection, { "v" });
                CHECK_EQ(calls.reads(), full ? 1 : 2);
                REQUIRE(unstructured.has_value());
                CHECK_FALSE(unstructured->structure.has_value());
                checkAgainstStageReads(stageId, selection, { "v" }, *unstructured);
            }
            CHECK_GT(served, 20);
            CHECK_GT(declined, 20);
            CHECK_GT(sparse, 5);
        }
        closeStage(stageId);
    }

    TEST_CASE("Current columns give each prim's type and applied schemas as the getters give them, in their order")
    {
        const auto stageId = importStageFromString(R"(#usda 1.0
def RenderVar "Var"
{
    custom float v = 1
}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "CollectionAPI:foo", "MadeUpAPI"])
{
    custom float v = 2
}
def DomeLight "Dome"
{
}
def "Typeless" (prepend apiSchemas = ["ShapingAPI"])
{
}
def Xform "Frame"
{
    custom float v = 3
}
def Cube "Ordered" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
}
)");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            // An untyped ancestor that definePrim() creates, a type no schema registers, and a prim that a native
            // write of a new pair creates without a type row.
            definePrim(stageId, "/Made/Deep", "Cube");
            definePrim(stageId, "/Odd", "NotARegisteredType");
            const auto floor = state->getWriteFloor().getValue();
            writeNatively(stageId, { "/Written" }, "v", floor + 1);
            REQUIRE(state->advanceWriteFloor(floor + 1).hasValue());
            const std::vector<std::string> paths{ "/Var",  "/Body",      "/Dome", "/Typeless", "/Frame",
                                                  "/Made", "/Made/Deep", "/Odd",  "/Written",  "/Ordered" };
            // `w` is held by no prim, so every read gives the structure.
            const std::vector<std::string> attributes{ "v", "w" };
            const auto check = [&](std::vector<std::string> selection, bool structured)
            {
                for (int order = 0; order < 2; ++order)
                {
                    const auto table = state->readCurrentColumns(selection, attributes, true);
                    REQUIRE(table.has_value());
                    CHECK_EQ(table->structure.has_value(), structured);
                    checkAgainstStageReads(stageId, selection, attributes, *table);
                    std::reverse(selection.begin(), selection.end());
                }
            };
            check(paths, true);
            for (const auto& path : paths)
            {
                check({ path }, true);
            }
            // Edits after the import that write both schema columns: a single-apply schema, a removal, and a
            // multiple-apply instance.
            REQUIRE(applyApi(stageId, "/Frame", "PhysicsMassAPI"));
            REQUIRE(removeApi(stageId, "/Body", "MadeUpAPI"));
            REQUIRE(applyApi(stageId, "/Body", "CollectionAPI", std::string("bar")));
            REQUIRE(applyApi(stageId, "/Written", "PhysicsRigidBodyAPI"));
            check(paths, true);
            // A live retype, and the removal of one column of a prim's schemas, which leaves the other's.
            REQUIRE(
                setPrimAttributeValues(stageId, { "/Frame" }, "usd-prim-type", std::vector<std::string>{ "Cube" }).front());
            REQUIRE(removePrimAttribute(stageId, "/Body", "usd-metadata:apiSchemas"));
            REQUIRE(removePrimAttribute(stageId, "/Typeless", "usd-schemas"));
            check(paths, true);
            // A write of the authored names alone, which lists them in another order than the registered ones.
            const auto next = state->getWriteFloor().getValue() + 1;
            const auto authored = state->write(std::vector<std::string>{ "/Ordered" }, "usd-metadata:apiSchemas",
                                               interfaces::Values(interfaces::Values::NestedStringList{
                                                   { "MadeUpAPI", "PhysicsMassAPI", "PhysicsRigidBodyAPI" } }),
                                               next);
            REQUIRE_MESSAGE(authored.hasValue(), (authored ? std::string() : authored.getError().message));
            REQUIRE(state->advanceWriteFloor(next).hasValue());
            check(paths, true);

            // Seeded edits of both columns between reads of random selections.
            const std::vector<std::pair<std::string, std::optional<std::string>>> schemas{
                { "PhysicsRigidBodyAPI", std::nullopt }, { "PhysicsMassAPI", std::nullopt },
                { "MadeUpAPI", std::nullopt },           { "ShapingAPI", std::nullopt },
                { "CollectionAPI", std::string("a") },   { "CollectionAPI", std::string("b") }
            };
            const std::vector<std::string> edited{ "/Var",       "/Body", "/Dome",   "/Typeless",
                                                   "/Made/Deep", "/Odd",  "/Written" };
            size_t structured = 0;
            for (const unsigned seed : { 1u, 2u, 3u })
            {
                std::mt19937 random(seed);
                for (int step = 0; step < 25; ++step)
                {
                    const auto& prim = edited[random() % edited.size()];
                    const auto& [schema, instance] = schemas[random() % schemas.size()];
                    if (random() % 2)
                    {
                        applyApi(stageId, prim, schema, instance);
                    }
                    else
                    {
                        removeApi(stageId, prim, schema, instance);
                    }
                    std::vector<std::string> selection;
                    for (const auto& path : edited)
                    {
                        if (random() % 2)
                        {
                            selection.push_back(path);
                        }
                    }
                    if (selection.empty())
                    {
                        continue;
                    }
                    if (random() % 2)
                    {
                        std::reverse(selection.begin(), selection.end());
                    }
                    INFO("seed ", seed, " step ", step);
                    const auto table = state->readCurrentColumns(selection, attributes, true);
                    REQUIRE(table.has_value());
                    structured += table->structure ? 1 : 0;
                    checkAgainstStageReads(stageId, selection, attributes, *table);
                }
            }
            CHECK_GT(structured, 30);
        }
        closeStage(stageId);
    }

    TEST_CASE(
        "A prim's two applied-schema columns read alone come in one group in the order asked, which the table's "
        "structure merges as the getter does")
    {
        // A read of several prims returns the two columns in groups of their own, so the table's structure merges them
        // by column: `usd-schemas`, then authored names it does not list. That equals getAppliedSchemas() because the
        // getter's read of one prim returns both in one group, in the order asked.
        const auto stageId = importStageFromString(R"(#usda 1.0
def Cube "Both" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "MadeUpAPI"])
{
}
def Xform "Multi" (prepend apiSchemas = ["CollectionAPI:foo"])
{
}
def Cube "Overlap" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
}
def Xform "Edited" (prepend apiSchemas = ["MadeUpAPI"])
{
}
)");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            // A multiple-apply instance; authored names that the registered ones overlap, listed in another order; and
            // an authored column removed and written again by an apply.
            REQUIRE(applyApi(stageId, "/Multi", "CollectionAPI", std::string("bar")));
            const auto next = state->getWriteFloor().getValue() + 1;
            REQUIRE(state
                        ->write(std::vector<std::string>{ "/Overlap" }, "usd-metadata:apiSchemas",
                                interfaces::Values(interfaces::Values::NestedStringList{
                                    { "MadeUpAPI", "PhysicsMassAPI", "PhysicsRigidBodyAPI" } }),
                                next)
                        .hasValue());
            REQUIRE(state->advanceWriteFloor(next).hasValue());
            REQUIRE(removePrimAttribute(stageId, "/Edited", "usd-metadata:apiSchemas"));
            REQUIRE(applyApi(stageId, "/Edited", "PhysicsMassAPI"));
            const std::vector<std::string> paths{ "/Both", "/Multi", "/Overlap", "/Edited" };
            auto* dictionary = ovstage_get_path_dictionary(static_cast<ovstage_instance_t*>(getStagePtr(stageId)));
            std::vector<std::vector<std::string>> merged;
            for (const auto& path : paths)
            {
                INFO(path);
                for (const bool authoredFirst : { false, true })
                {
                    const auto groups = readSchemaGroups(stageId, path, authoredFirst);
                    REQUIRE_EQ(groups.size(), 1);
                    REQUIRE_EQ(groups.front().size(), 2);
                    CHECK_EQ(groups.front()[0].registered, !authoredFirst);
                    CHECK_EQ(groups.front()[1].registered, authoredFirst);
                }
                // Both columns list names, so the order of the merge shows.
                const auto rows = readSchemaGroups(stageId, path, false).front();
                REQUIRE_FALSE(rows[0].tokens.empty());
                REQUIRE_FALSE(rows[1].tokens.empty());
                std::vector<std::string> names;
                for (const auto& row : rows)
                {
                    for (const auto token : row.tokens)
                    {
                        const auto name = details::resolveToken(dictionary, token);
                        if (std::find(names.begin(), names.end(), name) == names.end())
                        {
                            names.push_back(name);
                        }
                    }
                }
                CHECK_EQ(names, getAppliedSchemas(stageId, path));
                merged.push_back(std::move(names));
            }
            // A read of the prims together, in both orders, gives each prim's merge in the structure.
            auto selection = paths;
            for (int order = 0; order < 2; ++order)
            {
                const auto table = state->readCurrentColumns(selection, { "w" }, true);
                REQUIRE(table.has_value());
                REQUIRE(table->structure.has_value());
                for (size_t row = 0; row < selection.size(); ++row)
                {
                    INFO(selection[row]);
                    const auto at = std::find(paths.begin(), paths.end(), selection[row]) - paths.begin();
                    CHECK_EQ(table->structure->applied[row], merged[static_cast<size_t>(at)]);
                }
                std::reverse(selection.begin(), selection.end());
            }
        }
        closeStage(stageId);
    }

    TEST_CASE("Current columns decide every decline before they copy a value")
    {
        Fixture fixture;
        auto& state = *fixture.state;
        REQUIRE(createPrimAttribute(fixture.stageId, "/C", "declared", "float"));
        size_t copied = 0;
        // A prim with a declared type and no value, in a column after columns that hold values.
        CHECK_FALSE(details::CurrentColumnsAccess::read(
                        state, { "/A", "/B", "/C" }, { "a_double4", "q_matrix4d", "s_float", "declared" }, copied)
                        .has_value());
        CHECK_EQ(copied, 0);
        // A missing prim.
        CHECK_FALSE(details::CurrentColumnsAccess::read(state, { "/A", "/Missing" }, { "s_float" }, copied).has_value());
        CHECK_EQ(copied, 0);
        // A served table copies each column that holds a value once.
        const auto served = details::CurrentColumnsAccess::read(
            state, { "/A", "/B", "/C" }, { "a_double4", "q_matrix4d", "sparse", "kept" }, copied);
        REQUIRE(served.has_value());
        CHECK_EQ(copied, 3);
        checkAgainstStageReads(
            fixture.stageId, { "/A", "/B", "/C" }, { "a_double4", "q_matrix4d", "sparse", "kept" }, *served);
    }

    TEST_CASE("Kept selections read each list as a fresh query does, across changes of the prims and their attributes")
    {
        // Seeded: a pool of prims, some nested, that are removed (a parent apart from its descendants), redefined (also
        // with new ancestors), retyped, written, declared, stripped of an attribute and given schemas, while the stage
        // refuses to close, between reads of more lists than the stage keeps, so lists are kept, hit and evicted. Every
        // read, served or declined, is the read of a native selection made for it alone, and the per-prim reads tell
        // which.
        std::string text = "#usda 1.0\n";
        std::vector<std::string> pool;
        for (int index = 0; index < 4; ++index)
        {
            pool.push_back("/Q" + std::to_string(index));
            text += "def Xform \"Q" + std::to_string(index) + "\"\n{\n    custom float v = " + std::to_string(index) +
                    "\n}\n";
        }
        text +=
            "def Xform \"R\"\n{\n    custom float v = 4\n    def Xform \"S\"\n    {\n        custom float v = 5\n    }\n"
            "    def Xform \"T\"\n    {\n        def Xform \"U\"\n        {\n            custom float v = 6\n"
            "        }\n    }\n}\n";
        for (const char* path : { "/R", "/R/S", "/R/T", "/R/T/U" })
        {
            pool.push_back(path);
        }
        const auto stageId = importStageFromString(text);
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            // A second World State of the stage shares its kept selections.
            auto other = WorldState::create(stageId).getValue();
            NativeCalls calls(stageId);
            std::mt19937 random(20261203);
            // Sixteen different lists, twice the eight the stage keeps.
            std::vector<std::vector<std::string>> lists;
            while (lists.size() < 16)
            {
                auto list = pool;
                std::shuffle(list.begin(), list.end(), random);
                list.resize(1 + random() % 4);
                if (std::find(lists.begin(), lists.end(), list) == lists.end())
                {
                    lists.push_back(std::move(list));
                }
            }
            const std::vector<std::string> attributes{ "v", "w" };
            // A prim that declares a type for an attribute without a value declines, as the stage functions read it.
            const auto declaresOnly = [&](const std::string& prim)
            {
                return std::any_of(attributes.begin(), attributes.end(),
                                   [&](const std::string& attribute) {
                                       return !hasPrimAttributeValue(stageId, prim, attribute) &&
                                              !typeAlone(stageId, prim, attribute).empty();
                                   });
            };
            size_t hits = 0;
            size_t misses = 0;
            size_t served = 0;
            size_t declinedPresent = 0;
            size_t refusedCloses = 0;
            for (int step = 0; step < 600; ++step)
            {
                const auto& path = pool[random() % pool.size()];
                const bool exists = isPrimValid(stageId, path);
                switch (random() % 10)
                {
                case 0:
                    if (exists)
                    {
                        REQUIRE(removePrim(stageId, path));
                    }
                    break;
                case 1:
                    if (!exists)
                    {
                        // A nested prim's missing ancestors are defined with it.
                        definePrim(stageId, path, "Xform");
                    }
                    break;
                case 2:
                    if (exists)
                    {
                        createPrimAttribute(stageId, path, "v", "float");
                        REQUIRE(setPrimAttributeValues(stageId, { path }, "v",
                                                       array::Array(std::vector<float>{ static_cast<float>(step) }))
                                    .front());
                    }
                    break;
                case 3:
                    if (exists)
                    {
                        const auto& attribute = attributes[random() % attributes.size()];
                        if (hasPrimAttributeValue(stageId, path, attribute))
                        {
                            removePrimAttribute(stageId, path, attribute);
                        }
                        else if (!typeAlone(stageId, path, attribute).empty())
                        {
                            REQUIRE(setPrimAttributeValues(
                                        stageId, { path }, attribute, array::Array(std::vector<float>{ 0.5f }))
                                        .front());
                        }
                        else
                        {
                            createPrimAttribute(stageId, path, attribute, "float");
                        }
                    }
                    break;
                case 4:
                    if (exists)
                    {
                        applyApi(stageId, path, random() % 2 ? "PhysicsRigidBodyAPI" : "MadeUpAPI");
                    }
                    break;
                case 5:
                    if (exists)
                    {
                        REQUIRE(setPrimAttributeValues(stageId, { path }, "usd-prim-type",
                                                       std::vector<std::string>{ random() % 2 ? "Xform" : "Scope" })
                                    .front());
                    }
                    break;
                case 6:
                {
                    // A native upsert of a new pair, which may create the prim.
                    const auto floor = state->getWriteFloor().getValue();
                    writeNatively(stageId, { path }, "v", floor + 1);
                    REQUIRE(state->advanceWriteFloor(floor + 1).hasValue());
                    break;
                }
                case 7:
                    // A parent goes without its descendants; a deep prim brings its missing ancestors.
                    if (isPrimValid(stageId, "/R"))
                    {
                        REQUIRE(removePrim(stageId, "/R"));
                    }
                    else
                    {
                        definePrim(stageId, isPrimValid(stageId, "/R/T/U") ? "/R" : "/R/T/U", "Xform");
                    }
                    break;
                case 8:
                {
                    // A close that exclusive use or a hold refuses leaves the stage and its kept selections.
                    auto holder = WorldState::create(stageId).getValue();
                    if (random() % 2)
                    {
                        REQUIRE(holder->beginExclusiveUse().hasValue());
                    }
                    else
                    {
                        REQUIRE(holder->holdStageOpen().hasValue());
                    }
                    REQUIRE_FALSE(closeStage(stageId));
                    ++refusedCloses;
                    break;
                }
                default:
                    break;
                }
                const auto& list = lists[random() % lists.size()];
                const auto& reader = random() % 2 ? *state : *other;
                const bool allPresent = std::all_of(
                    list.begin(), list.end(), [&](const std::string& prim) { return isPrimValid(stageId, prim); });
                const bool expected = allPresent && std::none_of(list.begin(), list.end(), declaresOnly);
                calls.reset();
                const auto table = reader.readCurrentColumns(list, attributes, true);
                const auto queries = calls.queries();
                calls.reset();
                const auto fresh = details::CurrentColumnsAccess::readUncached(reader, list, attributes);
                // A read creates the native query of its list, and one of the prims without a row, to read them alone;
                // the uncached read tells those, as it makes the same reads of the same state.
                const auto alone = calls.queries() - 1;
                CHECK_GE(calls.queries(), 1);
                // A kept list creates no native query; a list read first, or again after its eviction, creates one.
                CHECK_GE(queries, alone);
                CHECK_LE(queries, alone + 1);
                (queries == alone ? hits : misses) += 1;
                INFO("step ", step);
                REQUIRE_EQ(table.has_value(), expected);
                REQUIRE_EQ(fresh.has_value(), expected);
                if (!table)
                {
                    declinedPresent += allPresent ? 1 : 0;
                    continue;
                }
                ++served;
                checkAgainstStageReads(stageId, list, attributes, *table);
                CHECK_UNARY(sameTable(*table, *fresh));
            }
            MESSAGE("served ", served, ", declined with every prim present ", declinedPresent, ", hits ", hits,
                    ", misses ", misses, ", refused closes ", refusedCloses);
            // Each way is taken often, so the comparisons cover served and declined reads, kept and new selections.
            CHECK_GT(served, 120);
            CHECK_GT(declinedPresent, 40);
            CHECK_GT(hits, 200);
            CHECK_GT(misses, 100);
            CHECK_GT(refusedCloses, 40);
        }
        closeStage(stageId);
    }

    TEST_CASE("Kept selections stay with a stage that refuses to close, which reads them without a new native query")
    {
        const auto stageId = importStageFromString(
            "#usda 1.0\ndef \"A\"\n{\n    custom float v = 1\n}\ndef \"B\"\n{\n    custom float v = 2\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            const std::vector<std::string> paths{ "/B", "/A" };
            REQUIRE(state->readCurrentColumns(paths, { "v" }).has_value());
            NativeCalls calls(stageId);
            const auto readKept = [&]
            {
                calls.reset();
                const auto table = state->readCurrentColumns(paths, { "v" });
                REQUIRE(table.has_value());
                CHECK_EQ(calls.queries(), 0);
                CHECK_EQ(calls.releases(), 0);
                checkAgainstStageReads(stageId, paths, { "v" }, *table);
            };
            auto holder = WorldState::create(stageId).getValue();
            REQUIRE(holder->beginExclusiveUse().hasValue());
            CHECK_FALSE(closeStage(stageId));
            readKept();
            holder->endExclusiveUse();
            REQUIRE(holder->holdStageOpen().hasValue());
            CHECK_FALSE(closeStage(stageId));
            readKept();
        }
        CHECK_UNARY(closeStage(stageId));
    }

    TEST_CASE("Kept selections are released when the stage closes, also while a World State of it lives")
    {
        // The native queries the stage releases when it closes, after reading some lists or none.
        const auto releasesAtClose = [](size_t lists)
        {
            const auto stageId = importStageFromString(
                "#usda 1.0\ndef \"A\"\n{\n    custom float v = 1\n}\ndef \"B\"\n{\n"
                "    custom float v = 2\n}\ndef \"C\"\n{\n}\n");
            REQUIRE(stageId >= 0);
            auto state = WorldState::create(stageId).getValue();
            const std::vector<std::vector<std::string>> selections{ { "/A" }, { "/B", "/A" }, { "/A", "/B", "/C" } };
            for (size_t index = 0; index < lists; ++index)
            {
                REQUIRE(state->readCurrentColumns(selections[index], { "v" }).has_value());
                REQUIRE(state->readCurrentColumns(selections[index], { "v" }).has_value());
            }
            auto calls = std::make_unique<NativeCalls>(stageId);
            closeStage(stageId);
            const auto released = calls->releases();
            // The stage is gone, so its native calls are not restored.
            calls->forget();
            // The World State outlives the stage and releases no native query of it.
            state.reset();
            return released;
        };
        const auto none = releasesAtClose(0);
        CHECK_EQ(releasesAtClose(3), none + 3);
        // The same paths on a new stage read through a new native query.
        const auto stageId = importStageFromString("#usda 1.0\ndef \"A\"\n{\n    custom float v = 3\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            NativeCalls calls(stageId);
            const auto table = state->readCurrentColumns({ "/A" }, { "v" });
            REQUIRE(table.has_value());
            CHECK_EQ(calls.queries(), 1);
            checkAgainstStageReads(stageId, { "/A" }, { "v" }, *table);
        }
        closeStage(stageId);
    }

    TEST_CASE("Two readers of one kept selection read while another thread defines and removes prims")
    {
        const auto stageId = importStageFromString(
            "#usda 1.0\ndef \"A\"\n{\n    custom float v = 1\n}\ndef \"B\"\n{\n    custom float v = 2\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto first = WorldState::create(stageId).getValue();
            auto second = WorldState::create(stageId).getValue();
            const std::vector<std::string> paths{ "/B", "/A" };
            REQUIRE(first->readCurrentColumns(paths, { "v" }).has_value());
            std::atomic<bool> done{ false };
            std::atomic<int> served{ 0 };
            std::atomic<int> wrong{ 0 };
            const auto read = [&](const WorldState& state)
            {
                while (!done)
                {
                    const auto table = state.readCurrentColumns(paths, { "v" });
                    if (!table)
                    {
                        continue;
                    }
                    ++served;
                    const auto& rows = table->columns.front().rows;
                    if (!rows[0] || !rows[1] || rows[0]->get<std::vector<float>>() != std::vector<float>{ 2.f } ||
                        rows[1]->get<std::vector<float>>() != std::vector<float>{ 1.f })
                    {
                        ++wrong;
                    }
                }
            };
            auto firstReader = std::async(std::launch::async, read, std::cref(*first));
            auto secondReader = std::async(std::launch::async, read, std::cref(*second));
            // Declared after the readers, so it stops them before their futures wait, also when the writer throws.
            struct StopReaders
            {
                std::atomic<bool>& done;
                ~StopReaders()
                {
                    done = true;
                }
            } stop{ done };
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
            for (int round = 0; round < 200 && std::chrono::steady_clock::now() < deadline; ++round)
            {
                const auto path = "/X" + std::to_string(round % 5);
                definePrim(stageId, path, "Xform");
                removePrim(stageId, path);
            }
            done = true;
            REQUIRE(firstReader.wait_until(deadline) == std::future_status::ready);
            REQUIRE(secondReader.wait_until(deadline) == std::future_status::ready);
            // A reader that threw fails the test.
            firstReader.get();
            secondReader.get();
            CHECK_GT(served.load(), 0);
            CHECK_EQ(wrong.load(), 0);
        }
        closeStage(stageId);
    }
}
