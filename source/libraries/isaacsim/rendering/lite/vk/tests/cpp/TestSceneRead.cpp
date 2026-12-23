// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "provider/source/attribute_reader.h"
#include "provider/source/attribute_snapshot.h"
#include "provider/source/column_value_view.h"
#include "provider/source/numeric_snapshot_read.h"
#include "provider/source/public_stage_paths.h"
#include "provider/source/read_column.h"
#include "provider/source/scene_attribute_view.h"
#include "provider/source/scene_read_context.h"

#include <doctest/doctest.h>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using ovr::source::NumericSnapshotRead;
using ovr::source::PulledColumn;
using ovr::source::PulledScene;

struct SnapshotFixture
{
    ovstage_instance_t* stage = nullptr;
    std::optional<NumericSnapshotRead> snapshot;

    SnapshotFixture()
    {
        ovstage_instance_desc_t description{};
        REQUIRE(ovstage_create_instance(&description, &stage) == OVSTAGE_OK);
        std::string scene =
            "#usda 1.0\ndef Mesh \"Root\" {\n"
            " float[] primvars:displayOpacity = [1]\n point3f[] points = [";
        for (size_t index = 0; index < 64; ++index)
        {
            scene += index ? ", (1, 1, 1)" : "(1, 1, 1)";
        }
        scene += "]\n}\n";
        ovstage_population_desc_t population{};
        population.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
        const auto opened = ovstage_population_open_usd_from_string_with_desc(
            stage, { scene.data(), scene.size() }, 1, 0, &population, 1);
        REQUIRE(opened.status == OVSTAGE_OK);
        REQUIRE(ovstage_population_wait_op(stage, opened.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        ovstage_write_floor_desc_t floor{};
        floor.ordinal = 1;
        floor.scope = OVSTAGE_SCOPE_ALL;
        const auto sealed = ovstage_advance_write_floor(stage, &floor);
        REQUIRE(sealed.status == OVSTAGE_OK);
        REQUIRE(ovstage_wait_op(stage, sealed.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        REQUIRE(ovstage_release_op(stage, sealed.op_index) == OVSTAGE_OK);
        snapshot = NumericSnapshotRead::acquireAll(stage, 1);
        REQUIRE(snapshot.has_value());
    }

    ~SnapshotFixture()
    {
        snapshot.reset();
        if (stage)
        {
            ovstage_destroy_instance(stage);
        }
    }

    PulledColumn column(const char* name) const
    {
        const ovx_string_t text{ name, std::strlen(name) };
        ovx_token_t token = OVX_INVALID_TOKEN;
        REQUIRE(path_dictionary_create_tokens_from_strings(ovstage_get_path_dictionary(stage), &text, 1, &token).status ==
                OVX_API_SUCCESS);
        const auto value = snapshot->value(snapshot->primId("/Root"), token);
        REQUIRE(value.has_value());
        return ovr::source::retainColumn(*value);
    }
};

/** @brief Foreign producer with independently masked columns and reordered prim groups. */
struct BulkReadFixture
{
    ovstage_instance_t* dictionaryOwner = nullptr;
    path_dictionary_instance_t* dictionary = nullptr;
    ovstage_data_plane_vtable_t api{};
    ovstage_instance_t stage{};
    std::vector<ovx_primpath_list_t> ownedLists;
    // The prim list of each fetched group.
    std::vector<ovx_primpath_list_t> lists;
    std::array<ovstage_read_column_t, 2> columns{};
    std::array<DLTensor, 2> tensors{};
    std::array<std::vector<float>, 2> values{ { { 10, 11, 12 }, { 20, 21, 22 } } };
    std::array<uint64_t, 2> masks{ 3, 1 };
    // The prim index map of each fetched group; an empty map leaves logical rows in list order.
    std::vector<std::vector<uint32_t>> primRows{ { 2, 0, 999 }, { 0, 2, 999 } };
    std::array<std::array<uint32_t, 3>, 2> valueRows{ { { 1, 2, 0 }, { 2, 0, 1 } } };
    int64_t rowCount = 3;
    size_t columnCount = 2;
    size_t fetched = 0;
    size_t released = 0;
    size_t readsReleased = 0;
    std::vector<ovstage_op_id_t> waitedOperations;
    std::vector<ovstage_op_id_t> releasedOperations;

    BulkReadFixture()
    {
        ovstage_instance_desc_t description{};
        REQUIRE(ovstage_create_instance(&description, &dictionaryOwner) == OVSTAGE_OK);
        dictionary = ovstage_get_path_dictionary(dictionaryOwner);
        const auto list = createList({ "/A", "/B", "/C" });
        lists = { list, list };
        const ovx_string_t names[]{ { "mass", 4 }, { "speed", 5 } };
        std::array<ovx_token_t, 2> tokens{};
        REQUIRE(path_dictionary_create_tokens_from_strings(dictionary, names, 2, tokens.data()).status == OVX_API_SUCCESS);
        for (size_t index = 0; index < columns.size(); ++index)
        {
            tensors[index].device = { kDLCPU, 0 };
            tensors[index].dtype = { kDLFloat, 32, 1 };
            tensors[index].ndim = 1;
            tensors[index].shape = &rowCount;
            columns[index].attribute = tokens[index];
            columns[index].ordinal = 2;
            columns[index].data.tensors = &tensors[index];
            columns[index].data.tensor_count = 1;
            columns[index].data.mask = &masks[index];
        }
        bindValues();
        stage.data_plane = { &api, reinterpret_cast<ovstage_data_plane_context_t*>(this) };
        api.get_path_dictionary = [](ovstage_data_plane_context_t* context)
        { return reinterpret_cast<BulkReadFixture*>(context)->dictionary; };
        api.query_from_path_list = [](ovstage_data_plane_context_t*, ovx_primpath_list_t, ovstage_query_handle_t* query)
        {
            *query = ovstage_query_handle_t{ 5 };
            return OVSTAGE_OK;
        };
        api.release_query = [](ovstage_data_plane_context_t*, ovstage_query_handle_t) -> ovstage_enqueue_result_t {
            return { OVSTAGE_OK, 3 };
        };
        api.read_attributes = [](ovstage_data_plane_context_t*, ovstage_query_handle_t, const ovx_token_t*, size_t,
                                 ovstage_ordinal_range_t, ovstage_read_handle_t* read) -> ovstage_enqueue_result_t
        {
            *read = ovstage_read_handle_t{ 1 };
            return { OVSTAGE_OK, 1 };
        };
        api.fetch_read_next = [](ovstage_data_plane_context_t* context, ovstage_read_handle_t, ovstage_timeout_ns_t,
                                 ovstage_read_group_t* groups, size_t capacity, size_t* count)
        {
            auto& fixture = *reinterpret_cast<BulkReadFixture*>(context);
            CHECK(capacity == 1);
            *count = 0;
            if (fixture.fetched == fixture.primRows.size())
            {
                return OVSTAGE_ERROR_END_OF_ITERATION;
            }
            auto& rows = fixture.primRows[fixture.fetched];
            groups[0] = {};
            groups[0].prims.list = fixture.lists[fixture.fetched];
            groups[0].prims.count = static_cast<size_t>(fixture.rowCount);
            groups[0].prims.index_map = rows.empty() ? nullptr : rows.data();
            groups[0].columns = fixture.columns.data();
            groups[0].column_count = fixture.columnCount;
            groups[0].read_group_id = ovstage_read_group_id_t{ ++fixture.fetched };
            *count = 1;
            return OVSTAGE_OK;
        };
        api.release_groups = [](ovstage_data_plane_context_t* context, const ovstage_read_group_t* groups, size_t count)
        {
            auto& fixture = *reinterpret_cast<BulkReadFixture*>(context);
            CHECK(count == 1);
            CHECK(groups[0].read_group_id.raw_id == ++fixture.released);
            return OVSTAGE_OK;
        };
        api.release_read = [](ovstage_data_plane_context_t* context, ovstage_read_handle_t) -> ovstage_enqueue_result_t
        {
            ++reinterpret_cast<BulkReadFixture*>(context)->readsReleased;
            return { OVSTAGE_OK, 2 };
        };
        api.wait_op = [](ovstage_data_plane_context_t* context, ovstage_op_id_t operation, ovstage_timeout_ns_t,
                         ovstage_op_wait_result_t* result)
        {
            reinterpret_cast<BulkReadFixture*>(context)->waitedOperations.push_back(operation);
            if (result)
            {
                *result = {};
            }
            return OVSTAGE_OK;
        };
        api.release_op = [](ovstage_data_plane_context_t* context, ovstage_op_id_t operation)
        {
            reinterpret_cast<BulkReadFixture*>(context)->releasedOperations.push_back(operation);
            return OVSTAGE_OK;
        };
    }

    ~BulkReadFixture()
    {
        for (const auto list : ownedLists)
        {
            path_dictionary_release_path_list_reference(dictionary, list);
        }
        ovstage_destroy_instance(dictionaryOwner);
    }

    ovx_primpath_list_t createList(const std::vector<std::string>& paths)
    {
        std::vector<ovx_string_t> views;
        views.reserve(paths.size());
        for (const auto& path : paths)
        {
            views.push_back({ path.data(), path.size() });
        }
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, views.data(), views.size(), &list).status ==
                OVX_API_SUCCESS);
        ownedLists.push_back(list);
        return list;
    }

    void bindValues()
    {
        for (size_t index = 0; index < columns.size(); ++index)
        {
            tensors[index].data = values[index].data();
            columns[index].data.count = static_cast<size_t>(rowCount);
        }
    }

    /**
     * @brief Serve unmasked columns over @p rows prims: the first group in path order, the second reversed.
     * @details Column c holds c * 1000 + row at each logical row.
     */
    void dense(size_t rows)
    {
        std::vector<std::string> forward;
        for (size_t row = 0; row < rows; ++row)
        {
            forward.push_back("/P" + std::to_string(row));
        }
        lists = { createList(forward), createList({ forward.rbegin(), forward.rend() }) };
        primRows = { {}, {} };
        rowCount = static_cast<int64_t>(rows);
        for (size_t index = 0; index < columns.size(); ++index)
        {
            values[index].resize(rows);
            for (size_t row = 0; row < rows; ++row)
            {
                values[index][row] = static_cast<float>(index * 1000 + row);
            }
            columns[index].data.mask = nullptr;
        }
        bindValues();
    }
};

struct BulkReadSink : ovr::source::ReadRowSink
{
    bool named = true;
    bool refuse = false;
    bool throwOnRecord = false;
    std::vector<std::string> names;
    std::vector<ovx_primpath_t> identities;
    std::vector<float> values;

    bool needs_path_names() const override
    {
        return named;
    }

    bool record(const ovr::source::ReadPathEntry& path,
                const ovr::source::ReadColumn&,
                const uint8_t* bytes,
                size_t size,
                bool deleted) override
    {
        if (throwOnRecord)
        {
            throw std::runtime_error("consumer failure");
        }
        CHECK_FALSE(deleted);
        REQUIRE(size == sizeof(float));
        float value = 0;
        std::memcpy(&value, bytes, sizeof(value));
        names.push_back(path.path);
        identities.push_back(path.source_id);
        values.push_back(value);
        return !refuse;
    }
};
} // namespace

TEST_SUITE("isaacsim.rendering.lite.vk scene reads")
{
    TEST_CASE("A multi-attribute scene read retains every column across repeated acquisitions")
    {
        SnapshotFixture fixture;
        const auto expectedPoints = fixture.column("points");
        const auto expectedOpacity = fixture.column("primvars:displayOpacity");
        for (size_t iteration = 0; iteration < 2; ++iteration)
        {
            PulledScene scene;
            std::set<std::string> attributes{ "points", "primvars:displayOpacity" };
            REQUIRE(ovr::source::pull_scene(fixture.stage, 1, &scene, nullptr, &attributes, true));
            REQUIRE(scene.count("/Root") == 1);
            const auto& columns = scene.at("/Root");
            REQUIRE(columns.count("points") == 1);
            REQUIRE(columns.count("primvars:displayOpacity") == 1);
            CHECK(columns.at("points").bytes == expectedPoints.bytes);
            CHECK(columns.at("primvars:displayOpacity").bytes == expectedOpacity.bytes);
        }
    }

    TEST_CASE("Bulk readers share only prim layouts across columns and release groups on refusal")
    {
        BulkReadFixture fixture;
        BulkReadSink sink;
        bool mapped = false;
        SUBCASE("named masked columns")
        {
        }
        SUBCASE("numeric masked columns")
        {
            sink.named = false;
        }
        SUBCASE("a later column selects a row no earlier column resolved")
        {
            fixture.masks = { 1, 2 };
        }
        SUBCASE("numeric later column selects a row no earlier column resolved")
        {
            fixture.masks = { 1, 2 };
            sink.named = false;
        }
        SUBCASE("different value mappings")
        {
            mapped = true;
            fixture.primRows[0][2] = 1;
            fixture.primRows[1][2] = 1;
            for (size_t index = 0; index < fixture.columns.size(); ++index)
            {
                fixture.columns[index].data.mask = nullptr;
                fixture.columns[index].data.index_map = fixture.valueRows[index].data();
            }
        }
        SUBCASE("consumer refusal")
        {
            sink.refuse = true;
        }
        ovr::source::PullQuery query;
        query.owner = &fixture.stage;
        query.query = ovstage_query_handle_t{ 1 };
        query.prim_count = 3;
        std::set<std::string> attributes{ "mass", "speed" };
        PulledScene scene;
        CHECK(ovr::source::pull_scene(&fixture.stage, 2, &scene, nullptr, &attributes, true, &query, &sink, true,
                                      nullptr, false) == !sink.refuse);
        CHECK(fixture.released == fixture.fetched);
        if (sink.refuse)
        {
            CHECK(fixture.released == 1);
            return;
        }
        CHECK(fixture.released == 2);
        const bool laterRow = fixture.masks[0] == 1;
        const std::vector<std::string> expected =
            mapped ? std::vector<std::string>{ "/C", "/A", "/B", "/C", "/A", "/B", "/A", "/C", "/B", "/A", "/C", "/B" } :
            laterRow ? std::vector<std::string>{ "/C", "/A", "/A", "/C" } :
                       std::vector<std::string>{ "/C", "/A", "/C", "/A", "/C", "/A" };
        if (sink.named)
        {
            CHECK(sink.names == expected);
        }
        REQUIRE(sink.identities.size() == expected.size());
        for (size_t index = 0; index < expected.size(); ++index)
        {
            CHECK(ovr::source::resolve_path(fixture.dictionary, sink.identities[index]) == expected[index]);
        }
        if (mapped)
        {
            CHECK(sink.values == std::vector<float>{ 11, 12, 10, 22, 20, 21, 11, 12, 10, 22, 20, 21 });
        }
        else if (laterRow)
        {
            CHECK(sink.values == std::vector<float>{ 10, 21, 10, 21 });
        }
        else
        {
            CHECK(sink.values == std::vector<float>{ 10, 11, 20, 10, 11, 20 });
        }
    }

    TEST_CASE("Bulk readers resolve dense multi-column groups through path blocks")
    {
        // At least 256 unmasked rows take the block path; the second group lists the same prims in reverse.
        constexpr size_t denseRows = 300;
        BulkReadFixture fixture;
        fixture.dense(denseRows);
        BulkReadSink sink;
        SUBCASE("named")
        {
        }
        SUBCASE("numeric")
        {
            sink.named = false;
        }
        ovr::source::PullQuery query;
        query.owner = &fixture.stage;
        query.query = ovstage_query_handle_t{ 1 };
        query.prim_count = denseRows;
        std::set<std::string> attributes{ "mass", "speed" };
        PulledScene scene;
        REQUIRE(ovr::source::pull_scene(
            &fixture.stage, 2, &scene, nullptr, &attributes, true, &query, &sink, true, nullptr, false));
        CHECK(fixture.released == 2);
        REQUIRE(sink.identities.size() == 2 * 2 * denseRows);
        REQUIRE(sink.values.size() == sink.identities.size());
        size_t mismatches = 0;
        for (size_t group = 0; group < 2; ++group)
        {
            for (size_t column = 0; column < 2; ++column)
            {
                for (size_t row = 0; row < denseRows; ++row)
                {
                    const size_t index = (group * 2 + column) * denseRows + row;
                    const auto expected = "/P" + std::to_string(group == 0 ? row : denseRows - 1 - row);
                    mismatches += ovr::source::resolve_path(fixture.dictionary, sink.identities[index]) != expected;
                    mismatches += sink.named && sink.names[index] != expected;
                    mismatches += sink.values[index] != static_cast<float>(column * 1000 + row);
                }
            }
        }
        CHECK(mismatches == 0);
    }

    // The core's bulk reader releases the read group, the read and its operation by hand, so a consumer that throws
    // leaks them on the stage. Enable this case with the Isaac patch that releases them with guards.
    TEST_CASE("A throwing row consumer still releases the group, the read operation, and the read" * doctest::skip())
    {
        BulkReadFixture fixture;
        BulkReadSink sink;
        sink.throwOnRecord = true;
        ovr::source::PullQuery query;
        query.owner = &fixture.stage;
        query.query = ovstage_query_handle_t{ 1 };
        query.prim_count = 3;
        std::set<std::string> attributes{ "mass", "speed" };
        PulledScene scene;
        CHECK_THROWS_AS(ovr::source::pull_scene(
                            &fixture.stage, 2, &scene, nullptr, &attributes, true, &query, &sink, true, nullptr, false),
                        std::runtime_error);
        CHECK(fixture.fetched == 1);
        CHECK(fixture.released == 1);
        CHECK(fixture.readsReleased == 1);
        // The read operation (1) and the read release (2) are both waited for and freed.
        const std::vector<ovstage_op_id_t> operations{ ovstage_op_id_t{ 1 }, ovstage_op_id_t{ 2 } };
        CHECK(fixture.waitedOperations == operations);
        CHECK(fixture.releasedOperations == operations);
    }

    TEST_CASE("A live scene read waits for and frees its read operation, read release, and query release")
    {
        BulkReadFixture fixture;
        fixture.columnCount = 1;
        const ovr::source::SceneReadContext live(&fixture.stage, 2);
        ovr::source::SceneAttribute value;
        std::string error;
        (void)live.read("/A", "mass", value, error);
        CHECK(fixture.released == fixture.fetched);
        CHECK(fixture.readsReleased == 1);
        // The read operation (1), then the read release (2), then the query release (3).
        const std::vector<ovstage_op_id_t> operations{ ovstage_op_id_t{ 1 }, ovstage_op_id_t{ 2 }, ovstage_op_id_t{ 3 } };
        CHECK(fixture.waitedOperations == operations);
        CHECK(fixture.releasedOperations == operations);
    }
}
