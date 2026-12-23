// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "provider/source/attribute_reader.h"
#include "provider/source/attribute_snapshot.h"
#include "provider/source/stage_api.h"

#include <doctest/doctest.h>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace
{
constexpr const char* g_kFirst = "primvars:displayOpacity";
constexpr const char* g_kSecond = "primvars:extraOpacity";

void completeOperation(ovstage_instance_t* stage, ovstage_enqueue_result_t operation)
{
    REQUIRE(operation.status == OVSTAGE_OK);
    REQUIRE(ovstage_wait_op(stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
    REQUIRE(ovstage_release_op(stage, operation.op_index) == OVSTAGE_OK);
}

/** @brief A stage whose prims /A, /B and /C got two attributes in one native write at ordinal 2. */
struct TwoAttributeStage
{
    ovstage_instance_t* stage = nullptr;
    ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;

    TwoAttributeStage()
    {
        ovstage_instance_desc_t description{};
        REQUIRE(ovstage_create_instance(&description, &stage) == OVSTAGE_OK);
        const std::string scene = "#usda 1.0\ndef Xform \"A\" {}\ndef Xform \"B\" {}\ndef Xform \"C\" {}\n";
        ovstage_population_desc_t population{};
        population.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
        const auto opened = ovstage_population_open_usd_from_string_with_desc(
            stage, { scene.data(), scene.size() }, 1, 0, &population, 1);
        REQUIRE(opened.status == OVSTAGE_OK);
        REQUIRE(ovstage_population_wait_op(stage, opened.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        seal(1);

        // One write of both attributes gives the read groups of /C and /A two columns that share their prim rows.
        const ovx_string_t paths[] = { { "/C", 2 }, { "/A", 2 } };
        REQUIRE(path_dictionary_create_path_list_from_strings(dictionary(), paths, 2, &list).status == OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(stage, list, &query) == OVSTAGE_OK);
        int64_t shape = 2;
        float first[] = { 3.f, 1.f };
        float second[] = { 30.f, 10.f };
        DLTensor tensors[2]{};
        ovstage_attribute_write_t writes[2]{};
        const char* names[] = { g_kFirst, g_kSecond };
        float* values[] = { first, second };
        for (size_t index = 0; index < 2; ++index)
        {
            tensors[index].data = values[index];
            tensors[index].device = { kDLCPU, 0 };
            tensors[index].ndim = 1;
            tensors[index].dtype = { kDLFloat, 32, 1 };
            tensors[index].shape = &shape;
            writes[index].attribute = { OVX_INVALID_TOKEN, { names[index], std::strlen(names[index]) } };
            writes[index].data.tensors = &tensors[index];
            writes[index].data.tensor_count = 1;
        }
        completeOperation(stage, ovstage_write_attributes(stage, query, writes, 2, 2, OVSTAGE_PRIM_MODE_UPSERT));
        completeOperation(stage, ovstage_release_query(stage, query));
        seal(2);
    }

    ~TwoAttributeStage()
    {
        if (list != OVX_INVALID_PRIMPATH_LIST)
        {
            path_dictionary_release_path_list_reference(dictionary(), list);
        }
        ovstage_destroy_instance(stage);
    }

    TwoAttributeStage(const TwoAttributeStage&) = delete;
    TwoAttributeStage& operator=(const TwoAttributeStage&) = delete;

    path_dictionary_instance_t* dictionary() const
    {
        return ovstage_get_path_dictionary(stage);
    }

    void seal(ovstage_ordinal_t ordinal) const
    {
        ovstage_write_floor_desc_t floor{};
        floor.ordinal = ordinal;
        floor.scope = OVSTAGE_SCOPE_ALL;
        completeOperation(stage, ovstage_advance_write_floor(stage, &floor));
    }

    /** @brief The most columns any group of the window's read of both attributes holds. */
    size_t widestGroup() const
    {
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(stage, list, &query) == OVSTAGE_OK);
        ovx_token_t tokens[2]{};
        const ovx_string_t names[] = { { g_kFirst, std::strlen(g_kFirst) }, { g_kSecond, std::strlen(g_kSecond) } };
        REQUIRE(path_dictionary_create_tokens_from_strings(dictionary(), names, 2, tokens).status == OVX_API_SUCCESS);
        ovstage_read_handle_t read = OVSTAGE_INVALID_READ_HANDLE;
        const auto enqueued = ovstage_read_attributes(stage, query, tokens, 2, { 2, 2, true }, &read);
        size_t widest = 0;
        for (;;)
        {
            ovstage_read_group_t group{};
            size_t count = 0;
            if (ovstage_fetch_read_next(stage, read, OVSTAGE_TIMEOUT_INFINITE, &group, 1, &count) != OVSTAGE_OK ||
                count == 0)
            {
                break;
            }
            widest = std::max(widest, group.column_count);
            REQUIRE(ovstage_release_groups(stage, &group, 1) == OVSTAGE_OK);
        }
        completeOperation(stage, enqueued);
        completeOperation(stage, ovstage_release_read(stage, read));
        completeOperation(stage, ovstage_release_query(stage, query));
        return widest;
    }
};
} // namespace

TEST_SUITE("isaacsim.rendering.lite.vk multi-column reads")
{
    TEST_CASE("A range read decodes every column of a group that holds several attributes")
    {
        TwoAttributeStage fixture;
        // The premise of this test: the stage answers with groups of two columns.
        REQUIRE(fixture.widestGroup() == 2);

        std::set<std::string> attributes{ g_kFirst, g_kSecond };
        ovr::source::PulledScene delta;
        REQUIRE_MESSAGE(ovr::source::pull_range(fixture.stage, 2, 2, &delta, &attributes), ovr::source::g_be_err);
        std::vector<std::tuple<std::string, std::string, float>> values;
        for (const auto& [path, columns] : delta)
        {
            for (const auto& [name, column] : columns)
            {
                REQUIRE(column.bytes.size() == sizeof(float));
                float value = 0;
                std::memcpy(&value, column.bytes.data(), sizeof(value));
                values.emplace_back(path, name, value);
            }
        }
        std::sort(values.begin(), values.end());
        CHECK(values == std::vector<std::tuple<std::string, std::string, float>>{ { "/A", g_kFirst, 1.f },
                                                                                  { "/A", g_kSecond, 10.f },
                                                                                  { "/C", g_kFirst, 3.f },
                                                                                  { "/C", g_kSecond, 30.f } });
    }
}
