// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "provider/backend_interface.h"
#include "provider/scene/collection/context.h"
#include "provider/source/scene_read_context.h"
#include "provider/stage/scene_sync.h"

#include <doctest/doctest.h>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace
{
/** @brief Data plane that records every operation it enqueues, waits for, and frees. */
struct OperationFixture
{
    static constexpr uint64_t s_kRead = 1;
    static constexpr uint64_t s_kReadRelease = 2;
    static constexpr uint64_t s_kQueryRelease = 3;
    static constexpr uint64_t s_kWrite = 11;
    static constexpr uint64_t s_kForeign = 99;

    ovstage_instance_t* dictionaryOwner = nullptr;
    path_dictionary_instance_t* dictionary = nullptr;
    ovstage_data_plane_vtable_t api{};
    ovstage_instance_t stage{};
    std::vector<uint64_t> waited;
    std::vector<uint64_t> freed;
    bool failWrite = false;
    /** @brief Failed operations the write's wait lists, as OVStage lists every failure seen on the thread. */
    std::vector<ovstage_op_id_t> listedFailures;

    OperationFixture()
    {
        ovstage_instance_desc_t description{};
        REQUIRE(ovstage_create_instance(&description, &dictionaryOwner) == OVSTAGE_OK);
        dictionary = ovstage_get_path_dictionary(dictionaryOwner);
        stage.data_plane = { &api, reinterpret_cast<ovstage_data_plane_context_t*>(this) };
        api.get_path_dictionary = [](ovstage_data_plane_context_t* context)
        { return reinterpret_cast<OperationFixture*>(context)->dictionary; };
        api.query_from_path_list = [](ovstage_data_plane_context_t*, ovx_primpath_list_t, ovstage_query_handle_t* query)
        {
            *query = ovstage_query_handle_t{ 5 };
            return OVSTAGE_OK;
        };
        api.release_query = [](ovstage_data_plane_context_t*, ovstage_query_handle_t) -> ovstage_enqueue_result_t {
            return { OVSTAGE_OK, s_kQueryRelease };
        };
        api.read_attributes = [](ovstage_data_plane_context_t*, ovstage_query_handle_t, const ovx_token_t*, size_t,
                                 ovstage_ordinal_range_t, ovstage_read_handle_t* read) -> ovstage_enqueue_result_t
        {
            *read = ovstage_read_handle_t{ 1 };
            return { OVSTAGE_OK, s_kRead };
        };
        api.fetch_read_next = [](ovstage_data_plane_context_t*, ovstage_read_handle_t, ovstage_timeout_ns_t,
                                 ovstage_read_group_t*, size_t, size_t* count)
        {
            *count = 0;
            return OVSTAGE_ERROR_END_OF_ITERATION;
        };
        api.release_read = [](ovstage_data_plane_context_t*, ovstage_read_handle_t) -> ovstage_enqueue_result_t {
            return { OVSTAGE_OK, s_kReadRelease };
        };
        api.write_attribute = [](ovstage_data_plane_context_t*, ovstage_query_handle_t, ovx_token_or_string_t,
                                 ovstage_ordinal_t, ovstage_write_data_t,
                                 ovstage_prim_mode_t) -> ovstage_enqueue_result_t {
            return { OVSTAGE_OK, s_kWrite };
        };
        api.wait_op = [](ovstage_data_plane_context_t* context, ovstage_op_id_t operation, ovstage_timeout_ns_t,
                         ovstage_op_wait_result_t* result)
        {
            auto& fixture = *reinterpret_cast<OperationFixture*>(context);
            fixture.waited.push_back(operation.raw_id);
            if (result)
            {
                *result = {};
                if (operation.raw_id == s_kWrite)
                {
                    result->error_op_ids = fixture.listedFailures.data();
                    result->error_op_id_count = fixture.listedFailures.size();
                }
            }
            return fixture.failWrite && operation.raw_id == s_kWrite ? OVSTAGE_ERROR_OP_FAILED : OVSTAGE_OK;
        };
        api.get_last_op_error = [](ovstage_data_plane_context_t*, ovstage_op_id_t operation)
        {
            static constexpr char s_kWriteMessage[] = "write rejected";
            static constexpr char s_kForeignMessage[] = "foreign failure";
            if (operation.raw_id == s_kWrite)
            {
                return ovx_string_t{ s_kWriteMessage, sizeof(s_kWriteMessage) - 1 };
            }
            if (operation.raw_id == s_kForeign)
            {
                return ovx_string_t{ s_kForeignMessage, sizeof(s_kForeignMessage) - 1 };
            }
            return ovx_string_t{};
        };
        api.release_op = [](ovstage_data_plane_context_t* context, ovstage_op_id_t operation)
        {
            reinterpret_cast<OperationFixture*>(context)->freed.push_back(operation.raw_id);
            return OVSTAGE_OK;
        };
    }

    ~OperationFixture()
    {
        ovstage_destroy_instance(dictionaryOwner);
    }
};
} // namespace

TEST_SUITE("isaacsim.rendering.lite.vk stage operations")
{
    TEST_CASE("A point read waits for and frees the read, its release, and the query release")
    {
        OperationFixture fixture;
        be_ctx backend;
        backend.stage = &fixture.stage;
        std::vector<uint8_t> value;
        CHECK_FALSE(ovr::provider::stage::read_attr_host(&backend, 4, "/A", "mass", value));
        const std::vector<uint64_t> operations{ OperationFixture::s_kRead, OperationFixture::s_kReadRelease,
                                                OperationFixture::s_kQueryRelease };
        CHECK(fixture.waited == operations);
        CHECK(fixture.freed == operations);
    }

    TEST_CASE("A batched read waits for and frees the read, its release, and the query release")
    {
        OperationFixture fixture;
        const ovr::source::SceneReadContext live(&fixture.stage, 4);
        std::vector<std::vector<uint8_t>> values;
        (void)ovr::provider::collection::read_attr_batched(live, { "/A", "/B" }, "mass", values);
        const std::vector<uint64_t> operations{ OperationFixture::s_kRead, OperationFixture::s_kReadRelease,
                                                OperationFixture::s_kQueryRelease };
        CHECK(fixture.waited == operations);
        CHECK(fixture.freed == operations);
    }

    TEST_CASE("A write is waited for and freed before its query is released, and its failure is reported")
    {
        OperationFixture fixture;
        be_ctx backend;
        backend.stage = &fixture.stage;
        const uint8_t byte = 1;
        SUBCASE("completed")
        {
            CHECK(ovr::provider::stage::write_bytes(&backend, 4, "/A", "flag", &byte, 1, false, OVSTAGE_SEMANTIC_NONE));
        }
        SUBCASE("failed")
        {
            fixture.failWrite = true;
            CHECK_FALSE(
                ovr::provider::stage::write_bytes(&backend, 4, "/A", "flag", &byte, 1, false, OVSTAGE_SEMANTIC_NONE));
            const std::string error = be_last_error();
            CHECK(error.find("write_attribute(/A.flag) wait failed") != std::string::npos);
            CHECK(error.find(": write rejected") != std::string::npos);
        }
        SUBCASE("another operation's listed failure does not fail it")
        {
            fixture.listedFailures = { ovstage_op_id_t{ OperationFixture::s_kForeign } };
            CHECK(ovr::provider::stage::write_bytes(&backend, 4, "/A", "flag", &byte, 1, false, OVSTAGE_SEMANTIC_NONE));
        }
        SUBCASE("its own listed failure fails it, reporting only its own error")
        {
            fixture.listedFailures = { ovstage_op_id_t{ OperationFixture::s_kForeign },
                                       ovstage_op_id_t{ OperationFixture::s_kWrite } };
            CHECK_FALSE(
                ovr::provider::stage::write_bytes(&backend, 4, "/A", "flag", &byte, 1, false, OVSTAGE_SEMANTIC_NONE));
            const std::string error = be_last_error();
            CHECK(error.find("write_attribute(/A.flag) wait failed") != std::string::npos);
            CHECK(error.find(": write rejected") != std::string::npos);
            CHECK(error.find("foreign failure") == std::string::npos);
        }
        const std::vector<uint64_t> operations{ OperationFixture::s_kWrite, OperationFixture::s_kQueryRelease };
        CHECK(fixture.waited == operations);
        CHECK(fixture.freed == operations);
    }
}
