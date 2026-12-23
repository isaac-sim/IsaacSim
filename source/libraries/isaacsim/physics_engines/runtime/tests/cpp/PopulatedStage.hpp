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

#pragma once

#include <doctest/doctest.h>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_population.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <ovx/string_types.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace runtime
{
namespace tests
{

struct StageDeleter
{
    void operator()(ovstage_instance_t* stage) const
    {
        ovstage_destroy_instance(stage);
    }
};

/**
 * @brief OVStage instance populated from a USDA string, destroyed with the fixture.
 */
class PopulatedStage
{
public:
    explicit PopulatedStage(const std::string& usda)
    {
        ovstage_instance_desc_t description{};
        description.name = "physics-engines-runtime-test";
        ovstage_instance_t* stage = nullptr;
        REQUIRE_EQ(ovstage_create_instance(&description, &stage), OVSTAGE_OK);
        m_stage.reset(stage);
        REQUIRE(m_stage);
        // The rendering domain records every prim's path and applied schemas, which the stage queries read.
        const ovstage_population_enqueue_result_t enqueued = ovstage_population_open_usd_from_string(
            stage, ovx_string_t{ usda.c_str(), usda.size() }, 1, 0.0, OVSTAGE_POPULATION_DOMAIN_RENDERING);
        REQUIRE_EQ(enqueued.status, OVSTAGE_OK);
        ovstage_population_op_wait_result_t wait{};
        REQUIRE_EQ(ovstage_population_wait_op(stage, enqueued.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait), OVSTAGE_OK);
        REQUIRE_EQ(wait.error_op_id_count, 0);
    }

    ovstage_instance_t* get() const
    {
        return m_stage.get();
    }

    /**
     * @brief Removes a prim at an ordinal after population, and seals that ordinal.
     */
    void removePrim(const std::string& path, ovstage_ordinal_t ordinal)
    {
        _withPrim(path, [&](ovstage_query_handle_t query)
                  { return ovstage_delete_attributes(m_stage.get(), query, nullptr, 0, ordinal); });
        ovstage_write_floor_desc_t floor{};
        floor.ordinal = ordinal;
        floor.scope = OVSTAGE_SCOPE_ALL;
        _complete(ovstage_advance_write_floor(m_stage.get(), &floor));
    }

    /**
     * @brief Replaces a prim's `usd-schemas` at an ordinal after population, as population stores them, without
     * sealing that ordinal.
     */
    void writeSchemas(const std::string& path, const std::vector<std::string>& schemas, ovstage_ordinal_t ordinal)
    {
        path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(m_stage.get());
        std::vector<ovx_string_t> names;
        for (const std::string& schema : schemas)
        {
            names.push_back({ schema.c_str(), schema.size() });
        }
        std::vector<ovx_token_t> tokens(names.size());
        REQUIRE_EQ(
            path_dictionary_create_tokens_from_strings(dictionary, names.data(), names.size(), tokens.data()).status,
            OVX_API_SUCCESS);
        std::vector<uint64_t> ids;
        for (const ovx_token_t token : tokens)
        {
            ids.push_back(token.raw_id);
        }
        int64_t shape[1] = { static_cast<int64_t>(ids.size()) };
        int64_t strides[1] = { 1 };
        DLTensor tensor{};
        tensor.data = ids.data();
        tensor.device = { kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = { kDLUInt, 64, 1 };
        tensor.shape = shape;
        tensor.strides = strides;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.semantic = OVSTAGE_SEMANTIC_NONE;
        data.is_array = true;
        const std::string attribute = "usd-schemas";
        const ovx_token_or_string_t name{ OVX_INVALID_TOKEN, { attribute.c_str(), attribute.size() } };
        _withPrim(
            path, [&](ovstage_query_handle_t query)
            { return ovstage_write_attribute(m_stage.get(), query, name, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT); });
    }

private:
    void _complete(ovstage_enqueue_result_t operation) const
    {
        REQUIRE_EQ(operation.status, OVSTAGE_OK);
        REQUIRE_EQ(ovstage_wait_op(m_stage.get(), operation.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr), OVSTAGE_OK);
        ovstage_release_op(m_stage.get(), operation.op_index);
    }

    /**
     * @brief Completes the operation that @p enqueue starts on a query of the prim at @p path.
     */
    template <class Enqueue>
    void _withPrim(const std::string& path, Enqueue&& enqueue)
    {
        ovstage_instance_t* stage = m_stage.get();
        path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
        const ovx_string_t pathString{ path.c_str(), path.size() };
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE_EQ(
            path_dictionary_create_path_list_from_strings(dictionary, &pathString, 1, &list).status, OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE_EQ(ovstage_query_from_path_list(stage, list, &query), OVSTAGE_OK);
        _complete(enqueue(query));
        _complete(ovstage_release_query(stage, query));
        path_dictionary_release_path_list_reference(dictionary, list);
    }

    std::unique_ptr<ovstage_instance_t, StageDeleter> m_stage;
};

} // namespace tests
} // namespace runtime
} // namespace physics_engines
} // namespace isaacsim
