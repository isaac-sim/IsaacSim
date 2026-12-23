// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace ovstage
{

/**
 * @brief Token-array attributes that together hold a prim's applied API schemas.
 * @details Population records the registered schemas in `usd-schemas` and every authored name, registered or not, in
 * `usd-metadata:apiSchemas`. Schema edits rewrite the whole set in both.
 */
inline constexpr std::array<std::string_view, 2> g_kAppliedSchemaAttributes{ "usd-schemas", "usd-metadata:apiSchemas" };

/**
 * @brief Intern g_kAppliedSchemaAttributes, in order, to read them together.
 * @param[in] dictionary Native path dictionary.
 * @param[out] tokens Attribute tokens.
 * @return The native dictionary result.
 */
inline ovx_api_result_t internAppliedSchemaAttributes(path_dictionary_instance_t* dictionary,
                                                      std::array<ovx_token_t, 2>& tokens)
{
    const std::array<ovx_string_t, 2> names{
        { { g_kAppliedSchemaAttributes[0].data(), g_kAppliedSchemaAttributes[0].size() },
          { g_kAppliedSchemaAttributes[1].data(), g_kAppliedSchemaAttributes[1].size() } }
    };
    return path_dictionary_create_tokens_from_strings(dictionary, names.data(), names.size(), tokens.data());
}

/**
 * @brief Visit the schema tokens of one logical prim row of a schema column.
 * @param[in] column Column of an acquired group, read for one of g_kAppliedSchemaAttributes.
 * @param[in] row Logical prim row of the column.
 * @param[in] visit Called with each token the row lists, in order; a tombstone lists none.
 * @return True if the column holds a value or a tombstone for @p row.
 */
template <typename Visit>
bool forEachAppliedSchema(const ReadColumnView& column, size_t row, Visit&& visit)
{
    if (row >= column.prims.count || !rowPresent(column, row))
    {
        return false;
    }
    if (column.is_delete || !column.is_array || !column.data.tensors)
    {
        return true;
    }
    const size_t index = column.data.index_map ? static_cast<size_t>(column.data.index_map[row]) : row;
    if (index >= column.data.tensor_count)
    {
        return true;
    }
    const DLTensor& tensor = column.data.tensors[index];
    if (!tensor.data || tensor.ndim != 1 || !tensor.shape || tensor.dtype.code != kDLUInt || tensor.dtype.bits != 64 ||
        tensor.dtype.lanes != 1)
    {
        return true;
    }
    const auto* bytes = static_cast<const std::byte*>(tensor.data) + tensor.byte_offset;
    const int64_t stride = tensor.strides ? tensor.strides[0] : 1;
    for (int64_t element = 0; element < tensor.shape[0]; ++element)
    {
        ovx_token_t token{};
        std::memcpy(&token.raw_id, bytes + element * stride * static_cast<int64_t>(sizeof(uint64_t)), sizeof(uint64_t));
        visit(token);
    }
    return true;
}

/**
 * @class AppliedSchemaSet
 * @brief Applied API schemas of one prim: the union of its rows in the g_kAppliedSchemaAttributes columns.
 * @details Column ordinals cannot order the two columns per prim, as a column reports a newer ordinal once any prim's
 * value changes. Since schema edits rewrite both columns, their union is the applied set. Rows can be merged in any
 * order.
 */
class AppliedSchemaSet
{
public:
    /**
     * @brief Merge one logical prim row of a schema column.
     * @param[in] column Column of an acquired group, read for one of g_kAppliedSchemaAttributes.
     * @param[in] row Logical prim row of the column.
     */
    void merge(const ReadColumnView& column, size_t row)
    {
        const bool present = forEachAppliedSchema(column, row,
                                                  [this](ovx_token_t token)
                                                  {
                                                      if (!contains(token))
                                                      {
                                                          m_tokens.push_back(token);
                                                      }
                                                  });
        if (present)
        {
            m_ordinal = std::max(m_ordinal, column.ordinal);
        }
    }

    /**
     * @brief Check whether a schema is applied.
     * @param[in] schema Schema name token.
     * @return True if a merged row lists @p schema.
     */
    bool contains(ovx_token_t schema) const
    {
        return std::find(m_tokens.begin(), m_tokens.end(), schema) != m_tokens.end();
    }

    /**
     * @brief Get the applied schemas.
     * @return Schema name tokens, without duplicates, in the order the merged rows list them.
     */
    const std::vector<ovx_token_t>& getTokens() const noexcept
    {
        return m_tokens;
    }

    /**
     * @brief Get the newest ordinal of the merged rows.
     * @return The ordinal, or OVSTAGE_ORDINAL_MIN before any present row was merged.
     */
    ovstage_ordinal_t getOrdinal() const noexcept
    {
        return m_ordinal;
    }

private:
    ovstage_ordinal_t m_ordinal = OVSTAGE_ORDINAL_MIN;
    std::vector<ovx_token_t> m_tokens;
};

/**
 * @brief Merge every schema column of an acquired group into the sets of its prims.
 * @param[in] group Group of a read of g_kAppliedSchemaAttributes.
 * @param[in] setForRow Called once per logical prim row; returns the row's AppliedSchemaSet, or nullptr to skip it.
 */
template <typename SetForRow>
void mergeAppliedSchemas(const ovstage_read_group_t& group, SetForRow&& setForRow)
{
    for (size_t row = 0; row < group.prims.count; ++row)
    {
        if (AppliedSchemaSet* set = setForRow(row))
        {
            for (size_t column = 0; column < group.column_count; ++column)
            {
                set->merge(readColumnView(group, group.columns[column]), row);
            }
        }
    }
}

/**
 * @brief Visit every group of a read of g_kAppliedSchemaAttributes with the prim identity of each of its rows.
 * @details Rows are matched by prim identity, not position: a prim's two columns can arrive in different groups, at
 * different rows, or through another list than the query's.
 * @param[in] stage Native stage.
 * @param[in] read Completed read of g_kAppliedSchemaAttributes.
 * @param[in] visit Called with each group and its rows' identities, in row order.
 * @return OVSTAGE_OK at the end of the read, the status of a failed fetch, or OVSTAGE_ERROR_INVALID_ARGUMENT if the
 * dictionary cannot list a row's prim.
 */
template <typename Visit>
ovstage_api_status_t forEachAppliedSchemaGroup(ovstage_instance_t* stage, const ReadLease& read, Visit&& visit)
{
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    std::vector<ovx_primpath_t> prims;
    ReadGroupLease group;
    for (;;)
    {
        const auto status = read.fetch(group);
        if (status != OVSTAGE_OK)
        {
            return status == OVSTAGE_ERROR_END_OF_ITERATION ? OVSTAGE_OK : status;
        }
        if (!listPrims(dictionary, group->prims, prims))
        {
            return OVSTAGE_ERROR_INVALID_ARGUMENT;
        }
        visit(group.get(), prims);
    }
}

/**
 * @brief Merge a read of g_kAppliedSchemaAttributes into one AppliedSchemaSet per prim.
 * @param[in] stage Native stage.
 * @param[in] read Completed read of g_kAppliedSchemaAttributes.
 * @param[in] setForPrim Called with a row's prim identity; returns its set, or nullptr to skip the row.
 * @return The status of forEachAppliedSchemaGroup().
 */
template <typename SetForPrim>
ovstage_api_status_t mergeAppliedSchemaRead(ovstage_instance_t* stage, const ReadLease& read, SetForPrim&& setForPrim)
{
    return forEachAppliedSchemaGroup(
        stage, read,
        [&](const ovstage_read_group_t& group, const std::vector<ovx_primpath_t>& prims)
        {
            mergeAppliedSchemas(group, [&](size_t row) -> AppliedSchemaSet* { return setForPrim(prims[row]); });
        });
}

} // namespace ovstage
} // namespace common
} // namespace isaacsim
