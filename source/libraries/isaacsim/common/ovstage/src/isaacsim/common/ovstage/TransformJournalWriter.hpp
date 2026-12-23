// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <dlpack/dlpack.h>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace ovstage
{

/**
 * @brief World poses of one transform publication, gathered before its journal is written.
 * @details A producer adds each body's path id and world matrix as it writes the body's pose. A batch whose paths
 * could not all be named is invalidated, and no journal is written for it.
 */
struct TransformJournalBatch
{
    /** @brief Entries in the order they were added. */
    std::vector<TransformJournalEntry> entries;

    /** @brief False once a pose of the publication could not be added. */
    bool valid{ true };

    /**
     * @brief Add bodies' world poses.
     * @param[in] paths Path ids of the bodies, in the stage the journal is written to.
     * @param[in] matrices Row-major 4-by-4 world matrices, 16 doubles per body.
     * @param[in] count Number of bodies.
     */
    void add(const ovx_primpath_t* paths, const double* matrices, size_t count)
    {
        if (!valid)
        {
            return;
        }
        entries.reserve(entries.size() + count);
        for (size_t index = 0; index < count; ++index)
        {
            TransformJournalEntry entry{};
            entry.primPath = paths[index].raw_id;
            std::memcpy(entry.worldMatrix, matrices + index * 16, sizeof(entry.worldMatrix));
            entries.push_back(entry);
        }
    }

    /** @brief Drop the entries; no journal is written for this publication. */
    void invalidate()
    {
        entries.clear();
        valid = false;
    }
};

/**
 * @brief Writes one producer's transform journals to an OVStage stage and keeps their chain.
 * @details Consecutive publications by the same producer form a chain, which lets a consumer skip the frames between
 * two journals: each journal names the ordinal before the chain's first publication. A publication at an ordinal that
 * does not follow the last one starts a new chain at its input ordinal. Callers that include this header link
 * OVStage.
 */
class TransformJournalWriter
{
public:
    /** @brief Start with no chain, under a generation no other writer is expected to draw. */
    TransformJournalWriter()
    {
        restart();
    }

    /** @brief Forget the chain and take a new generation, as when the producer attaches to another stage. */
    void restart()
    {
        std::random_device device;
        // The high bit stays clear: Newton's Python producer draws its generations from the high half.
        m_generation = ((static_cast<uint64_t>(device()) << 32) | device()) & ~(uint64_t{ 1 } << 63);
        m_baseOrdinal = 0;
        m_lastOrdinal = 0;
    }

    /** @brief End the chain, so the next publication starts a new one. */
    void breakChain()
    {
        m_lastOrdinal = 0;
    }

    /**
     * @brief Ordinal of the last transform publication recorded with advance(), or 0 when there is none.
     * @return The ordinal.
     */
    ovstage_ordinal_t getLastOrdinal() const noexcept
    {
        return m_lastOrdinal;
    }

    /**
     * @brief Write the journal of a publication at its ordinal, without sealing it.
     * @param[in] stage Stage holding the publication's poses.
     * @param[in] batch The publication's world poses; nothing is written for an empty or invalid batch.
     * @param[in] inputOrdinal Ordinal the publication was computed from, which starts a new chain.
     * @param[in] ordinal Ordinal of the publication, above the stage's write floor.
     * @param[out] failure Set to what failed when the write fails, if not null.
     * @return False if the native write failed, after which the journal at the ordinal is uncertain.
     */
    bool publish(ovstage_instance_t* stage,
                 const TransformJournalBatch& batch,
                 ovstage_ordinal_t inputOrdinal,
                 ovstage_ordinal_t ordinal,
                 std::string* failure = nullptr) const
    {
        std::string ignored;
        std::string& error = failure ? *failure : ignored;
        if (!batch.valid || batch.entries.empty())
        {
            return true;
        }
        TransformJournalHeader header{};
        header.generation = m_generation;
        header.baseOrdinal = _baseOrdinal(inputOrdinal, ordinal);
        header.ordinal = ordinal;
        header.entryCount = batch.entries.size();
        std::vector<uint8_t> payload(sizeof(header) + batch.entries.size() * sizeof(TransformJournalEntry));
        std::memcpy(payload.data(), &header, sizeof(header));
        std::memcpy(payload.data() + sizeof(header), batch.entries.data(),
                    batch.entries.size() * sizeof(TransformJournalEntry));

        path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
        if (!dictionary)
        {
            error = "the stage has no path dictionary";
            return false;
        }
        const ovx_string_t path{ g_kTransformJournalPrimPath, sizeof(g_kTransformJournalPrimPath) - 1 };
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        if (path_dictionary_create_path_list_from_strings(dictionary, &path, 1, &list).status != OVX_API_SUCCESS ||
            list == OVX_INVALID_PRIMPATH_LIST)
        {
            error = "the journal prim path was refused";
            return false;
        }
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        if (const auto status = ovstage_query_from_path_list(stage, list, &query);
            status != OVSTAGE_OK || query == OVSTAGE_INVALID_QUERY_HANDLE)
        {
            error = std::string("query the journal prim: ") + ovstage_get_error_string(stage, status);
            path_dictionary_release_path_list_reference(dictionary, list);
            return false;
        }
        int64_t shape[2] = { 1, static_cast<int64_t>(payload.size()) };
        DLTensor tensor{};
        tensor.data = payload.data();
        tensor.device = { kDLCPU, 0 };
        tensor.ndim = 2;
        tensor.dtype = { kDLUInt, 8, 1 };
        tensor.shape = shape;
        ovstage_write_data_t write{};
        write.tensors = &tensor;
        write.tensor_count = 1;
        write.semantic = OVSTAGE_SEMANTIC_NONE;
        write.is_array = true;
        ovx_token_or_string_t name{};
        name.token = OVX_INVALID_TOKEN;
        name.string = { g_kTransformJournalAttribute, sizeof(g_kTransformJournalAttribute) - 1 };
        const bool written = _complete(
            stage, ovstage_write_attribute(stage, query, name, ordinal, write, OVSTAGE_PRIM_MODE_UPSERT), "write", error);
        const bool queryReleased = _complete(stage, ovstage_release_query(stage, query), "release query", error);
        const bool pathsReleased =
            path_dictionary_release_path_list_reference(dictionary, list).status == OVX_API_SUCCESS;
        if (!pathsReleased && error.empty())
        {
            error = "release the journal prim path";
        }
        return written && queryReleased && pathsReleased;
    }

    /**
     * @brief Record that an ordinal holds a complete transform publication, continuing or starting the chain.
     * @param[in] inputOrdinal Ordinal the publication was computed from, as given to publish().
     * @param[in] ordinal Ordinal of the publication.
     */
    void advance(ovstage_ordinal_t inputOrdinal, ovstage_ordinal_t ordinal)
    {
        m_baseOrdinal = _baseOrdinal(inputOrdinal, ordinal);
        m_lastOrdinal = ordinal;
    }

private:
    ovstage_ordinal_t _baseOrdinal(ovstage_ordinal_t inputOrdinal, ovstage_ordinal_t ordinal) const noexcept
    {
        const bool continues = m_lastOrdinal != 0 && m_lastOrdinal != std::numeric_limits<ovstage_ordinal_t>::max() &&
                               ordinal == m_lastOrdinal + 1;
        return continues ? m_baseOrdinal : inputOrdinal;
    }

    /** @brief Wait for and release a native operation; describe the first failure in @p error. */
    static bool _complete(ovstage_instance_t* stage,
                          ovstage_enqueue_result_t enqueue,
                          const char* operation,
                          std::string& error)
    {
        const auto fail = [&](const std::string& reason)
        {
            if (error.empty())
            {
                error = std::string(operation) + ": " + reason;
            }
            return false;
        };
        if (enqueue.status != OVSTAGE_OK)
        {
            return fail(ovstage_get_error_string(stage, enqueue.status));
        }
        if (enqueue.op_index == OVSTAGE_INVALID_OP_ID)
        {
            return true;
        }
        ovstage_op_wait_result_t result{};
        const auto waited = ovstage_wait_op(stage, enqueue.op_index, OVSTAGE_TIMEOUT_INFINITE, &result);
        bool ok = waited == OVSTAGE_OK || fail(ovstage_get_error_string(stage, waited));
        for (size_t index = 0; index < result.error_op_id_count; ++index)
        {
            const ovx_string_t text = ovstage_get_last_op_error(stage, result.error_op_ids[index]);
            ok = fail(std::string(text.ptr ? text.ptr : "", text.ptr ? text.length : 0));
        }
        const auto released = ovstage_release_op(stage, enqueue.op_index);
        return (released == OVSTAGE_OK || fail(ovstage_get_error_string(stage, released))) && ok;
    }

    uint64_t m_generation{ 0 };
    ovstage_ordinal_t m_baseOrdinal{ 0 };
    ovstage_ordinal_t m_lastOrdinal{ 0 };
};

} // namespace ovstage
} // namespace common
} // namespace isaacsim
