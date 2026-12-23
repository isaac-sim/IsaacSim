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

#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <exception>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Compute the output timestamp of an activation after applying latency.
 * @details The output time is activation + configuredLatency + addedLatency. Both latencies must be
 * nonnegative and their sum must not exceed the sampling gap.
 * @param[in] activation Activation time in nanoseconds.
 * @param[in] configuredLatency Configured output latency in nanoseconds.
 * @param[in] addedLatency Additional latency in nanoseconds.
 * @param[in] minimumSamplingGap Largest total latency permitted, in nanoseconds.
 * @return The output timestamp in nanoseconds, or eInvalidArgument if a duration is negative, the total latency
 * exceeds the sampling gap, or the timestamp overflows.
 */
inline interfaces::Result<interfaces::Timestamp> computeOutputTimestamp(interfaces::Timestamp activation,
                                                                        interfaces::Duration configuredLatency,
                                                                        interfaces::Duration addedLatency,
                                                                        interfaces::Duration minimumSamplingGap)
{
    const auto configured = configuredLatency.count();
    const auto added = addedLatency.count();
    const auto gap = minimumSamplingGap.count();
    if (configured < 0 || added < 0 || gap < 0 || configured > gap || added > gap - configured)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                "Effective latency must be nonnegative and within the sampling gap" });
    }
    const auto latency = configured + added;
    if (activation > std::numeric_limits<interfaces::Timestamp>::max() - latency)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Output timestamp overflow" });
    }
    return activation + latency;
}

/**
 * @brief Ledger of accepted write timestamps that rejects repeated and non-monotonic writes.
 * @details The ledger tracks the latest accepted timestamp of every (path, attribute) column, not the written
 * values. A write is admitted only if its timestamp is strictly later than the latest accepted one for every
 * column it touches, and, when an Activation is supplied, only if the activation has not already written that
 * column through this ledger. Admission is two-step: prepare() checks a batch and allocates all bookkeeping, and
 * Prepared::commit() records it without allocating. A prepared batch that is discarded leaves the ledger's timestamps
 * unchanged. Each column's path and attribute are stored once, the first time a batch names it, so a participant that
 * writes the same columns every step copies no path after its first. The class is not thread-safe; the owner must hold
 * one lock from prepare() through commit().
 */
class WriteAdmission
{
public:
    /** @brief One write to check: an attribute on a list of paths at a time. Pointers are borrowed. */
    struct Request
    {
        /** @brief Paths written. Must remain valid for the duration of the prepare() call. */
        const std::vector<std::string>* paths;
        /** @brief Attribute name written on every path. Must remain valid for the duration of the prepare() call. */
        const std::string* attribute;
        /** @brief Physical output timestamp of the write, in nanoseconds. */
        interfaces::Timestamp time;
    };

    /**
     * @brief The set of columns written by one participant activation, used to reject duplicate writes.
     * @details Columns are told apart per ledger: a column written through one ledger is not a duplicate of the same
     * path and attribute written through another. Ledgers are never confused with each other, even after one ends.
     */
    class Activation
    {
    public:
        /** @brief Forget every column written, so the next activation starts empty. */
        void clear() noexcept
        {
            m_columns.clear();
        }

    private:
        friend class WriteAdmission;

        /** @brief Whether the activation wrote a column of a ledger. */
        bool _wrote(uint64_t ledger, uint32_t column) const noexcept
        {
            return std::binary_search(m_columns.begin(), m_columns.end(), std::make_pair(ledger, column));
        }

        // Columns written, as (ledger, column) pairs, sorted; cleared without releasing capacity.
        std::vector<std::pair<uint64_t, uint32_t>> m_columns;
    };

    /**
     * @brief Bookkeeping for a checked batch, recorded in the ledger only when commit() is called.
     * @details The WriteAdmission and the optional Activation used to create it must outlive this object, and an
     * activation has at most one uncommitted batch at a time, as each batch's check depends on the ones committed
     * before it. Moving or discarding it does not record the write.
     */
    class Prepared
    {
    public:
        /** @brief Prepared batches are not copyable. */
        Prepared(const Prepared&) = delete;
        /** @brief Prepared batches are not copyable. */
        Prepared& operator=(const Prepared&) = delete;
        /** @brief Move-construct a prepared batch; the source no longer records anything. */
        Prepared(Prepared&& other) noexcept
            : m_owner(std::exchange(other.m_owner, nullptr)),
              m_activation(other.m_activation),
              m_columns(std::move(other.m_columns)),
              m_sorted(std::move(other.m_sorted))
        {
        }
        /** @brief Move-assign a prepared batch; the source no longer records anything. */
        Prepared& operator=(Prepared&& other) noexcept
        {
            m_owner = std::exchange(other.m_owner, nullptr);
            m_activation = other.m_activation;
            m_columns = std::move(other.m_columns);
            m_sorted = std::move(other.m_sorted);
            return *this;
        }

        /**
         * @brief Record the batch in the ledger and in the activation, if one was supplied.
         * @details Does not allocate and cannot fail, within the room prepare() reserved. A second call has no effect.
         */
        void commit() noexcept
        {
            if (!m_owner)
            {
                return;
            }
            for (const auto& [column, time] : m_columns)
            {
                m_owner->m_states[column].latest = time;
            }
            if (m_activation)
            {
                // Merge the sorted batch into the sorted set from the back, within the room prepare() reserved.
                auto& written = m_activation->m_columns;
                auto kept = written.size();
                auto added = m_sorted.size();
                written.resize(kept + added);
                for (auto next = written.size(); added;)
                {
                    written[--next] =
                        kept && m_sorted[added - 1] < written[kept - 1] ? written[--kept] : m_sorted[--added];
                }
            }
            m_owner = nullptr;
        }

    private:
        friend class WriteAdmission;
        Prepared(WriteAdmission& owner, Activation* activation) : m_owner(&owner), m_activation(activation)
        {
        }
        WriteAdmission* m_owner;
        Activation* m_activation;
        // Each column of the batch once, with its latest timestamp in the batch.
        std::vector<std::pair<uint32_t, interfaces::Timestamp>> m_columns;
        // With an activation: the batch's (ledger, column) pairs, sorted, for the activation's set.
        std::vector<std::pair<uint64_t, uint32_t>> m_sorted;
    };

    /** @brief Start a ledger with no accepted writes. */
    WriteAdmission() : m_id(_nextId())
    {
    }

    /** @brief A ledger's activations refer to it by identity, so it is not copied. */
    WriteAdmission(const WriteAdmission&) = delete;
    /** @brief A ledger's activations refer to it by identity, so it is not copied. */
    WriteAdmission& operator=(const WriteAdmission&) = delete;

    /**
     * @brief Check a write of one attribute on a list of paths.
     * @details Within one activation, writing the same column twice conflicts even at different timestamps.
     * Across activations, the timestamp of every column must be strictly later than the latest accepted one.
     * Conflicting writes are rejected, never retimed or clamped. Nothing is recorded until commit().
     * @param[in] paths Paths written.
     * @param[in] attribute Attribute name written on every path.
     * @param[in] time Physical output timestamp of the write, in nanoseconds.
     * @param[in,out] activation Activation whose duplicate set is checked and updated on commit, or null to skip
     * the per-activation check.
     * @return The prepared batch, eWriteConflict if any column is repeated or not strictly later than its latest
     * accepted write, or eInternalError if bookkeeping cannot be allocated.
     */
    interfaces::Result<Prepared> prepare(const std::vector<std::string>& paths,
                                         const std::string& attribute,
                                         interfaces::Timestamp time,
                                         Activation* activation = nullptr)
    {
        return prepare(std::vector<Request>{ { &paths, &attribute, time } }, activation);
    }

    /**
     * @brief Check several writes as one batch.
     * @details Either every write is admissible or the whole batch is rejected; the ledger's timestamps and the
     * activation are not changed by a failed or discarded batch. Rules are those of the single-write overload.
     * @param[in] requests Writes to check.
     * @param[in,out] activation Activation whose duplicate set is checked and updated on commit, or null to skip
     * the per-activation check.
     * @return The prepared batch, eWriteConflict if any column conflicts, or eInternalError if bookkeeping
     * cannot be allocated.
     */
    interfaces::Result<Prepared> prepare(const std::vector<Request>& requests, Activation* activation = nullptr)
    {
        try
        {
            Prepared prepared(*this, activation);
            // Columns of this batch carry its number, so a repeat within it is found without a lookup.
            const uint64_t batch = ++m_batches;
            for (const auto& request : requests)
            {
                auto& columns = m_columns[*request.attribute];
                for (const auto& path : *request.paths)
                {
                    const auto time = request.time;
                    const auto column = _column(columns, path);
                    auto& state = m_states[column];
                    const bool repeated = state.batch == batch;
                    if ((state.latest && time <= *state.latest) || (activation && activation->_wrote(m_id, column)) ||
                        (repeated && (activation || time <= prepared.m_columns[state.batchEntry].second)))
                    {
                        return interfaces::Unexpected(interfaces::Status{
                            interfaces::StatusCode::eWriteConflict,
                            "Repeated or non-monotonic write at '" + path + "'",
                            { { "path", path }, { "attribute", *request.attribute }, { "timestamp", time } } });
                    }
                    if (repeated)
                    {
                        prepared.m_columns[state.batchEntry].second = time;
                        continue;
                    }
                    state.batch = batch;
                    state.batchEntry = static_cast<uint32_t>(prepared.m_columns.size());
                    prepared.m_columns.emplace_back(column, time);
                }
            }
            if (activation)
            {
                prepared.m_sorted.reserve(prepared.m_columns.size());
                for (const auto& entry : prepared.m_columns)
                {
                    prepared.m_sorted.emplace_back(m_id, entry.first);
                }
                std::sort(prepared.m_sorted.begin(), prepared.m_sorted.end());
                activation->m_columns.reserve(activation->m_columns.size() + prepared.m_sorted.size());
            }
            return prepared;
        }
        catch (const std::exception& error)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, error.what() });
        }
    }

private:
    /** @brief What the ledger knows of one column. */
    struct ColumnState
    {
        /** @brief Latest committed timestamp, if any. */
        std::optional<interfaces::Timestamp> latest;
        /** @brief Number of the last batch that named the column, and the column's entry in that batch. */
        uint64_t batch = 0;
        uint32_t batchEntry = 0;
    };

    static uint64_t _nextId() noexcept
    {
        static std::atomic<uint64_t> s_next{ 1 };
        return s_next.fetch_add(1, std::memory_order_relaxed);
    }

    /** @brief The number of a path's column among an attribute's columns, numbering it if it is new. */
    uint32_t _column(std::unordered_map<std::string, uint32_t>& columns, const std::string& path)
    {
        if (const auto found = columns.find(path); found != columns.end())
        {
            return found->second;
        }
        const auto column = static_cast<uint32_t>(m_states.size());
        m_states.emplace_back();
        try
        {
            columns.emplace(path, column);
        }
        catch (...)
        {
            m_states.pop_back();
            throw;
        }
        return column;
    }

    /** @brief Identity of this ledger in the activations that write through it. */
    uint64_t m_id;
    /** @brief Column number of each path, by attribute. */
    std::unordered_map<std::string, std::unordered_map<std::string, uint32_t>> m_columns;
    /** @brief State of each column, by number. */
    std::vector<ColumnState> m_states;
    /** @brief Number of the last prepared batch. */
    uint64_t m_batches = 0;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
