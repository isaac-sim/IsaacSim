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

/**
 * @file
 * @brief An in-memory simulation, and the context of its run, that the server and client tests serve over the OV Sim
 * World State protocol.
 */

#pragma once

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace testing
{
// The aliases serve the fake's definition; a details namespace keeps them out of the files that include it.
namespace details
{

namespace array = common::array;
namespace interfaces = common::interfaces;
namespace progression = interfaces::details::progression;
namespace ovsim = isaacsim::protocol::ovsim;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::StatusCode;
using interfaces::details::QueryAccess;
using interfaces::details::QueryOperation;

/**
 * @brief In-memory simulation that keeps every written row by time, as encoded one-row columns, and that is also the
 * context of its one run (interfaces::details::IRunBoundData), as a server takes the host's context.
 * @details Reads select a path list, or the prims that have every attribute a HAS predicate names. Serve it with
 * `SimulationServer::start(fake, fake, config)`.
 */
class FakeSimulation final : public interfaces::ISimulation,
                             public interfaces::IData,
                             public interfaces::details::IRunBoundData
{
public:
    std::atomic<interfaces::Timestamp> current{ 0 };
    std::atomic<interfaces::SimulationState> state{ interfaces::SimulationState::eRunning };
    mutable std::optional<interfaces::Status> failNext; ///< Failure returned by the next read or write.
    std::optional<interfaces::Status> failRoot; ///< Failure of every read of the pseudo-root alone; set it while idle.
    std::atomic<int> untimedWrites{ 0 }; ///< Writes that reached the simulation without a time.
    std::atomic<bool> sealed{ true }; ///< False to fail explicit-time reads, as before a simulation seals a time.
    /** @brief The latest time an explicit-time read can read while sealed, as when the run seals behind its progress.
     */
    std::atomic<interfaces::Timestamp> sealedThrough{ std::numeric_limits<interfaces::Timestamp>::max() };
    /**
     * @brief The latest time another participant published ahead of the confirmed time, which a read without a time
     * sees, as a store's write floor can be; no later than current while it is not.
     */
    std::atomic<interfaces::Timestamp> publishedAhead{ std::numeric_limits<interfaces::Timestamp>::min() };
    /** @brief Called after each read of publication times with its attribute; set it while no call runs. */
    std::function<void(std::string_view)> afterRead;
    std::atomic<bool> rejectHas{ false }; ///< True to reject HAS predicates, as for attributes OVStage cannot test.
    /** @brief The code a rejected HAS predicate fails with: eOutOfRange as a listing at an end it cannot serve. */
    std::atomic<StatusCode> hasRefusal{ StatusCode::eNotSupported };
    /** @brief True to move /X's "m" to /Y right after the next predicate listing, as a publication in between. */
    mutable bool moveAfterListing = false;
    /** @brief The run's time-to-ordinal mapping on /__sp, or none before it is fixed: ordinal(t) = t + 2. */
    std::optional<progression::TimeMapping> mapping{ progression::TimeMapping{ 2, 1 } };
    /** @brief Reads of the mapping that still find none, before it appears. */
    mutable std::atomic<int> mappingHiddenReads{ 0 };
    /** @brief Failure of a /__sp read without a mapping: not yet, or eNotFound for a simulation that has none. */
    StatusCode missingMapping = StatusCode::eOutOfRange;

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) const override
    {
        if (auto root = _readRoot(query, attribute))
        {
            return std::move(*root);
        }
        auto rows = _rows(query, attribute, time);
        if (!rows)
        {
            return interfaces::Unexpected(rows.getError());
        }
        return std::move(rows.getValue().values);
    }

    interfaces::Result<interfaces::TimestampedValues> readWithTimestamps(
        const interfaces::Query& query, std::string_view attribute, std::optional<interfaces::Timestamp> time) const override
    {
        if (auto root = _readRoot(query, attribute))
        {
            if (!*root)
            {
                return interfaces::Unexpected(root->getError());
            }
            return interfaces::TimestampedValues{ std::move(root->getValue()), { 0 } };
        }
        auto rows = _rows(query, attribute, time);
        if (afterRead)
        {
            afterRead(attribute);
        }
        return rows;
    }

    interfaces::Result<void> write(const interfaces::Query& query,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (failNext)
        {
            auto status = *failNext;
            failNext.reset();
            return interfaces::Unexpected(status);
        }
        auto paths = QueryAccess::requirePathList(query);
        if (!paths)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "fake", {} });
        }
        // Without a time, input goes to the earliest input position: the time after the current one.
        if (!time)
        {
            ++untimedWrites;
        }
        time = time.value_or(current + 1);
        if (*time < current)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eOutOfRange, "sealed", {} });
        }
        wire::ValueColumn column;
        auto encoded = ovsim::encodeValues(values, column);
        if (!encoded)
        {
            return encoded;
        }
        for (size_t index = 0; index < paths.getValue().size(); ++index)
        {
            auto& history = m_store[{ paths.getValue()[index], std::string(attribute) }];
            if (history.count(*time))
            {
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eWriteConflict, "written", {} });
            }
            wire::ValueColumn row;
            REQUIRE(ovsim::appendRows(column, { static_cast<int>(index) }, row).hasValue());
            history[*time] = row;
        }
        return {};
    }

    interfaces::Result<void> create() override
    {
        return {};
    }
    interfaces::Result<void> play() override
    {
        return {};
    }
    interfaces::Result<void> step(interfaces::Duration /*duration*/) override
    {
        return {};
    }
    void stop() override
    {
        state = interfaces::SimulationState::eCompleted;
    }
    void fail(interfaces::Status /*error*/) override
    {
        state = interfaces::SimulationState::eFailed;
    }
    interfaces::Result<void> close() override
    {
        return {};
    }
    interfaces::SimulationState getState() const override
    {
        return state;
    }
    interfaces::Timestamp getCurrentTime() const override
    {
        return current;
    }

    std::shared_ptr<const void> servedRun() const override
    {
        return m_run;
    }

    int64_t servedStageId() const override
    {
        return 1;
    }

    /** @brief Number of attributes HAS predicates named in the last predicate read, to check the filter arrived. */
    size_t lastHasCount() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_lastHas;
    }

private:
    /**
     * @brief Serve the mapping on /__sp alone, as a simulation does; no value for other reads, which find no prim at
     * /__sp, its path included.
     */
    std::optional<interfaces::Result<interfaces::Values>> _readRoot(const interfaces::Query& query,
                                                                    std::string_view attribute) const
    {
        const auto* list = QueryAccess::pathList(query);
        if (!list || list->size() != 1 || list->front() != progression::g_kRootPrimPath ||
            attribute.rfind("__sp:", 0) != 0)
        {
            return std::nullopt;
        }
        int hidden = mappingHiddenReads.load();
        while (hidden > 0 && !mappingHiddenReads.compare_exchange_weak(hidden, hidden - 1))
        {
        }
        if (!mapping || hidden > 0)
        {
            return interfaces::Result<interfaces::Values>(
                interfaces::Unexpected(interfaces::Status{ missingMapping, "no mapping", {} }));
        }
        const auto value = attribute == "__sp:timeZeroOrdinal" ? mapping->timeZeroOrdinal : mapping->roleCount;
        return interfaces::Result<interfaces::Values>(interfaces::Values(array::Array(std::vector<int64_t>{ value })));
    }

    interfaces::Result<interfaces::TimestampedValues> _rows(const interfaces::Query& query,
                                                            std::string_view attribute,
                                                            std::optional<interfaces::Timestamp> time) const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        // The server probes readability with a read of no prims; injected failures target real reads.
        const auto* probed = QueryAccess::pathList(query);
        if (failNext && !(probed && probed->empty()))
        {
            auto status = *failNext;
            failNext.reset();
            return interfaces::Unexpected(status);
        }
        if (failRoot && probed && probed->size() == 1 && probed->front() == "/")
        {
            return interfaces::Unexpected(*failRoot);
        }
        const auto untimedAt = std::max(current.load(), publishedAhead.load());
        const auto at = time.value_or(untimedAt);
        if (time && (!sealed || *time > sealedThrough))
        {
            return interfaces::Unexpected(
                interfaces::Status{ StatusCode::eOutOfRange, "No simulation time has been sealed", {} });
        }
        if (at > (time ? current.load() : untimedAt))
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eOutOfRange, "beyond progress", {} });
        }
        // A prim exists, or has an attribute, once a value was written at or before the read time.
        const auto holds = [&](const std::string& prim, const std::string* name)
        {
            for (const auto& [key, history] : m_store)
            {
                if (key.first == prim && (!name || key.second == *name) && history.begin()->first <= at)
                {
                    return true;
                }
            }
            return false;
        };
        std::vector<std::string> paths;
        if (const auto* list = QueryAccess::pathList(query))
        {
            paths = *list;
            for (const auto& prim : paths)
            {
                if (attribute == "usd-path" && !holds(prim, nullptr))
                {
                    return interfaces::Unexpected(
                        interfaces::details::makeAbsent(prim, interfaces::details::Absence::ePrim, "No prim " + prim));
                }
            }
        }
        else
        {
            // Like OVStage: a usd-path IN list orders the candidates, HAS narrows them, other predicates are
            // unsupported.
            std::optional<std::vector<std::string>> candidates;
            std::set<std::string> required;
            for (const auto& predicate : QueryAccess::predicates(query))
            {
                if (predicate.negated)
                {
                    return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "negated", {} });
                }
                if (predicate.attribute == "usd-path" && predicate.operation == QueryOperation::eIn)
                {
                    candidates = std::get<std::vector<std::string>>(predicate.operand);
                }
                else if (predicate.operation == QueryOperation::eHas)
                {
                    if (rejectHas)
                    {
                        return interfaces::Unexpected(interfaces::Status{ hasRefusal.load(), "has", {} });
                    }
                    required.insert(predicate.attribute);
                }
                else
                {
                    return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported, "predicate", {} });
                }
            }
            m_lastHas = required.size();
            if (!candidates)
            {
                std::set<std::string> prims;
                for (const auto& [key, history] : m_store)
                {
                    prims.insert(key.first);
                }
                candidates.emplace(prims.begin(), prims.end());
            }
            for (const auto& prim : *candidates)
            {
                bool matched = holds(prim, nullptr);
                for (const auto& name : required)
                {
                    // HAS on the prim path matches every prim that exists, as in OVStage.
                    const std::string label = "label";
                    matched = matched && (name == "usd-path" || holds(prim, name == "kids" ? &label : &name));
                }
                if (matched)
                {
                    paths.push_back(prim);
                }
            }
        }
        if (attribute == "usd-path")
        {
            if (moveAfterListing && !QueryAccess::pathList(query))
            {
                moveAfterListing = false;
                m_store[{ "/Y", "m" }] = m_store[{ "/X", "m" }];
                m_store.erase({ "/X", "m" });
            }
            return interfaces::TimestampedValues{ interfaces::Values(paths),
                                                  std::vector<interfaces::Timestamp>(paths.size(), at) };
        }
        if (attribute == "kids")
        {
            // A computed attribute, like OVStage's usd-children: every prim has it, but HAS matches only some.
            interfaces::Values::StringList kids;
            for (const auto& prim : paths)
            {
                if (!holds(prim, nullptr))
                {
                    return interfaces::Unexpected(
                        interfaces::details::makeAbsent(prim, interfaces::details::Absence::ePrim, "No prim " + prim));
                }
                kids.push_back(prim + "/kid");
            }
            return interfaces::TimestampedValues{ interfaces::Values(std::move(kids)),
                                                  std::vector<interfaces::Timestamp>(paths.size(), at) };
        }
        wire::ValueColumn gathered;
        interfaces::TimestampedValues result{ interfaces::Values(array::empty(array::Shape{ 0 })), {} };
        for (const auto& path : paths)
        {
            const auto missing =
                interfaces::details::makeAbsent(path, interfaces::details::Absence::eAttribute, "No value at " + path);
            const auto history = m_store.find({ path, std::string(attribute) });
            if (history == m_store.end())
            {
                return interfaces::Unexpected(missing);
            }
            const auto latest = history->second.upper_bound(at);
            if (latest == history->second.begin())
            {
                return interfaces::Unexpected(missing);
            }
            const auto& [written, row] = *std::prev(latest);
            auto appended = ovsim::appendRows(row, { 0 }, gathered);
            if (!appended)
            {
                return interfaces::Unexpected(appended.getError());
            }
            result.timestamps.push_back(written);
        }
        if (!paths.empty())
        {
            auto values = ovsim::decodeValues(gathered);
            if (!values)
            {
                return interfaces::Unexpected(values.getError());
            }
            result.values = std::move(values.getValue());
        }
        return result;
    }

    /** @brief The one run the fake serves, for the server's comparisons only. */
    std::shared_ptr<const void> m_run = std::make_shared<int>(0);
    mutable std::mutex m_mutex;
    mutable size_t m_lastHas = 0;
    mutable std::map<std::pair<std::string, std::string>, std::map<interfaces::Timestamp, wire::ValueColumn>> m_store;
};

} // namespace details

using details::FakeSimulation;

} // namespace testing
} // namespace isaacsim
