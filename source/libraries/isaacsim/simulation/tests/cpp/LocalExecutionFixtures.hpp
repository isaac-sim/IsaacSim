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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IParticipantWorker.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/simulation/details/IWorldStore.hpp>
#include <isaacsim/simulation/details/LocalExecution.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>

#include <algorithm>
#include <atomic>
#include <chrono> // IWYU pragma: keep
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace doctest
{
/** @brief Print the outcome of errorCode() in failed assertions. */
template <>
struct StringMaker<std::optional<isaacsim::common::interfaces::StatusCode>>
{
    static String convert(const std::optional<isaacsim::common::interfaces::StatusCode>& code)
    {
        return code ? toString(static_cast<int>(*code)) : String("success");
    }
};
} // namespace doctest

namespace test
{

using namespace std::chrono_literals;
namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
using isaacsim::common::ovstage::ForeignWriteKind;
using isaacsim::common::ovstage::NativeOutputWrites;
using isaacsim::common::ovstage::details::NativeOutputFacts;
using isaacsim::simulation::details::Endpoint;
using isaacsim::simulation::details::EndpointHandle;
using isaacsim::simulation::details::IWorldStore;
using isaacsim::simulation::details::LocalExecution;
using isaacsim::simulation::details::OrdinalMapping;

/** @brief The error code of a rejected result, or no value if it succeeded. */
template <class Value>
std::optional<interfaces::StatusCode> errorCode(const interfaces::Result<Value>& result)
{
    return result ? std::nullopt : std::optional<interfaces::StatusCode>(result.getError().code);
}

/**
 * @brief Latest-only store of one float per (path, attribute), with the read and write rules of OVStage.
 */
class FakeStore : public IWorldStore
{
public:
    using IWorldStore::checkWrite;
    using IWorldStore::read;
    using IWorldStore::write;
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                uint64_t ordinal) const override
    {
        if (onRead)
        {
            onRead();
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        if (ordinal > m_floor)
        {
            return _error(interfaces::StatusCode::eOutOfRange, "Read above the floor");
        }
        std::vector<float> values;
        for (const auto& path : *interfaces::details::QueryAccess::pathList(paths))
        {
            const auto found = m_values.find({ path, std::string(attribute) });
            if (found == m_values.end())
            {
                return _error(interfaces::StatusCode::eInvalidArgument, "No value at " + path);
            }
            if (found->second.first > ordinal)
            {
                return _error(interfaces::StatusCode::eOutOfRange, "Newer value retained at " + path);
            }
            values.push_back(found->second.second);
        }
        return interfaces::Values(array::Array(values));
    }

    interfaces::Result<void> checkWrite(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values) const override
    {
        // A store may support predicate writes; the scheduler must reject them independently.
        if (!interfaces::details::QueryAccess::pathList(paths))
        {
            return {};
        }
        const auto* input = std::get_if<array::Array>(&values.getStorage());
        if (!input || attribute.empty() || static_cast<size_t>(input->shape()[0]) != _list(paths).size())
        {
            return _error(interfaces::StatusCode::eInvalidArgument, "Invalid write");
        }
        // A query this store has not seen holds none of its state yet.
        if (!interfaces::details::QueryAccess::cache(paths, m_queryOwner))
        {
            interfaces::details::QueryAccess::cache(paths, m_queryOwner, std::make_shared<int>(0));
            std::lock_guard<std::mutex> lock(m_mutex);
            ++m_freshQueries;
        }
        return {};
    }

    /** @brief Number of checked queries that held none of this store's state. */
    size_t getFreshQueryCount() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_freshQueries;
    }

    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   const interfaces::Values& values,
                                   uint64_t ordinal) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (ordinal <= m_floor)
        {
            return _error(interfaces::StatusCode::eWriteConflict, "Write at or below the floor");
        }
        const auto rows = std::get<array::Array>(values.getStorage()).get<std::vector<float>>();
        const auto list = _list(paths);
        for (size_t row = 0; row < list.size(); ++row)
        {
            m_values[{ list[row], std::string(attribute) }] = { ordinal, rows[row] };
        }
        ++m_writes;
        m_typeNames[std::string(attribute)] = values.getTypeName();
        return {};
    }

    interfaces::Result<uint64_t> getWriteFloor() const override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_floorFailure)
        {
            return interfaces::Unexpected(*m_floorFailure);
        }
        return m_floor;
    }

    interfaces::Result<void> advanceWriteFloor(uint64_t ordinal) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_floor = std::max(m_floor, ordinal);
        return {};
    }

    interfaces::Result<void> sealStoreWrites(uint64_t ordinal) override
    {
        _record("seal " + std::to_string(ordinal));
        return advanceWriteFloor(ordinal);
    }

    void recordNativeOutput(uint64_t ordinal, NativeOutputFacts facts) override
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_facts[ordinal] = facts;
            if (countsNativePresenceChanges && (facts.withoutRangeHistory || facts.kind == ForeignWriteKind::eStructure))
            {
                m_presenceChanges.insert(ordinal);
            }
        }
        _record("native " + std::to_string(ordinal) + (facts.withoutRangeHistory ? " without history" : ""));
    }

    /**
     * @brief Report whether a write addPresenceChange() added, or with countsNativePresenceChanges a native output that
     * may have removed anything, lies at or after an ordinal. Calls onPresenceQuery first, outside the store's lock.
     */
    bool hasPresenceChangeSince(uint64_t ordinal) const override
    {
        if (onPresenceQuery)
        {
            onPresenceQuery(ordinal);
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_presenceChanges.lower_bound(ordinal) != m_presenceChanges.end();
    }

    /** @brief Count a write at an ordinal as one that may remove prims or attribute values, such as a removal. */
    void addPresenceChange(uint64_t ordinal)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_presenceChanges.insert(ordinal);
    }

    /** @brief The facts last recorded for each native output, by ordinal. */
    std::map<uint64_t, NativeOutputFacts> nativeFacts() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_facts;
    }

    /** @brief The seals of store writes and the native outputs recorded, in order. */
    std::vector<std::string> sealEvents() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_events;
    }

    interfaces::Result<void> beginExclusiveUse() override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_exclusiveFailure)
        {
            return interfaces::Unexpected(*m_exclusiveFailure);
        }
        m_exclusive = true;
        return {};
    }

    /** @brief Make getWriteFloor() fail with a status, or succeed again with none. */
    void setFloorFailure(std::optional<interfaces::Status> failure)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_floorFailure = std::move(failure);
    }

    /** @brief Make beginExclusiveUse() fail with a status, or succeed again with none. */
    void setExclusiveFailure(std::optional<interfaces::Status> failure)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_exclusiveFailure = std::move(failure);
    }

    void endExclusiveUse() override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_exclusive = false;
    }

    bool isExclusive() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_exclusive;
    }

    size_t getWriteCount() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_writes;
    }

    /** @brief The declared type name of the last write of an attribute. */
    std::optional<std::string> getTypeName(const std::string& attribute) const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const auto found = m_typeNames.find(attribute);
        return found == m_typeNames.end() ? std::nullopt : found->second;
    }

    std::optional<isaacsim::common::ovstage::NativeStage> getNativeStage() const override
    {
        if (!m_native)
        {
            return std::nullopt;
        }
        return isaacsim::common::ovstage::NativeStage{ const_cast<FakeStore*>(this), 42 };
    }

    void setNative(bool native)
    {
        m_native = native;
    }

    void recordTimeMapping(const OrdinalMapping& mapping) noexcept override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_mapping = mapping;
    }

    /** @brief The time mapping the execution recorded last, or no value before its first start. */
    std::optional<OrdinalMapping> getMapping() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_mapping;
    }

    /**
     * @brief The protocol-facing mapping of the recorded time mapping, which `/__sp` serves and which stays fixed
     * across storage growth, or no value before the first start.
     */
    std::optional<interfaces::details::progression::TimeMapping> getTimeMapping() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_mapping)
        {
            return std::nullopt;
        }
        return m_mapping->getTimeMapping();
    }

    /** @brief Write and seal /scene.populated at the next ordinal, as population of a stage from USD does. */
    interfaces::Result<void> applyPopulation(const std::string& name) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        populations.emplace_back(name, m_floor);
        if (populationFailure)
        {
            return interfaces::Unexpected(*populationFailure);
        }
        ++m_floor;
        m_values[{ "/scene", "populated" }] = { m_floor, static_cast<float>(populations.size()) };
        return {};
    }

    /** @brief Applied population names, each with the floor it was applied at. */
    std::vector<std::pair<std::string, uint64_t>> populations;
    /** @brief Failure every population returns, if set. */
    std::optional<interfaces::Status> populationFailure;

    /** @brief Called at the start of every read, outside the store's lock. */
    std::function<void()> onRead;
    /** @brief Called with the ordinal of every hasPresenceChangeSince() query, outside the store's lock. */
    std::function<void(uint64_t)> onPresenceQuery;
    /**
     * @brief Whether native outputs that may remove anything, those recorded as ForeignWriteKind::eStructure or
     * without range history, count for hasPresenceChangeSince(), as a stage's ledger counts them.
     */
    std::atomic<bool> countsNativePresenceChanges{ false };
    /** @brief Called with each event sealEvents() reports, as it happens, outside the store's lock. */
    std::function<void(const std::string&)> onSealEvent;

private:
    void _record(std::string event)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_events.push_back(event);
        }
        if (onSealEvent)
        {
            onSealEvent(event);
        }
    }

    static std::vector<std::string> _list(const interfaces::Query& paths)
    {
        return *interfaces::details::QueryAccess::pathList(paths);
    }

    static interfaces::Unexpected _error(interfaces::StatusCode code, std::string message)
    {
        return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
    }

    mutable std::mutex m_mutex;
    // Starts above zero, as a stage that was already authored.
    uint64_t m_floor = 7;
    std::map<std::pair<std::string, std::string>, std::pair<uint64_t, float>> m_values;
    size_t m_writes = 0;
    std::map<std::string, std::optional<std::string>> m_typeNames;
    bool m_exclusive = false;
    std::optional<interfaces::Status> m_floorFailure;
    std::optional<interfaces::Status> m_exclusiveFailure;
    bool m_native = false;
    std::shared_ptr<const void> m_queryOwner = std::make_shared<int>(0);
    mutable size_t m_freshQueries = 0;
    std::vector<std::string> m_events;
    std::optional<OrdinalMapping> m_mapping;
    std::map<uint64_t, NativeOutputFacts> m_facts;
    std::set<uint64_t> m_presenceChanges;
};

/** @brief A store that takes a batch as its columns, each checked and written as a write is. */
class BatchStore final : public FakeStore
{
public:
    interfaces::Result<void> checkWriteBatch(const std::vector<interfaces::AttributeWrite>& writes) const override
    {
        for (const auto& column : writes)
        {
            if (auto checked = checkWrite(column.paths, column.attribute, column.values); !checked)
            {
                return checked;
            }
        }
        return {};
    }

    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes, uint64_t ordinal) override
    {
        for (const auto& column : writes)
        {
            if (auto written = write(column.paths, column.attribute, column.values, ordinal); !written)
            {
                return written;
            }
        }
        return {};
    }
};

/** @brief A store that fails after the first column of a batch has been stored. */
class FailingBatchStore final : public FakeStore
{
public:
    interfaces::Result<void> checkWriteBatch(const std::vector<interfaces::AttributeWrite>& writes) const override
    {
        for (const auto& column : writes)
        {
            if (auto checked = checkWrite(column.paths, column.attribute, column.values); !checked)
            {
                return checked;
            }
        }
        return {};
    }

    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes, uint64_t ordinal) override
    {
        const auto& column = writes.front();
        if (auto written = write(column.paths, column.attribute, column.values, ordinal); !written)
        {
            return written;
        }
        partialOrdinal.store(ordinal);
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInternalError, "Batch storage failed", { { "mutation_started", true } } });
    }

    std::atomic<uint64_t> partialOrdinal{ 0 };
};

inline interfaces::Values scalar(float value)
{
    return interfaces::Values(array::Array(std::vector<float>{ value }));
}

inline float first(const interfaces::Result<interfaces::Values>& values)
{
    REQUIRE(values.hasValue());
    return std::get<array::Array>(values.getValue().getStorage()).get<std::vector<float>>().front();
}

/**
 * @brief Reads one attribute of a prim that an execution published to its store, as code outside the simulation reads
 * World State: under the owner lease, which excludes publication, at the store's floor, or at the end of the cycle of
 * @p time through the mapping the execution recorded.
 * @details FakeStore is not an OVStage stage, so ::isaacsim::usd::ovstage::readPublished(), which reads through a
 * stage's registration, cannot read it; this mirrors its rules over the store. The Simulation suite reads a real stage
 * through readPublished().
 * @param[in] execution Execution that publishes to @p store.
 * @param[in] store Store to read.
 * @param[in] path Prim to read.
 * @param[in] attribute Attribute name.
 * @param[in] time Simulation time to read the state after, or no value for the latest sealed state.
 * @return The values; StatusCode::eOutOfRange if @p time is not mapped yet or beyond the floor; the lease's or the
 * store's failure.
 */
inline interfaces::Result<interfaces::Values> readSealed(LocalExecution& execution,
                                                         const FakeStore& store,
                                                         const std::string& path,
                                                         std::string_view attribute,
                                                         std::optional<interfaces::Timestamp> time = std::nullopt)
{
    const auto lease = execution.acquireOwner();
    if (!lease)
    {
        return interfaces::Unexpected(lease.getError());
    }
    const auto floor = store.getWriteFloor();
    if (!floor)
    {
        return interfaces::Unexpected(floor.getError());
    }
    uint64_t ordinal = floor.getValue();
    if (time)
    {
        const auto mapping = store.getMapping();
        if (!mapping)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eOutOfRange, "No simulation time has been sealed", {} });
        }
        const auto end = mapping->getCycleEnd(*time);
        if (!end || static_cast<uint64_t>(end.getValue()) > ordinal)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eOutOfRange, "Read time is beyond sealed progress", {} });
        }
        ordinal = static_cast<uint64_t>(end.getValue());
    }
    return store.read(interfaces::Paths{ path }, attribute, ordinal);
}

/**
 * @brief View of a host-driven view participant on a FakeStore: data access only.
 * @details Reads and writes forward to the participant's endpoint, as the Simulation view does on OVStage; prim
 * edits are refused, and the host advances the view, so step() is refused too.
 */
class FakeView final : public interfaces::ISimulationView
{
public:
    /**
     * @brief Create the view of an endpoint.
     * @param[in] endpoint Endpoint the host passes to its view factory.
     */
    explicit FakeView(std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint)
        : m_endpoint(std::move(endpoint))
    {
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override
    {
        return m_endpoint->read(paths, attribute, time);
    }

    interfaces::Result<interfaces::AttributeTable> readAttributes(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override
    {
        return m_endpoint->readAttributes(paths, attributes, time);
    }

    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override
    {
        return m_endpoint->stageWrite(paths, attribute, values, time);
    }

    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   const interfaces::WriteOptions& options) override
    {
        if (options.addedLatency)
        {
            return _refused();
        }
        return write(paths, attribute, std::move(values));
    }

    interfaces::Result<bool> step() override
    {
        return _refused();
    }

    interfaces::Result<bool> step(interfaces::Duration) override
    {
        return _refused();
    }

    interfaces::Timestamp getCurrentTime() const override
    {
        return m_endpoint->getCurrentTime();
    }

    std::optional<interfaces::Timestamp> getOutputTime() const override
    {
        return m_endpoint->getOutputTime();
    }

    interfaces::Result<std::vector<interfaces::VariantSets>> getVariantSets(const interfaces::Query&) const override
    {
        return _refused();
    }

    interfaces::Result<std::vector<interfaces::VariantSelection>> getVariantSelection(const interfaces::Query&) const override
    {
        return _refused();
    }

    interfaces::Result<void> setVariantSelection(const interfaces::Query&, const interfaces::VariantSelection&) override
    {
        return _refused();
    }

    interfaces::Result<std::vector<bool>> applyApi(const interfaces::Query&,
                                                   std::string_view,
                                                   std::optional<std::string_view> = std::nullopt) override
    {
        return _refused();
    }

    interfaces::Result<std::vector<bool>> removeApi(const interfaces::Query&,
                                                    std::string_view,
                                                    std::optional<std::string_view> = std::nullopt) override
    {
        return _refused();
    }

    interfaces::Result<std::vector<bool>> isA(const interfaces::Query&, std::string_view) const override
    {
        return _refused();
    }

    interfaces::Result<std::vector<bool>> hasApi(const interfaces::Query&,
                                                 std::string_view,
                                                 std::optional<std::string_view> = std::nullopt) const override
    {
        return _refused();
    }

    interfaces::Result<void> definePrim(const interfaces::Query&, std::string_view) override
    {
        return _refused();
    }

    interfaces::Result<void> removePrim(const interfaces::Query&) override
    {
        return _refused();
    }

    interfaces::Result<void> movePrim(std::string_view, std::string_view) override
    {
        return _refused();
    }

    interfaces::Result<void> createPrimAttribute(const interfaces::Query&, std::string_view, std::string_view) override
    {
        return _refused();
    }

    interfaces::Result<void> removePrimAttribute(const interfaces::Query&, std::string_view) override
    {
        return _refused();
    }

    interfaces::Result<std::vector<interfaces::AttributeConnections>> getPrimAttributeConnections(
        const interfaces::Query&, std::string_view) const override
    {
        return _refused();
    }

    interfaces::Result<void> setPrimAttributeConnections(const interfaces::Query&,
                                                         std::string_view,
                                                         const std::vector<interfaces::AttributeConnections>&) override
    {
        return _refused();
    }

private:
    static interfaces::Unexpected _refused()
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "FakeView supports data access only", {} });
    }

    std::shared_ptr<interfaces::details::IExecutionEndpoint> m_endpoint;
};

/**
 * @brief Make a host on a test store whose view participants receive a FakeView.
 * @param[in] store Store the host publishes to.
 * @param[in] startupTimeout Startup timeout of the host.
 * @param[in] activationTimeout Activation timeout of the host.
 * @return The host, before create().
 */
inline std::shared_ptr<LocalExecution> makeExecution(std::shared_ptr<IWorldStore> store,
                                                     interfaces::Duration startupTimeout,
                                                     interfaces::Duration activationTimeout)
{
    auto execution = std::make_shared<LocalExecution>(std::move(store), startupTimeout, activationTimeout);
    REQUIRE(execution->setViewFactory([](std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint)
                                      { return std::make_shared<FakeView>(std::move(endpoint)); }));
    return execution;
}

/**
 * @brief View participant that publishes a counter at initialization and every 10 ns.
 */
class Counter final : public interfaces::IViewParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        return m_data->write(std::string("/counter"), "count", scalar(-1.0f));
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + 10;
        auto written = m_data->write(std::string("/counter"), "count", scalar(static_cast<float>(activation.time)));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    std::shared_ptr<interfaces::IData> getData() const
    {
        return m_data;
    }

private:
    std::shared_ptr<interfaces::IData> m_data;
    interfaces::Timestamp m_next = 0;
};

/**
 * @brief Engine with an OVStage fast path that writes a counter natively, and a view fallback.
 */
class NativeCounter final : public interfaces::IViewParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        ++fallbackCalls;
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        ++fallbackCalls;
        m_next = activation.time + 10;
        auto written = m_data->write(std::string("/counter"), "count", scalar(static_cast<float>(activation.time)));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& initialization) override
    {
        m_store = static_cast<FakeStore*>(initialization.stage.stage);
        stageId = initialization.stage.stageId;
        initializationOrdinals = { initialization.inputOrdinal, initialization.outputOrdinal };
        initializedReactively = initialization.reactive;
        if (auto populated = m_store->read(std::string("/scene"), "populated", initialization.inputOrdinal))
        {
            populatedAtInput = first(populated);
        }
        auto written = m_store->write(std::string("/counter"), "count", scalar(-1.0f), initialization.outputOrdinal);
        if (written && failsInitialization)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError, "initialization failed after writing", {} });
        }
        return written;
    }

    std::string getStagePopulation() const override
    {
        return population;
    }

    NativeOutputWrites lastOutputWrites() const noexcept override
    {
        const auto time = activations.back().time;
        if (const auto report = reports.find(time); report != reports.end())
        {
            return report->second;
        }
        return journaled && time != breaksJournalAt ? NativeOutputWrites::eContinuedTransformJournal :
                                                      NativeOutputWrites::eExistingValues;
    }

    bool lastOutputWroteWithoutRangeHistory() const noexcept override
    {
        return activations.back().time == unrecordedAt;
    }

    bool supportsOutputRate() const noexcept override
    {
        return true;
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        activations.push_back(activation);
        m_next = activation.time + period;
        if (!activation.publishesOutput)
        {
            // The solver made progress, but the stage receives no sample.
            return claimsSkippedOutput;
        }
        auto written = m_store->write(
            std::string("/counter"), "count", scalar(static_cast<float>(activation.time)), activation.outputOrdinal);
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        if (activation.time == failsAt)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError, "failed after writing", {} });
        }
        if (onExecute)
        {
            onExecute(activation);
        }
        // As a participant that triggers no consumer, though it wrote.
        return activation.time != returnsFalseAt;
    }

    int64_t stageId = 0;
    // Start true so fixed-rate coverage must observe the value supplied during initialization.
    bool initializedReactively = true;
    std::pair<uint64_t, uint64_t> initializationOrdinals;
    std::vector<isaacsim::common::ovstage::NativeActivation> activations;
    int fallbackCalls = 0;
    // Population named for the stage, and the /scene.populated value read at the input ordinal, if any.
    std::string population;
    std::optional<float> populatedAtInput;
    // Native activations follow each other by this period.
    interfaces::Timestamp period = 10;
    // Whether outputs continue a transform journal, except the one at breaksJournalAt.
    bool journaled = false;
    interfaces::Timestamp breaksJournalAt = -1;
    // Time of the output that reports writing without range history, as a population update does.
    interfaces::Timestamp unrecordedAt = -1;
    // Whether an activation between output slots wrongly reports output.
    bool claimsSkippedOutput = false;
    // Time of the activation that fails after writing its output.
    interfaces::Timestamp failsAt = -1;
    // Whether initialization fails after writing its output.
    bool failsInitialization = false;
    // What the output at a time reports writing, instead of what journaled and breaksJournalAt say.
    std::map<interfaces::Timestamp, NativeOutputWrites> reports;
    // Time of the activation that writes its output and returns false.
    interfaces::Timestamp returnsFalseAt = -1;
    // Called at the end of every activation that writes output and does not fail, while it holds exclusive use.
    std::function<void(const isaacsim::common::ovstage::NativeActivation&)> onExecute;

private:
    std::shared_ptr<interfaces::IData> m_data;
    FakeStore* m_store = nullptr;
    interfaces::Timestamp m_next = 0;
};

/**
 * @brief Native participant whose initialization fails, counting close calls.
 */
class FailingStart final : public interfaces::IViewParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView>) override
    {
        if (throwStatus)
        {
            throw interfaces::StatusError(
                interfaces::Status{ interfaces::StatusCode::eNotFound, "missing asset", { { "asset", "/robot.usd" } } });
        }
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "broken", {} });
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return interfaces::Timestamp(0);
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation&) override
    {
        return false;
    }

    interfaces::Result<void> close() override
    {
        ++closeCalls;
        if (closeFailures == 0)
        {
            return {};
        }
        --closeFailures;
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "close failed", {} });
    }

    int closeCalls = 0;
    int closeFailures = 0;
    bool throwStatus = false;
};

/** @brief Fixed-rate worker at position 1 that writes its activation time to /sensor.value every period. */
inline std::future<void> produce(LocalExecution& execution, Endpoint& endpoint, interfaces::Timestamp period)
{
    return std::async(std::launch::async,
                      [&execution, &endpoint, period]
                      {
                          for (interfaces::Timestamp time = 0;; time += period)
                          {
                              auto active = execution.step(endpoint, time, std::nullopt);
                              if (!active || !active.getValue())
                              {
                                  return;
                              }
                              CHECK(execution
                                        .write(endpoint, std::string("/sensor"), "value",
                                               scalar(static_cast<float>(time)), std::nullopt)
                                        .hasValue());
                          }
                      });
}

/**
 * @brief Native-only participant that tries to take an owner lease, and to read and write through the owner, during its
 * native call.
 */
class OwnerReader final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization&) override
    {
        return {};
    }

    interfaces::Result<void> close() override
    {
        if (closeFailures == 0)
        {
            return {};
        }
        --closeFailures;
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "still attached", {} });
    }

    int closeFailures = 0;

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        m_next = activation.time + 10;
        auto lease = owner->acquireOwner();
        codes.push_back(errorCode(lease));
        auto written = owner->writeInput(std::string("/counter"), "count", scalar(1.0f), std::nullopt);
        codes.push_back(errorCode(written));
        auto batch = owner->writeInputBatch(
            { { interfaces::Query(std::string("/counter")), "count", scalar(1.0f) } }, std::nullopt);
        codes.push_back(errorCode(batch));
        return false;
    }

    LocalExecution* owner = nullptr;
    std::vector<std::optional<interfaces::StatusCode>> codes;

private:
    interfaces::Timestamp m_next = 0;
};

/** @brief Run a native counter at position 1 and a reactive reader at position 2 to time 15. */
inline std::vector<float> runCounter(const std::shared_ptr<FakeStore>& store,
                                     const std::shared_ptr<NativeCounter>& counter)
{
    auto execution = makeExecution(store, 5s, 5s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("counter", counter, 1));
    REQUIRE(execution->attach("reader", true, 2, { "counter" }));
    auto bound = execution->bindEndpoint(interfaces::SimulationViewContext{ "reader" });
    REQUIRE(bound);
    auto& reader = *bound.getValue();
    auto reading = std::async(
        std::launch::async,
        [&]
        {
            std::vector<float> seen;
            for (;;)
            {
                auto active = execution->step(reader, std::nullopt, std::nullopt);
                if (!active || !active.getValue())
                {
                    return seen;
                }
                seen.push_back(first(execution->read(reader, std::string("/counter"), "count", std::nullopt)));
            }
        });
    auto started = execution->start(interfaces::Duration(15));
    REQUIRE(started);
    REQUIRE(execution->waitForTarget(*started.getValue()));
    // The owner sees the latest output, written natively or published.
    CHECK(first(readSealed(*execution, *store, "/counter", "count")) == 10.0f);
    execution->stop();
    auto seen = reading.get();
    REQUIRE(execution->close(true));
    return seen;
}

/**
 * @brief Participant that activates every ``period`` ns (10 by default) on its timeline, records each activation, and
 * writes its time.
 */
class Recorder final : public interfaces::IViewParticipant
{
public:
    explicit Recorder(std::string path, interfaces::Timestamp period = 10) : m_path(std::move(path)), m_period(period)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        activations.push_back(activation);
        m_next = activation.time + m_period;
        auto written = m_data->write(m_path, "time", scalar(static_cast<float>(activation.time)));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    /** @brief Activation times on the participant's timeline. */
    std::vector<interfaces::Timestamp> times() const
    {
        std::vector<interfaces::Timestamp> result;
        for (const auto& activation : activations)
        {
            result.push_back(activation.time);
        }
        return result;
    }

    /** @brief View received at initialization, or null before it. */
    std::shared_ptr<interfaces::IData> getData() const
    {
        return m_data;
    }

    std::vector<interfaces::ParticipantActivation> activations;

private:
    std::string m_path;
    interfaces::Timestamp m_period;
    std::shared_ptr<interfaces::IData> m_data;
    interfaces::Timestamp m_next = 0;
};

/**
 * @brief Participant that reads /setup's value while it initializes.
 */
class InitializationReader final : public interfaces::IViewParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        auto values = data->read(std::string("/setup"), "value");
        seen = values ? std::optional<float>(first(values)) : std::nullopt;
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + 10;
        return false;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    /** @brief The value read while initializing, if there was one. */
    std::optional<float> seen;

private:
    interfaces::Timestamp m_next = 0;
};

/**
 * @brief Recorder whose activation at time 10 blocks inside execute() until released.
 */
class Gate final : public interfaces::IViewParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView>) override
    {
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        activations.push_back(activation);
        m_next = activation.time + 10;
        if (activation.time == 10)
        {
            entered.set_value();
            // Bounded, so a test that fails before releasing the gate reports instead of hanging.
            released.get_future().wait_for(10s);
        }
        return false;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    std::vector<interfaces::ParticipantActivation> activations;
    std::promise<void> entered;
    std::promise<void> released;

private:
    interfaces::Timestamp m_next = 0;
};

/** @brief View-capability probe; the factory records its endpoint for dispatch assertions.
 * Data access through the concrete view is covered in isaacsim.simulation tests.
 */
class ViewProbe final : public interfaces::IViewParticipant
{
public:
    /**
     * @brief Creates a probe whose onPublished() reads the view's output from the store its host publishes to.
     * @param[in] published Store the probe's host publishes to.
     */
    explicit ViewProbe(std::shared_ptr<const FakeStore> published) : store(std::move(published))
    {
    }

    std::shared_ptr<const FakeStore> store;
    std::weak_ptr<LocalExecution> host;
    std::weak_ptr<Endpoint> endpoint;
    std::atomic<int> published{ 0 };
    std::atomic<int> stopped{ 0 };
    std::function<void()> executing;
    std::function<void()> acknowledged;
    bool failPublication = false;
    bool failInitialization = false;
    bool failStop = false;
    interfaces::Timestamp next = 0;

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView>) override
    {
        if (failInitialization)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "initialization" });
        }
        return {};
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return next;
    }
    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        next = activation.time + 10;
        if (executing)
        {
            executing();
        }
        // Alternate writes and empty activations: both must be acknowledged exactly once.
        if (activation.time % 20 == 0)
        {
            auto written = host.lock()->write(*endpoint.lock(), std::string("/view"), "value", scalar(1), std::nullopt);
            if (!written)
            {
                return interfaces::Unexpected(written.getError());
            }
        }
        return true;
    }
    interfaces::Result<void> onPublished() override
    {
        auto owner = host.lock();
        auto current = endpoint.lock();
        CHECK_FALSE(current->ready);
        CHECK_FALSE(current->inputs.has_value());
        // Owner leases take the host mutex: this also exercises calling outside that mutex.
        CHECK(owner->acquireOwner().hasValue());
        // Acknowledgement waits for the seal: the view's output is readable when the hook runs.
        CHECK(readSealed(*owner, *store, "/view", "value").hasValue());
        ++published;
        if (acknowledged)
        {
            acknowledged();
        }
        if (failPublication)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError, "publication hook" });
        }
        return {};
    }
    interfaces::Result<void> onStopped() override
    {
        ++stopped;
        if (failStop)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "stop hook" });
        }
        return {};
    }
    interfaces::Result<void> close() override
    {
        return {};
    }
};

/** @brief Reactive view participant that records activations and fails if its cadence is queried. */
class ReactiveViewRecorder final : public interfaces::IViewParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView>) override
    {
        ++initializeCalls;
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        ++cadenceQueries;
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInternalError, "Reactive participant has no cadence" });
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        activations.push_back(activation);
        return false;
    }

    interfaces::Result<void> close() override
    {
        ++closeCalls;
        return {};
    }

    // Inspect these only after close() has joined the worker.
    std::vector<interfaces::ParticipantActivation> activations;
    mutable int cadenceQueries = 0;
    int initializeCalls = 0;
    int closeCalls = 0;
};

/**
 * @brief Reactive participant that records its activations and writes its time, so that it triggers others.
 * @details It does not write at an activation 1 ns after its previous one, which is the feedback of a cycle, so a cycle
 * of relays settles. With ``skipWriteOnMove``, it also does not write at its first activation with a new epoch.
 */
class ReactiveRelay final : public interfaces::IViewParticipant
{
public:
    explicit ReactiveRelay(std::string path, bool skipWriteOnMove = false)
        : m_path(std::move(path)), m_skipWriteOnMove(skipWriteOnMove)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInternalError, "Reactive participant has no cadence" });
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        const bool moved = !activations.empty() && activations.back().epoch != activation.epoch;
        activations.push_back(activation);
        if (activation.elapsed == 1ns || (m_skipWriteOnMove && moved))
        {
            return false;
        }
        auto written = m_data->write(m_path, "time", scalar(static_cast<float>(activation.time)));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    // Inspect these only after close() has joined the worker.
    std::vector<interfaces::ParticipantActivation> activations;

private:
    std::string m_path;
    bool m_skipWriteOnMove;
    std::shared_ptr<interfaces::IData> m_data;
};

/**
 * @brief Fixed-rate participant that writes every 10 ns and blocks inside its activation at ``blockAt`` until released.
 */
class BlockingWriter final : public interfaces::IViewParticipant
{
public:
    explicit BlockingWriter(interfaces::Timestamp blockAt) : m_blockAt(blockAt)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + 10;
        if (activation.time == m_blockAt)
        {
            entered.set_value();
            // Bounded, so a test that fails before releasing it reports instead of hanging.
            released.get_future().wait_for(10s);
        }
        auto written = m_data->write(std::string("/blocking"), "time", scalar(static_cast<float>(activation.time)));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    std::promise<void> entered;
    std::promise<void> released;

private:
    interfaces::Timestamp m_blockAt;
    std::shared_ptr<interfaces::IData> m_data;
    interfaces::Timestamp m_next = 0;
};

/**
 * @brief Native reactive participant that records its activations and, given input and output paths, relays the value
 * at its input path to its output path when a producer triggered it.
 */
class ReactiveNative final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    bool supportsReactiveActivation() const noexcept override
    {
        return true;
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInternalError, "Reactive native cadence must not be queried", {} });
    }
    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& initialization) override
    {
        reactive = initialization.reactive;
        store = static_cast<FakeStore*>(initialization.stage.stage);
        return {};
    }
    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        activations.push_back(activation);
        if (!activation.triggered || inputPath.empty() || outputPath.empty())
        {
            return false;
        }
        auto value = store->read(inputPath, "value", activation.inputOrdinal);
        if (!value)
        {
            return interfaces::Unexpected(value.getError());
        }
        auto written = store->write(outputPath, "value", value.getValue(), activation.outputOrdinal);
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }
    interfaces::Result<void> close() override
    {
        closed = true;
        return {};
    }
    FakeStore* store = nullptr;
    std::string inputPath;
    std::string outputPath;
    bool reactive = false;
    bool closed = false;
    std::vector<isaacsim::common::ovstage::NativeActivation> activations;
};

/** @brief Run a bounded step and wait until it reaches its target. */
inline void runFor(LocalExecution& execution, int64_t duration)
{
    auto started = execution.start(interfaces::Duration(duration));
    REQUIRE(started);
    REQUIRE(execution.waitForTarget(*started.getValue()));
}

} // namespace test
