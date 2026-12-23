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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/simulation/details/IWorldStore.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace interfaces = ::isaacsim::common::interfaces;
namespace array = ::isaacsim::common::array;
namespace scheduling = ::isaacsim::simulation::details;
namespace details
{
/**
 * @class StageStore
 * @brief World store over an OVStage stage, used by Simulation.
 */
class StageStore final : public scheduling::IWorldStore
{
public:
    /**
     * @brief Wrap world-state access to a borrowed stage, recording a transform journal of the transforms written
     * through it and optionally recording stage inputs at each seal.
     * @param[in] state World-state access; must not be null.
     * @param[in] recordStageInputs Whether seals write the stage input record for renderers.
     */
    StageStore(std::unique_ptr<::isaacsim::usd::ovstage::WorldState> state, bool recordStageInputs)
        : m_state(std::move(state))
    {
        // Renderers of the stage take the poses that participants publish through this store from its journal, and
        // tell from the record, when it is on, which of their reads the run's writes since their last read can make
        // incomplete.
        m_state->recordTransformJournal();
        if (recordStageInputs)
        {
            m_state->recordStageInputs();
        }
    }

    /** @copydoc scheduling::IWorldStore::read */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                uint64_t ordinal) const override
    {
        return m_state->read(paths, attribute, ordinal);
    }

    /** @copydoc scheduling::IWorldStore::readAttributes */
    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  uint64_t ordinal) const override
    {
        // The table's rows follow the selection: an explicit list as given, or the prims that filters select at the
        // ordinal, which is sealed, so the selection and the rows describe the same state.
        std::vector<std::string> selected;
        if (const auto* list = interfaces::details::QueryAccess::pathList(paths))
        {
            selected = *list;
        }
        else
        {
            auto listed = m_state->read(paths, "usd-path", ordinal);
            if (listed)
            {
                selected = std::move(std::get<interfaces::Values::StringList>(listed.getValue().getStorage()));
            }
            else if (!interfaces::details::isAbsent(listed.getError()))
            {
                return interfaces::Unexpected(listed.getError());
            }
        }
        auto arrays = m_state->readAttributeArrays(interfaces::Query(selected), attributes, ordinal);
        if (!arrays)
        {
            return interfaces::Unexpected(arrays.getError());
        }
        // Each column lists its rows in selection order, so one forward pass places them; a column that does not
        // falls back to a lookup by path.
        std::unordered_map<std::string_view, size_t> rowOf;
        const auto rowIndex = [&](const std::string& path) -> std::optional<size_t>
        {
            if (rowOf.empty())
            {
                for (size_t row = 0; row < selected.size(); ++row)
                {
                    rowOf.emplace(selected[row], row);
                }
            }
            const auto found = rowOf.find(path);
            return found == rowOf.end() ? std::nullopt : std::optional<size_t>(found->second);
        };
        interfaces::AttributeTable table;
        table.columns.reserve(arrays.getValue().size());
        for (auto& column : arrays.getValue())
        {
            interfaces::AttributeColumn out{ std::move(column.attribute),
                                             std::vector<std::optional<array::Array>>(selected.size()),
                                             std::move(column.typeName) };
            size_t next = 0;
            for (size_t index = 0; index < column.paths.size(); ++index)
            {
                while (next < selected.size() && selected[next] != column.paths[index])
                {
                    ++next;
                }
                const auto row = next < selected.size() ? std::optional<size_t>(next++) : rowIndex(column.paths[index]);
                if (!row)
                {
                    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                                                      "The read returned prim '" + column.paths[index] +
                                                                          "', which it was not asked for",
                                                                      {} });
                }
                out.rows[*row] = std::move(column.rows[index]);
            }
            table.columns.push_back(std::move(out));
        }
        table.paths = std::move(selected);
        return table;
    }

    /** @copydoc scheduling::IWorldStore::checkWrite */
    interfaces::Result<void> checkWrite(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values) const override
    {
        return m_state->checkWrite(paths, attribute, values);
    }

    /** @copydoc scheduling::IWorldStore::write */
    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   const interfaces::Values& values,
                                   uint64_t ordinal) override
    {
        return m_state->write(paths, attribute, values, ordinal);
    }

    /** @copydoc scheduling::IWorldStore::getWriteAttributeName */
    std::string_view getWriteAttributeName(std::string_view attribute) const noexcept override
    {
        return ::isaacsim::usd::ovstage::WorldState::getStoredAttributeName(attribute);
    }

    /** @copydoc scheduling::IWorldStore::checkWriteBatch */
    interfaces::Result<void> checkWriteBatch(const std::vector<interfaces::AttributeWrite>& writes) const override
    {
        const auto* stage =
            static_cast<const ovstage_instance_t*>(::isaacsim::usd::ovstage::getStagePtr(m_state->getStageId()));
        if (!stage)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "The simulation stage is closed", {} });
        }
        const auto arrayAttributes = ::isaacsim::usd::ovstage::WorldState::arrayAttributes(stage);
        for (const auto& write : writes)
        {
            if (arrayAttributes->count(write.attribute) ||
                std::holds_alternative<interfaces::Values::ArrayList>(write.values.getStorage()))
            {
                return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                                                  "Atomic attribute writes cannot store multi-array values",
                                                                  { { "attribute", write.attribute } } });
            }
            if (auto result = m_state->checkWrite(write.paths, write.attribute, write.values); !result)
            {
                return result;
            }
        }
        return {};
    }

    /** @copydoc scheduling::IWorldStore::writeBatch */
    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes, uint64_t ordinal) override
    {
        std::vector<::isaacsim::usd::ovstage::AttributeWrite> columns;
        columns.reserve(writes.size());
        for (const auto& write : writes)
        {
            auto paths = interfaces::details::QueryAccess::requirePathList(write.paths);
            if (!paths)
            {
                return interfaces::Unexpected(std::move(paths.getError()));
            }
            columns.push_back({ std::move(paths.getValue()), write.attribute, write.values });
        }
        auto written = m_state->writeAttributes(columns, ordinal);
        if (!written && written.getError().details.count("mutation_started") != 0)
        {
            m_state->blockPublication();
        }
        return written;
    }

    /** @copydoc scheduling::IWorldStore::clone */
    interfaces::Result<void> clone(const std::string& source, const std::vector<std::string>& targets, uint64_t ordinal) override
    {
        return m_state->clone(source, targets, ordinal);
    }

    /** @copydoc scheduling::IWorldStore::removePrims */
    interfaces::Result<void> removePrims(const std::vector<std::string>& paths, uint64_t ordinal) override
    {
        return m_state->removePrims(paths, ordinal);
    }

    /** @copydoc scheduling::IWorldStore::getWriteFloor */
    interfaces::Result<uint64_t> getWriteFloor() const override
    {
        return m_state->getWriteFloor();
    }

    /** @copydoc scheduling::IWorldStore::advanceWriteFloor */
    interfaces::Result<void> advanceWriteFloor(uint64_t ordinal) override
    {
        return m_state->advanceWriteFloor(ordinal);
    }

    /** @copydoc scheduling::IWorldStore::sealStoreWrites */
    interfaces::Result<void> sealStoreWrites(uint64_t ordinal) override
    {
        return m_state->advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly);
    }

    /** @copydoc scheduling::IWorldStore::recordNativeOutput */
    void recordNativeOutput(uint64_t ordinal, ::isaacsim::common::ovstage::details::NativeOutputFacts facts) override
    {
        // Every attribute counts as written: getNativeOutputs() is for hosts in other processes.
        m_state->recordForeignWrites(ordinal, facts.withoutRangeHistory, facts.kind);
    }

    /** @copydoc scheduling::IWorldStore::hasPresenceChangeSince */
    bool hasPresenceChangeSince(uint64_t ordinal) const override
    {
        return m_state->hasPresenceChangeSince(ordinal);
    }

    /**
     * @brief Register the simulation's access for the stage, through this store's exclusive use.
     * @details Writers of the stage hand their attribute writes to @p access while this store has exclusive use.
     * The registration lasts until releaseRunAccess() or destruction, so it covers the simulation from creation to
     * close.
     * @param[in] access Access to the simulation.
     * @param[in] activationOwner Simulation that marks the threads of its activations over the stage.
     * @return Success, or the failure of ::isaacsim::usd::ovstage::registerRunAccess(), such as
     * StatusCode::ePreconditionFailed when another simulation already runs over the stage.
     */
    interfaces::Result<void> registerRunAccess(std::shared_ptr<::isaacsim::usd::ovstage::IRunAccess> access,
                                               const void* activationOwner)
    {
        // Set before the registration publishes the access, which its callers may then ask for it on other threads.
        m_registeredAccess = access;
        auto registered = ::isaacsim::usd::ovstage::registerRunAccess(*m_state, std::move(access), activationOwner);
        if (!registered)
        {
            m_registeredAccess.reset();
            return interfaces::Unexpected(std::move(registered.getError()));
        }
        m_runAccess = std::move(registered.getValue());
        return {};
    }

    /** @copydoc scheduling::IWorldStore::getRunAccess */
    std::shared_ptr<const void> getRunAccess() const override
    {
        return m_registeredAccess;
    }

    /** @copydoc scheduling::IWorldStore::beginExclusiveUse */
    interfaces::Result<void> beginExclusiveUse() override
    {
        return m_state->beginExclusiveUse();
    }

    /** @copydoc scheduling::IWorldStore::endExclusiveUse */
    void endExclusiveUse() override
    {
        m_state->endExclusiveUse();
    }

    /** @copydoc scheduling::IWorldStore::releaseRunAccess */
    void releaseRunAccess() override
    {
        m_runAccess.reset();
    }

    /** @copydoc scheduling::IWorldStore::recordTimeMapping */
    void recordTimeMapping(const scheduling::OrdinalMapping& mapping) noexcept override
    {
        // OrdinalMapping keeps its segments a valid mapping, and the host records it under its lock only while the
        // run can still start or grow, before close() withdraws the registration, so recording does not fail; if it
        // did, reads of the published data at a time would use the previous mapping.
        const auto recorded = m_runAccess.recordTimeMapping(mapping.getSegments());
        if (!recorded)
        {
            try
            {
                static const ::isaacsim::common::logging::Logger s_kLogger("isaacsim.simulation");
                ISAACSIM_LOG_ERROR(
                    s_kLogger, "World State did not record the run's time mapping: {}", recorded.getError().message);
            }
            catch (...)
            {
                // A failure to log must not escape the host's commit of the mapping.
            }
        }
    }

    /** @copydoc scheduling::IWorldStore::getNativeStage */
    std::optional<common::ovstage::NativeStage> getNativeStage() const override
    {
        const auto stageId = m_state->getStageId();
        return common::ovstage::NativeStage{ ::isaacsim::usd::ovstage::getStagePtr(stageId), stageId };
    }

    /** @copydoc scheduling::IWorldStore::applyPopulation */
    interfaces::Result<void> applyPopulation(const std::string& name) override
    {
        return ::isaacsim::usd::ovstage::ensureStagePopulation(m_state->getStageId(), name);
    }

private:
    std::unique_ptr<::isaacsim::usd::ovstage::WorldState> m_state;
    // Declared after m_state, so it is withdrawn before the world state it runs through is destroyed.
    ::isaacsim::usd::ovstage::RunAccessRegistration m_runAccess;
    /// The access registerRunAccess() registered, set once before the registration publishes it; null before. Kept for
    /// the store's life, so the address that identifies the run is not reused while the store exists.
    std::shared_ptr<const ::isaacsim::usd::ovstage::IRunAccess> m_registeredAccess;
};
} // namespace details

} // namespace simulation
} // namespace isaacsim
