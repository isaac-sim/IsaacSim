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

#include "JoinedSimulation.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/common/interfaces/details/TypeNaming.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/local/details/SchemaFallbacks.hpp>
#include <isaacsim/context/remote/RemoteContext.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/StageLayout.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace remote
{

namespace
{

using interfaces::Result;
using interfaces::StatusCode;

/** @brief Whether an attribute describes the structure (`usd-prim-type`, `usd-children`, ...), which is the host's. */
bool isStructural(std::string_view attribute)
{
    return attribute.substr(0, 4) == "usd-";
}

interfaces::Unexpected structureFixed()
{
    return interfaces::Unexpected(
        interfaces::Status{ StatusCode::eNotSupported,
                            "The structure of a joined simulation is the host's, which is fixed once its run starts",
                            {} });
}

/**
 * @brief Refuse writes of the progression protocol's reserved prims or names, or of a name reserved for simulation
 * input, before they are sent, with the messages a local run's input (usd::ovstage::IRunAccess::writeInput()) gives.
 */
Result<void> rejectReserved(const std::vector<interfaces::AttributeWrite>& writes)
{
    for (const auto& write : writes)
    {
        if (auto allowed = interfaces::details::progression::rejectReserved(write.paths, write.attribute); !allowed)
        {
            return allowed;
        }
    }
    return {};
}

/** @brief Identify writes whose values can use a type from the host's stage. */
const std::vector<std::string>* untypedPaths(const interfaces::AttributeWrite& write)
{
    const auto* paths = interfaces::details::QueryAccess::pathList(write.paths);
    return paths && !paths->empty() && !write.values.getTypeName() &&
                   !std::holds_alternative<interfaces::Values::ArrayList>(write.values.getStorage()) ?
               paths :
               nullptr;
}

/** @brief Read the shared stored type, including selections whose stored arrays have different lengths. */
std::optional<std::string> readStoredType(const interfaces::IData& host,
                                          const interfaces::AttributeWrite& write,
                                          const std::vector<std::string>& paths)
{
    const auto stored = host.read(write.paths, write.attribute);
    if (stored)
    {
        return stored.getValue().getTypeName();
    }
    if (!interfaces::details::isIncompatibleRows(stored.getError()) || paths.size() <= 1)
    {
        return std::nullopt;
    }

    // A batch can have a common type even when it cannot give its rows a common array shape.
    std::optional<std::string> type;
    for (const auto& path : paths)
    {
        const auto row = host.read(interfaces::Query(path), write.attribute);
        if (!row || !row.getValue().getTypeName() || (type && row.getValue().getTypeName() != type))
        {
            return std::nullopt;
        }
        type = row.getValue().getTypeName();
    }
    return type;
}

} // namespace

/** @brief This process's stage, as a simulation context, the host's data, and the simulation joined over it. */
class RemoteContext::Impl
{
public:
    RemoteContextConfig config;
    std::shared_ptr<isaacsim::context::local::LocalContext> local;
    std::shared_ptr<RemoteSimulationData> host;
    // The host's data for readAttributes() only, through a client that opts in to the host's context; every other call
    // goes to the host, whose client does not.
    std::shared_ptr<RemoteSimulationData> tables;
    // Released first, so its native participants stop before this context lets the stage go; a native participant
    // keeps the stage open while it runs.
    std::shared_ptr<isaacsim::simulation::Simulation> simulation;
    // Writes into the joined run, through the host connection; refused once this process left the run.
    JoinedWriter joined;
    // Types that writes name, for the attributes the host's run creates.
    isaacsim::context::local::details::CreationTypes creationTypes;
    // Set once the joined simulation's close() is admitted, which refuses this context's data calls.
    JoinClosed closed = std::make_shared<std::atomic<bool>>(false);

    /** @brief Send writes to the host's run, after the checks a local run's input makes (rejectReserved()). */
    Result<void> sendToRun(const std::vector<interfaces::AttributeWrite>& writes) const
    {
        if (auto allowed = rejectReserved(writes); !allowed)
        {
            return allowed;
        }
        return joined(writes);
    }

    /**
     * @brief Send a companion's writes to the host's run in one request, all or none.
     * @details The host's run creates an attribute it lacks from the values it is written, so untyped values are
     * written with the type the prims' schemas declare named where they hold it (details::CreationTypes). Refused with
     * StatusCode::eInvalidArgument, as a prim stores an attribute with another type, each untyped column the host
     * stores with a type other than the one sent is named once with the stored type, where that keeps the values'
     * shape and, for several numbers per row, gives one row per prim, and the writes are sent again; the other columns
     * keep their types. A column is never converted to another element type: one whose values have another element
     * type than stored is sent again with the caller's values, so the host takes or refuses the writes as host code's.
     * The `mutation_started` detail does not cross the wire, so this client cannot see it: the retry relies on the
     * host refusing a request all or none, which its run does. The host's structure, which this process's stage holds,
     * is fixed while the context simulates. Body fields are not planned here: the host's context takes them as it
     * takes host code's.
     */
    Result<void> sendNamedToRun(const std::vector<interfaces::AttributeWrite>& writes)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteContext.sendNamedToRun");
        // A reserved name is refused as given, before any type is named or read.
        if (auto allowed = rejectReserved(writes); !allowed)
        {
            return allowed;
        }
        std::vector<std::optional<interfaces::Values>> typed;
        typed.reserve(writes.size());
        for (const auto& item : writes)
        {
            typed.push_back(creationTypes.name(
                item.paths, item.attribute, item.values, *local, *local, static_cast<uint64_t>(local->getStageId())));
        }
        const auto send = [&]
        {
            std::vector<interfaces::AttributeWrite> named;
            named.reserve(writes.size());
            for (size_t index = 0; index < writes.size(); ++index)
            {
                const auto& item = writes[index];
                named.push_back({ item.paths, item.attribute, typed[index] ? *typed[index] : item.values });
            }
            return sendToRun(named);
        };
        auto written = send();
        if (written || written.getError().code != StatusCode::eInvalidArgument)
        {
            return written;
        }
        bool changed = false;
        for (size_t index = 0; index < writes.size(); ++index)
        {
            const auto& item = writes[index];
            const auto* paths = untypedPaths(item);
            // As for a declared type, several numbers per row are named only with one row per prim, so that no row is
            // broadcast to other prims.
            const auto* numbers = std::get_if<isaacsim::common::array::Array>(&item.values.getStorage());
            const auto rows = item.values.getBatchSize();
            if (!paths || (numbers && numbers->size() != rows && rows != paths->size()))
            {
                continue;
            }
            const auto stored = readStoredType(*host, item, *paths);
            if (!stored || stored == (typed[index] ? typed[index]->getTypeName() : item.values.getTypeName()))
            {
                continue;
            }
            // A column is never converted to another element type: it is sent again with the caller's values, without
            // the declared type named on them, which can have converted them.
            if (!interfaces::details::keepsElementType(item.values, *stored))
            {
                if (typed[index])
                {
                    typed[index].reset();
                    changed = true;
                }
                continue;
            }
            if (auto restored = interfaces::details::nameValuesTypeKeepingShape(item.values, *stored))
            {
                typed[index] = std::move(*restored);
                changed = true;
            }
        }
        return changed ? send() : std::move(written);
    }

    /** @brief The refusal of a data call once the joined simulation closed (refuseClosedJoin()). */
    std::optional<interfaces::Status> refuseClosed() const
    {
        return refuseClosedJoin(*closed);
    }

    bool simulating() const noexcept
    {
        return local->isSimulating();
    }

    /** @brief Run a stage operation only when the context can open or borrow a local stage. */
    template <class Operation>
    auto onLocalStage(Operation&& operation) const -> decltype(operation(*local))
    {
        if (config.stageFree)
        {
            return interfaces::Unexpected(
                interfaces::Status{ StatusCode::eNotSupported, "This operation requires a local stage", {} });
        }
        return operation(*local);
    }

    /** @brief Connect to the host, and join its simulation with the native participants on the local stage. */
    static Result<std::unique_ptr<Impl>> join(RemoteContextConfig config,
                                              std::shared_ptr<isaacsim::context::local::LocalContext> local)
    {
        // The data client, the control client and every participant's endpoint share the configured connection.
        RemoteSimulationClientConfig data{ config.connection, config.simulationId, config.accessToken, config.deadline };
        auto host = RemoteSimulationData::connect(data);
        if (!host)
        {
            return interfaces::Unexpected(std::move(host.getError()));
        }
        data.hostContext = true;
        auto tables = RemoteSimulationData::connect(std::move(data));
        if (!tables)
        {
            return interfaces::Unexpected(std::move(tables.getError()));
        }
        auto impl = std::make_unique<Impl>();
        impl->config = std::move(config);
        impl->local = std::move(local);
        impl->host = std::move(host.getValue());
        impl->tables = std::move(tables.getValue());
        const std::weak_ptr<isaacsim::context::local::LocalContext> weak = impl->local;
        auto simulation = joinSimulation(
            impl->config, impl->host,
            [weak]() -> std::optional<JoinedStage>
            {
                auto stage = weak.lock();
                if (!stage || !stage->isSimulating())
                {
                    return std::nullopt;
                }
                return JoinedStage{ stage->getStageId(), stage };
            },
            impl->closed);
        if (!simulation)
        {
            return interfaces::Unexpected(std::move(simulation.getError()));
        }
        impl->simulation = std::move(simulation.getValue().simulation);
        impl->joined = std::move(simulation.getValue().write);
        return impl;
    }
};

RemoteContext::RemoteContext(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

RemoteContext::~RemoteContext() = default;

Result<std::shared_ptr<RemoteContext>> makeRemoteContext(RemoteContextConfig config)
{
    if (auto checked = checkJoinConfig(config); !checked)
    {
        return interfaces::Unexpected(std::move(checked.getError()));
    }
    auto impl = RemoteContext::Impl::join(std::move(config), isaacsim::context::local::makeLocalContext());
    if (!impl)
    {
        return interfaces::Unexpected(std::move(impl.getError()));
    }
    return std::shared_ptr<RemoteContext>(new RemoteContext(std::move(impl.getValue())));
}

Result<std::shared_ptr<RemoteContext>> makeRemoteContext(RemoteContextConfig config,
                                                         int64_t stageId,
                                                         isaacsim::context::usd::Backend backend)
{
    if (config.stageFree)
    {
        return interfaces::Unexpected(
            interfaces::Status{ StatusCode::eInvalidArgument, "A stage-free context cannot borrow a stage", {} });
    }
    if (auto checked = checkJoinConfig(config); !checked)
    {
        return interfaces::Unexpected(std::move(checked.getError()));
    }
    auto local = isaacsim::context::local::makeLocalContext(stageId, backend);
    if (!local)
    {
        return interfaces::Unexpected(std::move(local.getError()));
    }
    auto impl = RemoteContext::Impl::join(std::move(config), std::move(local.getValue()));
    if (!impl)
    {
        return interfaces::Unexpected(std::move(impl.getError()));
    }
    return std::shared_ptr<RemoteContext>(new RemoteContext(std::move(impl.getValue())));
}

Result<void> RemoteContext::finalize()
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.finalize(); });
}

Result<void> RemoteContext::close()
{
    // A participant the simulation releases may hold the last reference to this context, so only locals are used.
    const auto local = m_impl->local;
    const auto simulation = m_impl->simulation;
    if (m_impl->config.stageFree)
    {
        return simulation->close();
    }
    // The simulation's native participants run on the stage, so they stop first.
    if (local->isSimulating())
    {
        if (auto closed = simulation->close(); !closed)
        {
            return closed;
        }
    }
    return local->close();
}

int64_t RemoteContext::getStageId() const noexcept
{
    return m_impl->local->getStageId();
}

bool RemoteContext::isSimulating() const noexcept
{
    return m_impl->simulating();
}

const RemoteContextConfig& RemoteContext::getConfig() const noexcept
{
    return m_impl->config;
}

std::shared_ptr<isaacsim::simulation::Simulation> RemoteContext::getSimulation() const noexcept
{
    return m_impl->simulation;
}

Result<interfaces::Values> RemoteContext::read(const interfaces::Query& paths,
                                               std::string_view attribute,
                                               std::optional<interfaces::Timestamp> time) const
{
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    if (m_impl->config.stageFree || (m_impl->simulating() && (time || !isStructural(attribute))))
    {
        auto read = _readHost(paths, attribute, time, false);
        if (!read)
        {
            return interfaces::Unexpected(std::move(read.getError()));
        }
        return std::move(read.getValue().values);
    }
    return m_impl->local->read(paths, attribute, time);
}

Result<interfaces::Values> RemoteContext::readColumns(const interfaces::Query& paths,
                                                      std::string_view attribute,
                                                      const std::vector<int64_t>& columns,
                                                      std::optional<interfaces::Timestamp> time) const
{
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    if (!m_impl->config.stageFree && !m_impl->simulating())
    {
        return m_impl->local->readColumns(paths, attribute, columns, time);
    }
    return interfaces::IData::readColumns(paths, attribute, columns, time);
}

Result<interfaces::TimestampedValues> RemoteContext::_readHost(const interfaces::Query& paths,
                                                               std::string_view attribute,
                                                               std::optional<interfaces::Timestamp> time,
                                                               bool timestamped) const
{
    // The host's context derives what host code gets, such as schema fallbacks, poses and masses. The protocol's
    // layout drops a unit component axis, so a host names the type of values that keep one, which then gets it back.
    bool declared = false;
    auto read = m_impl->tables->_read(paths, attribute, time, timestamped, &declared);
    if (read && declared)
    {
        read.getValue().values = isaacsim::usd::ovstage::toStageLayout(std::move(read.getValue().values));
    }
    return read;
}

Result<interfaces::TimestampedValues> RemoteContext::readWithTimestamps(const interfaces::Query& paths,
                                                                        std::string_view attribute,
                                                                        std::optional<interfaces::Timestamp> time) const
{
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    if (m_impl->config.stageFree || m_impl->simulating())
    {
        return _readHost(paths, attribute, time, true);
    }
    return m_impl->local->readWithTimestamps(paths, attribute, time);
}

Result<interfaces::AttributeTable> RemoteContext::readAttributes(const interfaces::Query& paths,
                                                                 const std::vector<std::string>& attributes,
                                                                 std::optional<interfaces::Timestamp> time) const
{
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    if (m_impl->config.stageFree || m_impl->simulating())
    {
        return isaacsim::usd::ovstage::toStageLayout(m_impl->tables->readAttributes(paths, attributes, time));
    }
    return m_impl->local->readAttributes(paths, attributes, time);
}

Result<std::vector<interfaces::Values>> RemoteContext::readBatch(const interfaces::Query& paths,
                                                                 const std::vector<std::string>& attributes,
                                                                 std::optional<interfaces::Timestamp> time) const
{
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    if (!m_impl->config.stageFree && !m_impl->simulating())
    {
        return m_impl->local->readBatch(paths, attributes, time);
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteContext.readBatch");
    // The host's table, packed as IData packs one once the selection is checked. Only the table's own refusal is
    // recovered from: a check of the selection, or rows the packing rejects, fail the batch.
    std::optional<interfaces::Status> declined;
    auto batch = interfaces::details::readDenseBatch(paths, attributes,
                                                     [&]
                                                     {
                                                         auto table = readAttributes(paths, attributes, time);
                                                         if (!table)
                                                         {
                                                             declined = table.getError();
                                                         }
                                                         return table;
                                                     });
    if (batch || !declined)
    {
        return batch;
    }
    // The wire names no absent prim or attribute of a table, so a table refused INVALID_ARGUMENT without details is
    // read column by column only to name the absence a column read reports; any other outcome keeps the table's
    // refusal.
    if (declined->code == StatusCode::eInvalidArgument && declined->details.empty())
    {
        for (const auto& attribute : attributes)
        {
            auto values = _readHost(paths, attribute, time, false);
            if (!values && interfaces::details::isAbsent(values.getError()))
            {
                return interfaces::Unexpected(std::move(values.getError()));
            }
        }
        return batch;
    }
    // A refusal that allows the scalar fallback goes to the caller, as host code's batch gives it before the first
    // start or while paused. A table the host refuses otherwise, such as of text or of poses its context derives, is
    // read column by column from the host, at the batch's time, as host code's batch reads each column in a run.
    if (declined->code != StatusCode::eNotSupported || interfaces::details::allowsScalarFallback(*declined))
    {
        return batch;
    }
    std::vector<interfaces::Values> columns;
    columns.reserve(attributes.size());
    for (const auto& attribute : attributes)
    {
        auto values = _readHost(paths, attribute, time, false);
        if (!values)
        {
            return interfaces::Unexpected(std::move(values.getError()));
        }
        columns.push_back(std::move(values.getValue().values));
    }
    return columns;
}

Result<void> RemoteContext::write(const interfaces::Query& paths,
                                  std::string_view attribute,
                                  interfaces::Values values,
                                  std::optional<interfaces::Timestamp> time)
{
    // This client has no participant identity, so it sets no time: refused before anything is read or sent.
    if (time)
    {
        return interfaces::Unexpected(interfaces::details::makeTimedWriteRefusal());
    }
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    if (m_impl->config.stageFree)
    {
        std::vector<interfaces::AttributeWrite> writes;
        writes.push_back({ paths, std::string(attribute), std::move(values) });
        return writeBatch(writes);
    }
    if (m_impl->simulating())
    {
        return m_impl->sendNamedToRun({ { paths, std::string(attribute), std::move(values) } });
    }
    return m_impl->local->write(paths, attribute, std::move(values));
}

Result<void> RemoteContext::writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                       std::optional<interfaces::Timestamp> time)
{
    // This client has no participant identity, so it sets no time: refused before anything is read or sent.
    if (time)
    {
        return interfaces::Unexpected(interfaces::details::makeTimedWriteRefusal());
    }
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteContext.writeBatch");
    // A companion's batch goes where its single write goes: to the host's run once finalized, else to its own stage.
    if (!m_impl->config.stageFree)
    {
        return m_impl->simulating() ? m_impl->sendNamedToRun(writes) : m_impl->local->writeBatch(writes);
    }

    // A host prim can be replaced during the run. Resolve its current declaration for every untyped column, except for
    // an entity-scoped engine name, which no schema of this repository declares, so that its write reads nothing from
    // the host first.
    std::vector<std::optional<std::string>> types;
    types.reserve(writes.size());
    for (const auto& item : writes)
    {
        types.push_back(untypedPaths(item) && interfaces::details::entityScope(item.attribute).empty() ?
                            isaacsim::context::local::details::declaredTypeName(
                                item.paths, item.attribute, *m_impl->host, *m_impl->local) :
                            std::nullopt);
    }
    const auto submit = [&]() -> Result<void>
    {
        if (std::none_of(types.begin(), types.end(), [](const auto& type) { return type.has_value(); }))
        {
            return m_impl->sendToRun(writes);
        }
        std::vector<interfaces::AttributeWrite> prepared;
        prepared.reserve(writes.size());
        for (size_t index = 0; index < writes.size(); ++index)
        {
            const auto& item = writes[index];
            if (!types[index])
            {
                prepared.push_back(item);
                continue;
            }
            auto typed = interfaces::details::nameValuesTypeKeepingShape(item.values, *types[index]);
            if (!typed)
            {
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eInvalidArgument,
                                                                  "Values cannot represent type '" + *types[index] +
                                                                      "' for '" + item.attribute + "'",
                                                                  {} });
            }
            prepared.push_back({ item.paths, item.attribute, std::move(*typed) });
        }
        return m_impl->sendToRun(prepared);
    };

    auto written = submit();
    if (written || written.getError().code != StatusCode::eInvalidArgument ||
        written.getError().details.count("mutation_started") != 0)
    {
        return written;
    }

    // Retry the entire request only with types known to be stored. A rejected write must not accidentally create a
    // schema property with a different type. Explicitly typed input is never changed, nor numbers of rank three or
    // more that a stored type would flatten: they travel as the wire names them or are refused. Nor is any column
    // converted to another element type: one whose values have another element type than stored is sent again with
    // the caller's values, and the host takes or refuses the request as host code's.
    bool changed = false;
    for (size_t index = 0; index < writes.size(); ++index)
    {
        const auto& item = writes[index];
        const auto* numbers = std::get_if<isaacsim::common::array::Array>(&item.values.getStorage());
        if (const auto* paths = untypedPaths(item))
        {
            auto stored = readStoredType(*m_impl->host, item, *paths);
            if (!stored || stored == types[index])
            {
                continue;
            }
            // A column is never converted to another element type: it is sent again with the caller's values, without
            // the declared type named on them, which can have converted them.
            if (!interfaces::details::keepsElementType(item.values, *stored))
            {
                if (types[index])
                {
                    types[index].reset();
                    changed = true;
                }
                continue;
            }
            if (!numbers || numbers->ndim() <= 2 || interfaces::details::nameValuesTypeKeepingShape(item.values, *stored))
            {
                types[index] = std::move(stored);
                changed = true;
            }
        }
    }
    return changed ? submit() : std::move(written);
}

Result<void> RemoteContext::create()
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.create(); });
}

Result<void> RemoteContext::create(const interfaces::StageSource& source)
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.create(source); });
}

Result<void> RemoteContext::save() const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.save(); });
}

Result<void> RemoteContext::save(const interfaces::StageSink& sink) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.save(sink); });
}

Result<void> RemoteContext::addReferenceToStage(std::string_view usdPath,
                                                const interfaces::Query& paths,
                                                std::string_view typeName)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.addReferenceToStage(usdPath, paths, typeName); });
}

Result<void> RemoteContext::setParameter(std::string_view provider, std::string_view name, interfaces::Parameter value)
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.setParameter(provider, name, std::move(value)); });
}

Result<interfaces::Parameter> RemoteContext::getParameter(std::string_view provider, std::string_view name) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.getParameter(provider, name); });
}

Result<std::vector<interfaces::SchemaAttribute>> RemoteContext::getSchemaAttributes(
    const std::string& typeName, const std::vector<std::string>& appliedSchemas) const
{
    return m_impl->local->getSchemaAttributes(typeName, appliedSchemas);
}

Result<bool> RemoteContext::canApplyApiSchema(const std::string& typeName, const std::string& apiSchema) const
{
    return m_impl->local->canApplyApiSchema(typeName, apiSchema);
}

Result<std::vector<interfaces::VariantSets>> RemoteContext::getVariantSets(const interfaces::Query& paths) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.getVariantSets(paths); });
}

Result<std::vector<interfaces::VariantSelection>> RemoteContext::getVariantSelection(const interfaces::Query& paths) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.getVariantSelection(paths); });
}

Result<void> RemoteContext::setVariantSelection(const interfaces::Query& paths,
                                                const interfaces::VariantSelection& variants)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.setVariantSelection(paths, variants); });
}

Result<std::vector<bool>> RemoteContext::applyApi(const interfaces::Query& paths,
                                                  std::string_view schemaType,
                                                  std::optional<std::string_view> instanceName)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.applyApi(paths, schemaType, instanceName); });
}

Result<std::vector<bool>> RemoteContext::removeApi(const interfaces::Query& paths,
                                                   std::string_view schemaType,
                                                   std::optional<std::string_view> instanceName)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.removeApi(paths, schemaType, instanceName); });
}

Result<std::vector<bool>> RemoteContext::isA(const interfaces::Query& paths, std::string_view schemaType) const
{
    if (!m_impl->config.stageFree)
    {
        return m_impl->local->isA(paths, schemaType);
    }
    if (auto refused = m_impl->refuseClosed())
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteContext.isA");

    // Resolve the original selection first. An absent explicit path is an error, while a type mismatch is false.
    auto selected = m_impl->host->read(paths, "usd-path");
    if (!selected)
    {
        auto error = std::move(selected.getError());
        if (interfaces::details::isAbsent(error))
        {
            error.code = StatusCode::eNotFound;
        }
        return interfaces::Unexpected(std::move(error));
    }
    // RemoteSimulationData validates that path columns contain strings before returning a successful read.
    const auto& ordered = std::get<interfaces::Values::StringList>(selected.getValue().getStorage());
    if (ordered.empty())
    {
        return std::vector<bool>{};
    }
    auto query = paths;
    query.contains("usd-prim-type-hierarchy", schemaType);
    auto matched = m_impl->host->read(query, "usd-path");
    if (!matched)
    {
        return interfaces::Unexpected(std::move(matched.getError()));
    }
    const auto& matches = std::get<interfaces::Values::StringList>(matched.getValue().getStorage());
    const std::unordered_set<std::string_view> members(matches.begin(), matches.end());
    std::vector<bool> result;
    result.reserve(ordered.size());
    for (const auto& path : ordered)
    {
        result.push_back(members.count(path) != 0);
    }
    return result;
}

Result<std::vector<bool>> RemoteContext::hasApi(const interfaces::Query& paths,
                                                std::string_view schemaType,
                                                std::optional<std::string_view> instanceName) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.hasApi(paths, schemaType, instanceName); });
}

Result<void> RemoteContext::definePrim(const interfaces::Query& paths, std::string_view typeName)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.definePrim(paths, typeName); });
}

Result<void> RemoteContext::clonePrim(std::string_view source, const std::vector<std::string>& targets)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.clonePrim(source, targets); });
}

Result<void> RemoteContext::removePrim(const interfaces::Query& paths)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.removePrim(paths); });
}

Result<void> RemoteContext::movePrim(std::string_view from, std::string_view to)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.movePrim(from, to); });
}

Result<void> RemoteContext::createPrimAttribute(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::string_view typeName)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.createPrimAttribute(paths, attribute, typeName); });
}

Result<void> RemoteContext::removePrimAttribute(const interfaces::Query& paths, std::string_view attribute)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.removePrimAttribute(paths, attribute); });
}

Result<std::vector<interfaces::AttributeConnections>> RemoteContext::getPrimAttributeConnections(
    const interfaces::Query& paths, std::string_view attribute) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.getPrimAttributeConnections(paths, attribute); });
}

Result<void> RemoteContext::setPrimAttributeConnections(const interfaces::Query& paths,
                                                        std::string_view attribute,
                                                        const std::vector<interfaces::AttributeConnections>& sources)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage)
                                { return stage.setPrimAttributeConnections(paths, attribute, sources); });
}

Result<std::vector<std::vector<std::string>>> RemoteContext::getPrimRelationshipTargets(const interfaces::Query& paths,
                                                                                        std::string_view relationship) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.getPrimRelationshipTargets(paths, relationship); });
}

Result<void> RemoteContext::setPrimRelationshipTargets(const interfaces::Query& paths,
                                                       std::string_view relationship,
                                                       const std::vector<std::vector<std::string>>& targets)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage)
                                { return stage.setPrimRelationshipTargets(paths, relationship, targets); });
}

Result<interfaces::Values> RemoteContext::getPrimPropertyMetadata(const interfaces::Query& paths,
                                                                  std::string_view property,
                                                                  std::string_view key) const
{
    return m_impl->onLocalStage([&](auto& stage) { return stage.getPrimPropertyMetadata(paths, property, key); });
}

Result<void> RemoteContext::setPrimPropertyMetadata(const interfaces::Query& paths,
                                                    std::string_view property,
                                                    std::string_view key,
                                                    const interfaces::Values& values)
{
    if (m_impl->simulating())
    {
        return structureFixed();
    }
    return m_impl->onLocalStage([&](auto& stage) { return stage.setPrimPropertyMetadata(paths, property, key, values); });
}

} // namespace remote
} // namespace context
} // namespace isaacsim
