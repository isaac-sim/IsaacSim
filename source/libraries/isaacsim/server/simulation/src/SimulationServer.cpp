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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/ControlRoute.hpp>
#include <isaacsim/server/simulation/ParticipantRouter.hpp>
#include <isaacsim/server/simulation/PrimPath.hpp>
#include <isaacsim/server/simulation/RaggedRead.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace server
{
namespace simulation
{

namespace
{

namespace interfaces = common::interfaces;
namespace protocol = isaacsim::protocol::ovsim;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::details::QueryAccess;
namespace progression = interfaces::details::progression;

interfaces::Status failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Status{ code, std::move(message), {} };
}

/**
 * @brief Refuse a key that names no single prim (namesOnePrim()) before a context's provider can take it as a pattern
 * that selects several prims.
 * @throw interfaces::Status StatusCode::eInvalidArgument naming the first such path.
 */
void requirePrimPaths(const std::vector<std::string>& paths)
{
    for (const auto& path : paths)
    {
        if (!namesOnePrim(path))
        {
            throw failure(interfaces::StatusCode::eInvalidArgument, "Invalid absolute prim path '" + path + "'");
        }
    }
}

/**
 * @brief A failure whose protocol status differs from the call code its StatusCode maps to.
 * @details A read beyond the simulation's progress is FAILED_PRECONDITION in the protocol, while
 * interfaces::IData reports it as StatusCode::eOutOfRange.
 */
struct ProtocolFailure
{
    interfaces::Status status; ///< Failure reported to Isaac Sim clients.
    protocol::CallCode code; ///< Call code of the protocol.
};

/**
 * @brief A call that the server refuses because the simulation it serves is not running any more: it was released,
 * or the server stops while the call waits.
 */
struct NotRunning
{
    protocol::MutationApplication application; ///< What the refused call applied.
};

/** @brief Rows of one attribute read: one value column, with the prim and publication time of each row. */
/**
 * @brief Prims refused as unpublished, beside others, that a path-list read of more than
 * protocol::g_kMaximumPrimByPrim prims splits its parts down to: past 2·g_kSplitRefusals·⌈log2 n⌉ attempts for n
 * prims, the parts not read are left out as refused, so that a list of n engine prims costs O(log n) reads rather than
 * 2n. Shorter lists are split down to every prim.
 */
constexpr int g_kSplitRefusals = 8;

/** @brief The structural attribute of a prim's type, empty for a typeless prim. */
constexpr std::string_view g_kPrimTypeAttribute = "usd-prim-type";

struct AttributeRows
{
    wire::ValueColumn column;
    std::vector<std::string> paths; ///< Prim of each row, or empty when the prims are unknown.
    std::vector<interfaces::Timestamp> times; ///< Publication time of each row, or empty without timestamps.
};

template <class Value>
Value take(interfaces::Result<Value> result)
{
    if (!result)
    {
        throw std::move(result.getError());
    }
    return std::move(result.getValue());
}

void check(interfaces::Result<void> result)
{
    if (!result)
    {
        throw std::move(result.getError());
    }
}

/** @brief Compare two byte strings in time independent of where they differ. */
bool sameSecret(std::string_view left, std::string_view right)
{
    if (left.size() != right.size())
    {
        return false;
    }
    unsigned char difference = 0;
    for (size_t index = 0; index < left.size(); ++index)
    {
        difference |= static_cast<unsigned char>(left[index] ^ right[index]);
    }
    return difference == 0;
}

/** @brief Whether an Isaac Sim client opted a request in to the host's context: its key once, set to `1`. */
bool optsInToHostContext(const protocol::IServerCall& call)
{
    const auto optIn = call.getRequestMetadata(protocol::g_kHostContextMetadata);
    return optIn.count == 1 && optIn.first == protocol::g_kHostContextRequest;
}

/** @brief Whether a request opts in to a rows read from the host's context: both keys, each once, set to `1`. */
bool asksForRows(const protocol::IServerCall& call)
{
    const auto rows = call.getRequestMetadata(protocol::g_kReadRowsMetadata);
    return optsInToHostContext(call) && rows.count == 1 && rows.first == protocol::g_kReadRowsRequest;
}

/** @brief The axes of one value of @p typeName in World State's layout: 1 for a value per prim, 2 for an array. */
size_t valueAxes(std::string_view typeName)
{
    const auto endsWith = [&](std::string_view suffix)
    { return typeName.size() >= suffix.size() && typeName.substr(typeName.size() - suffix.size()) == suffix; };
    return endsWith("_array") || endsWith("[]") ? 2 : 1;
}

/**
 * @brief Whether values of @p typeName keep the axis of one component that the protocol's layout drops, as a stage
 * lays them out: `(rows, 1)`, or `(rows, elements, 1)` for an array.
 */
bool keepsUnitComponentAxis(const common::array::Array& numbers, std::string_view typeName)
{
    return numbers.ndim() == 1 + valueAxes(typeName) && numbers.shape().shape().back() == 1;
}

/** @brief The steady-clock time of a call's deadline, or no value for a call without one. */
std::optional<std::chrono::steady_clock::time_point> steadyDeadline(const protocol::IServerCall& call)
{
    const auto deadline = call.getDeadline();
    if (deadline == std::chrono::system_clock::time_point::max())
    {
        return std::nullopt;
    }
    const auto left = std::max<std::chrono::system_clock::duration>(
        deadline - std::chrono::system_clock::now(), std::chrono::system_clock::duration::zero());
    return std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(left);
}

/**
 * @brief The run that a simulation or a context serves (interfaces::details::IRunBoundData), or null for none.
 * @param[in] served A simulation or a context; the run comes from its run-bound interface, not from its data.
 */
template <class Served>
std::shared_ptr<const void> runOf(const Served& served)
{
    const auto* bound = dynamic_cast<const interfaces::details::IRunBoundData*>(&served);
    return bound ? bound->servedRun() : nullptr;
}

/** @brief Whether a simulation and a context both still serve a run (runOf()); never for a null context or run. */
bool servesRun(const interfaces::ISimulation& simulation,
               const interfaces::IData* context,
               const std::shared_ptr<const void>& servedRun)
{
    return context && servedRun && runOf(simulation) == servedRun && runOf(*context) == servedRun;
}

/**
 * @brief Whether a read's failure refuses an attribute that the state the context serves does not hold: engine data
 * while a run is in progress (interfaces::details::g_kSimulationRunningDetail), or data the simulation does not publish
 * (interfaces::details::g_kUnpublishedDetail). The details of such a refusal are added to @p reasons.
 */
bool refusesUnpublished(const interfaces::Status& status, interfaces::Status& reasons)
{
    bool refused = false;
    for (const auto name : { interfaces::details::g_kSimulationRunningDetail, interfaces::details::g_kUnpublishedDetail })
    {
        const auto entry = status.details.find(std::string(name));
        if (entry != status.details.end() && entry->second == interfaces::DetailValue(true))
        {
            reasons.details.insert_or_assign(std::string(name), true);
            refused = true;
        }
    }
    return refused;
}

/**
 * @brief The host's context as the plain-route calls of one request read and write it.
 * @details Each call runs under the request's call scope (common::exceptions::details::enterCallScope()): its budget,
 * its cancellation or the server's shutdown, and the run the server serves, which the context's route checks again
 * when it admits the call. Before each call it checks itself that the simulation and the context still serve that
 * run, so a provider that wraps the context cannot skip the check; such a provider forwards the call scope, as the
 * context's admission enforces the run. Reads copy values that would share the engine's buffers before they return
 * (common::exceptions::details::CallScopeReads::snapshot), and name the type the prims store
 * (common::exceptions::details::CallScopeReads::nameStoredTypes); a request that names its end, or a path list that
 * names `/__sp`, reads published states only (servePublished()), and values the context read from the running engine
 * that the protocol cannot carry are refused rather than left out. The first refusal because the run retired is kept
 * (retired()), and no call is made after it, so a request whose helper swallowed it still fails, and a write is never
 * applied after it. The simulation serves only its lifecycle: its state and current time.
 */
class ScopedContext final : public interfaces::IData
{
public:
    /**
     * @param[in] simulation The served simulation, whose state and current time the request consults.
     * @param[in] context The host's context, or null once released.
     * @param[in] servedRun The run the simulation and @p context shared at start, or null once released.
     * @param[in] stageId The stage of @p servedRun.
     * @param[in] deadline Time the calls' waits end at, or no value for none.
     * @param[in] cancelled Reports whether the caller gave up or the server stops.
     * @param[in] hostContext Whether an Isaac Sim client opted the request in to the host's context (namesHostTypes()).
     */
    ScopedContext(interfaces::ISimulation& simulation,
                  std::shared_ptr<interfaces::IData> context,
                  std::shared_ptr<const void> servedRun,
                  int64_t stageId,
                  std::optional<std::chrono::steady_clock::time_point> deadline,
                  std::function<bool()> cancelled,
                  bool hostContext)
        : m_simulation(simulation),
          m_context(std::move(context)),
          m_servedRun(std::move(servedRun)),
          m_stageId(stageId),
          m_deadline(deadline),
          m_cancelled(std::move(cancelled)),
          m_hostContext(hostContext)
    {
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) const override
    {
        bool live = false;
        auto values = _call(
            [&]
            {
                auto read = m_context->read(paths, attribute, time);
                // Set by the context on _call()'s scope; a provider between the server and the context forwards that
                // scope rather than entering its own, as the class requires. The mark lasts for the request.
                live = common::exceptions::details::currentCallScope()->reads.servedLive;
                return read;
            });
        if (live && values)
        {
            ++m_live[std::string(attribute)];
        }
        if (values && !_carry(values.getValue()))
        {
            return interfaces::Unexpected(live ? _uncarriedLive(attribute) : _uncarried(paths, attribute));
        }
        return values;
    }

    interfaces::Result<interfaces::TimestampedValues> readWithTimestamps(
        const interfaces::Query& paths, std::string_view attribute, std::optional<interfaces::Timestamp> time) const override
    {
        auto values = _call([&] { return m_context->readWithTimestamps(paths, attribute, time); });
        if (values && !_carry(values.getValue().values))
        {
            return interfaces::Unexpected(_uncarried(paths, attribute));
        }
        return values;
    }

    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) const override
    {
        return _call([&] { return m_context->readAttributes(paths, attributes, time); });
    }

    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override
    {
        return _call([&] { return m_context->write(paths, attribute, std::move(values), time); }, {});
    }

    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                        std::optional<interfaces::Timestamp> time = std::nullopt) override
    {
        return _call([&] { return m_context->writeBatch(writes, time); }, {});
    }

    /**
     * @brief Read a table of the context, as an opted-in rows read reads it, its values encoded after the call.
     * @details Unlike readAttributes(), its scope asks for no snapshot and no stored types, as the opted-in read always
     * has: a table names each column's type itself, and its rows are what the context's readAttributes() gives, which
     * consults neither.
     */
    interfaces::Result<interfaces::AttributeTable> readTable(const interfaces::Query& paths,
                                                             const std::vector<std::string>& attributes,
                                                             std::optional<interfaces::Timestamp> time) const
    {
        return _call([&] { return m_context->readAttributes(paths, attributes, time); }, {});
    }

    /**
     * @brief Serve the reads without a time that the request's later calls make from the state the simulation
     * published (common::exceptions::details::CallScopeReads::published), as for a request that names its end or a path
     * list that names `/__sp`, such as the initial world, which it reads without a time until time zero is readable.
     */
    void servePublished() noexcept
    {
        m_published = true;
    }

    /** @brief The served simulation, for its state and current time. */
    interfaces::ISimulation& simulation() const noexcept
    {
        return m_simulation;
    }

    /**
     * @brief Check that the simulation and the context still serve the run, as before each call to the context.
     * @throw interfaces::Status The refusal because the run retired (retired()).
     */
    void requireServing() const
    {
        if (!_serving())
        {
            throw interfaces::details::makeRunRetired("The simulation was closed or replaced");
        }
    }

    /** @brief Whether a call was refused because the run retired. */
    bool retired() const noexcept
    {
        return m_retired;
    }

    /**
     * @brief How many reads of @p attribute gave values the context read from the running engine
     * (common::exceptions::details::CallScopeReads::servedLive), which each read takes from the engine's state then.
     */
    size_t liveReads(std::string_view attribute) const
    {
        const auto found = m_live.find(attribute);
        return found == m_live.end() ? 0 : found->second;
    }

    /**
     * @brief Whether the request's plain reads name the type of values that keep the axis of one component the
     * protocol's layout drops (keepsUnitComponentAxis()), so that an Isaac Sim client that opted in restores it.
     */
    bool namesHostTypes() const noexcept
    {
        return m_hostContext;
    }

private:
    /**
     * @brief Shape values as the protocol carries them, and tell whether it does: not several arrays for one value,
     * such as a multi-buffer engine getter gives, and numbers of rank above two only with a type. A stage gives the
     * path-dictionary ids of a `string[]` with a unit axis per element, (prims, N, 1), named `uint64_array`, which the
     * protocol carries as the simulation serves them: unnamed `uint64` rows. For a request opted in to the host's
     * context, untyped numbers of rank three with more than one component are named with the tuple array that the
     * protocol decodes to their shape and dtype (protocol::nameRowType()), as a table names them; for any other
     * request they stay uncarried, so a reader without the opt-in, such as the stored-type lookup of a write that a
     * RemoteContext retries, never takes that name for a type a prim stores.
     */
    bool _carry(interfaces::Values& values) const
    {
        if (std::holds_alternative<interfaces::Values::ArrayList>(values.getStorage()))
        {
            return false;
        }
        auto* numbers = std::get_if<common::array::Array>(&values.getStorage());
        if (!numbers || numbers->ndim() <= 2 || values.getTypeName())
        {
            return true;
        }
        if (numbers->ndim() != 3)
        {
            return false;
        }
        if (numbers->shape()[2] == 1 && numbers->dtype() == common::array::Dtype::UInt64())
        {
            values.setTypeName("uint64_array");
            return true;
        }
        if (m_hostContext && numbers->shape()[0] > 0 && numbers->shape()[2] > 1)
        {
            if (auto name = protocol::nameRowType(numbers->at(0)))
            {
                values.setTypeName(std::move(*name));
                return true;
            }
        }
        return false;
    }

    /**
     * @brief The absence of an attribute whose values the protocol cannot carry, as on a simulation that has none.
     */
    static interfaces::Status _uncarried(const interfaces::Query& paths, std::string_view attribute)
    {
        const auto* listed = QueryAccess::pathList(paths);
        return interfaces::details::makeAbsent(listed && !listed->empty() ? listed->front() : std::string(),
                                               interfaces::details::Absence::eAttribute,
                                               "'" + std::string(attribute) + "' has no type the protocol carries");
    }

    /**
     * @brief The refusal of values the context read from the engine's current state during a run that the protocol
     * cannot carry: StatusCode::eNotSupported, so a client does not read them again once paused, when the engine's
     * values may differ.
     */
    static interfaces::Status _uncarriedLive(std::string_view attribute)
    {
        return interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                   "'" + std::string(attribute) +
                                       "' has no type the protocol carries, so its values from the running engine "
                                       "cannot be read across it; read it in the server's process",
                                   {} };
    }

    /** @brief Whether the simulation and the context still serve the run; once not, the call that asks is retired. */
    bool _serving() const
    {
        if (m_retired || !servesRun(m_simulation, m_context.get(), m_servedRun))
        {
            m_retired = true;
        }
        return !m_retired;
    }

    /**
     * @param[in] reads How the call's reads deliver their values: a request's reads are encoded after the call ends;
     * writes, and the reads they make, are served as in process.
     */
    template <class Call>
    auto _call(const Call& call,
               common::exceptions::details::CallScopeReads reads = { /*snapshot=*/true, /*nameStoredTypes=*/true }) const
        -> decltype(call())
    {
        if (!_serving())
        {
            return interfaces::Unexpected(interfaces::details::makeRunRetired("The simulation was closed or replaced"));
        }
        namespace calls = common::exceptions::details;
        reads.published = reads.published || m_published;
        const auto scope = calls::enterCallScope(
            m_deadline, m_cancelled,
            calls::CallTarget{ m_stageId, m_servedRun.get(),
                               dynamic_cast<const interfaces::details::IRunBoundData*>(m_context.get()) },
            reads);
        auto result = call();
        m_retired = m_retired || (!result && interfaces::details::isRunRetired(result.getError()));
        return result;
    }

    interfaces::ISimulation& m_simulation;
    std::shared_ptr<interfaces::IData> m_context;
    std::shared_ptr<const void> m_servedRun;
    int64_t m_stageId;
    std::optional<std::chrono::steady_clock::time_point> m_deadline;
    std::function<bool()> m_cancelled;
    mutable bool m_retired = false;
    mutable std::map<std::string, size_t, std::less<>> m_live;
    /// Reads without a time serve the published state (servePublished()).
    bool m_published = false;
    /// Whether an Isaac Sim client opted the request in to the host's context (namesHostTypes()).
    const bool m_hostContext;
};

class Service final : public protocol::IWorldStateHandler
{
public:
    /**
     * @param[in] context The host's context over the simulation's stage.
     * @param[in] servedRun The run that the simulation and @p context share (interfaces::details::IRunBoundData), held
     * so that its address names no later run.
     * @param[in] stageId The stage of @p servedRun.
     */
    Service(std::shared_ptr<interfaces::ISimulation> simulation,
            std::shared_ptr<interfaces::IData> context,
            std::shared_ptr<const void> servedRun,
            int64_t stageId,
            SimulationServerConfig config)
        : m_simulation(std::move(simulation)),
          m_context(std::move(context)),
          m_servedRun(std::move(servedRun)),
          m_stageId(stageId),
          m_config(std::move(config))
    {
        // Only the router keeps the binder, so releasing the router releases it, and what it holds.
        if (m_config.bindParticipant)
        {
            m_router = std::make_unique<ParticipantRouter>(std::move(m_config.bindParticipant), m_config.maximumWait);
            m_config.bindParticipant = nullptr;
        }
        // start() checked that a simulation that accepts control implements its control interface.
        if (m_config.acceptControl)
        {
            m_control = std::make_unique<ControlRoute>(m_simulation.get(),
                                                       dynamic_cast<interfaces::ISimulationControl*>(m_simulation.get()),
                                                       m_config.maximumWait);
        }
    }

    /** @brief Stop waiting reads and release the simulation once no request uses it. */
    void stop()
    {
        m_stopping = true;
        if (m_router)
        {
            m_router->close();
        }
        if (m_control)
        {
            m_control->close();
        }
    }

    /** @brief Release the simulation, the context, the binder and the bound endpoints; called once no request runs. */
    void release()
    {
        std::shared_ptr<interfaces::ISimulation> released;
        std::shared_ptr<interfaces::IData> context;
        std::shared_ptr<const void> servedRun;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            released = std::move(m_simulation);
            context = std::move(m_context);
            servedRun = std::move(m_servedRun);
        }
        // The binder may hold its owner, as a Python one can, so it goes with the server's other references.
        m_router.reset();
        m_control.reset();
        // The last reference may destroy the simulation, which joins its workers; do that outside the lock. Destroying
        // the context can close the stage, so the simulation goes first, and the context last.
        released.reset();
        servedRun.reset();
        context.reset();
    }

    protocol::CallStatus readWorldState(protocol::IServerCall& call,
                                        const wire::ReadWorldStateRequest& request,
                                        wire::ReadWorldStateResponse& response) override
    {
        if (auto routed = _route(
                call, request.simulation_id(),
                [&](interfaces::ISimulation& simulation, const std::string& participantId)
                {
                    return m_router->read(
                        call, [&] { return _readMapping(call, simulation); }, participantId, request, response);
                },
                [&] { return m_control->read(call, request, response); }))
        {
            return *routed;
        }
        if (asksForRows(call))
        {
            return _serveTable(call, request, response);
        }
        return _serve(call, request.simulation_id(),
                      [&](interfaces::ISimulation& simulation) { _readPlain(call, simulation, request, response); });
    }

    protocol::CallStatus writeWorldState(protocol::IServerCall& call,
                                         const wire::WriteWorldStateRequest& request,
                                         wire::WriteWorldStateResponse& /*response*/) override
    {
        if (auto routed = _route(
                call, request.simulation_id(),
                [&](interfaces::ISimulation& /*simulation*/, const std::string& participantId)
                { return m_router->write(call, participantId, request); },
                [&] { return m_control->write(call, request); }))
        {
            return *routed;
        }
        return _serve(call, request.simulation_id(),
                      [&](interfaces::ISimulation& simulation) { _writePlain(call, simulation, request); });
    }

    protocol::CallStatus readSimulationTime(protocol::IServerCall& call,
                                            const wire::ReadSimulationTimeRequest& request,
                                            wire::ReadSimulationTimeResponse& response) override
    {
        return _serve(call, request.simulation_id(),
                      [&](interfaces::ISimulation& simulation)
                      {
                          if (request.attributes_size() > 0)
                          {
                              throw failure(interfaces::StatusCode::eNotSupported,
                                            "Per-attribute simulation times are not supported");
                          }
                          // Once the run retired, the time is refused as every other call through the context.
                          _throughContext(call, simulation, protocol::MutationApplication::eNotApplicable,
                                          [&](ScopedContext& data, interfaces::Status& /*leftOut*/)
                                          {
                                              const auto mapping = _findMapping(data);
                                              response.set_simulation_time_ns(_ordinalOf(mapping, _readableTime(data)));
                                          });
                      });
    }

private:
    /** @brief The failure of a request without this simulation's access token, if it lacks it. */
    std::optional<protocol::CallStatus> _unauthenticated(const protocol::IServerCall& call) const
    {
        if (m_config.accessToken.empty())
        {
            return std::nullopt;
        }
        // A repeated token entry is malformed, whatever the entries hold.
        const auto token = call.getRequestMetadata(protocol::g_kAccessTokenMetadata);
        if (token.count != 1 || !sameSecret(token.first, m_config.accessToken))
        {
            return protocol::CallStatus{ protocol::CallCode::eUnauthenticated,
                                         "The request lacks the World State access token of this simulation",
                                         {},
                                         false };
        }
        return std::nullopt;
    }

    /**
     * @brief Serve a request that names a participant on the participant route.
     * @return The request's status, or no value for a request that names no participant.
     */
    template <class Handler, class ControlHandler>
    std::optional<protocol::CallStatus> _route(protocol::IServerCall& call,
                                               const std::string& simulationId,
                                               Handler&& handler,
                                               ControlHandler&& controlHandler)
    {
        const auto participant = call.getRequestMetadata(protocol::g_kParticipantIdMetadata);
        if (participant.count == 0)
        {
            return std::nullopt;
        }
        // Access is checked first, so a caller without it learns nothing else about the simulation.
        if (auto denied = _unauthenticated(call))
        {
            return denied;
        }
        // Failures carry their StatusCode, as on the plain route.
        const auto refuse = [&](interfaces::StatusCode code, std::string message)
        { return protocol::failServerCall(call, failure(code, std::move(message))); };
        const std::string participantId(participant.first);
        if (participant.count > 1 || participantId.empty() ||
            participantId.size() > protocol::g_kMaximumParticipantIdBytes)
        {
            return refuse(interfaces::StatusCode::eInvalidArgument,
                          "A request names one participant of at most " +
                              std::to_string(protocol::g_kMaximumParticipantIdBytes) + " bytes");
        }
        std::shared_ptr<interfaces::ISimulation> simulation;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            simulation = m_simulation;
        }
        if (!simulation || simulationId != m_config.simulationId)
        {
            return refuse(interfaces::StatusCode::eNotFound, "Simulation '" + simulationId + "' does not exist");
        }
        // The control participant's route carries run commands, which the server accepts only when configured to.
        const bool control = participantId == progression::g_kControlEndpointName;
        if (control && !m_control)
        {
            return refuse(interfaces::StatusCode::eNotSupported, "This server accepts no control commands");
        }
        if (!control && !m_router)
        {
            return refuse(
                interfaces::StatusCode::eNotSupported, "This server serves no participants on the participant route");
        }
        try
        {
            return control ? controlHandler() : handler(*simulation, participantId);
        }
        catch (const std::exception& error)
        {
            return protocol::CallStatus{ protocol::CallCode::eInternal, error.what(), {}, false };
        }
    }

    /** @brief Admit a request, run it, and convert its failure to a call status. */
    template <class Handler>
    protocol::CallStatus _serve(protocol::IServerCall& call, const std::string& simulationId, Handler&& handler)
    {
        if (auto denied = _unauthenticated(call))
        {
            return *denied;
        }
        std::shared_ptr<interfaces::ISimulation> simulation;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            simulation = m_simulation;
        }
        try
        {
            if (simulationId != m_config.simulationId)
            {
                throw failure(interfaces::StatusCode::eNotFound, "Simulation '" + simulationId + "' does not exist");
            }
            // A released simulation is retired: refused before admission, the call applied nothing.
            if (!simulation)
            {
                throw NotRunning{ protocol::MutationApplication::eDefinitelyNotApplied };
            }
            handler(*simulation);
            return protocol::CallStatus{};
        }
        catch (const NotRunning& refused)
        {
            return protocol::failNotRunning(call, refused.application);
        }
        catch (const ProtocolFailure& error)
        {
            call.addTrailer(protocol::g_kStatusCodeMetadata, std::to_string(static_cast<int>(error.status.code)));
            return protocol::CallStatus{ error.code, error.status.message, {}, false };
        }
        catch (const interfaces::Status& status)
        {
            return protocol::failServerCall(call, status);
        }
        catch (const std::exception& error)
        {
            return protocol::CallStatus{ protocol::CallCode::eInternal, error.what(), {}, false };
        }
    }

    // -----------------------------------------------------------------------
    // Reads
    // -----------------------------------------------------------------------

    /**
     * @brief The end of a read's wait budget: its arrival plus its `max_wait_ms`, at most the server's maximum wait,
     * and no later than the call's own deadline.
     */
    std::chrono::steady_clock::time_point _requestDeadline(const protocol::IServerCall& call, int32_t maximumWaitMs) const
    {
        auto deadline = std::chrono::steady_clock::now() +
                        std::min(std::chrono::milliseconds(std::max(maximumWaitMs, 0)), m_config.maximumWait);
        if (const auto transport = steadyDeadline(call))
        {
            deadline = std::min(deadline, *transport);
        }
        return deadline;
    }

    /**
     * @brief Serve a plain-route call through the host's context (ScopedContext), under the call's deadline,
     * cancellation and the server's shutdown.
     * @details A call refused because the run retired fails the request as not running, with nothing applied, also
     * when a helper swallowed the refusal; so does a context call that the server's shutdown ended. The reply carries
     * at most one status details trailer (protocol::g_kStatusDetailsMetadata): a failure's details, or, on success,
     * those @p body collected, such as why attributes were left out.
     * @param[in] application What a refused call applied: nothing for a write, not applicable for a read.
     * @param[in] body Serves the call: `body(ScopedContext&, interfaces::Status& leftOut)`.
     */
    template <class Body>
    void _throughContext(protocol::IServerCall& call,
                         interfaces::ISimulation& simulation,
                         protocol::MutationApplication application,
                         Body&& body)
    {
        std::shared_ptr<interfaces::IData> context;
        std::shared_ptr<const void> servedRun;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            context = m_context;
            servedRun = m_servedRun;
        }
        // A read's wait budget bounds only its wait for its end. The context's calls are bounded by the call's
        // deadline: the simulation refuses a lease past its call scope's deadline even when it is free, so a budget
        // spent on that wait would fail calls on readable data.
        ScopedContext scoped(
            simulation, std::move(context), std::move(servedRun), m_stageId, steadyDeadline(call),
            [this, &call] { return m_stopping || call.isCancelled(); }, optsInToHostContext(call));
        const auto refuseEnded = [&](const interfaces::Status* failure)
        {
            if (scoped.retired())
            {
                protocol::addStatusDetails(call, interfaces::details::makeRunRetired({}));
                throw NotRunning{ application };
            }
            // The server's shutdown ends the context's waits too.
            if (failure && m_stopping && failure->code == interfaces::StatusCode::eCancelled)
            {
                throw NotRunning{ application };
            }
        };
        interfaces::Status leftOut{};
        try
        {
            body(scoped, leftOut);
        }
        catch (const ProtocolFailure& error)
        {
            refuseEnded(&error.status);
            protocol::addStatusDetails(call, error.status);
            throw;
        }
        catch (const interfaces::Status& status)
        {
            refuseEnded(&status);
            protocol::addStatusDetails(call, status);
            throw;
        }
        refuseEnded(nullptr);
        protocol::addStatusDetails(call, leftOut);
    }

    /**
     * @brief Serve a plain-route read from the host's context (_throughContext()).
     * @details A path list that names a reserved prim reads at the read's end, or at the latest time the simulation can
     * read, so that the progression's values and the other prims' come from one sealed state; before the first start
     * it is refused as the progression has no values yet.
     */
    void _readPlain(protocol::IServerCall& call,
                    interfaces::ISimulation& simulation,
                    const wire::ReadWorldStateRequest& request,
                    wire::ReadWorldStateResponse& response)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SimulationServer.read");
        const auto deadline = _requestDeadline(call, request.max_wait_ms());
        _throughContext(call, simulation, protocol::MutationApplication::eNotApplicable,
                        [&](ScopedContext& data, interfaces::Status& leftOut)
                        { _read(call, data, leftOut, deadline, request, response); });
    }

    /**
     * @brief Read on the plain route.
     * @param[in] data Serves the reads of attributes, prims and the progression: the host's context.
     * @param[in,out] leftOut Collects why attributes were left out (_readLeavingOut()).
     * @param[in] deadline The end of the read's wait budget (_requestDeadline()).
     */
    void _read(protocol::IServerCall& call,
               ScopedContext& data,
               interfaces::Status& leftOut,
               std::chrono::steady_clock::time_point deadline,
               const wire::ReadWorldStateRequest& request,
               wire::ReadWorldStateResponse& response)
    {
        if (request.query_case() != wire::ReadWorldStateRequest::kRead)
        {
            throw failure(interfaces::StatusCode::eInvalidArgument, "This server returns no iterators to continue");
        }
        const auto& spec = request.read();
        std::vector<std::string> selected;
        bool selectsPaths = false;
        for (const auto& name : spec.select())
        {
            if (name == "*")
            {
                throw failure(interfaces::StatusCode::eNotSupported, "Selecting every attribute is not supported");
            }
            if (name.empty() || name.find('*') != std::string::npos)
            {
                throw failure(interfaces::StatusCode::eInvalidArgument, "Invalid attribute name '" + name + "'");
            }
            if (name == protocol::g_kPathAttribute)
            {
                selectsPaths = true;
            }
            else if (std::find(selected.begin(), selected.end(), name) == selected.end())
            {
                selected.push_back(name);
            }
        }
        // The plain route addresses time by ordinal; the simulation reads by time.
        const auto& range = spec.simulation_time_range();
        const std::optional<int64_t> endOrdinal =
            range.has_simulation_time_ns() ? std::optional<int64_t>(range.simulation_time_ns()) : std::nullopt;
        const std::optional<int64_t> startOrdinal = range.has_start_simulation_time_ns() ?
                                                        std::optional<int64_t>(range.start_simulation_time_ns()) :
                                                        std::nullopt;
        if (startOrdinal && endOrdinal && *startOrdinal > *endOrdinal)
        {
            throw failure(interfaces::StatusCode::eInvalidArgument, "The time range starts after it ends");
        }
        if ((startOrdinal && *startOrdinal < 0) || (endOrdinal && *endOrdinal < 0))
        {
            throw failure(interfaces::StatusCode::eOutOfRange, "Ordinals are not negative");
        }
        const auto mapping = endOrdinal || startOrdinal ? std::optional<progression::TimeMapping>(_requireMapping(data)) :
                                                          _findMapping(data);
        // The initial world is the latest state until time zero is readable, so a read ending there reads the latest.
        const bool initialWorld = endOrdinal && *endOrdinal == mapping->timeZeroOrdinal - 1;
        const auto initialWorldGone = [&]
        {
            return failure(interfaces::StatusCode::eOutOfRange,
                           "The initial world is not readable once the simulation can read time zero");
        };
        if (initialWorld && _isReady(data, 0))
        {
            throw initialWorldGone();
        }
        const std::optional<interfaces::Timestamp> end =
            endOrdinal && !initialWorld ? std::optional<interfaces::Timestamp>(_timeEndingAt(*mapping, *endOrdinal)) :
                                          std::nullopt;
        const std::optional<interfaces::Timestamp> start =
            startOrdinal ? std::optional<interfaces::Timestamp>(_timeStartingAt(*mapping, *startOrdinal)) : std::nullopt;
        const auto history = spec.has_history() && spec.history() != wire::HISTORY_UNSPECIFIED ?
                                 spec.history() :
                                 (start ? wire::FULL : wire::LATEST);
        if (history == wire::FULL)
        {
            throw failure(interfaces::StatusCode::eNotSupported, "Reading the full change history is not supported");
        }
        const bool timestamped = history == wire::LATEST_TIMESTAMPED || start.has_value();
        auto query = take(protocol::decodeFilter(spec.filter()));
        const bool progressionList = progression::selectsReservedPrim(query);
        if (progressionList && !mapping)
        {
            throw failure(interfaces::StatusCode::eOutOfRange,
                          "The simulation fixes its time-to-ordinal mapping at its first start");
        }
        // A read that names its end, or a path list that names a reserved prim, which reads one sealed state, reads a
        // published state, never the engine's current one: before time zero is readable, both read the initial world.
        if (endOrdinal || progressionList)
        {
            data.servePublished();
        }

        if (end)
        {
            _waitFor(call, data, *end, request.max_wait_ms(), deadline);
        }
        // Progress before reading bounds from below what the reads deliver, as they read the latest state.
        // The latest time readable (_readableTime()); an explicit end was readable once the wait returned, and -1 is
        // the initial world.
        auto current = _readableTime(data);
        // A path list that names a reserved prim reads one sealed state: its end, or the latest readable one. With no
        // time readable, the initial world is the latest state, read without a time.
        auto at = !end && progressionList && current >= 0 ? std::optional<interfaces::Timestamp>(current) : end;
        // The context stamps a value it did not take from a publication, such as a schema fallback, with time zero,
        // which can be later than the state the read reports. Its result sets report at most the time read at, or the
        // latest time readable once an attribute was read: a stamp capped there, as a read without an end can return a
        // value another participant published after that time. A read without publication times reports none, so it
        // does not look for that time.
        const auto latestSet = [&]() -> std::optional<interfaces::Timestamp>
        {
            if (!timestamped)
            {
                return std::nullopt;
            }
            return at ? *at : _readableTime(data);
        };
        const auto readSets = [&]
        {
            if (selected.empty() && !selectsPaths)
            {
                return;
            }
            // Duplicate paths are dropped; a predicate is listed once, so every attribute reads the same prims.
            std::vector<std::string> prims;
            std::optional<std::vector<std::string>> existing;
            const auto* list = QueryAccess::pathList(query);
            if (list)
            {
                std::set<std::string_view> seen;
                for (const auto& path : *list)
                {
                    if (seen.insert(path).second)
                    {
                        prims.push_back(path);
                    }
                }
                // The context's providers can take a key as a pattern for several prims.
                requirePrimPaths(prims);
            }
            else
            {
                prims = _listPrims(data, query, at);
            }
            if (selected.empty())
            {
                auto* set = response.add_result_sets();
                if (history == wire::LATEST_TIMESTAMPED)
                {
                    // Prim paths have no publication time of their own; they are as of the read.
                    set->set_simulation_time_ns(endOrdinal.value_or(_ordinalOf(mapping, current)));
                }
                set->add_attributes(std::string(protocol::g_kPathAttribute));
                // A list of no prims reads none, so it lists none without a read.
                check(protocol::encodeValues(
                    interfaces::Values(list && !prims.empty() ? _existingPrims(data, prims, at) : prims),
                    *set->add_columns()));
            }
            std::set<std::string> listed;
            for (const auto& attribute : selected)
            {
                auto rows = _readLeavingOut(data, prims, existing, attribute, at, timestamped, leftOut);
                for (const auto& group : rows)
                {
                    listed.insert(group.paths.begin(), group.paths.end());
                }
                _addResultSets(response, std::move(rows), attribute, selectsPaths, start,
                               history == wire::LATEST_TIMESTAMPED, mapping, latestSet());
            }
            // Select is a projection, not a filter: matched prims without any selected attribute still list their
            // paths. A read from a start time returns changes, so it lists only prims with changed values.
            // A timestamped read has no time to give these prims, and a read from a start time returns changes.
            if (selectsPaths && !selected.empty() && history == wire::LATEST && !start && listed.size() < prims.size())
            {
                // Prims listed by a predicate may have left since, so take which exist now. The set is extra
                // information, so a simulation that cannot list prims this way only leaves it out.
                std::vector<std::string> matched;
                try
                {
                    matched = _existingPrims(data, prims, at);
                }
                catch (const interfaces::Status&)
                {
                    matched.clear();
                }
                interfaces::Values::StringList unlisted;
                for (const auto& path : matched)
                {
                    if (!listed.count(path))
                    {
                        unlisted.push_back(path);
                    }
                }
                if (!unlisted.empty())
                {
                    auto* set = response.add_result_sets();
                    set->add_attributes(std::string(protocol::g_kPathAttribute));
                    check(protocol::encodeValues(interfaces::Values(std::move(unlisted)), *set->add_columns()));
                }
            }
        };
        // A latest read that names a reserved prim reads again, whole, at the latest readable step (_readableTime())
        // when the step it read at did not serve it, at most twice: once if it read the initial world while the run
        // sealed time zero, as its attributes may then come from different steps, and once if it was out of range at a
        // pinned step.
        const auto pinAt = [&](interfaces::Timestamp time)
        {
            response.clear_result_sets();
            leftOut = interfaces::Status{};
            current = time;
            at = time;
        };
        bool retried = false;
        for (;;)
        {
            try
            {
                readSets();
            }
            catch (const interfaces::Status& status)
            {
                // The context may hold a value only from a step the run sealed after the time kept. Such a read is
                // out of range at that time, so it reads again at the latest readable step now, once; without a newer
                // one the refusal stands.
                if (retried || end || !at || status.code != interfaces::StatusCode::eOutOfRange)
                {
                    throw;
                }
                const auto newer = _readableTime(data);
                if (newer <= *at)
                {
                    throw;
                }
                retried = true;
                pinAt(newer);
                continue;
            }
            // Read without a time, the initial world is one state only while no step published over it; once time zero
            // is readable, a step may have published between two attributes' reads. Until then the reads found the
            // initial world. A read at a time stays pinned, so this reads again at most once.
            if (const auto sealed = !endOrdinal && progressionList && !at ? _readableTime(data) : -1; sealed >= 0)
            {
                pinAt(sealed);
                continue;
            }
            break;
        }
        // The context may read progression values without the check of the run that its other reads make, as
        // LocalContext does, so a run that replaced the served one during the reads could have given its own; as for
        // the mapping (_findMapping()), the run is checked once they are done.
        if (progressionList)
        {
            data.requireServing();
        }
        // Time zero may have become readable during the read, which then could hold its values.
        if (initialWorld && _isReady(data, 0))
        {
            throw initialWorldGone();
        }
        // Without an end, attributes are each read at their own latest state, which the run may have advanced past the
        // time taken before the reads, so the read watermark stays that time, through which every attribute was
        // delivered. The progress the run completed during the reads raises the available watermark.
        const auto progressed = data.simulation().getCurrentTime() > current ? _readableTime(data) : current;
        response.set_available_watermark_ns(_ordinalOf(mapping, progressed));
        response.set_read_watermark_ns(endOrdinal.value_or(_ordinalOf(mapping, current)));
    }

    // -----------------------------------------------------------------------
    // Opted-in reads from the host's context
    // -----------------------------------------------------------------------

    /**
     * @brief Serve a plain-route read that opts in to a rows read from the host's context.
     * @details The acknowledgment goes on every reply after the access token check, and every failure carries its
     * details of protocol::statusDetailNames(). The rest is the plain route's: the simulation identifier, a released
     * simulation, and the conversion of failures.
     */
    protocol::CallStatus _serveTable(protocol::IServerCall& call,
                                     const wire::ReadWorldStateRequest& request,
                                     wire::ReadWorldStateResponse& response)
    {
        if (auto denied = _unauthenticated(call))
        {
            return *denied;
        }
        call.addTrailer(protocol::g_kHostContextMetadata, protocol::g_kHostContextRowsForm);
        return _serve(call, request.simulation_id(),
                      [&](interfaces::ISimulation& simulation)
                      {
                          _throughContext(call, simulation, protocol::MutationApplication::eNotApplicable,
                                          [&](ScopedContext& data, interfaces::Status& /*leftOut*/)
                                          { _readTable(call, data, request, response); });
                      });
    }

    /**
     * @brief Read the selected attributes as one table of the host's context, the selection resolved in the same call.
     * @details The progression checks, the waits and the watermarks are the plain route's.
     */
    void _readTable(protocol::IServerCall& call,
                    ScopedContext& data,
                    const wire::ReadWorldStateRequest& request,
                    wire::ReadWorldStateResponse& response)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SimulationServer.readTable");
        // The context serves the simulation's run only while both still name the run they shared at start.
        data.requireServing();
        if (request.query_case() != wire::ReadWorldStateRequest::kRead)
        {
            throw failure(interfaces::StatusCode::eInvalidArgument, "This server returns no iterators to continue");
        }
        const auto& spec = request.read();
        std::vector<std::string> selected;
        for (const auto& name : spec.select())
        {
            if (name.empty() || name.find('*') != std::string::npos)
            {
                throw failure(interfaces::StatusCode::eInvalidArgument,
                              "A rows read selects attributes by name, not '" + name + "'");
            }
            if (name != protocol::g_kPathAttribute)
            {
                selected.push_back(name);
            }
        }
        // A table holds the latest values, without publication times or changes since a start.
        const auto& range = spec.simulation_time_range();
        if (range.has_start_simulation_time_ns() ||
            (spec.has_history() && spec.history() != wire::HISTORY_UNSPECIFIED && spec.history() != wire::LATEST))
        {
            throw failure(interfaces::StatusCode::eInvalidArgument,
                          "A rows read reads the latest values, without publication times or a start");
        }
        const std::optional<int64_t> endOrdinal =
            range.has_simulation_time_ns() ? std::optional<int64_t>(range.simulation_time_ns()) : std::nullopt;
        if (endOrdinal && *endOrdinal < 0)
        {
            throw failure(interfaces::StatusCode::eOutOfRange, "Ordinals are not negative");
        }
        const auto mapping =
            endOrdinal ? std::optional<progression::TimeMapping>(_requireMapping(data)) : _findMapping(data);
        // As for the plain route: the initial world is the latest state until time zero is readable.
        const bool initialWorld = endOrdinal && *endOrdinal == mapping->timeZeroOrdinal - 1;
        if (endOrdinal)
        {
            data.servePublished();
        }
        const auto initialWorldGone = [&]
        {
            return failure(interfaces::StatusCode::eOutOfRange,
                           "The initial world is not readable once the simulation can read time zero");
        };
        if (initialWorld && _isReady(data, 0))
        {
            throw initialWorldGone();
        }
        const std::optional<interfaces::Timestamp> end =
            endOrdinal && !initialWorld ? std::optional<interfaces::Timestamp>(_timeEndingAt(*mapping, *endOrdinal)) :
                                          std::nullopt;
        const auto query = take(protocol::decodeFilter(spec.filter()));
        if (end)
        {
            _waitFor(call, data, *end, request.max_wait_ms(), _requestDeadline(call, request.max_wait_ms()));
        }
        const auto current = _readableTime(data);
        const auto table = take(data.readTable(query, selected, end));
        // The table's prims, in its order, then each attribute's rows of the prims that hold a value.
        auto* prims = response.add_result_sets();
        prims->add_attributes(std::string(protocol::g_kPathAttribute));
        check(protocol::encodeValues(interfaces::Values(table.paths), *prims->add_columns()));
        for (const auto& column : table.columns)
        {
            if (column.rows.size() != table.paths.size())
            {
                throw failure(interfaces::StatusCode::eInternalError, "The context read a column of other prims");
            }
            // Rows of one encoding share a set; values of different types travel in sets of their own.
            std::vector<AttributeRows> groups;
            for (size_t index = 0; index < column.rows.size(); ++index)
            {
                if (!column.rows[index])
                {
                    continue;
                }
                // Without the column's type, each row names its own, so that it travels in its own shape.
                const auto& value = *column.rows[index];
                AttributeRows row;
                check(protocol::encodeRows(
                    { value }, column.typeName ? column.typeName : protocol::nameRowType(value), row.column));
                // The column's declared type travels, so the client lays out its rows as the context does, unless the
                // row holds World State's layout of a one-component type, which a client then keeps; a type named
                // only to carry an untyped row does not.
                if (column.typeName && value.ndim() != valueAxes(*column.typeName) - 1)
                {
                    row.column.set_type_name(*column.typeName);
                }
                auto group = std::find_if(groups.begin(), groups.end(),
                                          [&](const AttributeRows& candidate)
                                          { return protocol::sameEncoding(candidate.column, row.column); });
                if (group == groups.end())
                {
                    groups.emplace_back();
                    group = std::prev(groups.end());
                }
                check(protocol::appendRows(row.column, { 0 }, group->column));
                group->paths.push_back(table.paths[index]);
            }
            for (auto& group : groups)
            {
                auto* set = response.add_result_sets();
                set->add_attributes(std::string(protocol::g_kPathAttribute));
                check(protocol::encodeValues(interfaces::Values(std::move(group.paths)), *set->add_columns()));
                set->add_attributes(column.attribute);
                *set->add_columns() = std::move(group.column);
            }
        }
        // Time zero may have become readable during the read, which then could hold its values.
        if (initialWorld && _isReady(data, 0))
        {
            throw initialWorldGone();
        }
        const auto progressed = data.simulation().getCurrentTime() > current ? _readableTime(data) : current;
        response.set_available_watermark_ns(_ordinalOf(mapping, progressed));
        response.set_read_watermark_ns(endOrdinal.value_or(_ordinalOf(mapping, current)));
        call.addTrailer(protocol::g_kTableTimeMetadata, std::to_string(table.time));
    }

    /**
     * @brief The run's time-to-ordinal mapping, or no value before the simulation has fixed it.
     * @details The context reads it from `/__sp`. The simulation fixes it at its first start for its run, so once read
     * it is kept, and served while the simulation and the context still serve that run; an absent one is read again.
     * @throw interfaces::Status The read's failure, such as the refusal because the run retired.
     */
    std::optional<progression::TimeMapping> _findMapping(const ScopedContext& data)
    {
        // The check of the run calls the simulation and the context, so it runs outside the lock; the mapping is
        // never cleared once kept.
        if (auto kept = _keptMapping())
        {
            data.requireServing();
            return kept;
        }
        auto mapping = progression::readTimeMapping(data);
        if (!mapping)
        {
            // A run that replaced the served one before the read may not have started, and then has no mapping either,
            // so the run is checked before the failure says the served one has none.
            data.requireServing();
            // A simulation without a mapping yet, or one that publishes none, serves untimed requests only.
            if (!data.retired() && (mapping.getError().code == interfaces::StatusCode::eOutOfRange ||
                                    mapping.getError().code == interfaces::StatusCode::eNotFound ||
                                    interfaces::details::isAbsent(mapping.getError())))
            {
                return std::nullopt;
            }
            throw std::move(mapping.getError());
        }
        // The run may have retired between the two reads, which then may have read another run's values.
        data.requireServing();
        std::lock_guard<std::mutex> lock(m_mappingMutex);
        m_mapping = mapping.getValue();
        return m_mapping;
    }

    /** @brief The mapping an earlier request found for the served run (_findMapping()), or no value before. */
    std::optional<progression::TimeMapping> _keptMapping()
    {
        std::lock_guard<std::mutex> lock(m_mappingMutex);
        return m_mapping;
    }

    /**
     * @brief The run's mapping for the participant route's barrier (_findMapping()), under the call's scope.
     * @return The mapping; StatusCode::eOutOfRange before the simulation has fixed it; or the read's failure.
     */
    interfaces::Result<progression::TimeMapping> _readMapping(protocol::IServerCall& call,
                                                              interfaces::ISimulation& simulation)
    {
        std::shared_ptr<interfaces::IData> context;
        std::shared_ptr<const void> servedRun;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            context = m_context;
            servedRun = m_servedRun;
        }
        const ScopedContext data(
            simulation, std::move(context), std::move(servedRun), m_stageId, steadyDeadline(call),
            [this, &call] { return m_stopping || call.isCancelled(); }, /*hostContext=*/false);
        try
        {
            if (auto mapping = _findMapping(data))
            {
                return *mapping;
            }
            return interfaces::Unexpected(failure(interfaces::StatusCode::eOutOfRange, "The run has no mapping yet"));
        }
        catch (const interfaces::Status& status)
        {
            return interfaces::Unexpected(status);
        }
    }

    /** @brief The run's time-to-ordinal mapping, which a request that names an ordinal needs. */
    progression::TimeMapping _requireMapping(const ScopedContext& data)
    {
        auto mapping = _findMapping(data);
        if (!mapping)
        {
            // As for a time not yet readable: a client may retry once the simulation has started.
            throw ProtocolFailure{ failure(interfaces::StatusCode::eOutOfRange,
                                           "The simulation has no time-to-ordinal mapping before its first start"),
                                   protocol::CallCode::eFailedPrecondition };
        }
        return *mapping;
    }

    /**
     * @brief The ordinal of the end of a time step, or the initial world for a time before zero.
     * @details Without a mapping no step can have completed, which -1 reports.
     */
    static int64_t _ordinalOf(const std::optional<progression::TimeMapping>& mapping, interfaces::Timestamp time)
    {
        if (!mapping)
        {
            return -1;
        }
        if (time < 0)
        {
            return mapping->timeZeroOrdinal - 1;
        }
        const auto ordinal = mapping->getStepEnd(time);
        if (!ordinal)
        {
            throw failure(interfaces::StatusCode::eOutOfRange, "The time has no ordinal");
        }
        return *ordinal;
    }

    /** @brief The time whose state a read ending at an ordinal returns: reads end at the end of a time step. */
    static interfaces::Timestamp _timeEndingAt(const progression::TimeMapping& mapping, int64_t ordinal)
    {
        if (ordinal < mapping.timeZeroOrdinal - 1)
        {
            throw failure(interfaces::StatusCode::eOutOfRange, "The ordinal precedes the run");
        }
        const auto time = mapping.getTimeEndingAt(ordinal);
        if (!time)
        {
            throw failure(interfaces::StatusCode::eNotSupported,
                          "This simulation reads at the end of a time step, not at ordinal " + std::to_string(ordinal));
        }
        return *time;
    }

    /** @brief The first time a read of changes from an ordinal covers: changes start with a time step. */
    static interfaces::Timestamp _timeStartingAt(const progression::TimeMapping& mapping, int64_t ordinal)
    {
        if (ordinal <= mapping.timeZeroOrdinal)
        {
            return 0;
        }
        const auto time = mapping.getTimeStartingAt(ordinal);
        if (!time)
        {
            throw failure(interfaces::StatusCode::eNotSupported,
                          "This simulation reads changes from the start of a time step, not from ordinal " +
                              std::to_string(ordinal));
        }
        return *time;
    }

    /**
     * @brief Whether the context can read time zero.
     * @details The simulation confirms time zero without moving its current time from zero, so probe the context's
     * read of no prims at time zero, which waits no longer than the call's deadline.
     * @throw interfaces::Status The probe's failure when its wait ended (StatusCode::eTimeout,
     * StatusCode::eCancelled) or the run retired; any other failure but StatusCode::eOutOfRange counts as readable.
     */
    static bool _timeZeroReadable(const ScopedContext& data)
    {
        auto probe = data.read(interfaces::Query(std::vector<std::string>{}), protocol::g_kPathAttribute, 0);
        if (probe)
        {
            return true;
        }
        auto& error = probe.getError();
        if (error.code == interfaces::StatusCode::eTimeout || error.code == interfaces::StatusCode::eCancelled ||
            interfaces::details::isRunRetired(error))
        {
            throw std::move(error);
        }
        return error.code != interfaces::StatusCode::eOutOfRange;
    }

    /**
     * @brief The latest time the context can read, or -1 while only the initial world is: the simulation's current
     * time once it is past zero, as the simulation confirms a time only once its cycle is sealed; at exactly zero, time
     * zero while the context can read it (_timeZeroReadable()); a negative current time is the initial world.
     * @details An end `t` is ready once this is at least `t`. The time only grows while the server serves its run, so
     * the watermarks of sequential calls do not go back.
     * @throw interfaces::Status The refusal with run_retired once the run retired (ScopedContext::requireServing()),
     * or the probe's failure (_timeZeroReadable()).
     */
    static interfaces::Timestamp _readableTime(const ScopedContext& data)
    {
        const auto current = data.simulation().getCurrentTime();
        if (current != 0)
        {
            data.requireServing();
            return std::max<interfaces::Timestamp>(current, -1);
        }
        return _timeZeroReadable(data) ? 0 : -1;
    }

    /**
     * @brief Whether the context can read an end: a time past zero once the simulation's current time reached it,
     * time zero as _readableTime() finds it.
     * @throw interfaces::Status As _readableTime().
     */
    static bool _isReady(const ScopedContext& data, interfaces::Timestamp time)
    {
        if (time > 0)
        {
            const bool reached = data.simulation().getCurrentTime() >= time;
            data.requireServing();
            return reached;
        }
        return _readableTime(data) >= 0;
    }

    /**
     * @brief Wait, within the request's budget, for the simulation to confirm progress through a time.
     * @param[in] deadline The end of the request's budget (_requestDeadline()).
     * @throw interfaces::Status The refusal with run_retired as soon as the run retires during the wait
     * (ScopedContext::requireServing()), or the probe's failure (_isReady()).
     */
    void _waitFor(const protocol::IServerCall& call,
                  const ScopedContext& data,
                  interfaces::Timestamp time,
                  int32_t maximumWaitMs,
                  std::chrono::steady_clock::time_point deadline)
    {
        const auto readable = [&] { return _isReady(data, time); };
        if (readable())
        {
            return;
        }
        if (maximumWaitMs <= 0)
        {
            throw ProtocolFailure{ failure(interfaces::StatusCode::eOutOfRange,
                                           "The simulation has not progressed through " + std::to_string(time) + " ns"),
                                   protocol::CallCode::eFailedPrecondition };
        }
        auto interval = std::chrono::milliseconds(1);
        while (!readable())
        {
            data.requireServing();
            const auto state = data.simulation().getState();
            if (state == interfaces::SimulationState::eCompleted || state == interfaces::SimulationState::eFailed)
            {
                throw failure(interfaces::StatusCode::ePreconditionFailed,
                              "The simulation ended before progressing through " + std::to_string(time) + " ns");
            }
            // The server retires the simulation it serves when it stops; a read applied nothing.
            if (m_stopping)
            {
                throw NotRunning{ protocol::MutationApplication::eNotApplicable };
            }
            if (call.isCancelled() || std::chrono::steady_clock::now() >= deadline)
            {
                throw failure(interfaces::StatusCode::eTimeout, "The simulation did not progress through " +
                                                                    std::to_string(time) + " ns within the wait budget");
            }
            std::this_thread::sleep_for(interval);
            interval = std::min(interval * 2, std::chrono::milliseconds(16));
        }
    }

    /**
     * @brief Read one attribute of a selection as per-prim rows of their own shapes, when every selected prim holds it.
     * @return The encoded rows, or no value if the provider cannot read them so, so that the dense read's failure
     * stands.
     */
    static std::optional<AttributeRows> _readRaggedRows(const interfaces::IData& data,
                                                        const interfaces::Query& selection,
                                                        const std::string& attribute,
                                                        std::optional<interfaces::Timestamp> end)
    {
        auto table = data.readAttributes(selection, { attribute }, end);
        if (!table || table.getValue().columns.size() != 1)
        {
            return std::nullopt;
        }
        std::vector<common::array::Array> present;
        for (auto& row : table.getValue().columns.front().rows)
        {
            if (!row)
            {
                return std::nullopt;
            }
            present.push_back(std::move(*row));
        }
        AttributeRows rows;
        if (!protocol::encodeRows(present, table.getValue().columns.front().typeName, rows.column))
        {
            return std::nullopt;
        }
        return rows;
    }

    /** @brief Read one attribute of a selection, as encoded rows with their publication times when requested. */
    static interfaces::Result<AttributeRows> _readRows(const interfaces::IData& data,
                                                       const interfaces::Query& selection,
                                                       const std::string& attribute,
                                                       std::optional<interfaces::Timestamp> end,
                                                       bool timestamped)
    {
        AttributeRows rows;
        interfaces::Values values(interfaces::Values::StringList{});
        if (timestamped)
        {
            auto read = data.readWithTimestamps(selection, attribute, end);
            if (!read)
            {
                return interfaces::Unexpected(std::move(read.getError()));
            }
            values = std::move(read.getValue().values);
            rows.times = std::move(read.getValue().timestamps);
        }
        else
        {
            auto read = data.read(selection, attribute, end);
            if (!read)
            {
                // Rows of different shapes, such as point clouds of different sizes, cannot form one array; the
                // protocol carries them as per-prim arrays.
                if (auto ragged = needsRaggedRead(read.getError()) ? _readRaggedRows(data, selection, attribute, end) :
                                                                     std::nullopt)
                {
                    return std::move(*ragged);
                }
                return interfaces::Unexpected(std::move(read.getError()));
            }
            values = std::move(read.getValue());
        }
        auto encoded = protocol::encodeValues(values, rows.column);
        if (!encoded)
        {
            return interfaces::Unexpected(std::move(encoded.getError()));
        }
        // The packed field implies a structural type in the protocol's layout, which drops a unit component axis; an
        // opted-in request is told the host's type where its values keep that axis, so the client lays them out again.
        const auto* context = dynamic_cast<const ScopedContext*>(&data);
        const auto* numbers = std::get_if<common::array::Array>(&values.getStorage());
        if (context && context->namesHostTypes() && numbers && values.getTypeName() &&
            keepsUnitComponentAxis(*numbers, *values.getTypeName()))
        {
            rows.column.set_type_name(*values.getTypeName());
        }
        return rows;
    }

    /** @brief List the prims a predicate selection matches, in the provider's order. */
    static std::vector<std::string> _listPrims(const interfaces::IData& data,
                                               const interfaces::Query& selection,
                                               std::optional<interfaces::Timestamp> end)
    {
        auto values = take(data.read(selection, protocol::g_kPathAttribute, end));
        auto* paths = std::get_if<interfaces::Values::StringList>(&values.getStorage());
        if (!paths)
        {
            throw failure(interfaces::StatusCode::eInternalError, "The simulation listed prims that are not paths");
        }
        return std::move(*paths);
    }

    /** @brief The prims of a path list that a HAS listing of an attribute names, or the failure of that listing. */
    static interfaces::Result<std::set<std::string, std::less<>>> _listHolders(const interfaces::IData& data,
                                                                               const std::vector<std::string>& paths,
                                                                               const std::string& attribute,
                                                                               std::optional<interfaces::Timestamp> end)
    {
        auto holding = interfaces::Query(paths);
        holding.has(attribute);
        auto listed = data.read(holding, protocol::g_kPathAttribute, end);
        if (!listed)
        {
            return interfaces::Unexpected(std::move(listed.getError()));
        }
        const auto* found = std::get_if<interfaces::Values::StringList>(&listed.getValue().getStorage());
        if (!found)
        {
            throw failure(interfaces::StatusCode::eInternalError, "The simulation listed prims that are not paths");
        }
        return std::set<std::string, std::less<>>(found->begin(), found->end());
    }

    /**
     * @brief Keep the prims of a path list that exist, in its order.
     * @details A path list that names a missing prim fails a read as a whole, so the existing prims are listed with a
     * HAS predicate on their paths, which does not list the pseudo-root: that is read on its own. A list whose
     * predicate the provider refuses, as one it cannot evaluate or one at an end it cannot serve, is read by halves
     * (_readByHalves()).
     */
    static std::vector<std::string> _existingPrims(const interfaces::IData& data,
                                                   const std::vector<std::string>& paths,
                                                   std::optional<interfaces::Timestamp> end)
    {
        const std::string attribute(protocol::g_kPathAttribute);
        auto all = data.read(interfaces::Query(paths), attribute, end);
        if (all || !interfaces::details::isAbsent(all.getError()))
        {
            take(std::move(all));
            return paths;
        }
        auto listed = _listHolders(data, paths, attribute, end);
        std::set<std::string, std::less<>> exists;
        if (listed)
        {
            exists = std::move(listed.getValue());
            if (std::find(paths.begin(), paths.end(), "/") != paths.end() && !exists.count("/"))
            {
                // Only the root's absence leaves it out; another failure fails the read.
                auto root = data.read(interfaces::Query(std::string("/")), attribute, end);
                if (root || !interfaces::details::isAbsent(root.getError()))
                {
                    take(std::move(root));
                    exists.insert("/");
                }
            }
        }
        else
        {
            // A listing the provider refuses, as one it cannot evaluate or one at an end it cannot serve, is no hint.
            std::vector<AttributeRows> groups;
            _readByHalves(data, paths, attribute, end, false, std::move(all.getError()), nullptr, groups);
            for (const auto& group : groups)
            {
                exists.insert(group.paths.begin(), group.paths.end());
            }
        }
        std::vector<std::string> existing;
        for (const auto& path : paths)
        {
            if (exists.count(path))
            {
                existing.push_back(path);
            }
        }
        return existing;
    }

    /** @brief Add rows of prims to the group of their encoding, or as a group of their own. */
    static void _addRows(std::vector<AttributeRows>& groups, AttributeRows rows)
    {
        const auto group = std::find_if(groups.begin(), groups.end(),
                                        [&](const AttributeRows& candidate)
                                        { return protocol::sameEncoding(candidate.column, rows.column); });
        if (group == groups.end())
        {
            groups.push_back(std::move(rows));
            return;
        }
        std::vector<int> all(static_cast<size_t>(protocol::rowCount(rows.column)));
        std::iota(all.begin(), all.end(), 0);
        check(protocol::appendRows(rows.column, all, group->column));
        group->paths.insert(group->paths.end(), rows.paths.begin(), rows.paths.end());
        group->times.insert(group->times.end(), rows.times.begin(), rows.times.end());
    }

    /** @brief Order the rows of each group as their prims are in @p paths, which name each prim once. */
    static void _inPathOrder(std::vector<AttributeRows>& groups, const std::vector<std::string>& paths)
    {
        std::map<std::string_view, size_t> order;
        for (size_t index = 0; index < paths.size(); ++index)
        {
            order.emplace(paths[index], index);
        }
        for (auto& group : groups)
        {
            std::vector<int> rows(group.paths.size());
            std::iota(rows.begin(), rows.end(), 0);
            const auto before = [&](int first, int second) {
                return order.at(group.paths[static_cast<size_t>(first)]) <
                       order.at(group.paths[static_cast<size_t>(second)]);
            };
            if (std::is_sorted(rows.begin(), rows.end(), before))
            {
                continue;
            }
            std::sort(rows.begin(), rows.end(), before);
            AttributeRows sorted;
            check(protocol::appendRows(group.column, rows, sorted.column));
            for (const int row : rows)
            {
                sorted.paths.push_back(std::move(group.paths[static_cast<size_t>(row)]));
                if (!group.times.empty())
                {
                    sorted.times.push_back(group.times[static_cast<size_t>(row)]);
                }
            }
            group = std::move(sorted);
        }
    }

    /**
     * @brief Read one attribute of a path list whose read as a whole failed, by halves, keeping the rows of every prim
     * that gives a value, in one group per encoding.
     * @details Each half is read, and a half that fails as the list did (absent, refused as unpublished, or values of
     * different types) is split again, down to single prims, which are left out when absent or refused as
     * unpublished. For k such prims among n, that is at most 2k⌈log2 n⌉ attempts to read a part, and never more than
     * 2n − 2; an attempt is one read of the context, or two where rows of different shapes are read again as a table.
     * Any other failure fails the read.
     * @param[in] cause The failure of the read of @p paths as a whole.
     * @param[in,out] leftOut Collects the details of the refusals as unpublished of the prims left out; null to fail
     * with such a refusal instead.
     * @param[in,out] groups The rows read, one group per encoding.
     * @param[in,out] attempts The attempts left to split parts refused as unpublished, which are left out once it is
     * spent; null for no bound.
     */
    static void _readByHalves(const interfaces::IData& data,
                              const std::vector<std::string>& paths,
                              const std::string& attribute,
                              std::optional<interfaces::Timestamp> end,
                              bool timestamped,
                              interfaces::Status cause,
                              interfaces::Status* leftOut,
                              std::vector<AttributeRows>& groups,
                              int* attempts = nullptr)
    {
        interfaces::Status reasons{};
        const bool unpublished = leftOut && refusesUnpublished(cause, reasons);
        const bool mixed = cause.code == interfaces::StatusCode::eInvalidArgument && paths.size() > 1;
        if (!interfaces::details::isAbsent(cause) && !unpublished && !mixed)
        {
            throw std::move(cause);
        }
        if (paths.size() == 1 || (unpublished && attempts && *attempts < 2))
        {
            if (unpublished)
            {
                leftOut->details.insert(reasons.details.begin(), reasons.details.end());
            }
            return;
        }
        if (unpublished && attempts)
        {
            *attempts -= 2;
        }
        const auto middle = paths.begin() + static_cast<std::ptrdiff_t>(paths.size() / 2);
        std::vector<std::string> first(paths.begin(), middle);
        std::vector<std::string> second(middle, paths.end());
        for (auto* half : { &first, &second })
        {
            _readPart(data, std::move(*half), attribute, end, timestamped, leftOut, groups, attempts);
        }
    }

    /** @brief Read one attribute of a part of a path list whole, or, when that fails, by halves (_readByHalves()). */
    static void _readPart(const interfaces::IData& data,
                          std::vector<std::string> paths,
                          const std::string& attribute,
                          std::optional<interfaces::Timestamp> end,
                          bool timestamped,
                          interfaces::Status* leftOut,
                          std::vector<AttributeRows>& groups,
                          int* attempts = nullptr)
    {
        auto read = _readRows(data, interfaces::Query(paths), attribute, end, timestamped);
        if (!read)
        {
            _readByHalves(
                data, paths, attribute, end, timestamped, std::move(read.getError()), leftOut, groups, attempts);
            return;
        }
        read.getValue().paths = std::move(paths);
        _addRows(groups, std::move(read.getValue()));
    }

    /**
     * @brief Read one attribute of a path list whose read as a whole failed, keeping the rows of every prim that gives
     * a value, in one group per encoding.
     * @details Values of different types are read by halves (_readByHalves()). A list with prims that are absent or
     * refused as unpublished (refusesUnpublished()) is narrowed instead:
     * - after an absence, to the prims that exist (_existingPrims()), the pseudo-root and reserved prims among them,
     *   which are read together;
     * - a refusal that a read of no prims gets too refuses the attribute by its name, so nothing more is read;
     * - otherwise to the prims that a HAS listing of the attribute names, schema fallbacks included, which are read
     *   together, by halves where that fails.
     * After an absence, the prims HAS does not list are left out as absent; after a refusal, those without a prim type,
     * whose values HAS does not list, are read together too, by halves where that fails, and the rows keep the list's
     * order. In a list of more than protocol::g_kMaximumPrimByPrim prims, parts refused as unpublished are split for at
     * most g_kSplitRefusals such prims' worth of attempts; past that, the parts not read are left out as refused. The
     * check of a read of no prims assumes the provider refuses an empty selection only for a refusal by the attribute's
     * name, as it would refuse any other selection. Structural `usd-` and progression `__sp:` names, which HAS does not
     * list on every prim that has one, and lists whose HAS listing the provider refuses, as one it cannot evaluate or
     * one at an end it cannot serve, are read by halves instead.
     * @param[in,out] existing The prims of @p paths that existed when last taken, shared by the attributes of a
     * request; a list that a read finds stale is taken again once.
     * @param[in] cause The failure of the read of @p paths as a whole.
     * @param[in,out] leftOut Collects the details of the refusals as unpublished of the prims left out.
     * @param[in,out] groups The rows read, one group per encoding.
     */
    static void _readRecovering(const interfaces::IData& data,
                                const std::vector<std::string>& paths,
                                std::optional<std::vector<std::string>>& existing,
                                const std::string& attribute,
                                std::optional<interfaces::Timestamp> end,
                                bool timestamped,
                                interfaces::Status cause,
                                interfaces::Status& leftOut,
                                std::vector<AttributeRows>& groups)
    {
        auto prims = paths;
        if (interfaces::details::isAbsent(cause) && paths.size() > 1)
        {
            bool fresh = !existing;
            if (fresh)
            {
                existing = _existingPrims(data, paths, end);
            }
            while (true)
            {
                // The pseudo-root and the reserved prims have no path HAS lists in every state, so they are read.
                const std::set<std::string_view> exists(existing->begin(), existing->end());
                std::vector<std::string> present;
                for (const auto& path : paths)
                {
                    if (path == "/" || progression::isReservedPrimPath(path) || exists.count(path))
                    {
                        present.push_back(path);
                    }
                }
                if (present.size() < prims.size())
                {
                    prims = std::move(present);
                    if (prims.empty())
                    {
                        return;
                    }
                    auto read = _readRows(data, interfaces::Query(prims), attribute, end, timestamped);
                    if (read)
                    {
                        read.getValue().paths = std::move(prims);
                        _addRows(groups, std::move(read.getValue()));
                        return;
                    }
                    cause = std::move(read.getError());
                    if (!interfaces::details::isAbsent(cause))
                    {
                        break;
                    }
                }
                if (fresh)
                {
                    break;
                }
                // A list taken again that matches the kept one would only repeat the read that failed.
                auto kept = std::move(*existing);
                existing = _existingPrims(data, paths, end);
                fresh = true;
                if (*existing == kept)
                {
                    break;
                }
                prims = paths;
            }
        }
        interfaces::Status reasons{};
        const bool unpublished = refusesUnpublished(cause, reasons);
        // Up to the lists the server once read prim by prim, every refused prim is split down to; above, the splits
        // are bounded.
        int attempts = 0;
        for (size_t parts = 1; parts < prims.size(); parts *= 2)
        {
            attempts += 2 * g_kSplitRefusals;
        }
        int* bound = paths.size() > protocol::g_kMaximumPrimByPrim ? &attempts : nullptr;
        if ((!interfaces::details::isAbsent(cause) && !unpublished) || prims.size() == 1)
        {
            _readByHalves(data, prims, attribute, end, timestamped, std::move(cause), &leftOut, groups, bound);
            return;
        }
        if (unpublished)
        {
            auto none = _readRows(data, interfaces::Query(std::vector<std::string>{}), attribute, end, timestamped);
            interfaces::Status ignored{};
            if (!none && refusesUnpublished(none.getError(), ignored))
            {
                leftOut.details.insert(reasons.details.begin(), reasons.details.end());
                return;
            }
        }
        // HAS does not list such names on every prim that has one.
        if (interfaces::details::isStructuralAttribute(attribute) || progression::isReservedAttributeName(attribute))
        {
            _readByHalves(data, prims, attribute, end, timestamped, std::move(cause), &leftOut, groups, bound);
            return;
        }
        auto holders = _listHolders(data, prims, attribute, end);
        if (!holders)
        {
            // A listing the provider refuses, as one it cannot evaluate or one at an end it cannot serve, is no hint.
            _readByHalves(data, prims, attribute, end, timestamped, std::move(cause), &leftOut, groups, bound);
            return;
        }
        std::vector<std::string> listed;
        std::vector<std::string> others;
        for (auto& path : prims)
        {
            (holders.getValue().count(path) ? listed : others).push_back(std::move(path));
        }
        if (others.empty())
        {
            _readByHalves(data, listed, attribute, end, timestamped, std::move(cause), &leftOut, groups, bound);
            return;
        }
        if (!listed.empty())
        {
            _readPart(data, std::move(listed), attribute, end, timestamped, &leftOut, groups, bound);
        }
        // After an absence, the prims HAS does not list lack the attribute. After a refusal, they hold data the context
        // refuses, or, as typeless prims, a value HAS does not list: those are read too, and the rows put in order.
        if (unpublished)
        {
            auto types = data.read(interfaces::Query(others), std::string(g_kPrimTypeAttribute), end);
            const auto* names =
                types ? std::get_if<interfaces::Values::StringList>(&types.getValue().getStorage()) : nullptr;
            std::vector<std::string> typeless;
            for (size_t index = 0; index < others.size(); ++index)
            {
                if (!names || names->size() != others.size() || (*names)[index].empty())
                {
                    typeless.push_back(std::move(others[index]));
                }
            }
            if (typeless.size() < others.size())
            {
                leftOut.details.insert(reasons.details.begin(), reasons.details.end());
            }
            if (!typeless.empty())
            {
                _readPart(data, std::move(typeless), attribute, end, timestamped, &leftOut, groups, bound);
                _inPathOrder(groups, paths);
            }
        }
    }

    /**
     * @brief Read one attribute of the prims of a path list that give a value, leaving out what the host's context
     * refuses because the state it serves does not hold it (refusesUnpublished()), in every state.
     * @details The list is read as a whole and, when that fails, in parts (_readRecovering()): the prims that are
     * absent or refused are left out, and the other prims keep their rows, in the list's order. A selection refused as
     * a whole whose every prim then gives a value, more than one part of it from the running engine
     * (ScopedContext::liveReads()), stays refused, since those values come from separate engine states.
     * @param[in,out] existing The prims of @p paths that exist, shared by the attributes of a request
     * (_readRecovering()).
     * @param[in,out] leftOut Collects the details of the refusals left out.
     */
    static std::vector<AttributeRows> _readLeavingOut(const ScopedContext& data,
                                                      const std::vector<std::string>& paths,
                                                      std::optional<std::vector<std::string>>& existing,
                                                      const std::string& attribute,
                                                      std::optional<interfaces::Timestamp> end,
                                                      bool timestamped,
                                                      interfaces::Status& leftOut)
    {
        if (paths.empty())
        {
            return {};
        }
        auto all = _readRows(data, interfaces::Query(paths), attribute, end, timestamped);
        if (all)
        {
            all.getValue().paths = paths;
            std::vector<AttributeRows> groups;
            groups.push_back(std::move(all.getValue()));
            return groups;
        }
        auto cause = std::move(all.getError());
        interfaces::Status reasons{};
        const bool refused = refusesUnpublished(cause, reasons);
        const size_t liveBefore = data.liveReads(attribute);
        std::vector<AttributeRows> groups;
        _readRecovering(data, paths, existing, attribute, end, timestamped, cause, leftOut, groups);
        size_t kept = 0;
        for (const auto& group : groups)
        {
            kept += group.paths.size();
        }
        if (refused && kept == paths.size() && data.liveReads(attribute) - liveBefore > 1)
        {
            throw std::move(cause);
        }
        return groups;
    }

    /**
     * @brief Add the result sets of one attribute, one per encoding and, when timestamped, per publication time.
     * @param[in] latest The latest publication time a result set may report, or no value for any. A later time is
     * taken as this one, for the start bound too.
     */
    static void _addResultSets(wire::ReadWorldStateResponse& response,
                               std::vector<AttributeRows> groups,
                               const std::string& attribute,
                               bool selectsPaths,
                               std::optional<interfaces::Timestamp> start,
                               bool perTime,
                               const std::optional<progression::TimeMapping>& mapping,
                               std::optional<interfaces::Timestamp> latest)
    {
        for (auto& group : groups)
        {
            const int count = protocol::rowCount(group.column);
            if (selectsPaths && group.paths.size() != static_cast<size_t>(count))
            {
                throw failure(interfaces::StatusCode::eNotSupported,
                              "The prims of '" + attribute + "' are unknown, so 'usd-path' cannot be returned");
            }
            // Bucket the rows by their set: one bucket, or one per publication time.
            const bool timed = perTime && !group.times.empty();
            std::map<interfaces::Timestamp, std::vector<int>> buckets;
            for (int row = 0; row < count; ++row)
            {
                interfaces::Timestamp time{};
                if (!group.times.empty())
                {
                    time = group.times[static_cast<size_t>(row)];
                    if (latest)
                    {
                        time = std::min(time, *latest);
                    }
                    if (start && time < *start)
                    {
                        continue;
                    }
                }
                buckets[timed ? time : interfaces::Timestamp{}].push_back(row);
            }
            for (const auto& [time, rows] : buckets)
            {
                auto* set = response.add_result_sets();
                if (timed)
                {
                    // A value is published within its time step; the step's end bounds its ordinal.
                    set->set_simulation_time_ns(_ordinalOf(mapping, time));
                }
                if (selectsPaths)
                {
                    interfaces::Values::StringList paths;
                    paths.reserve(rows.size());
                    for (const int row : rows)
                    {
                        paths.push_back(group.paths[static_cast<size_t>(row)]);
                    }
                    set->add_attributes(std::string(protocol::g_kPathAttribute));
                    check(protocol::encodeValues(interfaces::Values(std::move(paths)), *set->add_columns()));
                }
                set->add_attributes(attribute);
                check(protocol::appendRows(group.column, rows, *set->add_columns()));
            }
        }
    }

    // -----------------------------------------------------------------------
    // Writes
    // -----------------------------------------------------------------------

    /**
     * @brief Serve a plain-route write through the host's context (_throughContext(), _writeThrough()).
     * @details A write refused because the run retired, or that the server's shutdown ended while it waited, fails as
     * not running with nothing applied, and the run's retirement is named in the status details trailer
     * (protocol::g_kStatusDetailsMetadata); any other failure's details travel in it too.
     */
    void _writePlain(protocol::IServerCall& call,
                     interfaces::ISimulation& simulation,
                     const wire::WriteWorldStateRequest& request)
    {
        _throughContext(call, simulation, protocol::MutationApplication::eDefinitelyNotApplied,
                        [&](ScopedContext& context, interfaces::Status& /*leftOut*/) { _write(context, request); });
    }

    /**
     * @brief Write on the plain route.
     * @param[in] context The host's context, which the writes go through (_writeThrough()).
     */
    void _write(ScopedContext& context, const wire::WriteWorldStateRequest& request)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SimulationServer.write");
        // A write on this route has no participant identity, so a time anywhere in the request refuses all of it
        // first, as omniverse-simulation's outside-in endpoint refuses it: the request's, or any Update's, also one
        // that writes nothing.
        if (request.has_simulation_time_ns() ||
            std::any_of(request.write().begin(), request.write().end(),
                        [](const auto& operation)
                        { return operation.has_update() && operation.update().has_simulation_time_ns(); }))
        {
            throw interfaces::details::makeTimedWriteRefusal();
        }
        if (request.write_size() == 0)
        {
            throw failure(interfaces::StatusCode::eInvalidArgument, "The write request has no operations");
        }
        // Unsupported operations are reported before malformed ones, as the protocol orders them.
        for (const auto& operation : request.write())
        {
            if (operation.has_update_simulation_time_ns())
            {
                throw failure(interfaces::StatusCode::eNotSupported,
                              "The simulation advances its own time; it cannot be advanced by a write");
            }
            if (operation.has_delete_())
            {
                throw failure(interfaces::StatusCode::eNotSupported, "Deleting attributes is not supported");
            }
            if (operation.has_update() && operation.update().write_mode() == wire::INSERT)
            {
                throw failure(interfaces::StatusCode::eNotSupported, "Create-only writes are not supported");
            }
        }
        std::vector<interfaces::AttributeWrite> pending;
        for (const auto& operation : request.write())
        {
            if (!operation.has_update())
            {
                throw failure(interfaces::StatusCode::eInvalidArgument, "A write operation has no content");
            }
            const auto& update = operation.update();
            // Each update is input from outside the simulation, as on the outside-in route, which the context takes
            // (_writeThrough()).
            if (update.keys().attribute().attribute_name() != protocol::g_kPathAttribute)
            {
                throw failure(interfaces::StatusCode::eInvalidArgument, "Update keys must be the 'usd-path' column");
            }
            for (const auto& column : update.values())
            {
                // `*` selects every attribute only in a read's select list.
                const auto& attribute = column.attribute().attribute_name();
                if (attribute.empty() || attribute == protocol::g_kPathAttribute ||
                    attribute.find('*') != std::string::npos)
                {
                    throw failure(interfaces::StatusCode::eInvalidArgument,
                                  "Update values must name one attribute other than 'usd-path'");
                }
            }
            // An update without columns or without keys writes nothing; a key column without rows may leave its
            // value arm unset.
            const auto& keyColumn = update.keys().values();
            if (update.values_size() == 0 || protocol::rowCount(keyColumn) == 0)
            {
                continue;
            }
            auto keys = take(protocol::decodeValues(keyColumn));
            const auto* paths = std::get_if<interfaces::Values::StringList>(&keys.getStorage());
            if (!paths)
            {
                throw failure(interfaces::StatusCode::eInvalidArgument, "Update keys must be prim paths");
            }
            const interfaces::Query selection(*paths);
            for (const auto& column : update.values())
            {
                const auto& attribute = column.attribute().attribute_name();
                // Untyped unless the client named a type, so the host takes the values as host code's.
                auto values = take(protocol::decodeWrittenValues(column.values()));
                if (values.getBatchSize() != paths->size())
                {
                    throw failure(interfaces::StatusCode::eInvalidArgument,
                                  "The '" + attribute + "' column has " + std::to_string(values.getBatchSize()) +
                                      " values for " + std::to_string(paths->size()) + " keys");
                }
                pending.push_back({ selection, attribute, std::move(values) });
            }
        }
        if (pending.empty())
        {
            return;
        }
        // The context writes engine data without the run's check of the reserved names, so the server checks them
        // first, as the simulation does.
        if (std::any_of(pending.begin(), pending.end(),
                        [](const interfaces::AttributeWrite& write) {
                            return progression::isReservedAttributeName(write.attribute) ||
                                   progression::selectsReservedPrim(write.paths);
                        }))
        {
            throw failure(interfaces::StatusCode::eInvalidArgument,
                          "'/__sp' and '__sp:' are reserved for simulation progression");
        }
        for (const auto& write : pending)
        {
            if (progression::isReservedInputName(write.attribute))
            {
                throw failure(
                    interfaces::StatusCode::eInvalidArgument, progression::reservedInputMessage(write.attribute));
            }
        }
        // The context's providers can take a key as a pattern for several prims.
        for (const auto& write : pending)
        {
            requirePrimPaths(*QueryAccess::pathList(write.paths));
        }
        check(_writeThrough(context, pending));
    }

    /**
     * @brief Write through the host's context: one column as its write, several as its batch.
     * @details Input is the context's untimed write, and a batch the context refuses gets that refusal.
     */
    interfaces::Result<void> _writeThrough(ScopedContext& context, std::vector<interfaces::AttributeWrite>& pending)
    {
        return pending.size() == 1 ?
                   context.write(pending.front().paths, pending.front().attribute, std::move(pending.front().values)) :
                   context.writeBatch(pending);
    }

    std::mutex m_mutex;
    std::shared_ptr<interfaces::ISimulation> m_simulation;
    /** @brief The host's context over the simulation's stage, which serves the plain route's data; null once released.
     */
    std::shared_ptr<interfaces::IData> m_context;
    /** @brief The run the simulation and the context shared at start, which the context's calls expect. */
    std::shared_ptr<const void> m_servedRun;
    /** @brief The stage of m_servedRun, which the context's calls name in their call scope. */
    const int64_t m_stageId;
    /** @brief The configuration, without its binder, which the router keeps. */
    SimulationServerConfig m_config;
    std::atomic<bool> m_stopping{ false };
    /** @brief Serves the participant route, when the configuration binds participants. */
    std::unique_ptr<ParticipantRouter> m_router;
    /** @brief Serves the control participant's route, when the configuration accepts control. */
    std::unique_ptr<ControlRoute> m_control;
    /** @brief Guards m_mapping, which concurrent calls fill. */
    std::mutex m_mappingMutex;
    /** @brief The served run's time-to-ordinal mapping, once read (_findMapping()). */
    std::optional<progression::TimeMapping> m_mapping;
};

} // namespace

struct SimulationServer::Impl
{
    std::unique_ptr<Service> service;
    /** @brief Dispatch calls to the service until it shuts down; only the listeners that started. */
    std::vector<std::shared_ptr<protocol::IWorldStateListener>> listeners;
    std::once_flag shutdown;

    /** @brief End waiting reads, shut every started listener down, then release what the service holds. */
    void close()
    {
        service->stop();
        for (const auto& listener : listeners)
        {
            listener->shutdown();
        }
        service->release();
    }
};

SimulationServer::SimulationServer(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

SimulationServer::~SimulationServer()
{
    shutdown();
}

interfaces::Result<std::unique_ptr<SimulationServer>> SimulationServer::start(
    std::shared_ptr<interfaces::ISimulation> simulation,
    std::shared_ptr<interfaces::IData> context,
    SimulationServerConfig config)
{
    if (!simulation)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument, "The simulation is null"));
    }
    if (config.simulationId.empty())
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInvalidArgument, "The simulation identifier must not be empty"));
    }
    if (auto invalid = protocol::checkAccessToken(config.accessToken))
    {
        return interfaces::Unexpected(std::move(*invalid));
    }
    if (config.maximumWait.count() <= 0)
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInvalidArgument, "The maximum wait must be positive"));
    }
    if (config.listeners.empty())
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument, "The server has no listener"));
    }
    for (auto listener = config.listeners.begin(); listener != config.listeners.end(); ++listener)
    {
        if (!*listener)
        {
            return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument, "A listener is null"));
        }
        if (std::find(config.listeners.begin(), listener, *listener) != listener)
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInvalidArgument, "A listener is listed more than once"));
        }
    }
    for (const auto& listener : config.listeners)
    {
        if (auto missing = protocol::checkCapabilities(listener->getCapabilities()))
        {
            return interfaces::Unexpected(std::move(*missing));
        }
    }
    if (config.acceptControl && !dynamic_cast<interfaces::ISimulationControl*>(simulation.get()))
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument,
                                              "A server that accepts control serves a simulation that can be controlled"));
    }
    if (!context)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument, "The context is null"));
    }
    // A context serves the simulation's run when both name the same run over the same stage; both register at
    // construction, so this holds before the first start.
    std::shared_ptr<const void> servedRun;
    int64_t stageId = -1;
    const auto* simulationRun = dynamic_cast<const interfaces::details::IRunBoundData*>(simulation.get());
    const auto* contextRun = dynamic_cast<const interfaces::details::IRunBoundData*>(context.get());
    if (simulationRun && contextRun)
    {
        servedRun = simulationRun->servedRun();
        stageId = contextRun->servedStageId();
    }
    if (!servedRun || servedRun != contextRun->servedRun() || stageId < 0 || stageId != simulationRun->servedStageId())
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInvalidArgument,
                    "The context does not serve the simulation's run: pass the host's context over its stage"));
    }
    auto impl = std::make_unique<Impl>();
    // The service keeps the rest of the configuration; the listeners belong to the server.
    auto listeners = std::move(config.listeners);
    impl->service = std::make_unique<Service>(
        std::move(simulation), std::move(context), std::move(servedRun), stageId, std::move(config));
    for (auto& listener : listeners)
    {
        const auto started = listener->start(*impl->service);
        if (!started)
        {
            // The listeners that started may already be serving calls, which closing ends as shutdown() does.
            impl->close();
            return interfaces::Unexpected(started.getError());
        }
        impl->listeners.push_back(std::move(listener));
    }
    return std::unique_ptr<SimulationServer>(new SimulationServer(std::move(impl)));
}

void SimulationServer::shutdown()
{
    std::call_once(m_impl->shutdown, [this] { m_impl->close(); });
}

} // namespace simulation
} // namespace server
} // namespace isaacsim
