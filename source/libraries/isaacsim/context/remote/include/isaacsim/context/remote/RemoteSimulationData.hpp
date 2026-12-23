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

#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/remote/Export.h>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace remote
{

/**
 * @brief Settings of a RemoteSimulationData client.
 */
struct RemoteSimulationClientConfig
{
    /**
     * @brief Connection to the World State service, such as an isaacsim::transport::grpc::GrpcConnection. Must not be
     * null, and must carry every capability the protocol needs.
     * @details Clients may share one connection; the client keeps it while it lives.
     */
    std::shared_ptr<protocol::ovsim::IWorldStateConnection> connection;

    /**
     * @brief Identifier of the simulation to access.
     */
    std::string simulationId;

    /**
     * @brief Access token sent with every request, exactly 32 bytes, or empty to send none.
     */
    std::string accessToken;

    /**
     * @brief Longest each call may take, including connecting, before it fails with StatusCode::eTimeout. Must be
     * positive.
     */
    std::chrono::milliseconds deadline{ 10000 };

    /**
     * @brief Whether every request of the client carries the `isaacsim-host-context` key, which opts it in to being
     * served by the host's context.
     * @details readAttributes() carries the key either way (see there). Other calls carry it without opting in to a
     * form: a SimulationServer reads them from the host's context, as it reads calls without the key, except that its
     * plain-read replies to them also name the type of values that keep a unit component axis the protocol's layout
     * drops, which read() and readWithTimestamps() then decode without that axis, and carry untyped numbers of rank
     * three as the tuple array of their shape, as RemoteContext's reads describe.
     */
    bool hostContext = false;
};

/**
 * @class RemoteSimulationData
 * @brief Simulation data of another process, read and written over the OV Sim World State protocol.
 * @details The service must be an Isaac Sim SimulationServer (isaacsim::server::simulation::SimulationServer) of the
 * same release; other World State services and earlier releases are not supported. Reads return the latest values as of
 * the given time, or the latest state without one, in the order of a path list, including repeated paths. A read of a
 * path list is one request. A read selected by predicates is two: the first lists the matched prims in the simulation's
 * order, and the second reads them as a path list, so a prim that changes between the two can fail the read as absent,
 * with StatusCode::eInvalidArgument and the absence detail (common::interfaces::details::isAbsent). On an Isaac Sim
 * host (isaacsim::server::simulation::SimulationServer): HAS and applied-schema predicates select prims by their
 * current membership, also at an earlier time, so such a selection can include prims that gained the attribute or
 * schema later and miss prims that lost it, were removed or were retyped since. List the paths for the exact prims at
 * that time. Prim paths (`usd-path`) have no publication times to read. Values name the protocol type they travelled
 * as, even where a local read names none, such as a computed text attribute or a `uint64`. Writes need an explicit path
 * list. A write carries no time, as on the outside-in route: this client has no participant identity, so a write or
 * batch at a time fails with StatusCode::eInvalidArgument before anything is sent. A SimulationServer writes it through
 * the host's context, as the context writes in process: before the first start it authors the host's stage at once;
 * once the run has started, engine data is a command that physics applies before its next step, also while paused,
 * where physics runs in the host's process, and is refused during a run where physics joined the host from another
 * process.
 *
 * The client speaks time and the protocol's plain route speaks ordinals: the client reads the run's time-to-ordinal
 * mapping from `/__sp` once, then reads at the end of the requested time step, and reports publication times and the
 * simulation time as the time steps their ordinals fall in. Until the run has a mapping, as before a simulation's first
 * start, timed reads fail with StatusCode::eOutOfRange and
 * readSimulationTime() reports -1; a timestamped read without a time reads the initial world, whose values a
 * SimulationServer reports at the ordinal before any mapping, -1, and which are stamped with time zero, as a local
 * read stamps them. A run that starts during such a read is read again with its mapping, so a value it published
 * later keeps its own time.
 *
 * Failures keep the StatusCode the SimulationServer reports. A service that cannot be reached fails calls with
 * StatusCode::eUnavailable, or StatusCode::eTimeout once the deadline passes. A failed read or write keeps the status
 * details the service reported in `isaacsim-status-details`, such as `scalar_fallback` on a batch to write column by
 * column. Every call waits for the service without the Python interpreter
 * lock of a thread that holds it, so a host in the same process whose engine runs Python is not blocked by the caller.
 *
 * A SimulationServer reads plain-route requests from the host's context: live values while
 * nothing runs, the published state during a run, and World State at a time.
 *
 * The plain route carries no activation, so on such a host a call of a participant's process through this client or a
 * RemoteContext is an outside call, even inside the participant's own activation. During a run, a read without a time
 * that the host's context answers, read() or readAttributes(), serves the state the host last
 * published, which includes the activation's input, and a read at the activation's time fails with
 * StatusCode::eOutOfRange until the activation completes. Reads of engine data without a time give the host engine's
 * state where physics runs in the host's process, and are otherwise left out or refused, with the
 * `simulation_running` detail without a time and the `unpublished` detail at a time; a stage write becomes input to
 * the run, and an engine write is a command physics applies before its next step where physics runs in the host's
 * process.
 * The participant route reads an activation's input and publishes its output: a view over a
 * RemoteExecutionEndpoint, or a native participant's synced inputs and step write.
 *
 * Methods may be called from any thread.
 */
class ISAACSIM_CONTEXT_REMOTE_API RemoteSimulationData final : public common::interfaces::IData
{
public:
    // The base overloads are documented on IData; Doxygen would copy them here with unresolvable types.
    /// @cond INTERNAL
    using common::interfaces::IData::read;
    using common::interfaces::IData::write;
    /// @endcond

    /**
     * @brief Create a client of a World State service, over the connection of its settings.
     * @details Nothing is sent before the first request, so a service that is not running yet is not an error here.
     * @param[in] config Client settings.
     * @return The data interface; StatusCode::eInvalidArgument for a null connection, an empty simulation identifier,
     * a deadline that is not positive, or an access token that is not 32 bytes; or StatusCode::eNotSupported for a
     * connection that lacks a capability the protocol needs.
     */
    static common::interfaces::Result<std::shared_ptr<RemoteSimulationData>> connect(RemoteSimulationClientConfig config);

    /** @brief Release the client; the connection stays open while others share it. */
    ~RemoteSimulationData() override;

    RemoteSimulationData(const RemoteSimulationData&) = delete;
    RemoteSimulationData& operator=(const RemoteSimulationData&) = delete;

    /**
     * @copydoc common::interfaces::IData::read
     * @note Prims of a path list that lack the attribute fail the read as absent, with StatusCode::eInvalidArgument and
     * the absence detail, and values of different types across prims with StatusCode::eInvalidArgument. Numeric arrays
     * of different lengths across prims, which a service answers one array per prim, fail it with
     * StatusCode::eInvalidArgument, the `attribute` and the `incompatible_rows` detail
     * (common::interfaces::details::isIncompatibleRows()), as host code's context refuses them; readAttributes() reads
     * them as rows of their own shapes. Token arrays of different lengths read as one list per prim; a USD `string[]`
     * of an OVStage host, which travels as `uint64` dictionary ids, is refused as numeric arrays are, except a string
     * name Isaac's schemas declare, which travels as text. A host that reads
     * from its context and leaves the attribute out, for some prims or all, because that context refuses it fails the
     * read as the context does: StatusCode::ePreconditionFailed with the `simulation_running` detail for engine data
     * during a run that it does not read from the engine, or StatusCode::eNotSupported with the `unpublished` detail
     * for data the simulation does not publish.
     */
    common::interfaces::Result<common::interfaces::Values> read(
        const common::interfaces::Query& paths,
        std::string_view attribute,
        std::optional<common::interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @copydoc common::interfaces::IData::readWithTimestamps
     * @note Reading the timestamps of `usd-path` fails with StatusCode::eNotSupported. The read asks the service for
     * its `LATEST_TIMESTAMPED` history. An attribute that a host which reads from its context leaves out fails the read
     * as read() does.
     */
    common::interfaces::Result<common::interfaces::TimestampedValues> readWithTimestamps(
        const common::interfaces::Query& paths,
        std::string_view attribute,
        std::optional<common::interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @copydoc common::interfaces::IData::readAttributes
     * @note One call asks for the table that the host's context reads, its selection included, with or without
     * RemoteSimulationClientConfig::hostContext: the call carries the `isaacsim-host-context` key either way. Rows of
     * an attribute whose per-prim arrays differ in length are read as rows of their own shapes. The reply is that
     * table, with the context's semantics, such as a missing prim failing the read, at the time the host reports for
     * it: during a run the one published state it was read from, and while nothing runs the latest completed time, a
     * lower bound of the values each read live. Its columns name the type the host's context declares for them,
     * structural types included, except for rows in World State's layout of a one-component type; a column without a
     * declared type names none, and its type is that of the values. A USD `string` or `string[]`, which the population
     * of the host's OVStage stage stores as dictionary ids in the layout of `uint64` values without a type name,
     * arrives as those `uint64` numbers, as without the opt-in and as read() gives it; a string name Isaac's schemas
     * declare arrives as text. Its failures keep the code of
     * the host's context and, of the details `simulation_running`, `unpublished`, `scalar_fallback`,
     * `incompatible_rows`, `runFailed` and `run_retired`, those set to true: a refusal while the simulation runs is
     * StatusCode::ePreconditionFailed with the `simulation_running` detail
     * (common::interfaces::details::isSimulationRunning), one of data the simulation does not publish is
     * StatusCode::eNotSupported with the `unpublished` detail, and a read whose run the host retired carries the
     * `run_retired` detail (common::interfaces::details::isRunRetired). Details with other values, such as the absence
     * detail and its path, do not travel. A successful reply that does not acknowledge the table form, from a service
     * that is not a SimulationServer of this release, fails the read with StatusCode::eNotSupported. A list of no prims
     * reads no table: it gives the time of the host's latest completed step, zero before the first, or the given time
     * once the host reached it.
     */
    common::interfaces::Result<common::interfaces::AttributeTable> readAttributes(
        const common::interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<common::interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @copydoc common::interfaces::IData::write
     * @note A write at a time fails with StatusCode::eInvalidArgument before anything is sent (see the class). Writes
     * need an explicit path list; others fail with StatusCode::eNotSupported. A write goes as a SimulationServer writes
     * it through the host's context (see the class). One scalar or tuple row
     * broadcasts across the paths. An array-valued attribute needs a row per path. Untyped numbers of rank three travel
     * as the array of tuples per path that decodes to their shape and dtype, such as `float2[]` for float32 (N, L, 2)
     * or `matrix3d[]` for float64 (N, L, 9); other untyped numbers of rank three or more fail with
     * StatusCode::eInvalidArgument before the write request is sent.
     */
    common::interfaces::Result<void> write(const common::interfaces::Query& paths,
                                           std::string_view attribute,
                                           common::interfaces::Values values,
                                           std::optional<common::interfaces::Timestamp> time = std::nullopt) override;

    /**
     * @copydoc common::interfaces::IData::writeBatch
     * @note A batch at a time fails with StatusCode::eInvalidArgument before anything is sent, as write() does.
     * Otherwise sends one WorldState request, once every column has a wire form (write()). A SimulationServer writes
     * the batch as the host's context writes it (see the class). A failure keeps the status
     * details the server reported, such as `scalar_fallback` when the host's context does not take the batch as one
     * (common::interfaces::details::allowsScalarFallback()), so its columns can be written one by one.
     */
    common::interfaces::Result<void> writeBatch(const std::vector<common::interfaces::AttributeWrite>& writes,
                                                std::optional<common::interfaces::Timestamp> time = std::nullopt) override;

    /**
     * @brief Read the service's confirmed simulation time.
     * @param[in] deadline When the request for the service's progress fails with StatusCode::eTimeout, or no value for
     * the client's deadline (RemoteSimulationClientConfig::deadline) from now. The first call also reads the run's
     * time-to-ordinal mapping, within the client's deadline.
     * @return The latest completed time step in nanoseconds, -1 before any, or the failure, which keeps the status
     * details the server reported, such as `run_retired` once the host's run retired.
     */
    common::interfaces::Result<common::interfaces::Timestamp> readSimulationTime(
        std::optional<std::chrono::system_clock::time_point> deadline = std::nullopt) const;

private:
    // readAttributes() of the host's context, in one call, after its arguments were checked.
    common::interfaces::Result<common::interfaces::AttributeTable> _readTable(
        const common::interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<common::interfaces::Timestamp> time) const;
    // readAttributes() of a list of no prims, which no request selects: an empty table at the host's time.
    common::interfaces::Result<common::interfaces::AttributeTable> _readNothing(
        const std::vector<std::string>& attributes, std::optional<common::interfaces::Timestamp> time) const;
    struct Impl;

    explicit RemoteSimulationData(std::unique_ptr<Impl> impl);

    // read() or readWithTimestamps(); @p declared, when given, is set to whether the reply named the values' type,
    // which a server names on a reply to a client with the opt-in where the host's values keep a unit component axis
    // that the protocol's layout drops.
    common::interfaces::Result<common::interfaces::TimestampedValues> _read(const common::interfaces::Query& paths,
                                                                            std::string_view attribute,
                                                                            std::optional<common::interfaces::Timestamp> time,
                                                                            bool timestamped,
                                                                            bool* declared = nullptr) const;

    // RemoteContext lays out the values whose type a reply named (_read()).
    friend class RemoteContext;

    std::unique_ptr<Impl> m_impl;
};

} // namespace remote
} // namespace context
} // namespace isaacsim
