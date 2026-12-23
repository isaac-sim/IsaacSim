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
 * @brief A listener that dispatches World State reads made in the server's own process, with no network endpoint.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace server
{
namespace simulation
{

/**
 * @brief The values of one attribute in one result set of an in-process read, one row per prim of the set.
 */
struct InProcessColumn
{
    /** @brief Attribute name. */
    std::string attribute;
    /** @brief The column's wire arm, such as `packed_float3` or `packed_uint64`. */
    std::string packedKind;
    /** @brief The column's semantic type name, if it carries one. */
    std::optional<std::string> typeName;
    /** @brief The decoded column; one array per prim for array values of different lengths. */
    std::variant<common::interfaces::Values, std::vector<common::array::Array>> rows;
};

/**
 * @brief One result set of an in-process read: prims that share a time and an attribute set.
 */
struct InProcessSet
{
    /** @brief The time step, in nanoseconds, whose state the values belong to; 0 for the initial world. */
    int64_t timeNs = 0;
    /** @brief The prims, in row order. */
    std::vector<std::string> paths;
    /** @brief The selected attributes other than `usd-path`. */
    std::vector<InProcessColumn> columns;
};

/**
 * @brief The answer of an in-process read.
 */
struct InProcessRead
{
    /** @brief The result sets, in the server's order. */
    std::vector<InProcessSet> sets;
    /** @brief The `isaacsim-status-details` trailer, naming why data was left out, if the server sent one. */
    std::optional<std::string> leftOut;
};

/**
 * @brief A read of selected attributes up to an end time, as the in-process listener sends it.
 */
struct InProcessReadRequest
{
    /** @brief The server's simulation identifier. */
    std::string simulationId;
    /** @brief The attributes to read; `usd-path` is added when absent. */
    std::vector<std::string> select;
    /** @brief The prims to read, or no value for every prim; paths that name no single prim are left out. */
    std::optional<std::vector<std::string>> paths;
    /** @brief Attributes a prim must have, each one `HAS` predicate. */
    std::vector<std::string> has;
    /** @brief The end time, in nanoseconds; the read is of the state at the end of its step. */
    int64_t endNs = 0;
    /** @brief The start time, in nanoseconds, or no value for none. */
    std::optional<int64_t> startNs;
    /** @brief When the read's waits end. */
    std::chrono::system_clock::time_point deadline;
};

/**
 * @brief The wire arm of each (prim path, attribute) pair that a read returned a value for.
 */
using InProcessArms = std::map<std::pair<std::string, std::string>, std::string>;

/**
 * @class InProcessListener
 * @brief Dispatches World State reads that code in the server's process makes, to the server's handler.
 * @details It reports every capability the server needs. Its calls carry no request metadata, so the server answers
 * them on its plain route, and a deadline, past which, or once the listener shuts down, the call is cancelled. A
 * single call cannot be cancelled otherwise: the in-process caller has no way to abandon one. Calls are admitted under
 * the listener's mutex, which is released while the handler runs. The listener exposes reads only. The deadline bounds
 * only a call's waits: a call that needs none answers even past it. Calls carry no access token, so a server configured
 * with one refuses them as UNAUTHENTICATED.
 *
 * A failed call is returned as the failure the server reported, restored from its status code and status details
 * trailers, with the call's code name, such as `FAILED_PRECONDITION`, in the `call_code` detail. Before the run's
 * first start the server refuses the `/__sp` read itself, with StatusCode::eOutOfRange and a `call_code`. An expired
 * deadline may be reported as `CANCELLED` rather than `DEADLINE_EXCEEDED`, as the server checks the call's
 * cancellation first. Failures of the listener itself carry no `call_code`: StatusCode::eStopped while it does not
 * serve calls, before start() or once shut down; StatusCode::eOutOfRange when `/__sp` holds no mapping yet or no time
 * step is complete; StatusCode::ePreconditionFailed for a time without an ordinal; StatusCode::eInvalidArgument for a
 * filter the protocol cannot encode; and StatusCode::eDataLoss for an invalid mapping or a result set without prim
 * paths.
 */
class InProcessListener final : public protocol::ovsim::IWorldStateListener
{
public:
    /**
     * @brief Shut the listener down.
     */
    ~InProcessListener() override;

    /**
     * @brief Get the features the listener carries: all of them.
     * @return The capabilities.
     */
    protocol::ovsim::Capabilities getCapabilities() const noexcept override;

    /**
     * @brief Keep the handler that serves the calls.
     * @param[in] handler Serves the calls; it must outlive shutdown().
     * @return Success; or StatusCode::ePreconditionFailed if the listener was started before.
     */
    common::interfaces::Result<void> start(protocol::ovsim::IWorldStateHandler& handler) override;

    /**
     * @brief Refuse later calls, cancel the calls in flight, wait for them to return, and drop the handler.
     */
    void shutdown() override;

    /**
     * @brief Read selected attributes at an end time, with the time of each result set.
     * @details The read is sent with history `LATEST_TIMESTAMPED` and no wait. Times convert with the run's
     * time-to-ordinal mapping, read from `/__sp`, asked again while absent, and then kept. Callers pass a checked time.
     * @param[in] request The read.
     * @return The result sets; or the failure, as the class describes.
     */
    common::interfaces::Result<InProcessRead> read(const InProcessReadRequest& request);

    /**
     * @brief Read the latest time step the simulation completed.
     * @param[in] simulationId The server's simulation identifier.
     * @param[in] deadline When the call's waits end.
     * @return The time in nanoseconds of the latest complete time step; or the failure, StatusCode::eOutOfRange until
     * time step 0 is complete, which is after the run starts, once every participant has sealed it.
     */
    common::interfaces::Result<int64_t> readSimulationTime(const std::string& simulationId,
                                                           std::chrono::system_clock::time_point deadline);

    /**
     * @brief Read the wire arm of the latest value of attributes of prims, without converting values.
     * @param[in] simulationId The server's simulation identifier.
     * @param[in] paths The prims; paths that name no single prim are left out.
     * @param[in] names The attributes.
     * @param[in] deadline When the call's waits end.
     * @return The arm of each pair the server returned a value for, where `usd-path` has no arm; or the failure.
     */
    common::interfaces::Result<InProcessArms> readArms(const std::string& simulationId,
                                                       const std::vector<std::string>& paths,
                                                       const std::vector<std::string>& names,
                                                       std::chrono::system_clock::time_point deadline);

private:
    template <typename Request, typename Response>
    common::interfaces::Result<protocol::ovsim::Metadata> _dispatch(
        protocol::ovsim::CallStatus (protocol::ovsim::IWorldStateHandler::*method)(protocol::ovsim::IServerCall&,
                                                                                   const Request&,
                                                                                   Response&),
        const Request& request,
        Response& response,
        std::chrono::system_clock::time_point deadline);

    common::interfaces::Result<void> _checkServing();

    common::interfaces::Result<common::interfaces::details::progression::TimeMapping> _getMapping(
        const std::string& simulationId, std::chrono::system_clock::time_point deadline);

    /** @brief Guards the members below it, except m_stopped, which calls read without it. */
    std::mutex m_mutex;
    std::condition_variable m_idle;
    protocol::ovsim::IWorldStateHandler* m_handler = nullptr;
    bool m_started = false;
    size_t m_inFlight = 0;
    std::optional<common::interfaces::details::progression::TimeMapping> m_mapping;
    /** @brief Set once shutdown() begins; cancels every call. */
    std::atomic<bool> m_stopped{ false };
};

} // namespace simulation
} // namespace server
} // namespace isaacsim
