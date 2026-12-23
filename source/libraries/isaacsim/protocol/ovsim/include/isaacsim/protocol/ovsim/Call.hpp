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
 * @brief The calls of an OV Sim backend: how a call ends, its settings, and the client and server views of one call.
 * @details These types are independent of the backend that carries the calls. They are unstable until a second
 * backend exists.
 */

#pragma once

#include <isaacsim/protocol/ovsim/Export.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @brief Canonical status code of an OV Sim call.
 * @details The protocol names its errors in these codes, numbered as `google.rpc.Code`. A backend translates its own
 * codes to and from them; a code outside this list is kept as its number.
 */
enum class CallCode : int32_t
{
    /** @brief The call succeeded. */
    eOk = 0,
    /** @brief The caller cancelled the call. */
    eCancelled = 1,
    /** @brief The outcome is unknown. */
    eUnknown = 2,
    /** @brief The request is malformed. */
    eInvalidArgument = 3,
    /** @brief The call's deadline passed before it finished. */
    eDeadlineExceeded = 4,
    /** @brief A named entity does not exist. */
    eNotFound = 5,
    /** @brief An entity to create already exists. */
    eAlreadyExists = 6,
    /** @brief The caller may not make the call. */
    ePermissionDenied = 7,
    /** @brief A resource, such as a size or concurrency limit, is exhausted. */
    eResourceExhausted = 8,
    /** @brief The system is not in a state that allows the call. */
    eFailedPrecondition = 9,
    /** @brief The call conflicted with another and was aborted. */
    eAborted = 10,
    /** @brief The call addressed a position outside the valid range. */
    eOutOfRange = 11,
    /** @brief The service does not implement the call. */
    eUnimplemented = 12,
    /** @brief An invariant of the service broke. */
    eInternal = 13,
    /** @brief The service cannot be reached now; the call may succeed when sent again. */
    eUnavailable = 14,
    /** @brief Data was lost or corrupted. */
    eDataLoss = 15,
    /** @brief The call lacks valid credentials. */
    eUnauthenticated = 16,
};

/**
 * @brief How a call ended.
 */
struct CallStatus
{
    /** @brief The call's status code. */
    CallCode code = CallCode::eOk;
    /** @brief The status message. */
    std::string message;
    /** @brief Binary error details; they carry the `WorldStateTermination` detail of a retired simulation. */
    std::string details;
    /**
     * @brief Client side: the backend refused a message over its size limit, which sending the call again cannot fix.
     */
    bool messageTooLarge = false;

    /**
     * @brief Whether the call succeeded.
     * @return True for CallCode::eOk.
     */
    bool ok() const noexcept
    {
        return code == CallCode::eOk;
    }
};

/**
 * @brief Request metadata, in order: key and value pairs. Keys that end in `-bin` carry bytes.
 */
using Metadata = std::vector<std::pair<std::string, std::string>>;

/**
 * @brief Settings of one client call.
 */
struct CallOptions
{
    /** @brief When the call fails with CallCode::eDeadlineExceeded; `time_point::max()` sets no deadline. */
    std::chrono::system_clock::time_point deadline = std::chrono::system_clock::time_point::max();
    /** @brief Request metadata the call sends. */
    Metadata metadata;
};

/**
 * @brief Features a backend carries. The OV Sim clients and server need all of them.
 */
struct Capabilities
{
    /** @brief Calls carry their deadline to the server. */
    bool deadlines = false;
    /** @brief A client can cancel a call in flight, and a server sees the cancellation. */
    bool cancellation = false;
    /** @brief Calls carry request metadata. */
    bool requestMetadata = false;
    /** @brief Calls answer trailing metadata. */
    bool trailingMetadata = false;
    /** @brief Failed calls carry binary error details. */
    bool errorDetails = false;
};

/**
 * @class IClientCall
 * @brief One client call: a connection sends it once, after which it holds the call's trailing metadata.
 * @details A connection creates the call with IWorldStateConnection::prepareCall(). cancel() may be called from any
 * thread while the call is in flight; the other methods are called by the thread that sent the call, after it returns.
 */
class ISAACSIM_PROTOCOL_OVSIM_API IClientCall
{
public:
    /**
     * @brief Destroy the call.
     */
    virtual ~IClientCall();

    /**
     * @brief Cancel the call from any thread.
     * @details A call in flight ends with CallCode::eCancelled; a call not sent yet ends with it when it is sent.
     */
    virtual void cancel() noexcept = 0;

    /**
     * @brief Get a trailing metadata value of the finished call.
     * @param[in] key Metadata key.
     * @return The first value the server sent under @p key, or no value; it stays valid while this call lives.
     */
    virtual std::optional<std::string_view> getTrailer(std::string_view key) const = 0;
};

/**
 * @brief The values a request carried under one metadata key: the first, and how many there were.
 */
struct RequestMetadata
{
    /** @brief The first value, or empty when there is none; valid while the call's handler runs. */
    std::string_view first;
    /** @brief How many values the request carried under the key. */
    size_t count = 0;
};

/**
 * @class IServerCall
 * @brief One call a listener dispatches, as its handler sees it; it lives while the handler runs.
 * @details The listener owns the call. The handler that receives it reads its metadata, deadline and cancellation, and
 * adds trailing metadata to its answer.
 */
class ISAACSIM_PROTOCOL_OVSIM_API IServerCall
{
public:
    /**
     * @brief Get the request metadata under a key.
     * @param[in] key Metadata key.
     * @return The first value and the number of values.
     */
    virtual RequestMetadata getRequestMetadata(std::string_view key) const = 0;

    /**
     * @brief Get the caller's deadline.
     * @return The deadline, or `time_point::max()` when the caller set none.
     */
    virtual std::chrono::system_clock::time_point getDeadline() const noexcept = 0;

    /**
     * @brief Whether the caller cancelled the call, or its deadline passed.
     * @return True once the call is cancelled.
     */
    virtual bool isCancelled() const noexcept = 0;

    /**
     * @brief Add trailing metadata to the call's answer.
     * @param[in] key Metadata key; a key that ends in `-bin` carries bytes.
     * @param[in] value Metadata value.
     */
    virtual void addTrailer(std::string_view key, std::string_view value) = 0;

protected:
    ~IServerCall() = default;
};

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
