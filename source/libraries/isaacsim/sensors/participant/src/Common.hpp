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
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/sensors/interfaces/Strings.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <ovsensors/ovsensors.h>

#include <algorithm>
#include <chrono>
#include <initializer_list>
#include <iterator>
#include <string>
#include <utility>

namespace isaacsim
{
namespace sensors
{
namespace participant
{

namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
namespace ovstage = isaacsim::common::ovstage;

/**
 * @brief Make a failed result.
 *
 * @param[in] message Error message.
 * @param[in] code Status code of the error.
 *
 * @return Failure value that converts to a failed `interfaces::Result`.
 */
inline interfaces::Unexpected failure(std::string message,
                                      interfaces::StatusCode code = interfaces::StatusCode::eInternalError)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message) });
}

/**
 * @brief Make a failed result from a status, with a prefix added to its message.
 *
 * @param[in] prefix Text to put before the message of the status.
 * @param[in] status Status of the failure.
 *
 * @return Failure value that converts to a failed `interfaces::Result`.
 */
inline interfaces::Unexpected prefixed(const std::string& prefix, interfaces::Status status)
{
    status.message = prefix + status.message;
    return interfaces::Unexpected(std::move(status));
}

/**
 * @brief Make a failed result from the last ovsensors error of the calling thread.
 *
 * @param[in] context Text that describes the failed call. The function appends the ovsensors error detail, when there
 *            is one.
 * @param[in] code Status code of the failure.
 *
 * @return Failure value with the status code @p code.
 */
inline interfaces::Unexpected ovsensorsError(const std::string& context,
                                             interfaces::StatusCode code = interfaces::StatusCode::eInternalError)
{
    const ovx_string_t detail = ovsensors_get_last_error();
    return failure(context + (detail.ptr ? ": " + std::string(detail.ptr, detail.length) : std::string()), code);
}

using isaacsim::sensors::interfaces::statusName;
using isaacsim::sensors::interfaces::toString;

/** @brief An ovsensors call whose statuses policy() classifies. */
enum class Call
{
    eCreateSensor,
    eStep,
    eFetch,
    eMap,
    eUnmap,
    eRelease,
    eReset,
    eDestroySensor,
    eDestroyInstance
};

/** @brief What the participant does after an ovsensors call. */
enum class Outcome
{
    eDone, ///< The call did what was asked, or the handle it releases is already gone (INVALID_HANDLE).
    eRefuse, ///< The provider refused the product, which waits until one of its routing attributes is written.
    eTransient, ///< The product is not served yet, and is tried again at the next activation.
    eInvalidate, ///< The output's RenderVars are invalid in this frame.
    eCount, ///< The step failed: every sensor publishes invalid frames, counted against maxFailedSteps.
    eNeedsReset, ///< The providers reset before the next step.
    eWait, ///< Not finished: a later activation repeats the call, within the wait limit.
    eRetry, ///< A provider's cleanup failed: the call is repeated with the same handle.
    eFatal, ///< The activation fails: the participant cannot publish correctly after it.
};

/**
 * @brief The outcome of each status of each ovsensors call, from the statuses ovsensors.h documents for it.
 *
 * @details A status that the call does not document, or that means the participant misused it, is fatal. A cleanup
 * call that answers RESET_REQUIRED is retried, and the providers also reset before the next step.
 */
inline Outcome policy(Call call, ovsensors_api_status_t status) noexcept
{
    const auto in = [status](std::initializer_list<ovsensors_api_status_t> statuses)
    { return std::find(statuses.begin(), statuses.end(), status) != statuses.end(); };
    if (status == OVSENSORS_API_SUCCESS)
    {
        return Outcome::eDone;
    }
    switch (call)
    {
    case Call::eCreateSensor:
        // BUSY: a sensor of the product whose destruction failed still holds its claim.
        return in({ OVSENSORS_API_INVALID_ARGUMENT, OVSENSORS_API_NOT_SUPPORTED }) ? Outcome::eRefuse :
               in({ OVSENSORS_API_BUSY, OVSENSORS_API_OP_FAILED })                 ? Outcome::eTransient :
               status == OVSENSORS_API_RESET_REQUIRED                              ? Outcome::eNeedsReset :
                                                                                     Outcome::eFatal;
    case Call::eStep:
        return status == OVSENSORS_API_RESET_REQUIRED ? Outcome::eNeedsReset : Outcome::eFatal;
    case Call::eFetch:
        return status == OVSENSORS_API_TIMEOUT   ? Outcome::eWait :
               status == OVSENSORS_API_OP_FAILED ? Outcome::eCount :
                                                   Outcome::eFatal;
    case Call::eMap:
        // An output without data in this frame: a deferred lidar between scans (OP_FAILED), a map that missed the
        // deadline (TIMEOUT) or waits on a live prerequisite (BUSY), or an output not offered on the CPU.
        return status == OVSENSORS_API_RESET_REQUIRED ? Outcome::eNeedsReset :
               in({ OVSENSORS_API_OP_FAILED, OVSENSORS_API_TIMEOUT, OVSENSORS_API_BUSY, OVSENSORS_API_NOT_SUPPORTED }) ?
                                                        Outcome::eInvalidate :
                                                        Outcome::eFatal;
    case Call::eReset:
        // BUSY: cleanup that a failed map left is still pending. OP_FAILED ends this attempt; another may succeed.
        return in({ OVSENSORS_API_TIMEOUT, OVSENSORS_API_BUSY }) ? Outcome::eWait :
               status == OVSENSORS_API_OP_FAILED                 ? Outcome::eNeedsReset :
                                                                   Outcome::eFatal;
    case Call::eUnmap:
    case Call::eRelease:
    case Call::eDestroySensor:
    case Call::eDestroyInstance:
        // BUSY here is a provider's cleanup failure: the participant releases steps oldest first once they resolve, and
        // destroys only sensors that no step or reset refers to, so ovsensors' own BUSY, which waits for such work,
        // cannot answer them. Only an instance destroy waits.
        return status == OVSENSORS_API_INVALID_HANDLE                         ? Outcome::eDone :
               status == OVSENSORS_API_BUSY && call == Call::eDestroyInstance ? Outcome::eWait :
               in({ OVSENSORS_API_BUSY, OVSENSORS_API_OUT_OF_MEMORY, OVSENSORS_API_OP_FAILED,
                    OVSENSORS_API_RESET_REQUIRED, OVSENSORS_API_INTERNAL }) ?
                                                                                Outcome::eRetry :
                                                                                Outcome::eFatal;
    }
    return Outcome::eFatal;
}

/** @brief The time @p budget from now, saturated so that a budget standing for no limit does not overflow. */
inline std::chrono::steady_clock::time_point deadlineAfter(interfaces::Duration budget) noexcept
{
    return interfaces::details::saturatedDeadline(budget);
}

/** @brief The nanoseconds left until @p deadline, or a poll once it has passed. */
inline ovsensors_timeout_ns_t remainingUntil(std::chrono::steady_clock::time_point deadline) noexcept
{
    const auto left = std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - std::chrono::steady_clock::now());
    return left.count() > 0 ? static_cast<ovsensors_timeout_ns_t>(left.count()) : OVSENSORS_TIMEOUT_POLL;
}

/**
 * @brief Destroy the providers, the last token first, and forget them.
 * @details Call only after the ovsensors instance has stopped using the providers.
 *
 * @param[in,out] providers The providers. Empty afterwards.
 */
inline void destroyLastFirst(SensorParticipant::Providers& providers) noexcept
{
    while (!providers.empty())
    {
        const auto last = std::prev(providers.end());
        providers.erase(last);
    }
}

/**
 * @brief Guard of the provider handles that a caller passes to SensorParticipant::create().
 *
 * @details
 * The guard owns the handles until validation and transfer finish. On refusal or exception its destructor releases
 * the aliases of a repeated context before it destroys any context, even if allocating the validation map or
 * diagnostic failed. A transfer into a participant empties the providers, so the destructor then has nothing to do.
 */
class IncomingProviders
{
public:
    explicit IncomingProviders(SensorParticipant::Providers& providers) noexcept : m_providers(providers)
    {
    }

    ~IncomingProviders();
    IncomingProviders(const IncomingProviders&) = delete;
    IncomingProviders& operator=(const IncomingProviders&) = delete;

    /**
     * @brief Check that no non-null context appears under more than one token.
     *
     * @return Success, or StatusCode::eInvalidArgument naming the tokens that share a context.
     */
    interfaces::Result<void> checkDistinctContexts() const;

private:
    SensorParticipant::Providers& m_providers;
};

} // namespace participant
} // namespace sensors
} // namespace isaacsim
