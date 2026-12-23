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
#include <isaacsim/simulation/details/Errors.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>

#include <cstdint>
#include <limits>
#include <optional>
#include <set>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Pending activation times of one reactive consumer.
 * @details Every consumer starts with a pending activation at time zero. Later activations are added only by
 * writes from a selected producer or an input position, or by an explicit deadline. Completing an activation
 * without output never adds one. The owner serializes access and decides which writes are routed here.
 *
 * An activation is admitted only once input is complete through the ordinal preceding it. The owner must keep
 * those inputs from changing until the activation ends. The queue stores activation times only, not payloads.
 */
class ReactiveActivations
{
public:
    /**
     * @brief Construct the queue for one consumer, with an activation pending at time zero.
     * @param[in] mapping Ordinal mapping shared by the pipeline.
     * @param[in] position Validated pipeline position of the consumer.
     */
    ReactiveActivations(const OrdinalMapping& mapping, uint32_t position) : m_mapping(mapping), m_position(position)
    {
    }

    /**
     * @brief Adopt the scheduler's current storage mapping without changing pending work.
     * @details The caller validates pending times against the new mapping before installing it. Mapping snapshots
     * share immutable storage, so adoption does not allocate.
     * @param[in] mapping Current storage mapping.
     */
    void updateMapping(const OrdinalMapping& mapping) noexcept
    {
        m_mapping = mapping;
    }

    /**
     * @brief Get the latest accepted pending activation time for mapping validation.
     * @return The latest pending producer-write time, deadline, or initial activation; no value if none is pending.
     */
    std::optional<interfaces::Timestamp> getLatestPendingTime() const noexcept
    {
        auto latest = m_deadline;
        if (!m_admitted)
        {
            latest = 0;
        }
        if (!m_writes.empty() && (!latest || *m_writes.rbegin() > *latest))
        {
            latest = *m_writes.rbegin();
        }
        return latest;
    }

    /**
     * @brief Record one actual write from a selected producer or an input position.
     * @details Downstream positions consume at the write time. Feedback crosses the
     * pipeline cut and consumes at the next nanosecond. Multiple writes mapping to
     * the same consumer coordinate coalesce, regardless of their values or producer.
     * The owner must report writes before the input boundary they affect is admitted.
     * @param[in] producer Time and pipeline position of the write.
     * @return Success, eInvalidArgument if the producer or consumer coordinate is outside the ordinal domain or
     * feedback overflows the timestamp range, or eInternalError if the write maps to an activation that was
     * already admitted.
     */
    interfaces::Result<void> recordWrite(::isaacsim::usd::ovstage::RunTimePoint producer)
    {
        if (!m_mapping.getOrdinal(producer))
        {
            return makeError(
                interfaces::StatusCode::eInvalidArgument, "Reactive producer coordinate is outside the ordinal domain");
        }
        auto time = producer.time;
        if (producer.position >= m_position)
        {
            if (time == std::numeric_limits<interfaces::Timestamp>::max())
            {
                return makeError(interfaces::StatusCode::eInvalidArgument, "Reactive feedback timestamp overflows");
            }
            ++time;
        }
        if (!m_mapping.getOrdinal({ time, m_position }))
        {
            return makeError(
                interfaces::StatusCode::eInvalidArgument, "Reactive consumer coordinate is outside the ordinal domain");
        }
        if (m_admitted && time <= *m_admitted)
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInternalError, "Reactive write arrived after its consumer input was admitted" });
        }
        m_writes.insert(time);
        return {};
    }

    /**
     * @brief Check the deadline's own validity without changing any state.
     * @details Lets a caller reject an invalid deadline before completing the current activation. Unlike
     * setDeadline(), a conflicting pending deadline is not checked.
     * @param[in] deadline Absolute activation time in nanoseconds.
     * @return Success, or eInvalidArgument if an activation has been admitted and the deadline is not after it
     * or is outside the ordinal domain.
     */
    interfaces::Result<void> validateDeadline(interfaces::Timestamp deadline) const
    {
        if (m_admitted && (deadline <= *m_admitted || !m_mapping.getOrdinal({ deadline, m_position })))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument,
                             "Reactive deadline must follow the current activation within the ordinal domain");
        }
        return {};
    }

    /**
     * @brief Set the optional absolute activation deadline of the current step.
     * @details The initial activation stays at time zero, so this has no effect before the first activation
     * is admitted. Afterwards the deadline must be strictly after the last admitted time. An earlier write
     * retires the deadline; a write at the same time coalesces with it. Repeating the pending deadline is
     * harmless.
     * @param[in] deadline Absolute activation time in nanoseconds, or an empty optional when none is
     * requested; clearing a pending deadline returns ePreconditionFailed.
     * @return Success, eInvalidArgument if the deadline is not after the last admitted time or is outside the
     * ordinal domain, or ePreconditionFailed if a different deadline is already pending.
     */
    interfaces::Result<void> setDeadline(std::optional<interfaces::Timestamp> deadline)
    {
        if (!m_admitted)
        {
            return {};
        }
        if (deadline)
        {
            auto valid = validateDeadline(*deadline);
            if (!valid.hasValue())
            {
                return valid;
            }
        }
        if (m_deadline && m_deadline != deadline)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                                              "A different reactive deadline is already pending" });
        }
        m_deadline = deadline;
        return {};
    }

    /**
     * @brief Get the earliest pending activation time without changing any state.
     * @return Zero, the time of the initial activation, until an activation has been admitted; afterwards the
     * earlier of the next write time and the deadline, or an empty optional if neither is pending.
     */
    std::optional<interfaces::Timestamp> getNextTime() const noexcept
    {
        if (!m_admitted)
        {
            return 0;
        }
        auto next = m_deadline;
        if (!m_writes.empty() && (!next || *m_writes.begin() < *next))
        {
            next = *m_writes.begin();
        }
        return next;
    }

    /**
     * @brief Admit the earliest pending activation if its input is complete.
     * @details At most one activation is admitted per call. Admission removes the activation and any pending
     * deadline from the queue.
     * @param[in] inputFloor Highest ordinal through which input is known to be complete.
     * @return The admitted activation time, or an empty optional if nothing is pending or input is incomplete.
     */
    std::optional<interfaces::Timestamp> admitThrough(int64_t inputFloor)
    {
        const auto next = getNextTime();
        if (!next)
        {
            return {};
        }
        const auto predecessor = m_mapping.getPredecessor({ *next, m_position });
        if (!predecessor || predecessor.getValue() > inputFloor)
        {
            return {};
        }
        m_triggered = m_writes.erase(*next) != 0;
        m_deadline.reset();
        m_admitted = next;
        return next;
    }

    /**
     * @brief Report whether an actual publication triggered the most recently admitted activation.
     * @return False before admission, for an untriggered bootstrap, or for a deadline alone.
     */
    bool wasTriggered() const noexcept
    {
        return m_triggered;
    }

private:
    /** @brief Mapping that validates the consumer's coordinates. */
    OrdinalMapping m_mapping;
    /** @brief Pipeline position of the consumer. */
    uint32_t m_position;
    /** @brief Pending activation times triggered by producer writes. */
    std::set<interfaces::Timestamp> m_writes;
    /** @brief Pending deadline activation time, if any. */
    std::optional<interfaces::Timestamp> m_deadline;
    /** @brief Time of the most recently admitted activation, or empty before the first admission. */
    std::optional<interfaces::Timestamp> m_admitted;
    /** @brief True if a producer write triggered the most recently admitted activation. */
    bool m_triggered = false;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
