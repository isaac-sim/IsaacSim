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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/simulation/details/Endpoint.hpp>
#include <isaacsim/simulation/details/Errors.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/** @brief One owner input request: a single attribute write, or a batch published together. */
using ScheduledInput = std::variant<Output, std::vector<interfaces::AttributeWrite>>;

/**
 * @class InputQueue
 * @brief Owner input staged per time, published at pipeline position zero, before every participant at that time.
 * @details Not synchronized: the owner calls every method with its scheduling mutex held.
 */
class InputQueue
{
public:
    /**
     * @brief Queue one complete input request after those already queued at its time.
     * @param[in] time Input time, chosen by chooseTime().
     * @param[in] input Owned input to publish.
     */
    void push(interfaces::Timestamp time, ScheduledInput input)
    {
        const auto next = m_inputs.lower_bound(time);
        if (next != m_inputs.end() && next->first == time)
        {
            next->second.push_back(std::move(input));
            return;
        }
        std::vector<ScheduledInput> inputs;
        inputs.push_back(std::move(input));
        m_inputs.emplace_hint(next, time, std::move(inputs));
    }

    /**
     * @brief Report whether no input is queued.
     * @return True if the queue is empty.
     */
    bool isEmpty() const noexcept
    {
        return m_inputs.empty();
    }

    /**
     * @brief Get the latest queued input time.
     * @return The time, or no value if the queue is empty.
     */
    std::optional<interfaces::Timestamp> getLatestTime() const
    {
        if (m_inputs.empty())
        {
            return std::nullopt;
        }
        return m_inputs.rbegin()->first;
    }

    /**
     * @brief Get the ordinal the earliest queued input is published at.
     * @param[in] mapping Mapping of the run, which schedules every queued time.
     * @return The ordinal. The queue must not be empty.
     */
    uint64_t getEarliestOrdinal(const OrdinalMapping& mapping) const
    {
        return static_cast<uint64_t>(mapping.getOrdinal({ m_inputs.begin()->first, 0 }).getValue());
    }

    /**
     * @brief Dequeue the earliest input to publish it; until finishPublishing(), no input time at or below its
     * ordinal is open.
     * @param[in] ordinal Ordinal the input is published at.
     * @return The input requests of the earliest time, in queue order. The queue must not be empty.
     */
    std::vector<ScheduledInput> takeEarliest(uint64_t ordinal)
    {
        std::vector<ScheduledInput> inputs;
        inputs.swap(m_inputs.begin()->second);
        m_inputs.erase(m_inputs.begin());
        m_publishingOrdinal = ordinal;
        return inputs;
    }

    /** @brief Forget the input dequeued by takeEarliest(), once its publication finished or was abandoned. */
    void finishPublishing() noexcept
    {
        m_publishingOrdinal.reset();
    }

    /**
     * @brief Find the earliest unsealed input time, or no value when ordinal space is exhausted.
     * @details Before ordinary execution, time zero remains open.
     * @param[in] mapping Mapping of the run, or no value before the first start.
     * @param[in] writeFloor Write floor recorded by the dispatcher, or no value before the first start.
     * @return The earliest time input can still be queued at, or no value.
     */
    std::optional<interfaces::Timestamp> computeNextTime(const std::optional<OrdinalMapping>& mapping,
                                                         std::optional<uint64_t> writeFloor) const
    {
        if (!mapping || !writeFloor)
        {
            return 0;
        }
        // A request removed from the queue for publication can no longer take additional writes.
        const auto floor = std::max(*writeFloor, m_publishingOrdinal.value_or(*writeFloor));
        auto after = mapping->getExecutionPointAfter(static_cast<int64_t>(floor));
        if (!after)
        {
            return floor <= static_cast<uint64_t>(mapping->getInitialWorldOrdinal()) ?
                       std::optional<interfaces::Timestamp>(0) :
                       std::nullopt;
        }
        const auto point = after.getValue();
        if (point.position == 0)
        {
            return point.time;
        }
        if (point.time < std::numeric_limits<interfaces::Timestamp>::max() && mapping->getOrdinal({ point.time + 1, 0 }))
        {
            return point.time + 1;
        }
        return std::nullopt;
    }

    /**
     * @brief Resolve the time of an input request.
     * @param[in] time Requested input time, or no value for the earliest time not yet sealed.
     * @param[in] mapping Mapping of the run, or no value before the first start.
     * @param[in] writeFloor Write floor recorded by the dispatcher, or no value before the first start.
     * @return The input time; eOutOfRange if it is already sealed or no input position remains; or eInvalidArgument
     * if the mapping cannot schedule it.
     */
    interfaces::Result<interfaces::Timestamp> chooseTime(std::optional<interfaces::Timestamp> time,
                                                         const std::optional<OrdinalMapping>& mapping,
                                                         std::optional<uint64_t> writeFloor) const
    {
        const auto earliest = computeNextTime(mapping, writeFloor);
        if (!earliest)
        {
            return makeError(interfaces::StatusCode::eOutOfRange, "No representable input position remains");
        }
        const auto at = time.value_or(*earliest);
        if (at < *earliest)
        {
            return makeError(interfaces::StatusCode::eOutOfRange, "Input time is already sealed or publishing");
        }
        if (mapping && !mapping->getOrdinal({ at, 0 }))
        {
            return makeError(
                interfaces::StatusCode::eInvalidArgument, "Input time " + std::to_string(at) + " cannot be scheduled");
        }
        return at;
    }

private:
    /** @brief Queued input requests per time. */
    std::map<interfaces::Timestamp, std::vector<ScheduledInput>> m_inputs;
    /** @brief Ordinal of the input dequeued for publication while the scheduler lock is released, or no value. */
    std::optional<uint64_t> m_publishingOrdinal;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
