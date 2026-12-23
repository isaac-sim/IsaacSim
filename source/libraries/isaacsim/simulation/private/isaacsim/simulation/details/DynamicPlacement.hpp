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
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/simulation/details/Endpoint.hpp>
#include <isaacsim/simulation/details/Errors.hpp>
#include <isaacsim/simulation/details/ExecutionControl.hpp>
#include <isaacsim/simulation/details/InputQueue.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @class DynamicPlacement
 * @brief Places participants attached after the first start and plans the mapping growth their positions need.
 * @details A view of the owner's roster, write floor, run control and input queue, which it does not own. Build and
 * use it only while holding the owner's scheduling mutex, after the first start has set the write floor.
 */
class DynamicPlacement
{
public:
    /**
     * @brief Create a view of the owner's scheduling state.
     * @param[in] endpoints Attached participants.
     * @param[in] floor Write floor recorded by the dispatcher.
     * @param[in] control Run control, for the confirmed time and the latest accepted run target.
     * @param[in] inputs Queued owner input.
     */
    DynamicPlacement(const std::vector<std::shared_ptr<Endpoint>>& endpoints,
                     const std::optional<uint64_t>& floor,
                     const ExecutionControl& control,
                     const InputQueue& inputs) noexcept
        : m_endpoints(endpoints), m_floor(floor), m_control(control), m_inputs(inputs)
    {
    }

    /**
     * @brief Get the latest ordinal that sealed, admitted, or staged work holds.
     * @details Dynamic placement takes the first free slot after this work, so a coordinate before another
     * participant's reserved initialization stays usable. Mapping growth must also lie beyond acknowledging work and
     * every reserved initialization, because a new segment cannot renumber an ordinal that is already assigned.
     * @param[in] includeReservations True to include acknowledging outputs and reserved initialization ordinals.
     * @return The latest such ordinal, at least the sealed floor.
     */
    uint64_t getLatestAssignedOrdinal(bool includeReservations) const
    {
        uint64_t assigned = *m_floor;
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->active || endpoint->ready || (includeReservations && endpoint->acknowledging))
            {
                assigned = std::max(assigned, endpoint->outputOrdinal);
            }
            if (!endpoint->publication.empty() || endpoint->publishing)
            {
                assigned = std::max(assigned, endpoint->publicationOrdinal);
            }
            if (includeReservations && endpoint->initializationOrdinal)
            {
                assigned = std::max(assigned, *endpoint->initializationOrdinal);
            }
        }
        return assigned;
    }

    /**
     * @brief Choose the first free coordinate after sealed, admitted, and staged work.
     * @param[in] endpoint Participant to place, at its pipeline position.
     * @param[in] mapping Mapping that will schedule the participant.
     * @return The coordinate, or eInvalidArgument naming the participant and its position if ordering space is
     * exhausted.
     */
    interfaces::Result<::isaacsim::usd::ovstage::RunTimePoint> computeFutureCoordinate(const Endpoint& endpoint,
                                                                                       const OrdinalMapping& mapping) const
    {
        auto following =
            mapping.getExecutionPointAfter(static_cast<int64_t>(getLatestAssignedOrdinal(/*includeReservations=*/false)));
        auto eligible = mapping.getFirstTimeForParticipantPosition(endpoint.position);
        if (!following || !eligible)
        {
            return _unschedulable(endpoint);
        }
        auto point = following.getValue();
        if (endpoint.position < point.position)
        {
            if (point.time == std::numeric_limits<interfaces::Timestamp>::max())
            {
                return _unschedulable(endpoint);
            }
            ++point.time;
        }
        point.time = std::max(point.time, eligible.getValue());
        point.position = endpoint.position;
        if (!mapping.getOrdinal(point))
        {
            return _unschedulable(endpoint);
        }
        return point;
    }

    /**
     * @brief Check that growth preserves every accepted future scheduling obligation.
     * @param[in] mapping Candidate internal mapping.
     * @return Success, or eInvalidArgument if an accepted time cannot be represented after growth.
     */
    interfaces::Result<void> validateGrowth(const OrdinalMapping& mapping) const
    {
        const auto target = m_control.getLatestPendingTarget();
        const auto latestInput = m_inputs.getLatestTime();
        if ((target && !mapping.getCycleEnd(*target)) || (latestInput && !mapping.getOrdinal({ *latestInput, 0 })))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument,
                             "Participant growth would invalidate an accepted run target or input time");
        }
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->requested)
            {
                if (*endpoint->requested > std::numeric_limits<interfaces::Timestamp>::max() - endpoint->offset ||
                    !mapping.getOrdinal({ *endpoint->requested + endpoint->offset, endpoint->position }))
                {
                    return makeError(interfaces::StatusCode::eInvalidArgument,
                                     "Participant growth would invalidate a pending activation");
                }
            }
            if (endpoint->activations)
            {
                const auto pending = endpoint->activations->getLatestPendingTime();
                if (pending && !mapping.getOrdinal({ *pending, endpoint->position }))
                {
                    return makeError(interfaces::StatusCode::eInvalidArgument,
                                     "Participant growth would invalidate a reactive activation");
                }
            }
        }
        return {};
    }

    /**
     * @brief Plan automatic capacity growth beyond every assigned storage coordinate.
     * @param[in] current Running mapping.
     * @param[in] position New participant position.
     * @return The unchanged or expanded mapping, or a failure without changing the running mapping.
     */
    interfaces::Result<OrdinalMapping> planMapping(const OrdinalMapping& current, uint32_t position) const
    {
        const uint32_t required = position + 2;
        const auto width = current.getLatestRoleCount();
        if (required <= width)
        {
            return current;
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.growParticipantMapping");
        auto time = std::max(m_control.getCurrentTime(), current.getLastGrowthTime());
        const auto assigned = getLatestAssignedOrdinal(/*includeReservations=*/true);
        if (const auto point = current.getExecutionPoint(static_cast<int64_t>(assigned)))
        {
            time = std::max(time, point.getValue().time);
        }
        if (time == std::numeric_limits<interfaces::Timestamp>::max())
        {
            return makeError(
                interfaces::StatusCode::eInvalidArgument, "Participant mapping cannot grow beyond this time");
        }
        const auto firstTime = time + 1;
        const auto doubled =
            width <= std::numeric_limits<uint32_t>::max() / 2 ? width * 2 : std::numeric_limits<uint32_t>::max();
        const uint32_t grownWidth = std::max(required, doubled);
        auto grown = current.withGrowth(firstTime, grownWidth);
        if (grown && validateGrowth(grown.getValue()))
        {
            return grown;
        }
        // Geometric spare capacity is optional; retain accepted future times whenever minimal growth fits.
        if (grownWidth != required)
        {
            grown = current.withGrowth(firstTime, required);
            if (grown && validateGrowth(grown.getValue()))
            {
                return grown;
            }
        }
        return makeError(interfaces::StatusCode::eInvalidArgument,
                         "Participant mapping growth cannot preserve accepted future scheduling times");
    }

    /**
     * @brief Reserve a dynamic host participant's initialization ordinal and place its local time zero right after
     * it.
     * @param[in,out] endpoint Dynamic host-driven endpoint, not yet attached.
     * @param[in] mapping Mapping that will schedule the participant.
     * @return Success, or eInvalidArgument if the initialization or first activation cannot be scheduled.
     */
    interfaces::Result<void> reserveInitialization(Endpoint& endpoint, const OrdinalMapping& mapping) const
    {
        auto coordinate = computeFutureCoordinate(endpoint, mapping);
        if (!coordinate)
        {
            return interfaces::Unexpected(coordinate.getError());
        }
        if (coordinate.getValue().time == std::numeric_limits<interfaces::Timestamp>::max())
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Dynamic initialization cannot be scheduled");
        }
        // Reserve initialization before spawning the worker, so a fast existing participant cannot seal
        // past it before that worker starts. Ordinary execution follows it at the same pipeline position.
        const auto offset = coordinate.getValue().time + 1;
        if (!mapping.getOrdinal({ offset, endpoint.position }))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Dynamic initialization cannot be scheduled");
        }
        endpoint.initializationOrdinal = static_cast<uint64_t>(mapping.getOrdinal(coordinate.getValue()).getValue());
        endpoint.offset = offset;
        endpoint.moves.emplace_back(0, offset);
        endpoint.joining = false;
        return {};
    }

private:
    /** @brief Failure of a participant that cannot be placed, naming it and its position. */
    static interfaces::Unexpected _unschedulable(const Endpoint& endpoint)
    {
        return makeError(interfaces::StatusCode::eInvalidArgument, "Dynamic participant '" + endpoint.identity +
                                                                       "' cannot be scheduled at position " +
                                                                       std::to_string(endpoint.position));
    }

    /** @brief Attached participants. */
    const std::vector<std::shared_ptr<Endpoint>>& m_endpoints;
    /** @brief Write floor recorded by the dispatcher. */
    const std::optional<uint64_t>& m_floor;
    /** @brief Run control of the owner. */
    const ExecutionControl& m_control;
    /** @brief Queued owner input. */
    const InputQueue& m_inputs;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
