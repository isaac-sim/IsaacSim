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
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/simulation/details/Errors.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Immutable snapshot mapping simulation time and pipeline position to 64-bit storage ordinals.
 * @details Growth adds a wider segment at a future simulation time and preserves every earlier coordinate.
 * Copies share their immutable segment table. The first segment's progression mapping remains the protocol-facing
 * time mapping; later segments describe storage ordering only. Coordinate queries allocate only on failure. The
 * segments are those that World State records (::isaacsim::usd::ovstage::RunAccessRegistration::recordTimeMapping()),
 * so they reach it without a copy.
 */
class OrdinalMapping
{
public:
    /**
     * @brief Create a mapping with one segment after validating its initial world and every time-zero position.
     * @param[in] roleCount Number of pipeline positions per nanosecond. Must be nonzero.
     * @param[in] timeZeroOrdinal Ordinal of position zero at time zero. Must be at least 2.
     * @return The mapping; eInvalidArgument for an empty role count or an invalid time-zero ordinal; or
     * eOutOfRange if the initial cycle cannot fit in signed 64-bit ordinal space.
     */
    static interfaces::Result<OrdinalMapping> create(uint32_t roleCount, int64_t timeZeroOrdinal = 2)
    {
        if (!roleCount || timeZeroOrdinal < 2)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument,
                             "Role count must be nonzero and the time-zero ordinal at least 2");
        }
        if (!interfaces::details::progression::TimeMapping{ timeZeroOrdinal, roleCount }.isValid())
        {
            return makeError(interfaces::StatusCode::eOutOfRange, s_kOverflow);
        }
        return OrdinalMapping(std::make_shared<const std::vector<Segment>>(1, Segment{ 0, timeZeroOrdinal, roleCount }));
    }

    /**
     * @brief Return a wider mapping snapshot whose earlier coordinates remain unchanged.
     * @details The new segment begins at the ordinal that the current mapping assigns to position zero at
     * firstTime. The current snapshot is not modified. The caller ensures no storage coordinates at or after
     * firstTime have been committed to pending or completed work.
     * @param[in] firstTime First simulation time, in nanoseconds, governed by the new segment; later than the
     * latest segment's start time.
     * @param[in] roleCount New number of pipeline positions; greater than the latest segment's role count.
     * @return The wider snapshot; eInvalidArgument if the time or role count does not increase; or eOutOfRange
     * if the new segment's first complete cycle cannot fit in signed 64-bit ordinal space.
     */
    interfaces::Result<OrdinalMapping> withGrowth(interfaces::Timestamp firstTime, uint32_t roleCount) const
    {
        if (firstTime <= getLastGrowthTime() || roleCount <= getLatestRoleCount())
        {
            return makeError(interfaces::StatusCode::eInvalidArgument,
                             "Mapping growth requires a later time and a larger role count");
        }
        auto base = getOrdinal({ firstTime, 0 });
        if (!base)
        {
            return interfaces::Unexpected(base.getError());
        }
        if (static_cast<int64_t>(roleCount) - 1 > std::numeric_limits<int64_t>::max() - base.getValue())
        {
            return makeError(interfaces::StatusCode::eOutOfRange, s_kOverflow);
        }
        auto segments = std::make_shared<std::vector<Segment>>(*m_segments);
        segments->push_back({ firstTime, base.getValue(), roleCount });
        return OrdinalMapping(std::move(segments));
    }

    /**
     * @brief Get the original protocol-facing mapping published on `/__sp`.
     * @details This mapping remains fixed across storage growth. Protocol adapters translate through simulation
     * time; it cannot be used to decode storage ordinals from later segments.
     * @return The startup time-zero ordinal and role count.
     */
    interfaces::details::progression::TimeMapping getTimeMapping() const noexcept
    {
        const auto& first = m_segments->front();
        return { first.firstOrdinal, static_cast<int64_t>(first.roleCount) };
    }

    /**
     * @brief Get the segments, as World State records them for reads of the published data.
     * @details The first segment's time-zero ordinal and role count are the protocol-facing mapping published on
     * `/__sp`, fixed across storage growth; later segments describe storage ordering only.
     * @return The segments, in increasing start time, the first at time zero; shared, never null.
     */
    const std::shared_ptr<const std::vector<::isaacsim::usd::ovstage::RunTimeSegment>>& getSegments() const noexcept
    {
        return m_segments;
    }

    /**
     * @brief Get the number of pipeline positions at a simulation time.
     * @param[in] time Simulation time in nanoseconds.
     * @return The role count, or eInvalidArgument if time is negative.
     */
    interfaces::Result<uint32_t> getRoleCount(interfaces::Timestamp time) const
    {
        if (time < 0)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, s_kOutsideDomain);
        }
        return ::isaacsim::usd::ovstage::findRunSegment(*m_segments, time).roleCount;
    }

    /**
     * @brief Get the role count of the latest segment.
     * @return Number of positions in the latest segment.
     */
    uint32_t getLatestRoleCount() const noexcept
    {
        return m_segments->back().roleCount;
    }

    /**
     * @brief Get the latest segment's start time.
     * @return Simulation time in nanoseconds.
     */
    interfaces::Timestamp getLastGrowthTime() const noexcept
    {
        return m_segments->back().firstTime;
    }

    /**
     * @brief Get the first time a position is available to an ordinary participant.
     * @details Position zero belongs to outside-in input and each segment's last position belongs to control.
     * @param[in] position Participant pipeline position.
     * @return The first eligible segment's start time, or eInvalidArgument if the position is zero or no segment
     * has that participant position.
     */
    interfaces::Result<interfaces::Timestamp> getFirstTimeForParticipantPosition(uint32_t position) const
    {
        if (position)
        {
            const auto found =
                std::find_if(m_segments->begin(), m_segments->end(),
                             [position](const Segment& segment) { return position < segment.roleCount - 1; });
            if (found != m_segments->end())
            {
                return found->firstTime;
            }
        }
        return makeError(interfaces::StatusCode::eInvalidArgument, "Participant position is outside the mapping domain");
    }

    /**
     * @brief Get the initialized-world ordinal, before all ordinary participant output.
     * @return The ordinal immediately before position zero at time zero, unchanged by growth.
     */
    int64_t getInitialWorldOrdinal() const noexcept
    {
        return m_segments->front().firstOrdinal - 1;
    }

    /**
     * @brief Map an exact execution point to its storage ordinal.
     * @param[in] point Execution point; time in nanoseconds, position within the segment at that time.
     * @return The ordinal; eInvalidArgument for a negative time or invalid position; or eOutOfRange if the
     * ordinal cannot fit in signed 64 bits.
     */
    interfaces::Result<int64_t> getOrdinal(::isaacsim::usd::ovstage::RunTimePoint point) const
    {
        if (point.time < 0)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, s_kOutsideDomain);
        }
        const auto& segment = ::isaacsim::usd::ovstage::findRunSegment(*m_segments, point.time);
        if (point.position >= segment.roleCount)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, s_kOutsideDomain);
        }
        // Inside the domain, the only failure left is an ordinal that does not fit.
        const auto ordinal = ::isaacsim::usd::ovstage::getSegmentOrdinal(segment, point);
        if (!ordinal)
        {
            return makeError(interfaces::StatusCode::eOutOfRange, s_kOverflow);
        }
        return *ordinal;
    }

    /**
     * @brief Get the ordinal immediately before the given execution point's output.
     * @param[in] point Execution point to map.
     * @return Its predecessor ordinal, or the error returned by getOrdinal().
     */
    interfaces::Result<int64_t> getPredecessor(::isaacsim::usd::ovstage::RunTimePoint point) const
    {
        auto value = getOrdinal(point);
        if (!value)
        {
            return interfaces::Unexpected(value.getError());
        }
        return value.getValue() - 1;
    }

    /**
     * @brief Decode a storage ordinal using the segment that contains it.
     * @param[in] value Storage ordinal to decode.
     * @return The execution point, or eInvalidArgument if the ordinal precedes all ordinary output.
     */
    interfaces::Result<::isaacsim::usd::ovstage::RunTimePoint> getExecutionPoint(int64_t value) const
    {
        const auto point = ::isaacsim::usd::ovstage::getRunTimePoint(*m_segments, value);
        if (!point)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, s_kNotOutput);
        }
        return *point;
    }

    /**
     * @brief Decode the execution point immediately after a completion floor.
     * @param[in] floor Highest completed ordinal; at least the initialized-world ordinal.
     * @return The following execution point; eInvalidArgument before the initialized world; or eOutOfRange
     * if the floor is already the maximum signed 64-bit ordinal.
     */
    interfaces::Result<::isaacsim::usd::ovstage::RunTimePoint> getExecutionPointAfter(int64_t floor) const
    {
        if (floor < getInitialWorldOrdinal())
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, s_kNotOutput);
        }
        if (floor == std::numeric_limits<int64_t>::max())
        {
            return makeError(interfaces::StatusCode::eOutOfRange, s_kOverflow);
        }
        return getExecutionPoint(floor + 1);
    }

    /**
     * @brief Get the ordinal of the last position at a simulation timestamp.
     * @param[in] time Simulation time in nanoseconds.
     * @return The cycle's end ordinal; eInvalidArgument if time is negative; or eOutOfRange if the ordinal cannot fit
     * in signed 64 bits.
     */
    interfaces::Result<int64_t> getCycleEnd(interfaces::Timestamp time) const
    {
        if (time < 0)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, s_kOutsideDomain);
        }
        const auto end = ::isaacsim::usd::ovstage::getRunCycleEnd(*m_segments, time);
        if (!end)
        {
            return makeError(interfaces::StatusCode::eOutOfRange, s_kOverflow);
        }
        return *end;
    }

private:
    /** @brief One immutable time interval's storage ordering. */
    using Segment = ::isaacsim::usd::ovstage::RunTimeSegment;

    /** @brief Mapping snapshots retain their immutable segment tables. */
    explicit OrdinalMapping(std::shared_ptr<const std::vector<Segment>> segments) : m_segments(std::move(segments))
    {
    }

    /** @brief Message of a failure whose result does not fit a signed 64-bit ordinal. */
    static constexpr const char* s_kOverflow = "Ordinal mapping overflow";
    /** @brief Message of an invalid time or position. */
    static constexpr const char* s_kOutsideDomain = "Execution point is outside the mapping domain";
    /** @brief Message of a coordinate before ordinary participant output. */
    static constexpr const char* s_kNotOutput = "Ordinal does not denote participant output";
    /** @brief Immutable storage segments, shared by snapshots. */
    std::shared_ptr<const std::vector<Segment>> m_segments;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
