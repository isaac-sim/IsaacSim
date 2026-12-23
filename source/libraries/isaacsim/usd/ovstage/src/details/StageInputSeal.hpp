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

#include "WriteLedger.hpp"

#include <isaacsim/common/interfaces/Types.hpp>

#include <array>
#include <cstdint>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

/** @brief Version of the stage input record that readers accept; version 0 marks a record as invalid. */
inline constexpr int64_t g_kStageInputRecordVersion = 1;

/**
 * @brief The values of a stage input record as the stage stores them: {version, sealed, range, pose, structure}.
 * @param[in] record The record.
 * @param[in] version Version to store, g_kStageInputRecordVersion or 0 to invalidate the record.
 * @return The five values.
 */
inline std::array<int64_t, 5> encodeStageInputRecord(const StageInputRecord& record, int64_t version) noexcept
{
    return { version, record.sealed, record.rangeBreak, record.poseBreak, record.structureBreak };
}

/**
 * @brief Write a stage input record, then advance the floor over it, so that no reader sees a record of a seal that
 * did not happen.
 * @details A failed record write lets the seal go on, since the record possibly written holds the values of this seal,
 * unless @p rewrite says a record was already submitted at this ordinal: then the stage may hold an earlier record
 * there, which the seal must not expose, and the failure propagates before the floor advances. A failed floor advance
 * writes the record again with version 0, so a later seal of the ordinal by any writer exposes no valid record; if
 * that fails too, @p block stops publication on the stage. The advance's failure then propagates.
 * @param[in] record Record of the seal.
 * @param[in] rewrite Whether a record write was submitted at the seal's ordinal before.
 * @param[in] write Writes the given values at the seal's ordinal and waits for the write; throws
 *            common::interfaces::Status on failure.
 * @param[in] advance Advances the floor to the seal's ordinal; throws common::interfaces::Status on failure.
 * @param[in] block Blocks publication on the stage; must not throw.
 * @return Whether the record write completed without a failure.
 * @throws common::interfaces::Status The failure of a rewrite, or of the floor advance.
 */
template <typename Write, typename Advance, typename Block>
bool sealWithStageInputRecord(const StageInputRecord& record, bool rewrite, Write&& write, Advance&& advance, Block&& block)
{
    bool written = false;
    try
    {
        write(encodeStageInputRecord(record, g_kStageInputRecordVersion));
        written = true;
    }
    catch (const common::interfaces::Status&)
    {
        if (rewrite)
        {
            throw;
        }
    }
    try
    {
        advance();
    }
    catch (const common::interfaces::Status&)
    {
        try
        {
            write(encodeStageInputRecord(record, 0));
        }
        catch (const common::interfaces::Status&)
        {
            block();
        }
        throw;
    }
    return written;
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
