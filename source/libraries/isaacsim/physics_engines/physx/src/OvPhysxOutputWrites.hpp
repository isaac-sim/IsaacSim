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

#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace details
{

/**
 * @brief Report whether every path id in @p paths is also in @p previous.
 * @param[in] paths Path ids, in any order, without repeats.
 * @param[in] previous Path ids, in any order, without repeats.
 * @return True when @p paths is a subset of @p previous.
 */
inline bool pathsWithin(const std::vector<uint64_t>& paths, const std::vector<uint64_t>& previous)
{
    if (paths == previous)
    {
        return true;
    }
    std::vector<uint64_t> sortedPaths = paths;
    std::vector<uint64_t> sortedPrevious = previous;
    std::sort(sortedPaths.begin(), sortedPaths.end());
    std::sort(sortedPrevious.begin(), sortedPrevious.end());
    return std::includes(sortedPrevious.begin(), sortedPrevious.end(), sortedPaths.begin(), sortedPaths.end());
}

/**
 * @brief Classify what one transform publication wrote to the stage.
 * @param[in] written Bodies whose rows the publication wrote, or no value when it could not name them.
 * @param[in] previous Bodies the last publication that wrote any row wrote, or no value when there was none since the
 * stage was attached or that publication could not name them.
 * @param[in] continued True when the publication continued the transform journal of the publication before it.
 * @param[in] resetsGrew True when the publication wrote the stack reset of a body for the first time.
 * @pre @p continued implies !@p resetsGrew: a publication that wrote stack resets wrote more than its journal. A call
 * that breaks it is classified as if @p continued were false.
 * @return eNone when no row was written; eContinuedTransformJournal when the journal continued; eStructure when the
 * bodies are unknown, nothing was written before, a stack reset was written for the first time, or a body is not in
 * @p previous; otherwise eExistingValues.
 */
inline common::ovstage::NativeOutputWrites classifyPublication(const std::optional<std::vector<uint64_t>>& written,
                                                               const std::optional<std::vector<uint64_t>>& previous,
                                                               bool continued,
                                                               bool resetsGrew)
{
    using common::ovstage::NativeOutputWrites;
    if (written && written->empty())
    {
        return NativeOutputWrites::eNone;
    }
    if (continued && !resetsGrew)
    {
        return NativeOutputWrites::eContinuedTransformJournal;
    }
    // A body whose stack reset or pose the stage did not hold may receive its first value of the attribute.
    if (!written || !previous || resetsGrew || !pathsWithin(*written, *previous))
    {
        return NativeOutputWrites::eStructure;
    }
    return NativeOutputWrites::eExistingValues;
}

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
