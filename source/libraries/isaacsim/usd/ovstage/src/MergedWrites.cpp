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

#include "isaacsim/usd/ovstage/MergedWrites.hpp"

#include "details/MergeRows.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

namespace interfaces = isaacsim::common::interfaces;

namespace
{

interfaces::Unexpected failure(std::string message, interfaces::StatusCode code = interfaces::StatusCode::eInternalError)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

interfaces::Unexpected prefixed(const std::string& prefix, interfaces::Status status)
{
    status.message = prefix + status.message;
    return interfaces::Unexpected(std::move(status));
}

} // namespace

interfaces::Result<void> writeMergedAttributes(WorldState& state,
                                               const std::vector<AttributeWrite>& writes,
                                               uint64_t ordinal,
                                               size_t maxMergedRowBytes)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.writeMergedAttributes");

    // The stage keeps one value per attribute at an ordinal, so a second write to the same prim would silently replace
    // the first, and the reported sample would depend on the order of the writes.
    std::set<std::pair<std::string, std::string>> written;
    for (const AttributeWrite& write : writes)
    {
        for (const std::string& path : write.paths)
        {
            if (!written.emplace(write.attribute, path).second)
            {
                return failure(write.attribute + ": " + path + " is written more than once in one batch",
                               interfaces::StatusCode::eInvalidArgument);
            }
        }
    }
    // Every value is merged into one write per attribute and row layout, and stored by one batch.
    std::vector<const AttributeWrite*> values;
    values.reserve(writes.size());
    for (const AttributeWrite& write : writes)
    {
        values.push_back(&write);
    }
    std::vector<AttributeWrite> batch;
    try
    {
        batch = details::mergeRows(values, maxMergedRowBytes);
    }
    catch (const std::exception& error)
    {
        return failure(std::string("merge attribute rows: ") + error.what());
    }
    if (auto stored = state.writeAttributes(batch, ordinal); !stored)
    {
        // A failure before storing began stored nothing; after it, the rows stay unsealed and the activation fails.
        return prefixed("merged attribute writes: ", stored.getError());
    }
    return {};
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
