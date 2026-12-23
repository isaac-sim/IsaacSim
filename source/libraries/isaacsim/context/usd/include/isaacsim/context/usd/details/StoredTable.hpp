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

#include <isaacsim/context/usd/Export.h>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
/// @cond INTERNAL
namespace usd
{
namespace ovstage
{
struct CurrentTable;
} // namespace ovstage
} // namespace usd
/// @endcond

namespace context
{
namespace usd
{

class UsdContext;

namespace details
{

/// @cond INTERNAL
/**
 * @brief Reads the current numeric values of several attributes of explicit prims of an OVStage context in one native
 * read, row for row as the context reads each prim alone, or declines.
 * @details Holds the context's stage access shared, as UsdContext::read() does, so close() waits for it, and reads
 * through the context's own World State (isaacsim::usd::ovstage::WorldState::readCurrentColumns(), whose rows, type
 * names, prims' structure and declines the result has). It also declines, without reading, unless the context has a
 * stage, its backend is Backend::eOvStage and its stage is @p stageId, and declines on any failure, including one to
 * create the World State. The caller includes `isaacsim/usd/ovstage/WorldState.hpp` to use the result. On OVStage, a
 * read that selects prims storing the attribute together with prims that show an unauthored schema fallback of another
 * type can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read such
 * prims separately.
 *
 * @param[in] stage The context.
 * @param[in] stageId Stage the caller expects the context to hold.
 * @param[in] paths Absolute prim paths.
 * @param[in] attributes Attribute names.
 * @param[in] structure Whether to read the prims' structure when a column has a prim without a value.
 *
 * @return One column per attribute, in order, with the prims' structure when it was read, or no value.
 */
ISAACSIM_CONTEXT_USD_API std::optional<isaacsim::usd::ovstage::CurrentTable> readStoredTable(
    const UsdContext& stage,
    int64_t stageId,
    const std::vector<std::string>& paths,
    const std::vector<std::string>& attributes,
    bool structure);
/// @endcond

} // namespace details
} // namespace usd
} // namespace context
} // namespace isaacsim
