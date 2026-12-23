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
 * @brief Batched attribute writes that merge rows of one layout across prims, for publishers of many small rows.
 */

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Export.h>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/**
 * @brief Default largest row, in bytes, that writeMergedAttributes() merges with the rows of other paths into one
 * write.
 *
 * @details Merging copies the rows into one buffer to save a native write per row. In a release build, merging rows of
 * up to 64 KiB was 1.3 to 13 times faster than separate writes for 8 to 1024 prims, and a few microseconds slower for
 * two; rows of a megabyte or more cost more to copy than the writes they save. Measure again when the native write path
 * changes.
 */
inline constexpr size_t g_kDefaultMaxMergedRowBytes = 64 * 1024;

/**
 * @brief Largest buffer, in bytes, that writeMergedAttributes() merges rows into; more rows of one layout take several
 * merged writes.
 *
 * @details In a release build, merged buffers of up to 8 MiB were still faster than separate writes, while buffers of
 * 32 MiB or more were up to 7 times slower. Measure again when the native write path changes.
 */
inline constexpr size_t g_kMaxMergedWriteBytes = 8 * 1024 * 1024;

/**
 * @brief Store attribute writes as one unit, merging rows of one attribute and layout across prims into one write.
 *
 * @details
 * The function checks every write before it stores any. If a check fails, the function stores nothing; a prim that two
 * writes name for the same attribute fails the check, because the later write would replace the earlier. The function
 * stores the writes as one batch. A write that fails after storing began leaves the stored values unsealed, and the
 * caller must fail the activation. A merged write holds rows of at most @p maxMergedRowBytes each and at most
 * g_kMaxMergedWriteBytes in all. Only a numeric host (CPU) write with one row per path is merged; any other write,
 * including one of device (CUDA) arrays, is stored on its own, so WorldState::writeAttributes() copies, broadcasts or
 * refuses it.
 *
 * @param[in] state World state to write through.
 * @param[in] writes Writes to store.
 * @param[in] ordinal Ordinal to store the writes at.
 * @param[in] maxMergedRowBytes Largest row, in bytes, that the function merges with rows of other paths into one
 *            write; see g_kDefaultMaxMergedRowBytes.
 *
 * @return Success, or the error of the first check or write that failed.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<void> writeMergedAttributes(
    WorldState& state,
    const std::vector<AttributeWrite>& writes,
    uint64_t ordinal,
    size_t maxMergedRowBytes = g_kDefaultMaxMergedRowBytes);

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
