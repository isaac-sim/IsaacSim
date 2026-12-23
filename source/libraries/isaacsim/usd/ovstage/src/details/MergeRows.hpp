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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/MergedWrites.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

/**
 * @brief Merge writes of one attribute whose rows share an element type and row shape into one write of several rows.
 *
 * @details One write stores many rows for about the cost of one, so the frame attributes of every RenderVar, and a
 * field that several RenderVars publish with the same layout, take one write each. Rows of different shapes, such as
 * point clouds of different sizes, stay separate writes. A merged write holds at most g_kMaxMergedWriteBytes, so many
 * rows of one layout take several writes.
 *
 * @param[in] writes Numeric writes; each holds one array whose leading dimension indexes its paths.
 * @param[in] maxMergedRowBytes Largest row, in bytes, that is merged; a larger row keeps its own write, and 0 merges
 *            nothing.
 *
 * @return The merged writes, in the order of their first rows.
 */
inline std::vector<AttributeWrite> mergeRows(const std::vector<const AttributeWrite*>& writes, size_t maxMergedRowBytes)
{
    struct Group
    {
        std::vector<std::string> paths;
        std::string attribute;
        std::vector<const common::array::Array*> parts;
        int64_t rows = 0;
        size_t bytes = 0;
        const AttributeWrite* whole = nullptr; // a write that is not merged
    };
    std::vector<Group> groups;
    std::map<std::tuple<std::string, int, std::vector<int64_t>>, size_t> byLayout;
    for (const AttributeWrite* write : writes)
    {
        const auto* numbers = std::get_if<common::array::Array>(&write->values.getStorage());
        if (!numbers || write->values.getTypeName() || !numbers->device().isCpu())
        {
            // Text, declared types and device arrays keep their own write: merging copies rows on the host, which
            // cannot read device memory.
            groups.push_back({ {}, write->attribute, {}, 0, 0, write });
            continue;
        }
        std::vector<int64_t> row = numbers->shape().shape();
        const int64_t count = row.empty() ? 1 : row.front();
        if (!row.empty())
        {
            row.erase(row.begin());
        }
        // Merged rows are assigned to the merged paths in order, so a write whose row count differs from its path
        // count would shift values onto the prims of other writes. It keeps its own write, which broadcasts or rejects
        // it.
        if (count != static_cast<int64_t>(write->paths.size()))
        {
            groups.push_back({ {}, write->attribute, {}, 0, 0, write });
            continue;
        }
        // Merging copies the rows into one buffer, which costs more than a separate write once rows are large. A limit
        // of 0 merges nothing, not even empty rows.
        if (maxMergedRowBytes == 0 ||
            (count > 0 && numbers->size() / static_cast<size_t>(count) * numbers->dtype().size() > maxMergedRowBytes))
        {
            groups.push_back({ {}, write->attribute, {}, 0, 0, write });
            continue;
        }
        const auto key = std::make_tuple(write->attribute, static_cast<int>(numbers->dtype().kind()), row);
        // A merged buffer of tens of megabytes costs more to allocate and fill than the writes it saves, so a write
        // that would take its group past the limit starts the next group of that layout.
        const size_t bytes = numbers->size() * numbers->dtype().size();
        auto found = byLayout.find(key);
        if (found == byLayout.end() || groups[found->second].bytes + bytes > g_kMaxMergedWriteBytes)
        {
            found = byLayout.insert_or_assign(key, groups.size()).first;
            groups.push_back({ {}, write->attribute, {}, 0, 0, nullptr });
        }
        Group& group = groups[found->second];
        group.paths.insert(group.paths.end(), write->paths.begin(), write->paths.end());
        group.parts.push_back(numbers);
        group.rows += count;
        group.bytes += bytes;
    }
    std::vector<AttributeWrite> merged;
    merged.reserve(groups.size());
    for (const Group& group : groups)
    {
        if (group.whole)
        {
            merged.push_back({ group.whole->paths, group.whole->attribute, group.whole->values });
            continue;
        }
        if (group.parts.size() == 1)
        {
            merged.push_back({ group.paths, group.attribute, common::interfaces::Values(*group.parts.front()) });
            continue;
        }
        std::vector<int64_t> shape = group.parts.front()->shape().shape();
        if (shape.empty())
        {
            shape.push_back(1);
        }
        shape.front() = group.rows;
        const common::array::Dtype dtype = group.parts.front()->dtype();
        size_t bytes = 0;
        for (const common::array::Array* part : group.parts)
        {
            bytes += part->size() * dtype.size();
        }
        std::shared_ptr<std::byte[]> buffer(new std::byte[std::max<size_t>(bytes, 1)]);
        size_t offset = 0;
        for (const common::array::Array* part : group.parts)
        {
            const common::array::Array contiguous = part->isContiguous() ? *part : part->copy();
            const size_t size = contiguous.size() * dtype.size();
            if (size)
            {
                std::memcpy(buffer.get() + offset, contiguous.data(), size);
            }
            offset += size;
        }
        merged.push_back({ group.paths, group.attribute,
                           common::interfaces::Values(common::array::Array::fromBuffer(
                               std::move(buffer), std::max<size_t>(bytes, 1), common::array::Shape(shape), dtype)) });
    }
    return merged;
}


} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
