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
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>

#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{

/**
 * @brief The payload of a filed engine write (usd::ovstage::details::RunCommand::payload): what physics applies before
 * its next step, through one write, or one batch.
 */
struct FiledWrite
{
    /** @brief The write, or the columns of a batch, with values the command owns. */
    std::vector<common::interfaces::AttributeWrite> columns;
    /** @brief Applied as one batch (PhysicsContext::writeBatch()), also with one column. */
    bool batch = false;
};

/**
 * @brief Whether an attribute is a one-step force, which the engine accumulates until its next integrating step: a
 * force at the center of mass (`forces`, `apply-forces`), a wrench (`wrenches`, `link-wrenches`) or a force at a
 * position (`apply-forces-and-torques-at-position`).
 */
inline bool isForce(std::string_view attribute)
{
    const auto colon = attribute.rfind(':');
    const auto operation = colon == std::string_view::npos ? attribute : attribute.substr(colon + 1);
    return operation == "forces" || operation == "apply-forces" || operation == "wrenches" ||
           operation == "link-wrenches" || operation == "apply-forces-and-torques-at-position";
}

/**
 * @brief Whether a write enables or disables a body's simulation (`disable-simulations` or its alias
 * `physics:rigidBodyEnabled`), which gates how the engine takes the writes after it: a keyless barrier.
 */
inline bool isBarrier(std::string_view attribute)
{
    const auto colon = attribute.rfind(':');
    return attribute == "physics:rigidBodyEnabled" ||
           (colon == std::string_view::npos ? attribute : attribute.substr(colon + 1)) == "disable-simulations";
}

/**
 * @brief Whether a write's values select the bodies an action applies to (`wake-up`, `put-to-sleep`) rather than set a
 * field, so a later write of the same form names other bodies and never supersedes it: a keyless command.
 */
inline bool selectsBodies(std::string_view attribute)
{
    const auto colon = attribute.rfind(':');
    const auto operation = colon == std::string_view::npos ? attribute : attribute.substr(colon + 1);
    return operation == "wake-up" || operation == "put-to-sleep";
}

/** @brief The dtype and shape of one numeric array, or empty for other values, which are never coalesced. */
inline std::string valueForm(const common::interfaces::Values& values)
{
    const auto* numbers = std::get_if<common::array::Array>(&values.getStorage());
    if (!numbers)
    {
        return {};
    }
    std::string form = numbers->dtype().toString();
    const auto& shape = numbers->shape();
    for (size_t axis = 0; axis < shape.ndim(); ++axis)
    {
        form += ',';
        form += std::to_string(shape[static_cast<int64_t>(axis)]);
    }
    return form;
}

/** @brief Whether two filed writes name equal path lists, column by column. */
inline bool samePaths(const FiledWrite& first, const FiledWrite& second)
{
    if (first.columns.size() != second.columns.size())
    {
        return false;
    }
    for (size_t index = 0; index < first.columns.size(); ++index)
    {
        const auto* one = common::interfaces::details::QueryAccess::pathList(first.columns[index].paths);
        const auto* other = common::interfaces::details::QueryAccess::pathList(second.columns[index].paths);
        if (!one || !other || (one != other && *one != *other))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief The coalescing key of one column: its name, a digest of its path list, dtype and shape; empty for a column
 * that is never coalesced: masked, without an explicit path list, or with non-numeric values.
 */
inline std::string columnKey(const common::interfaces::AttributeWrite& column)
{
    const auto* pathList = common::interfaces::details::QueryAccess::pathList(column.paths);
    if (!pathList || common::interfaces::details::isMaskedArticulationField(column.attribute))
    {
        return {};
    }
    size_t digest = pathList->size();
    for (const auto& path : *pathList)
    {
        digest = (digest * 1099511628211ULL) ^ std::hash<std::string>{}(path);
    }
    auto form = valueForm(column.values);
    if (form.empty())
    {
        return {};
    }
    char identity[2 * sizeof(size_t) + 1];
    std::snprintf(identity, sizeof(identity), "%zx", digest);
    std::string key(column.attribute);
    key += '\x1f';
    key += form;
    key += '\x1f';
    key += identity;
    return key;
}

/**
 * @brief Makes the journal command of a filed write: its name, its coalescing key, and whether it is a one-step force
 * or a barrier.
 * @details A batch is a force, or a barrier, if any column is, and coalesces only with an identical batch of no masked
 * and no barrier column.
 */
inline usd::ovstage::details::RunCommand makeRunCommand(std::shared_ptr<FiledWrite> write)
{
    usd::ovstage::details::RunCommand command;
    const auto& columns = write->columns;
    command.name = columns.front().attribute;
    if (!write->batch)
    {
        command.force = isForce(command.name);
        command.barrier = isBarrier(command.name);
        command.key = command.barrier || selectsBodies(command.name) ? std::string() : columnKey(columns.front());
    }
    else
    {
        std::string key = "batch";
        for (size_t index = 0; index < columns.size(); ++index)
        {
            command.force = command.force || isForce(columns[index].attribute);
            command.barrier = command.barrier || isBarrier(columns[index].attribute);
            const auto column = selectsBodies(columns[index].attribute) ? std::string() : columnKey(columns[index]);
            if (column.empty())
            {
                key.clear();
            }
            if (!key.empty())
            {
                key += '\x1e';
                key += column;
            }
        }
        command.key = command.barrier ? std::string() : std::move(key);
    }
    if (!command.key.empty())
    {
        // The key holds a digest of the path lists: the journal checks the lists themselves on a match.
        command.sameKey = [incoming = write.get()](const void* pending)
        { return samePaths(*static_cast<const FiledWrite*>(pending), *incoming); };
    }
    command.payload = std::move(write);
    return command;
}

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
