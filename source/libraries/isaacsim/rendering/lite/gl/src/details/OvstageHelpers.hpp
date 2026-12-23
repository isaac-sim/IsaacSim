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

#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#include <limits>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace details
{

// OVStage reads use scalar lanes and trailing component dimensions.
// Fold those dimensions into the element type used by lite.gl's byte columns.
// The leading dimension counts fixed rows or array elements, not components.
inline bool getPackedTensorLayout(const DLTensor& tensor, DLDataType& elementType, size_t& totalBytes)
{
    if (tensor.ndim < 1 || !tensor.shape || tensor.shape[0] < 0 || !tensor.dtype.bits || !tensor.dtype.lanes)
    {
        return false;
    }

    elementType = tensor.dtype;
    for (int32_t axis = 1; axis < tensor.ndim; ++axis)
    {
        const int64_t width = tensor.shape[axis];
        if (width <= 0 || width > std::numeric_limits<uint16_t>::max() / elementType.lanes)
        {
            return false;
        }
        elementType.lanes = static_cast<uint16_t>(elementType.lanes * width);
    }

    size_t stride = 1;
    for (int32_t axis = tensor.ndim; axis-- > 0;)
    {
        const size_t width = static_cast<size_t>(tensor.shape[axis]);
        if (tensor.strides && width > 1 &&
            (tensor.strides[axis] < 0 || static_cast<uint64_t>(tensor.strides[axis]) != stride))
        {
            return false;
        }
        if (width != 0 && stride > std::numeric_limits<size_t>::max() / width)
        {
            return false;
        }
        stride *= width;
    }

    const size_t elementBytes = (static_cast<size_t>(elementType.bits) * elementType.lanes + 7) / 8;
    const size_t count = static_cast<size_t>(tensor.shape[0]);
    if (count > std::numeric_limits<size_t>::max() / elementBytes)
    {
        return false;
    }
    totalBytes = count * elementBytes;
    return (totalBytes == 0 || tensor.data) && tensor.byte_offset <= std::numeric_limits<size_t>::max() - totalBytes;
}

inline bool waitAndRelease(ovstage_instance_t* stage, const ovstage_enqueue_result_t& operation)
{
    if (!stage || operation.status != OVSTAGE_OK || operation.op_index == OVSTAGE_INVALID_OP_ID)
    {
        return false;
    }
    ovstage_op_wait_result_t waitResult{};
    const ovstage_api_status_t waitStatus =
        ovstage_wait_op(stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, &waitResult);
    const ovstage_api_status_t releaseStatus = ovstage_release_op(stage, operation.op_index);
    return waitStatus == OVSTAGE_OK && waitResult.error_op_id_count == 0 && releaseStatus == OVSTAGE_OK;
}

// Copy the prim path handles of a dictionary-owned path list. Returns false when the list cannot be read.
inline bool getPrimPathHandles(path_dictionary_instance_t* dictionary,
                               ovx_primpath_list_t list,
                               std::vector<ovx_primpath_t>* handles)
{
    handles->clear();
    if (!dictionary || !dictionary->vtable || list == OVX_INVALID_PRIMPATH_LIST)
    {
        return false;
    }
    auto* vtable = dictionary->vtable;
    auto* context = dictionary->context;
    size_t pathCount = 0;
    if (vtable->get_num_paths_from_path_list(context, list, &pathCount).status != OVX_API_SUCCESS)
    {
        return false;
    }
    handles->resize(pathCount);
    size_t filled = 0;
    while (filled < pathCount)
    {
        size_t count = 0;
        if (vtable->get_paths_from_path_list(context, list, filled, pathCount - filled, handles->data() + filled, &count)
                    .status != OVX_API_SUCCESS ||
            count == 0)
        {
            handles->clear();
            return false;
        }
        filled += count;
    }
    return true;
}

// Resolve dictionary path handles to "/a/b/c" strings in one batch. Returns an empty vector on failure.
inline std::vector<std::string> resolvePrimPathHandles(path_dictionary_instance_t* dictionary,
                                                       const ovx_primpath_t* handles,
                                                       size_t pathCount)
{
    std::vector<std::string> result;
    if (!dictionary || !dictionary->vtable || pathCount == 0)
    {
        return result;
    }
    auto* vtable = dictionary->vtable;
    auto* context = dictionary->context;
    std::vector<ovx_token_t> tokenBuffer(pathCount * 8 + 8);
    std::vector<ovx_token_t*> pathTokens(pathCount, nullptr);
    std::vector<size_t> pathTokenCounts(pathCount, 0);
    size_t processed = 0;
    for (;;)
    {
        if (vtable
                ->get_tokens_from_paths(context, handles, pathCount, tokenBuffer.data(), tokenBuffer.size(),
                                        pathTokens.data(), pathTokenCounts.data(), &processed)
                .status != OVX_API_SUCCESS)
        {
            return {};
        }
        if (processed >= pathCount)
        {
            break;
        }
        tokenBuffer.resize(tokenBuffer.size() * 2);
    }

    result.reserve(pathCount);
    std::vector<ovx_string_t> components;
    for (size_t i = 0; i < pathCount; ++i)
    {
        components.resize(pathTokenCounts[i]);
        if (pathTokenCounts[i] != 0 &&
            vtable->get_strings_from_tokens(context, pathTokens[i], pathTokenCounts[i], components.data()).status !=
                OVX_API_SUCCESS)
        {
            return {};
        }
        std::string path;
        for (const ovx_string_t& component : components)
        {
            path.push_back('/');
            path.append(component.ptr, component.length);
        }
        result.push_back(std::move(path));
    }
    return result;
}

// Resolve a dictionary-owned path list through the public path-dictionary vtable.
inline std::vector<std::string> resolvePrimPaths(path_dictionary_instance_t* dictionary, ovx_primpath_list_t list)
{
    std::vector<ovx_primpath_t> handles;
    if (!getPrimPathHandles(dictionary, list, &handles))
    {
        return {};
    }
    return resolvePrimPathHandles(dictionary, handles.data(), handles.size());
}

// Enumerate the paths matched by a query using readable value groups. Query
// result handles and path-list handles intentionally belong to different ID spaces.
inline std::optional<std::vector<std::string>> resolveQueryPrimPaths(ovstage_instance_t* stage,
                                                                     ovstage_query_handle_t query,
                                                                     const ovx_token_t* attributes,
                                                                     size_t attributeCount,
                                                                     ovstage_ordinal_t ordinal)
{
    std::vector<std::string> result;
    std::unordered_set<std::string> seen;
    if (!stage || query == OVSTAGE_INVALID_QUERY_HANDLE || (attributeCount != 0 && !attributes))
    {
        return std::nullopt;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary)
    {
        return std::nullopt;
    }

    ovstage_ordinal_range_t range{};
    range.has_start_ordinal = false;
    range.end_ordinal = ordinal;

    const auto readAttribute = [&](ovx_token_t token) -> bool
    {
        if (token == OVX_INVALID_TOKEN)
        {
            return false;
        }
        isaacsim::common::ovstage::ReadLease read(stage);
        isaacsim::common::ovstage::OperationLease operation(
            stage, ovstage_read_attributes(stage, query, &token, 1, range, read.getHandleSlot()));
        if (operation.get().status != OVSTAGE_OK || read.get() == OVSTAGE_INVALID_READ_HANDLE)
        {
            return false;
        }

        bool succeeded = true;
        {
            // Declared after the read, so a throwing consumer releases the group before the read.
            isaacsim::common::ovstage::ReadGroupLease nativeGroup;
            while (succeeded)
            {
                const ovstage_api_status_t fetched = read.fetch(nativeGroup);
                if (fetched == OVSTAGE_ERROR_END_OF_ITERATION)
                {
                    break;
                }
                const auto column = fetched == OVSTAGE_OK ?
                                        isaacsim::common::ovstage::singleColumnView(nativeGroup.get()) :
                                        std::nullopt;
                if (!column)
                {
                    succeeded = false;
                    break;
                }
                const auto& group = *column;
                if (!group.is_delete && group.prims.count != 0 && group.prims.list != OVX_INVALID_PRIMPATH_LIST)
                {
                    std::vector<std::string> groupPaths = resolvePrimPaths(dictionary, group.prims.list);
                    for (size_t i = 0; i < group.prims.count; ++i)
                    {
                        const size_t pathIndex = group.prims.index_map ? static_cast<size_t>(group.prims.index_map[i]) :
                                                                         static_cast<size_t>(group.prims.offset) + i;
                        if (pathIndex >= groupPaths.size() || groupPaths[pathIndex].empty())
                        {
                            succeeded = false;
                            break;
                        }
                        if (seen.insert(groupPaths[pathIndex]).second)
                        {
                            result.push_back(std::move(groupPaths[pathIndex]));
                        }
                    }
                }
                if (nativeGroup.release() != OVSTAGE_OK)
                {
                    succeeded = false;
                }
            }
        }
        if (!waitAndRelease(stage, operation.release()))
        {
            succeeded = false;
        }
        if (!waitAndRelease(stage, read.release()))
        {
            succeeded = false;
        }
        return succeeded;
    };

    const ovx_string_t typeName{ "usd-prim-type", sizeof("usd-prim-type") - 1 };
    ovx_token_t typeToken = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dictionary, &typeName, 1, &typeToken).status != OVX_API_SUCCESS ||
        typeToken == OVX_INVALID_TOKEN || !readAttribute(typeToken))
    {
        return std::nullopt;
    }
    if (result.empty())
    {
        for (size_t i = 0; i < attributeCount; ++i)
        {
            if (attributes[i] != typeToken)
            {
                if (!readAttribute(attributes[i]))
                {
                    return std::nullopt;
                }
            }
        }
    }
    return result;
}

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
