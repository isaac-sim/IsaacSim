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
#include "NameTable.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <new>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

namespace interfaces = isaacsim::common::interfaces;

/** @brief Computed prim path attribute. */
inline constexpr std::string_view g_kPathAttribute = "usd-path";
/** @brief Computed parent path attribute, which OVStage derives on demand and records no changes of. */
inline constexpr std::string_view g_kParentAttribute = "usd-parent";
/** @brief Computed prim activity attribute. */
inline constexpr std::string_view g_kActiveAttribute = "usd-active";
/** @brief Prim type name attribute. */
inline constexpr std::string_view g_kPrimTypeAttribute = "usd-prim-type";
/**
 * @brief Prim type that population and definePrim() write for a prim defined without a type; reads give "".
 * @details The name is reserved: a type of this name reads as no type, and selecting by it matches typeless prims.
 */
inline constexpr std::string_view g_kUntypedSentinel = "__ovstage_population_untyped__";
/** @brief Applied API schemas attribute. */
inline constexpr std::string_view g_kSchemasAttribute = "usd-schemas";
/** @brief Ancestor type names attribute. */
inline constexpr std::string_view g_kAncestorTypesAttribute = "usd-ancestor-types";
/** @brief Computed prim type hierarchy attribute. */
inline constexpr std::string_view g_kPrimTypeHierarchyAttribute = "usd-prim-type-hierarchy";
/** @brief Computed schema hierarchy attribute. */
inline constexpr std::string_view g_kSchemasHierarchyAttribute = "usd-schemas-hierarchy";

/**
 * @brief Whether OVStage writes a stored column itself, deriving it at seals, so no writer's record covers its values.
 * @param[in] stored Stored attribute name (storedAttributeName()).
 */
inline bool isDerivedColumn(std::string_view stored) noexcept
{
    // World matrices follow local transforms (compute_hierarchy and floor advances), and world visibility follows
    // visibility at floor advances.
    return stored == "omni:fabric:worldMatrix" || stored == "_worldVisibility";
}

/**
 * @brief Get the name under which OVStage stores an attribute, which is the name its HAS filter matches.
 * @details OVStage stores the transform attributes "omni:xform" and "omni:resetXformStack" as
 * "omni:fabric:localMatrix" and "omni:fabric:resetXformStack". A read accepts either name, but a HAS filter on the
 * public name matches no prim.
 * @param[in] attribute Attribute name.
 * @return The stored name; any other attribute is stored under its own name.
 */
inline std::string_view storedAttributeName(std::string_view attribute) noexcept
{
    if (attribute == "omni:xform")
    {
        return "omni:fabric:localMatrix";
    }
    if (attribute == "omni:resetXformStack")
    {
        return "omni:fabric:resetXformStack";
    }
    return attribute;
}

/**
 * @brief Map a native status to a common status, keeping the native diagnostic.
 * @details A write-floor violation means an unsealed value for a read and a sealed ordinal for a write.
 * @param[in] code Native status.
 * @param[in] operation Description of the failed operation.
 * @param[in] read True if the operation was a read.
 * @return The common status.
 */
inline interfaces::Status nativeError(ovstage_api_status_t code, const char* operation, bool read = false)
{
    auto common = interfaces::StatusCode::eInternalError;
    switch (code)
    {
    case OVSTAGE_ERROR_WRITE_FLOOR_VIOLATION:
        common = read ? interfaces::StatusCode::eOutOfRange : interfaces::StatusCode::eWriteConflict;
        break;
    case OVSTAGE_ERROR_INVALID_ARGUMENT:
        common = interfaces::StatusCode::eInvalidArgument;
        break;
    case OVSTAGE_ERROR_NOT_FOUND:
        common = interfaces::StatusCode::eNotFound;
        break;
    case OVSTAGE_ERROR_NOT_SUPPORTED:
        common = interfaces::StatusCode::eNotSupported;
        break;
    case OVSTAGE_ERROR_OUT_OF_RANGE:
        common = interfaces::StatusCode::eOutOfRange;
        break;
    case OVSTAGE_ERROR_TIMEOUT:
        common = interfaces::StatusCode::eTimeout;
        break;
    default:
        break;
    }
    const auto text = ovstage_get_last_error();
    std::string message(operation);
    if (text.ptr && text.length)
    {
        message += ": " + std::string(text.ptr, text.length);
    }
    return { common, std::move(message), { { "ovstage.code", static_cast<int64_t>(code) } } };
}

/**
 * @brief Throw the common status of a failed native call.
 * @param[in] code Native status.
 * @param[in] operation Description of the operation.
 * @param[in] read True if the operation was a read.
 * @throws isaacsim::common::interfaces::Status The status that nativeError() maps @p code to, if @p code is not
 *         OVSTAGE_OK.
 */
inline void check(ovstage_api_status_t code, const char* operation, bool read = false)
{
    if (code != OVSTAGE_OK)
    {
        throw nativeError(code, operation, read);
    }
}

/**
 * @brief Wait for an enqueued native operation and throw the common status of its failure.
 * @param[in] instance Native stage instance.
 * @param[in] operation Enqueued operation.
 * @param[in] description Description of the operation.
 * @param[in] read True if the operation was a read.
 * @throws isaacsim::common::interfaces::Status The status that nativeError() maps a failed enqueue or wait to, or
 *         eInternalError if the operation itself failed.
 */
inline void complete(ovstage_instance_t* instance,
                     ovstage_enqueue_result_t operation,
                     const char* description,
                     bool read = false)
{
    check(operation.status, description, read);
    ovstage_op_wait_result_t result{};
    const auto status = ovstage_wait_op(instance, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, &result);
    // Each op is waited for on its own, so only this op's failure counts among the failed ids.
    const auto* end = result.error_op_ids + result.error_op_id_count;
    const bool failed = status == OVSTAGE_OK && std::find(result.error_op_ids, end, operation.op_index) != end;
    const auto native = ovstage_get_last_op_error(instance, operation.op_index);
    const std::string message = native.ptr ? std::string(native.ptr, native.length) : std::string();
    // Release before reporting, so a failed wait does not leak the op.
    ovstage_release_op(instance, operation.op_index);
    check(status, description, read);
    if (failed)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError,
                                  std::string(description) + " failed: " + message,
                                  {} };
    }
}

/**
 * @brief Reject a retained value newer than the requested read ordinal.
 * @details The runtime keeps only the latest value, so a newer value cannot stand in for the requested one.
 * @param[in] retained Ordinal of the retained value.
 * @param[in] requested Requested read ordinal.
 * @param[in] attribute Attribute being read.
 * @throws isaacsim::common::interfaces::Status With eOutOfRange if @p retained is greater than @p requested.
 */
inline void checkReadOrdinal(ovstage_ordinal_t retained, ovstage_ordinal_t requested, std::string_view attribute)
{
    if (retained > requested)
    {
        throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                  "No retained value at ordinal " + std::to_string(requested) + " for '" +
                                      std::string(attribute) + "'",
                                  { { "attribute", std::string(attribute) },
                                    { "requested_ordinal", static_cast<int64_t>(requested) },
                                    { "retained_ordinal", static_cast<int64_t>(retained) } } };
    }
}

/**
 * @brief Check whether values with a native semantic are numeric.
 * @param[in] semantic Native value semantic.
 * @return True for numeric semantics, false for text, token and path semantics.
 */
inline bool isNumeric(ovstage_attribute_semantic_t semantic)
{
    switch (semantic)
    {
    case OVSTAGE_SEMANTIC_NONE:
    case OVSTAGE_SEMANTIC_POINT:
    case OVSTAGE_SEMANTIC_VECTOR:
    case OVSTAGE_SEMANTIC_NORMAL:
    case OVSTAGE_SEMANTIC_COLOR:
    case OVSTAGE_SEMANTIC_QUATERNION:
    case OVSTAGE_SEMANTIC_MATRIX:
    case OVSTAGE_SEMANTIC_TEXTURE_COORDINATE:
    case OVSTAGE_SEMANTIC_TIME_CODE:
    case OVSTAGE_SEMANTIC_FRAME:
        return true;
    default:
        return false;
    }
}

/**
 * @brief Throw if a native dictionary call failed, releasing its error.
 * @param[in] dictionary Native path dictionary.
 * @param[in] result Result of the dictionary call.
 * @throws isaacsim::common::interfaces::Status With eInternalError if the call failed.
 */
inline void checkDictionary(path_dictionary_instance_t* dictionary, ovx_api_result_t result)
{
    if (result.status == OVX_API_SUCCESS)
    {
        return;
    }
    path_dictionary_release_error(dictionary, result.error);
    throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Cannot resolve world-state identity", {} };
}

/**
 * @brief Intern an attribute name as a native token.
 * @param[in] instance Native stage instance.
 * @param[in] attribute Attribute name.
 * @return The token.
 * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary rejects the name.
 */
inline ovx_token_t internToken(ovstage_instance_t* instance, std::string_view attribute)
{
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const ovx_string_t name{ attribute.data(), attribute.size() };
    ovx_token_t token = OVX_INVALID_TOKEN;
    checkDictionary(dictionary, path_dictionary_create_tokens_from_strings(dictionary, &name, 1, &token));
    return token;
}

/**
 * @brief Intern strings as native token or prim path identifiers, using the dictionary's validation.
 * @param[in] dictionary Native path dictionary.
 * @param[in] values Strings to intern.
 * @param[in] paths True to intern prim paths, false to intern tokens.
 * @return The identifiers, in input order.
 * @throws isaacsim::common::interfaces::Status With eInvalidArgument if the dictionary rejects a value.
 */
inline std::vector<uint64_t> internIdentifiers(path_dictionary_instance_t* dictionary,
                                               const std::vector<std::string>& values,
                                               bool paths)
{
    std::vector<uint64_t> identifiers(values.size());
    // An empty token is the native identifier zero, matching resolveToken().
    std::vector<ovx_string_t> views;
    std::vector<size_t> rows;
    views.reserve(values.size());
    rows.reserve(values.size());
    for (size_t row = 0; row < values.size(); ++row)
    {
        if (!paths && values[row].empty())
        {
            continue;
        }
        views.push_back({ values[row].data(), values[row].size() });
        rows.push_back(row);
    }
    if (views.empty())
    {
        return identifiers;
    }
    std::vector<uint64_t> interned(views.size());
    // Paths and tokens differ only in their identifier type.
    const auto intern = [&](auto create, auto identifier)
    {
        std::vector<decltype(identifier)> native(views.size());
        const auto status = create(dictionary, views.data(), views.size(), native.data());
        for (size_t index = 0; index < native.size(); ++index)
        {
            interned[index] = native[index].raw_id;
        }
        return status;
    };
    const auto result = paths ? intern(path_dictionary_create_paths_from_strings, ovx_primpath_t{}) :
                                intern(path_dictionary_create_tokens_from_strings, ovx_token_t{});
    if (result.status != OVX_API_SUCCESS)
    {
        std::string message = paths ? "OVStage rejected input path values" : "OVStage rejected input token values";
        if (result.error.ptr && result.error.length)
        {
            message += ": " + std::string(result.error.ptr, result.error.length);
        }
        path_dictionary_release_error(dictionary, result.error);
        throw interfaces::Status{ interfaces::StatusCode::eInvalidArgument, std::move(message), {} };
    }
    for (size_t index = 0; index < rows.size(); ++index)
    {
        identifiers[rows[index]] = interned[index];
    }
    return identifiers;
}

/**
 * @brief Resolve a native token to its string.
 * @param[in] dictionary Native path dictionary.
 * @param[in] token Token identifier.
 * @return The token string; empty for token zero.
 * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary cannot resolve @p token.
 */
inline std::string resolveToken(path_dictionary_instance_t* dictionary, ovx_token_t token)
{
    // Identifier zero is the native empty token.
    if (token.raw_id == 0)
    {
        return {};
    }
    ovx_string_t text{};
    checkDictionary(dictionary, path_dictionary_get_strings_from_tokens(dictionary, &token, 1, &text));
    return text.ptr ? std::string(text.ptr, text.length) : std::string();
}

/**
 * @brief Resolve a native prim path identifier to its path string.
 * @param[in] dictionary Native path dictionary.
 * @param[in] path Prim path identifier.
 * @return The prim path.
 * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary cannot resolve @p path.
 */
inline std::string resolvePath(path_dictionary_instance_t* dictionary, ovx_primpath_t path)
{
    std::vector<ovx_token_t> buffer(32);
    ovx_token_t* tokens = nullptr;
    size_t tokenCount = 0;
    size_t processed = 0;
    for (;;)
    {
        checkDictionary(
            dictionary, path_dictionary_get_tokens_from_paths(
                            dictionary, &path, 1, buffer.data(), buffer.size(), &tokens, &tokenCount, &processed));
        if (processed == 1)
        {
            break;
        }
        // Retry with a larger buffer, up to a depth no real prim path reaches.
        if (buffer.size() >= 65536)
        {
            throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Cannot resolve a world-state path", {} };
        }
        buffer.resize(buffer.size() * 2);
    }
    std::string result;
    for (size_t i = 0; i < tokenCount; ++i)
    {
        result += "/" + resolveToken(dictionary, tokens[i]);
    }
    return result.empty() ? "/" : result;
}

/**
 * @brief Resolve the prim path identifier of one row of a native prim group.
 * @details Rows are resolved through the dictionary rather than assuming native order matches the requested list.
 * @param[in] dictionary Native path dictionary.
 * @param[in] prims Native prim group.
 * @param[in] row Row within the group.
 * @return The prim path identifier.
 * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary cannot resolve the row.
 */
inline ovx_primpath_t primPathAt(path_dictionary_instance_t* dictionary, const ovstage_prim_group_t& prims, size_t row)
{
    const size_t index = isaacsim::common::ovstage::primListIndex(prims, row);
    ovx_primpath_t path = OVX_INVALID_PRIMPATH;
    size_t count = 0;
    checkDictionary(
        dictionary, path_dictionary_get_paths_from_path_list(dictionary, prims.list, index, 1, &path, &count));
    if (count != 1)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "World-state group has an invalid prim", {} };
    }
    return path;
}

/**
 * @brief Resolve the path string of one row of a native prim group.
 * @param[in] dictionary Native path dictionary.
 * @param[in] prims Native prim group.
 * @param[in] row Row within the group.
 * @return The prim path.
 * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary cannot resolve the row.
 */
inline std::string resolvePath(path_dictionary_instance_t* dictionary, const ovstage_prim_group_t& prims, size_t row)
{
    return resolvePath(dictionary, primPathAt(dictionary, prims, row));
}

/** @brief Lazily resolve logical prim rows while their native group remains acquired. */
class ReadGroupPaths
{
public:
    /**
     * @brief Borrow a prim layout and optionally cache its resolved paths.
     * @param[in] dictionary Dictionary that owns the prim layout.
     * @param[in] names Name table of the stage, which keeps the paths it has resolved.
     * @param[in] prims Borrowed logical prim layout.
     * @param[in] cache Whether multiple columns will reuse resolved rows.
     */
    ReadGroupPaths(path_dictionary_instance_t* dictionary, NameTable& names, const ovstage_prim_group_t& prims, bool cache)
        : m_dictionary(dictionary), m_names(names), m_prims(prims), m_paths(cache ? prims.count : 0)
    {
    }

    /**
     * @brief Resolve a logical row without resolving any unused rows.
     * @param[in] row Logical row in the borrowed layout.
     * @return Path valid until the next call or this object's destruction.
     * @throws interfaces::Status If the row or its dictionary identity is invalid.
     */
    const std::string& get(size_t row)
    {
        if (m_paths.empty())
        {
            m_path = _resolve(_checked(row));
            return m_path;
        }
        auto& path = m_paths[_checked(row)];
        if (path.empty())
        {
            path = _resolve(row);
        }
        return path;
    }

    /**
     * @brief Get a copy of the absolute path of a row, without keeping one when the paths are not cached.
     * @param[in] row Logical row of the group.
     * @return The path.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the row is out of range or its path cannot
     *         be resolved.
     */
    std::string copy(size_t row)
    {
        return m_paths.empty() ? _resolve(_checked(row)) : get(row);
    }

    /**
     * @brief The native id of a logical row's prim.
     * @param[in] row Logical row in the borrowed layout.
     * @return The id.
     * @throws interfaces::Status If the row or its dictionary identity is invalid.
     */
    ovx_primpath_t id(size_t row) const
    {
        return primPathAt(m_dictionary, m_prims, _checked(row));
    }

private:
    /**
     * @brief Check that a logical row is in the group.
     * @param[in] row Logical row in the borrowed layout.
     * @return @p row.
     * @throws interfaces::Status With eInternalError if @p row is past the group's prims.
     */
    size_t _checked(size_t row) const
    {
        if (row >= m_prims.count)
        {
            throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Invalid logical prim row", {} };
        }
        return row;
    }

    /**
     * @brief Resolve the path of a row _checked() accepted.
     * @param[in] row Logical row in the borrowed layout.
     * @return The absolute path.
     * @throws interfaces::Status If the row's prim or its dictionary identity is invalid.
     */
    std::string _resolve(size_t row) const
    {
        return m_names.path(m_dictionary, primPathAt(m_dictionary, m_prims, row));
    }

    path_dictionary_instance_t* m_dictionary;
    NameTable& m_names;
    ovstage_prim_group_t m_prims;
    std::vector<std::string> m_paths;
    std::string m_path;
};

using isaacsim::common::ovstage::rowPresent;

/**
 * @brief Build an invalid-argument status.
 * @param[in] message Description of the rejected input.
 * @return The status.
 */
inline interfaces::Status invalid(std::string message)
{
    return interfaces::Status{ interfaces::StatusCode::eInvalidArgument, std::move(message), {} };
}

/**
 * @brief Borrow the tensor of one row of a native read group, as a single element for fixed values.
 * @param[in] group Native read group.
 * @param[in] row Row within the group.
 * @return The row tensor, borrowed from the group.
 * @throws isaacsim::common::interfaces::Status With eInternalError if the group layout does not cover @p row.
 */
inline DLTensor valueRow(const isaacsim::common::ovstage::ReadColumnView& group, size_t row)
{
    if ((group.data.index_map || group.data.mask) && row >= group.data.count)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Read sparsity does not cover its group", {} };
    }
    const size_t index = group.data.index_map ? group.data.index_map[row] : row;
    const size_t tensorIndex = group.is_array ? index : 0;
    if (!group.data.tensors || tensorIndex >= group.data.tensor_count)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Read group has an invalid tensor", {} };
    }
    auto tensor = group.data.tensors[tensorIndex];
    if (group.is_array)
    {
        return tensor;
    }
    if (group.data.tensor_count != 1 || tensor.ndim < 1 || !tensor.shape || tensor.shape[0] < 0 ||
        index >= static_cast<size_t>(tensor.shape[0]) || !tensor.data || !tensor.dtype.lanes || !tensor.dtype.bits ||
        tensor.dtype.bits % 8)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Unexpected fixed read layout", {} };
    }
    int64_t contiguousStride = 1;
    for (int axis = 1; axis < tensor.ndim; ++axis)
    {
        if (tensor.shape[axis] <= 0 || contiguousStride > std::numeric_limits<int64_t>::max() / tensor.shape[axis])
        {
            throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Invalid value row shape", {} };
        }
        contiguousStride *= tensor.shape[axis];
    }
    const auto stride = tensor.strides ? tensor.strides[0] : contiguousStride;
    const auto bytes = static_cast<int64_t>(tensor.dtype.bits / 8) * tensor.dtype.lanes;
    const auto maximum = std::numeric_limits<ptrdiff_t>::max();
    if (tensor.byte_offset > static_cast<uint64_t>(maximum) ||
        (index && (stride > maximum / bytes / static_cast<int64_t>(index) ||
                   stride < -maximum / bytes / static_cast<int64_t>(index))))
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Value row offset overflow", {} };
    }
    const auto offset = static_cast<int64_t>(index) * stride * bytes;
    if (offset > 0 && static_cast<int64_t>(tensor.byte_offset) > maximum - offset)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Value row byte offset overflow", {} };
    }
    tensor.data = static_cast<std::byte*>(tensor.data) + static_cast<ptrdiff_t>(tensor.byte_offset) + offset;
    tensor.byte_offset = 0;
    tensor.ndim -= 1;
    tensor.shape = tensor.ndim ? tensor.shape + 1 : nullptr;
    tensor.strides = tensor.ndim && tensor.strides ? tensor.strides + 1 : nullptr;
    return tensor;
}

/**
 * @class NativePathQuery
 * @brief Owned native query over an ordered list of prim paths.
 */
class NativePathQuery
{
public:
    /**
     * @brief Create the query; paths that do not exist yet are retained.
     * @param[in] instance Native stage instance, which must outlive the query.
     * @param[in] paths Prim paths.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary rejects a path, or the status
     *         that nativeError() maps a failed query creation to.
     */
    NativePathQuery(ovstage_instance_t* instance, const std::vector<std::string>& paths)
        : NativePathQuery(instance, paths, std::nothrow)
    {
        if (m_list.get() == OVX_INVALID_PRIMPATH_LIST)
        {
            throw interfaces::Status{ interfaces::StatusCode::eInternalError,
                                      "Cannot resolve world-state identity" +
                                          (m_listError.empty() ? std::string() : ": " + m_listError),
                                      {} };
        }
        check(m_status, "Create world-state path query");
    }

    /**
     * @brief Create the query without reporting failures, for readers that treat what they cannot select as empty.
     * @param[in] instance Native stage instance, which must outlive the query.
     * @param[in] paths Prim paths.
     * @param[in] tag Selects this overload.
     * @details Check valid() before using handle().
     */
    NativePathQuery(ovstage_instance_t* instance, const std::vector<std::string>& paths, std::nothrow_t tag)
        : m_list(ovstage_get_path_dictionary(instance)), m_query(instance)
    {
        static_cast<void>(tag);
        auto* dictionary = ovstage_get_path_dictionary(instance);
        std::vector<ovx_string_t> strings;
        strings.reserve(paths.size());
        for (const auto& path : paths)
        {
            strings.push_back({ path.data(), path.size() });
        }
        const auto created = path_dictionary_create_path_list_from_strings(
            dictionary, strings.data(), strings.size(), m_list.getHandleSlot());
        if (created.status != OVX_API_SUCCESS)
        {
            if (created.error.ptr)
            {
                m_listError.assign(created.error.ptr, created.error.length);
            }
            path_dictionary_release_error(dictionary, created.error);
            *m_list.getHandleSlot() = OVX_INVALID_PRIMPATH_LIST;
            return;
        }
        m_status = ovstage_query_from_path_list(instance, m_list.get(), m_query.getHandleSlot());
        if (m_status != OVSTAGE_OK)
        {
            *m_query.getHandleSlot() = OVSTAGE_INVALID_QUERY_HANDLE;
        }
    }

    /**
     * @brief Create the query from the ids a stage's name table holds, parsing only paths it has not seen.
     * @param[in] instance Native stage instance, which must outlive the query.
     * @param[in] names Name table of the stage of @p instance.
     * @param[in] paths Prim paths.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary rejects a path, or the status
     *         that nativeError() maps a failed query creation to.
     */
    NativePathQuery(ovstage_instance_t* instance, NameTable& names, const std::vector<std::string>& paths)
        : NativePathQuery(instance, names.paths(ovstage_get_path_dictionary(instance), paths))
    {
    }

    /**
     * @brief Create the query from prim ids of the stage's dictionary.
     * @param[in] instance Native stage instance, which must outlive the query.
     * @param[in] ids Native prim ids.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary rejects an id, or the status
     *         that nativeError() maps a failed query creation to.
     */
    NativePathQuery(ovstage_instance_t* instance, std::vector<ovx_primpath_t> ids)
        : m_list(ovstage_get_path_dictionary(instance)), m_query(instance), m_ids(std::move(ids))
    {
        auto* dictionary = ovstage_get_path_dictionary(instance);
        const auto created =
            path_dictionary_create_path_list_from_paths(dictionary, m_ids.data(), m_ids.size(), m_list.getHandleSlot());
        if (created.status != OVX_API_SUCCESS)
        {
            *m_list.getHandleSlot() = OVX_INVALID_PRIMPATH_LIST;
        }
        checkDictionary(dictionary, created);
        m_status = ovstage_query_from_path_list(instance, m_list.get(), m_query.getHandleSlot());
        if (m_status != OVSTAGE_OK)
        {
            *m_query.getHandleSlot() = OVSTAGE_INVALID_QUERY_HANDLE;
        }
        check(m_status, "Create world-state path query");
    }

    /**
     * @brief Evaluate a supported conjunction against current native content.
     * @param[in] instance Native stage instance, which must outlive the query.
     * @param[in] query Conjunction of predicates to evaluate.
     * @throws isaacsim::common::interfaces::Status The structural validation failure of @p query, eNotSupported for an
     *         unsupported predicate, or the failure that complete() reports for the native query.
     */
    NativePathQuery(ovstage_instance_t* instance, const interfaces::Query& query)
        : m_list(ovstage_get_path_dictionary(instance)), m_query(instance)
    {
        using interfaces::details::QueryAccess;
        using interfaces::details::QueryOperation;
        auto valid = QueryAccess::validateStructure(query);
        if (!valid)
        {
            throw std::move(valid.getError());
        }
        const auto& predicates = QueryAccess::predicates(query);
        std::vector<ovstage_predicate_t> native;
        std::vector<std::vector<ovx_string_t>> operands(predicates.size());
        for (size_t index = 0; index < predicates.size(); ++index)
        {
            const auto& predicate = predicates[index];
            const auto& name = predicate.attribute;
            const bool supported = predicate.operation == QueryOperation::eHas ||
                                   (predicate.operation == QueryOperation::eIn &&
                                    (name == g_kPathAttribute || name == g_kPrimTypeAttribute)) ||
                                   (predicate.operation == QueryOperation::ePrefix && name == g_kPathAttribute) ||
                                   (predicate.operation == QueryOperation::eContains &&
                                    (name == g_kPrimTypeAttribute || name == g_kSchemasAttribute ||
                                     name == g_kPrimTypeHierarchyAttribute || name == g_kSchemasHierarchyAttribute));
            if (predicate.negated || !supported || name == g_kSchemasHierarchyAttribute)
            {
                throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                          "Unsupported predicate on '" + name + "'",
                                          {} };
            }
            // These computed columns need metadata evaluation rather than native scalar/array filters. Applied schemas
            // merge two native columns, so their reader evaluates membership too.
            const bool hierarchy = name == g_kPrimTypeHierarchyAttribute;
            if ((predicate.operation == QueryOperation::eContains &&
                 (name == g_kPrimTypeAttribute || name == g_kSchemasAttribute || hierarchy)) ||
                (predicate.operation == QueryOperation::eHas &&
                 (name == g_kActiveAttribute || name == g_kSchemasAttribute || hierarchy)))
            {
                continue;
            }
            ovstage_predicate_t lowered{};
            const auto stored = storedAttributeName(name);
            lowered.attribute.string = { stored.data(), stored.size() };
            switch (predicate.operation)
            {
            case QueryOperation::eHas:
                lowered.op = OVSTAGE_FILTER_OP_HAS;
                break;
            case QueryOperation::eIn:
                lowered.op = OVSTAGE_FILTER_OP_IN;
                break;
            case QueryOperation::ePrefix:
                lowered.op = OVSTAGE_FILTER_OP_PREFIX;
                break;
            case QueryOperation::eContains:
                lowered.op = OVSTAGE_FILTER_OP_CONTAINS;
                break;
            default:
                break;
            }
            if (const auto* values = std::get_if<std::vector<std::string>>(&predicate.operand))
            {
                for (const auto& value : *values)
                {
                    operands[index].push_back({ value.data(), value.size() });
                }
                lowered.values = operands[index].data();
                lowered.value_count = operands[index].size();
            }
            native.push_back(lowered);
        }
        const ovstage_filter_t filter{ native.data(), native.size() };
        complete(instance, ovstage_query(instance, &filter, nullptr, 0, m_query.getHandleSlot()),
                 "Select world-state prims");
    }

    NativePathQuery(const NativePathQuery&) = delete;
    NativePathQuery& operator=(const NativePathQuery&) = delete;

    /**
     * @brief Get the native query handle.
     * @return The handle.
     */
    ovstage_query_handle_t handle() const noexcept
    {
        return m_query.get();
    }

    /**
     * @brief Get the native ids of the prims the query lists, when it was created from ids or a name table.
     * @return The ids, in the order of the query's list; empty otherwise.
     */
    const std::vector<ovx_primpath_t>& ids() const noexcept
    {
        return m_ids;
    }

    /**
     * @brief Get the path list the query selects, which a read group that lists the same prims shares.
     * @return The list.
     */
    ovx_primpath_list_t list() const noexcept
    {
        return m_list.get();
    }

    /**
     * @brief Check whether the query was created.
     * @return False only after the non-reporting constructor failed.
     */
    bool valid() const noexcept
    {
        return m_query.get() != OVSTAGE_INVALID_QUERY_HANDLE;
    }

    /**
     * @brief Get the positions in the query's list of each prim it lists, built on first use.
     * @return The positions by prim, or null when the query knows no ids: it was not created from a name table, or
     *         lists no paths.
     */
    const std::unordered_map<ovx_primpath_t, std::vector<size_t>>* positions() const
    {
        if (m_ids.empty())
        {
            return nullptr;
        }
        std::call_once(m_positionsBuilt,
                       [this]
                       {
                           for (size_t position = 0; position < m_ids.size(); ++position)
                           {
                               m_positions[m_ids[position]].push_back(position);
                           }
                       });
        return &m_positions;
    }

private:
    // The query borrows the path list, so the list is declared first and released last, also when a constructor
    // throws.
    isaacsim::common::ovstage::PathListLease m_list;
    isaacsim::common::ovstage::QueryLease m_query;
    ovstage_api_status_t m_status = OVSTAGE_OK;
    std::string m_listError;
    // The prims of the list, in order, when the name table created it.
    std::vector<ovx_primpath_t> m_ids;
    mutable std::once_flag m_positionsBuilt;
    mutable std::unordered_map<ovx_primpath_t, std::vector<size_t>> m_positions;
};

/**
 * @class RetainedRead
 * @brief Native read whose groups stay retained while their rows are inspected or copied.
 * @details Destruction releases every retained group, in the order it was fetched, then the native read.
 */
class RetainedRead
{
public:
    /**
     * @brief Create an empty read; a native read call fills getHandleSlot().
     * @param[in] instance Native stage instance, which must outlive the read.
     */
    explicit RetainedRead(ovstage_instance_t* instance) : m_read(instance)
    {
    }

    /**
     * @brief Release every retained group in the order it was fetched, then the native read.
     */
    ~RetainedRead()
    {
        // The order std::deque destroys its elements in is unspecified (MSVC destroys them last to first), so the
        // groups are released explicitly; the read lease, a member, is released after this body.
        for (auto& group : m_groups)
        {
            group.reset();
        }
    }

    RetainedRead(const RetainedRead&) = delete;
    RetainedRead& operator=(const RetainedRead&) = delete;

    /**
     * @brief Fetch the next attribute column while retaining its native group.
     * @return The column, or nullptr after the last group has been consumed.
     * @throws isaacsim::common::interfaces::Status The status that nativeError() maps a failed fetch to, as a read.
     */
    const isaacsim::common::ovstage::ReadColumnView* next()
    {
        if (m_groups.empty() || m_columnIndex == m_groups.back()->column_count)
        {
            if (!nextGroup())
            {
                return nullptr;
            }
            m_columnIndex = 0;
        }
        const auto& group = m_groups.back().get();
        // native column: the retained-read adapter; callers choose
        m_columns.push_back(isaacsim::common::ovstage::readColumnView(group, group.columns[m_columnIndex++]));
        return &m_columns.back();
    }

    /**
     * @brief Fetch and retain the next native group with all its columns.
     * @details Any unconsumed columns of the previous group are skipped. Returned groups and their values
     * remain valid until this read is destroyed.
     * @return The group, or nullptr at the end of the read.
     * @throws interfaces::Status If the native fetch fails.
     */
    const ovstage_read_group_t* nextGroup()
    {
        // Allocate before fetching so an allocation failure cannot leak a native acquisition.
        m_groups.emplace_back();
        const auto status = m_read.fetch(m_groups.back());
        if (status != OVSTAGE_OK)
        {
            m_groups.pop_back();
            if (!m_groups.empty())
            {
                m_columnIndex = m_groups.back()->column_count;
            }
            if (status == OVSTAGE_ERROR_END_OF_ITERATION)
            {
                return nullptr;
            }
            check(status, "Fetch world-state read group", true);
        }
        m_columnIndex = m_groups.back()->column_count;
        return &m_groups.back().get();
    }

    /**
     * @brief Get the slot a native read call fills with its handle.
     * @return Address of the owned read handle.
     */
    ovstage_read_handle_t* getHandleSlot() noexcept
    {
        return m_read.getHandleSlot();
    }

private:
    // Declared before the groups so they are released before the read.
    isaacsim::common::ovstage::ReadLease m_read;
    // A deque keeps returned group addresses stable while later groups are fetched.
    std::deque<isaacsim::common::ovstage::ReadGroupLease> m_groups;
    std::deque<isaacsim::common::ovstage::ReadColumnView> m_columns;
    size_t m_columnIndex = 0;
};

/**
 * @struct ListedColumn
 * @brief Layout of a listed attribute's stored value.
 */
struct ListedColumn
{
    ovstage_attribute_semantic_t semantic; //!< Authored interpretation of the stored value.
    bool isArray; //!< True when the value is an array or byte string per prim.
};

/**
 * @brief List the attributes that one prim holds a value for, by name, with the layout of each value.
 * @details Names in the hidden `_` and `usd-` spaces, such as the derived `usd-path`, are left out unless
 * @p prefix is in that space. A removed name is left out.
 * @param[in] instance Native stage instance.
 * @param[in] query Native query that selects exactly one prim.
 * @param[in] prefix Prefix of the listed names, without a read selector.
 * @param[in] ordinal Read ordinal; OVSTAGE_ORDINAL_MAX reads the latest state.
 * @return The listed names, sorted by byte value, each with the layout of its value.
 * @throws isaacsim::common::interfaces::Status With eOutOfRange if a listed name changed after @p ordinal, as
 *         checkReadOrdinal() reports it, or the status of a failed native read.
 */
inline std::map<std::string, ListedColumn> listAttributeNames(ovstage_instance_t* instance,
                                                              ovstage_query_handle_t query,
                                                              std::string_view prefix,
                                                              ovstage_ordinal_t ordinal)
{
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const ovx_token_t selector = internToken(instance, std::string(prefix) + "*");
    ovstage_ordinal_range_t range{};
    range.end_ordinal = ordinal;
    const auto hidden = [prefix](std::string_view name)
    {
        for (const std::string_view space : { std::string_view("_"), std::string_view("usd-") })
        {
            if (name.substr(0, space.size()) == space && prefix.substr(0, space.size()) != space)
            {
                return true;
            }
        }
        return false;
    };
    std::map<std::string, ListedColumn> names;
    RetainedRead read(instance);
    complete(instance, ovstage_read_attributes(instance, query, &selector, 1, range, read.getHandleSlot()),
             "List world-state attributes", true);
    // native column: attribute listing
    while (const auto* group = read.nextGroup())
    {
        for (size_t column = 0; column < group->column_count; ++column)
        {
            const ovstage_read_column_t& entry = group->columns[column];
            std::string name = resolveToken(dictionary, entry.attribute);
            if (hidden(name))
            {
                continue;
            }
            // The runtime keeps only the latest value, so a name that changed after the ordinal, also by a removal,
            // may not have had that state at it.
            checkReadOrdinal(entry.ordinal, ordinal, name);
            if (!entry.is_delete)
            {
                names.emplace(std::move(name), ListedColumn{ entry.semantic, entry.is_array });
            }
        }
    }
    return names;
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
