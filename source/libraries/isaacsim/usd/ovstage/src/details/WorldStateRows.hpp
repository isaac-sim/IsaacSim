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

#include "WorldStateNative.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <ovstage/ovstage.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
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

/** @brief Size of the compact row-major copy of a native tensor. */
struct TensorBytes
{
    /** @brief Size of the compact copy in bytes. */
    size_t size = 0;
    /** @brief True when the tensor is already compact. */
    bool compact = true;
};

/**
 * @brief Check the type, rank, and device of a native tensor before its shape is read.
 * @param[in] tensor Native tensor.
 * @throws isaacsim::common::interfaces::Status On an invalid layout or an unsupported device.
 */
inline void checkTensor(const DLTensor& tensor)
{
    if (tensor.ndim < 0 || (tensor.ndim && !tensor.shape) || !tensor.dtype.lanes || !tensor.dtype.bits ||
        tensor.dtype.bits % 8)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Invalid native tensor layout", {} };
    }
    if (tensor.device.device_type != kDLCPU && tensor.device.device_type != kDLCUDA)
    {
        throw interfaces::Status{ interfaces::StatusCode::eNotSupported, "Unsupported native tensor device", {} };
    }
}

/**
 * @brief Describe the compact row-major copy of a native tensor.
 * @param[in] tensor Native tensor.
 * @return Its byte size and whether it is already compact.
 * @throws isaacsim::common::interfaces::Status On an invalid layout, an unsupported device, a negative dimension,
 * size or stride overflow, or missing storage.
 */
inline TensorBytes describeBytes(const DLTensor& tensor)
{
    checkTensor(tensor);
    const int64_t itemBytes = static_cast<int64_t>(tensor.dtype.bits / 8) * tensor.dtype.lanes;
    TensorBytes result;
    int64_t size = itemBytes;
    for (int32_t axis = tensor.ndim; axis-- > 0;)
    {
        const auto extent = tensor.shape[axis];
        if (extent < 0)
        {
            throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Negative native tensor dimension", {} };
        }
        if (extent && size > INT64_MAX / extent)
        {
            throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Native tensor size overflow", {} };
        }
        const auto stride = tensor.strides ? tensor.strides[axis] : size / itemBytes;
        if (stride > INT64_MAX / itemBytes || stride < INT64_MIN / itemBytes)
        {
            throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Native tensor stride overflow", {} };
        }
        // A unit axis never applies its stride.
        result.compact = result.compact && (extent <= 1 || stride == size / itemBytes);
        size *= extent;
    }
    if (size && !tensor.data)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "Missing native tensor storage", {} };
    }
    result.size = static_cast<size_t>(size);
    return result;
}

/**
 * @brief Copy a native tensor in compact row-major order, preserving its scalar type.
 * @param[in] tensor Native tensor.
 * @param[in] layout Its layout from describeBytes().
 * @param[out] destination Storage for layout.size bytes.
 * @throws std::exception From the array library's device copy, such as std::invalid_argument when a device tensor
 * has a negative stride on an axis longer than one, or a CUDA runtime error; host tensors follow negative strides.
 */
inline void copyTensorBytes(const DLTensor& tensor, const TensorBytes& layout, void* destination)
{
    if (!layout.size)
    {
        return;
    }
    const auto* base = static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset;
    if (layout.compact && tensor.device.device_type == kDLCPU)
    {
        std::memcpy(destination, base, layout.size);
        return;
    }
    const int64_t itemBytes = static_cast<int64_t>(tensor.dtype.bits / 8) * tensor.dtype.lanes;
    // Byte strides of the tensor axes, then one axis over the bytes of an element.
    std::vector<int64_t> shape(tensor.shape, tensor.shape + tensor.ndim);
    std::vector<int64_t> strides(shape.size());
    int64_t compactStride = 1;
    for (size_t axis = shape.size(); axis-- > 0;)
    {
        // A unit axis never applies its stride, so it takes the compact one, which device copies accept.
        strides[axis] = (tensor.strides && shape[axis] > 1 ? tensor.strides[axis] : compactStride) * itemBytes;
        compactStride *= shape[axis];
    }
    if (tensor.device.device_type == kDLCPU)
    {
        // Copy element by element, which also follows negative strides; device copies reject them.
        auto* output = static_cast<uint8_t*>(destination);
        std::vector<int64_t> index(shape.size(), 0);
        for (size_t copied = 0; copied < layout.size; copied += static_cast<size_t>(itemBytes))
        {
            int64_t offset = 0;
            for (size_t axis = 0; axis < index.size(); ++axis)
            {
                offset += index[axis] * strides[axis];
            }
            std::memcpy(output + copied, base + offset, static_cast<size_t>(itemBytes));
            for (size_t axis = index.size(); axis-- > 0;)
            {
                if (++index[axis] < shape[axis])
                {
                    break;
                }
                index[axis] = 0;
            }
        }
        return;
    }
    shape.push_back(itemBytes);
    strides.push_back(1);
    DLTensor bytes = tensor;
    bytes.dtype = { kDLUInt, 8, 1 };
    bytes.ndim = static_cast<int32_t>(shape.size());
    bytes.shape = shape.data();
    bytes.strides = strides.data();
    // Byte views allow exact half and native integer copies without widening through public numeric dtypes.
    const auto host = common::array::fromDLPackBorrowed(bytes).toDevice(common::array::Device::Cpu()).contiguous();
    std::memcpy(destination, host.data(), layout.size);
}

/**
 * @brief Copy borrowed numeric rows into one CPU array whose leading dimension indexes the rows.
 * @details Every row must share a dtype and shape. The caller keeps the source groups retained during the copy.
 * @param[in] rows Native rows in output order; a row may repeat.
 * @param[in] attribute Attribute being read, for diagnostics.
 * @return The copied values.
 * @throws isaacsim::common::interfaces::Status On an incompatible or invalid row.
 * @throws std::invalid_argument On a scalar type the array library cannot hold, such as bfloat16.
 * @throws std::exception As copyTensorBytes().
 */
common::array::Array copyNumericRows(const std::vector<DLTensor>& rows, std::string_view attribute);

/**
 * @brief Copy numeric native rows into one owned CPU array per row, each in its own element shape.
 * @details Rows of at most 64 KiB that share a dtype and element shape are copied once into one buffer, and each
 * row is a view of it; other rows are copied one by one. A scalar row is one element of shape [1].
 * @param[in] rows Native rows, resident on the CPU.
 * @param[in] attribute Attribute name, for diagnostics.
 * @return One array per row, in order.
 * @throws isaacsim::common::interfaces::Status On an unsupported dtype or layout.
 */
std::vector<common::array::Array> copyNumericRowArrays(const std::vector<DLTensor>& rows, std::string_view attribute);

/** @brief Lexically recognize absolute POSIX or Windows paths and URIs; empty paths return false. */
bool isAbsoluteAssetPath(std::string_view path);

/**
 * @brief Whether a stage read of a single prim (getPrimAttributeValues()) gives the values of a native column as
 * they are stored: numbers in an element type it holds, in host memory, laid out compactly with no byte offset, as its
 * copy assumes.
 * @param[in] group A column of a native read group.
 * @return Whether its values read as stored.
 */
bool readsAsStored(const isaacsim::common::ovstage::ReadColumnView& group);

/**
 * @brief One decoded text value: a string, or a list of strings for an array.
 */
using TextValue = std::variant<std::string, std::vector<std::string>>;

/**
 * @brief Check whether values with a native semantic are text, token, prim path, path expression, or asset values.
 * @param[in] semantic Native value semantic.
 * @return True for text semantics this adapter decodes.
 */
inline bool isText(ovstage_attribute_semantic_t semantic)
{
    return semantic == OVSTAGE_SEMANTIC_STRING || semantic == OVSTAGE_SEMANTIC_TOKEN_ID ||
           semantic == OVSTAGE_SEMANTIC_ASSET_PATH_ID || semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID ||
           semantic == OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING;
}

/**
 * @brief Check whether a presented column is text: a text semantic, or dictionary ids of a declared string.
 * @param[in] semantic Native value semantic.
 * @param[in] stringIds The read's flag for dictionary ids of `string` text.
 * @return True for text this adapter decodes.
 */
inline bool isText(ovstage_attribute_semantic_t semantic, bool stringIds)
{
    return stringIds || isText(semantic);
}

/**
 * @brief Find a string name that Isaac's schemas declare, from `data/declared_strings.txt`.
 * @details USD population stores these `string` and `string[]` values as dictionary ids with no semantic, as it
 * stores every string its own schemas do not know, so reads present them as text by name.
 * @param[in] name Attribute name, compared case-sensitively.
 * @return True for an array (`string[]`), false for a scalar, or no value for any other name.
 */
std::optional<bool> declaredString(std::string_view name);

/**
 * @class DeclaredNames
 * @brief Tell, by its native name token, whether a column holds a declared string name.
 * @details The token is resolved to its string, never interned, so a read adds no dictionary entries. Matches are
 * remembered; misses are not, as code that runs later may intern the same name.
 */
class DeclaredNames
{
public:
    /**
     * @brief Check names against the dictionary they were interned in.
     * @param[in] dictionary Native path dictionary of the read.
     */
    explicit DeclaredNames(path_dictionary_instance_t* dictionary) : m_dictionary(dictionary)
    {
    }

    /**
     * @brief Find the declared string a native name token names.
     * @param[in] attribute Native attribute name token.
     * @return True for an array, false for a scalar, or no value for a name that is not declared.
     */
    std::optional<bool> find(ovx_token_t attribute);

private:
    path_dictionary_instance_t* m_dictionary;
    std::vector<std::pair<uint64_t, bool>> m_matches;
};

/**
 * @brief A read column as it is presented, with the Isaac-owned flag for dictionary ids of `string` text.
 */
struct PresentedColumn
{
    /** @brief The native column, unchanged. */
    isaacsim::common::ovstage::ReadColumnView view;

    /** @brief True when the column's `uint64` values are dictionary ids of a declared string name. */
    bool stringIds = false;
};

/**
 * @brief Present a native read column: mark a `uint64` column with no semantic under a declared name, of the declared
 * rank, as string ids.
 * @details Only reads present columns; writes keep the physical storage. A column of the other rank stays ids.
 * @param[in] view Native column of an acquired group.
 * @param[in,out] names Declared-name check of the read's dictionary.
 * @return The column and its flag.
 */
PresentedColumn presentedView(const isaacsim::common::ovstage::ReadColumnView& view, DeclaredNames& names);

/**
 * @brief Decode one borrowed native text, token, prim path, or asset row into owned strings.
 * @details Token and path identifiers are resolved through the dictionary; assets return their authored path. Byte
 * strings are a scalar unless arrayValue is true, in which case they use the native NUL-separated array encoding.
 * @param[in] dictionary Native path dictionary.
 * @param[in] row Native row, resident on the CPU.
 * @param[in] semantic Native value semantic.
 * @param[in] arrayValue True for an array value.
 * @param[in] path Prim path of the row, for diagnostics.
 * @param[in] stringIds True when the row holds dictionary ids of a declared string, which decode as tokens do.
 * @return The decoded value.
 * @throws isaacsim::common::interfaces::Status On an unexpected layout, or with eInvalidArgument when @p stringIds is
 * set and a nonzero id names no string of the dictionary.
 */
TextValue decodeTextRow(path_dictionary_instance_t* dictionary,
                        const DLTensor& row,
                        ovstage_attribute_semantic_t semantic,
                        bool arrayValue,
                        const std::string& path,
                        bool stringIds = false);

/**
 * @class TextWriteRows
 * @brief Native copy-in descriptors for text, token, prim path, or asset rows.
 * @details String bytes and interned identifiers are owned by this object, which must stay alive until the native
 * write completes. Nonempty assets must be absolute paths or URIs; they are not resolved. Prim path and token
 * contents are validated by the native dictionary.
 */
class TextWriteRows
{
public:
    /**
     * @brief Prepare selected input rows for one native layout.
     * @param[in] dictionary Native path dictionary.
     * @param[in] input Text input: a list of strings for scalars or a list of string lists for arrays.
     * @param[in] indices Input rows to write, in path order.
     * @param[in] semantic Native value semantic.
     * @param[in] arrayValue True for an array value per prim.
     * @return The prepared rows, or eInvalidArgument for mismatched input or a rejected value.
     */
    static common::interfaces::Result<std::unique_ptr<TextWriteRows>> create(path_dictionary_instance_t* dictionary,
                                                                             const common::interfaces::Values& input,
                                                                             const std::vector<uint32_t>& indices,
                                                                             ovstage_attribute_semantic_t semantic,
                                                                             bool arrayValue);

    TextWriteRows(const TextWriteRows&) = delete;
    TextWriteRows& operator=(const TextWriteRows&) = delete;

    /**
     * @brief Borrow the native write descriptor, whose storage this object owns.
     * @return The descriptor.
     */
    ovstage_write_data_t data() const noexcept;

private:
    TextWriteRows(ovstage_attribute_semantic_t semantic, bool arrayValue)
        : m_semantic(semantic), m_arrayValue(arrayValue)
    {
    }

    ovstage_attribute_semantic_t m_semantic;
    bool m_arrayValue;
    std::vector<int64_t> m_shapes;
    std::vector<DLTensor> m_tensors;
    std::vector<std::vector<uint8_t>> m_bytes;
    std::vector<std::vector<uint64_t>> m_identifiers;
};

/**
 * @brief Existing native numeric layout of an attribute.
 */
struct NumericWriteLayout
{
    /**
     * @brief Components per element, such as 3 for a vector.
     */
    uint16_t lanes;

    /**
     * @brief True for an array value per prim, false for a fixed value.
     */
    bool array;

    /**
     * @brief Native value semantic.
     */
    ovstage_attribute_semantic_t semantic;
};

/**
 * @class NumericWriteRows
 * @brief Retained numeric input column and its native copy-in descriptor.
 * @details Keep the object alive until the native write completes. Existing attributes keep their fixed or array
 * kind, lanes and semantic. Without an existing layout, scalar rows create a fixed scalar and one-dimensional rows
 * create an array; higher-rank rows are rejected. Input dtypes are passed through unchanged.
 */
class NumericWriteRows
{
public:
    /**
     * @brief Validate the input against a layout and prepare the descriptor.
     * @param[in] input CPU, C-contiguous input with one row per path.
     * @param[in] rowCount Number of paths.
     * @param[in] existing Existing layout, or no value for a new attribute.
     * @return The prepared rows, or StatusCode::eInvalidArgument for a mismatched row count or shape.
     */
    static common::interfaces::Result<std::unique_ptr<NumericWriteRows>> create(
        common::array::Array input, size_t rowCount, std::optional<NumericWriteLayout> existing = std::nullopt);

    NumericWriteRows(const NumericWriteRows&) = delete;
    NumericWriteRows& operator=(const NumericWriteRows&) = delete;

    /**
     * @brief Select the input rows written by one native call, without copying values.
     * @param[in] indices Input row indices, in path order.
     * @return Success, or StatusCode::eInvalidArgument for an out-of-range index.
     */
    common::interfaces::Result<void> selectRows(std::vector<uint32_t> indices);

    /**
     * @brief Borrow the native write descriptor, whose storage this object owns.
     * @return The descriptor.
     */
    ovstage_write_data_t data() const noexcept;

private:
    NumericWriteRows(common::array::Array input, NumericWriteLayout layout);

    common::array::Array m_input;
    int64_t m_shape;
    DLTensor m_tensor;
    NumericWriteLayout m_layout;
    int64_t m_rowShape = 0;
    std::vector<uint32_t> m_indices;
    std::vector<DLTensor> m_rows;
};

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
