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

#include "WorldStateRows.hpp"

#include "UsdHelpers.hpp"
#include "WorldStateNative.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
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

namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;

namespace
{

interfaces::Status internal(const char* message)
{
    return interfaces::Status{ interfaces::StatusCode::eInternalError, message, {} };
}

} // namespace

array::Array copyNumericRows(const std::vector<DLTensor>& rows, std::string_view attribute)
{
    // Rows join one array when their scalar type and element shape match, counting lanes as a trailing axis.
    const auto rank = [](const DLTensor& row) { return row.ndim + (row.dtype.lanes > 1 ? 1 : 0); };
    const auto extent = [](const DLTensor& row, int32_t axis)
    { return axis < row.ndim ? row.shape[axis] : static_cast<int64_t>(row.dtype.lanes); };
    std::vector<TensorBytes> layouts;
    layouts.reserve(rows.size());
    std::vector<int64_t> elementShape;
    for (const auto& row : rows)
    {
        layouts.push_back(describeBytes(row));
        if (layouts.size() == 1)
        {
            for (int32_t axis = 0; axis < rank(row); ++axis)
            {
                elementShape.push_back(extent(row, axis));
            }
            continue;
        }
        bool sameShape = rank(row) == static_cast<int32_t>(elementShape.size());
        for (int32_t axis = 0; sameShape && axis < rank(row); ++axis)
        {
            sameShape = extent(row, axis) == elementShape[axis];
        }
        if (!sameShape || row.dtype.code != rows.front().dtype.code || row.dtype.bits != rows.front().dtype.bits)
        {
            // The detail tells this refusal apart from others, so a caller can read the rows one array per prim.
            throw interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                      "Read spans incompatible dtypes or row shapes for '" + std::string(attribute) + "'",
                                      { { "attribute", std::string(attribute) },
                                        { std::string(interfaces::details::g_kIncompatibleRowsDetail), true } } };
        }
    }
    // Resolve the element type through an empty CPU tensor; no native storage is borrowed.
    int64_t emptySize = 0;
    DLTensor empty{};
    empty.device = { kDLCPU, 0 };
    empty.ndim = 1;
    empty.shape = &emptySize;
    empty.dtype = { rows.front().dtype.code, rows.front().dtype.bits, 1 };
    const auto dtype = array::fromDLPackBorrowed(empty).dtype();
    std::vector<int64_t> shape{ static_cast<int64_t>(rows.size()) };
    shape.insert(shape.end(), elementShape.begin(), elementShape.end());
    auto output = array::empty(array::Shape(shape), dtype, array::Device::Cpu());
    auto* destination = static_cast<std::byte*>(output.data());
    for (size_t row = 0; row < rows.size(); ++row)
    {
        copyTensorBytes(rows[row], layouts[row], destination);
        destination += layouts[row].size;
    }
    return output;
}

std::vector<array::Array> copyNumericRowArrays(const std::vector<DLTensor>& rows, std::string_view attribute)
{
    const auto rank = [](const DLTensor& row) { return row.ndim + (row.dtype.lanes > 1 ? 1 : 0); };
    const auto extent = [](const DLTensor& row, int32_t axis)
    { return axis < row.ndim ? row.shape[axis] : static_cast<int64_t>(row.dtype.lanes); };
    const auto sameLayout = [&](const DLTensor& a, const DLTensor& b)
    {
        if (a.dtype.code != b.dtype.code || a.dtype.bits != b.dtype.bits || rank(a) != rank(b))
        {
            return false;
        }
        for (int32_t axis = 0; axis < rank(a); ++axis)
        {
            if (extent(a, axis) != extent(b, axis))
            {
                return false;
            }
        }
        return true;
    };
    // A row alone keeps its own shape: drop the leading axis of one that the joined copy adds.
    const auto asRow = [](array::Array row) { return row.ndim() == 0 ? row.reshape(array::Shape({ 1 })) : row; };
    std::vector<array::Array> arrays;
    arrays.reserve(rows.size());
    const bool uniform =
        std::all_of(rows.begin(), rows.end(), [&](const DLTensor& row) { return sameLayout(row, rows.front()); });
    // Rows of one layout share a copy, viewed per row. A row larger than kMaxSharedRowBytes keeps a copy of its own, so
    // holding it does not hold other rows. A shared copy holds at most kMaxSharedCopyBytes: one allocation of tens of
    // megabytes costs more than a copy per row, so more rows share several copies.
    constexpr size_t kMaxSharedRowBytes = 64 * 1024;
    constexpr size_t kMaxSharedCopyBytes = 8 * 1024 * 1024;
    const size_t rowBytes = rows.empty() ? 0 : describeBytes(rows.front()).size;
    if (uniform && rowBytes <= kMaxSharedRowBytes)
    {
        const size_t perCopy = std::max<size_t>(1, kMaxSharedCopyBytes / std::max<size_t>(rowBytes, 1));
        for (size_t first = 0; first < rows.size(); first += perCopy)
        {
            const size_t last = std::min(rows.size(), first + perCopy);
            const std::vector<DLTensor> part(
                rows.begin() + static_cast<std::ptrdiff_t>(first), rows.begin() + static_cast<std::ptrdiff_t>(last));
            auto joined = copyNumericRows(part, attribute);
            for (size_t row = 0; row < part.size(); ++row)
            {
                arrays.push_back(asRow(joined.at(static_cast<int64_t>(row))));
            }
        }
        return arrays;
    }
    for (const auto& row : rows)
    {
        arrays.push_back(asRow(copyNumericRows({ row }, attribute).at(0)));
    }
    return arrays;
}

namespace
{

std::vector<std::string> splitStrings(const char* bytes, size_t size)
{
    // Follow the native NUL-separated array encoding; an embedded NUL in an element is also a separator.
    std::vector<std::string> values;
    size_t start = 0;
    while (start < size)
    {
        size_t end = start;
        while (end < size && bytes[end] != '\0')
        {
            ++end;
        }
        values.emplace_back(bytes + start, end - start);
        start = end < size ? end + 1 : size;
    }
    return values;
}

std::vector<uint8_t> encodeStringArray(const std::vector<std::string>& values)
{
    std::vector<uint8_t> bytes;
    for (const auto& value : values)
    {
        // Elements are NUL-separated natively, so an embedded NUL would split one element into two.
        if (value.find('\0') != std::string::npos)
        {
            throw interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                      "String array elements must not contain NUL characters",
                                      {} };
        }
        bytes.insert(bytes.end(), value.begin(), value.end());
        bytes.push_back(0);
    }
    return bytes;
}

bool isAsciiLetter(char value)
{
    return (value >= 'a' && value <= 'z') || (value >= 'A' && value <= 'Z');
}

/** @brief Intern assets into native (authored, resolved) token pairs; an empty asset clears the value. */
std::vector<uint64_t> encodeAssetPaths(path_dictionary_instance_t* dictionary, const std::vector<std::string>& paths)
{
    std::vector<uint64_t> pairs;
    pairs.reserve(paths.size() * 2);
    for (const auto& path : paths)
    {
        if (!path.empty() && !isAbsoluteAssetPath(path))
        {
            throw interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                      "Asset values must be absolute paths or URIs: '" + path + "'",
                                      {} };
        }
        const uint64_t token = path.empty() ? 0 : internIdentifiers(dictionary, { path }, false).front();
        pairs.push_back(token);
        pairs.push_back(token);
    }
    return pairs;
}

} // namespace

/** @brief Lexically recognize absolute POSIX or Windows paths and URIs, without resolving them. */
bool isAbsoluteAssetPath(std::string_view path)
{
    if (path.empty() || path.find('\0') != std::string_view::npos)
    {
        return false;
    }
    if (path.front() == '/')
    {
        return true;
    }
    if (path.size() > 2 && path[0] == '\\' && path[1] == '\\')
    {
        return true;
    }
    if (path.size() >= 2 && isAsciiLetter(path[0]) && path[1] == ':')
    {
        return path.size() > 2 && (path[2] == '/' || path[2] == '\\');
    }
    if (!isAsciiLetter(path.front()))
    {
        return false;
    }
    for (size_t index = 1; index < path.size(); ++index)
    {
        const auto value = path[index];
        if (value == ':')
        {
            return true;
        }
        if (!isAsciiLetter(value) && !(value >= '0' && value <= '9') && value != '+' && value != '-' && value != '.')
        {
            return false;
        }
    }
    return false;
}

namespace
{

/** @brief One string name a schema declares, and whether it is an array. */
struct DeclaredStringEntry
{
    std::string_view name;
    bool array;
};

/** @brief The names in `data/declared_strings.txt`, sorted by name. */
constexpr DeclaredStringEntry g_kDeclaredStrings[] = {
#include "DeclaredStrings.inc"
};

} // namespace

std::optional<bool> declaredString(std::string_view name)
{
    const auto end = std::end(g_kDeclaredStrings);
    const auto found =
        std::lower_bound(std::begin(g_kDeclaredStrings), end, name,
                         [](const DeclaredStringEntry& entry, std::string_view key) { return entry.name < key; });
    return found != end && found->name == name ? std::optional<bool>(found->array) : std::nullopt;
}

std::optional<bool> DeclaredNames::find(ovx_token_t attribute)
{
    const auto match = std::find_if(
        m_matches.begin(), m_matches.end(), [&](const auto& entry) { return entry.first == attribute.raw_id; });
    if (match != m_matches.end())
    {
        return match->second;
    }
    ovx_string_t text{};
    const auto result = path_dictionary_get_strings_from_tokens(m_dictionary, &attribute, 1, &text);
    if (result.status != OVX_API_SUCCESS)
    {
        path_dictionary_release_error(m_dictionary, result.error);
        return std::nullopt;
    }
    const auto array = text.ptr ? declaredString(std::string_view(text.ptr, text.length)) : std::nullopt;
    if (array)
    {
        m_matches.emplace_back(attribute.raw_id, *array);
    }
    return array;
}

PresentedColumn presentedView(const isaacsim::common::ovstage::ReadColumnView& view, DeclaredNames& names)
{
    if (view.is_delete || view.semantic != OVSTAGE_SEMANTIC_NONE || !view.data.tensors || view.data.tensor_count == 0 ||
        view.data.tensors[0].ndim < 1 || !view.data.tensors[0].shape || view.data.tensors[0].dtype.lanes == 0)
    {
        return { view, false };
    }
    // One id per element, as a stage read types the column: a trailing axis of several numbers is a vector.
    const auto element = getElementDataType(view.data.tensors[0]);
    const bool ids = element.code == kDLUInt && element.bits == 64 && element.lanes == 1;
    return { view, ids && names.find(view.attribute) == view.is_array };
}

TextValue decodeTextRow(path_dictionary_instance_t* dictionary,
                        const DLTensor& input,
                        ovstage_attribute_semantic_t semantic,
                        bool arrayValue,
                        const std::string& path,
                        bool stringIds)
{
    DLTensor row = input;
    const bool asset = semantic == OVSTAGE_SEMANTIC_ASSET_PATH_ID;
    // OVStage represents each asset token pair as a trailing scalar dimension.
    if (asset && row.dtype.lanes == 1 && row.ndim >= 1 && row.shape && row.shape[row.ndim - 1] == 2)
    {
        if (row.strides && (row.strides[row.ndim - 1] != 1 || (row.ndim == 2 && row.strides[0] != 2)))
        {
            throw internal("Unexpected strided asset token pairs");
        }
        row.dtype.lanes = 2;
        --row.ndim;
        row.strides = nullptr;
    }
    const bool pathId = semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID;
    // Tokens and path expressions are interned token ids.
    const bool identifier = stringIds || semantic == OVSTAGE_SEMANTIC_TOKEN_ID ||
                            semantic == OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING || pathId || asset;
    if (row.device.device_type != kDLCPU)
    {
        throw interfaces::Status{ interfaces::StatusCode::eNotSupported, "Device-resident text is not supported", {} };
    }
    if (row.dtype.code != kDLUInt || row.dtype.bits != (identifier ? 64 : 8) || row.dtype.lanes != (asset ? 2 : 1) ||
        row.ndim > 1 || (row.ndim == 1 && (!row.shape || row.shape[0] < 0)) ||
        (row.strides && row.ndim == 1 && row.strides[0] != 1))
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError,
                                  "Unexpected native text layout at '" + path + "'",
                                  {} };
    }
    const size_t count = row.ndim ? static_cast<size_t>(row.shape[0]) : 1;
    const auto* base = static_cast<const char*>(row.data) + row.byte_offset;
    if (!identifier)
    {
        if (arrayValue)
        {
            return splitStrings(base, count);
        }
        return std::string(base, count);
    }
    std::vector<std::string> strings;
    strings.reserve(count);
    const size_t lanes = asset ? 2 : 1;
    for (size_t index = 0; index < count; ++index)
    {
        uint64_t value = 0;
        std::memcpy(&value, base + index * lanes * sizeof(value), sizeof(value));
        if (asset && value == 0)
        {
            strings.emplace_back();
        }
        else if (stringIds && value != 0)
        {
            // A declared string's value is an id of its text; a value that names nothing is not one.
            ovx_token_t token{ value };
            ovx_string_t text{};
            const auto result = path_dictionary_get_strings_from_tokens(dictionary, &token, 1, &text);
            if (result.status != OVX_API_SUCCESS)
            {
                path_dictionary_release_error(dictionary, result.error);
            }
            if (result.status != OVX_API_SUCCESS || !text.ptr)
            {
                throw interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                          "Value at '" + path + "' is not a string id of this stage",
                                          {} };
            }
            strings.emplace_back(text.ptr, text.length);
        }
        else
        {
            strings.push_back(pathId ? resolvePath(dictionary, ovx_primpath_t{ value }) :
                                       resolveToken(dictionary, ovx_token_t{ value }));
        }
    }
    if (arrayValue)
    {
        return strings;
    }
    if (strings.size() != 1)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError,
                                  "Expected one native text value at '" + path + "'",
                                  {} };
    }
    return strings.front();
}

interfaces::Result<std::unique_ptr<TextWriteRows>> TextWriteRows::create(path_dictionary_instance_t* dictionary,
                                                                         const interfaces::Values& input,
                                                                         const std::vector<uint32_t>& indices,
                                                                         ovstage_attribute_semantic_t semantic,
                                                                         bool arrayValue)
{
    const auto* strings = std::get_if<interfaces::Values::StringList>(&input.getStorage());
    const auto* arrays = std::get_if<interfaces::Values::NestedStringList>(&input.getStorage());
    if (!isText(semantic) || (arrayValue && !arrays) || (!arrayValue && !strings))
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "Text input does not match the stored scalar or array type", {} });
    }
    const size_t rowCount = strings ? strings->size() : arrays->size();
    if (indices.empty())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Empty text write row selection", {} });
    }
    for (const auto index : indices)
    {
        if (index >= rowCount)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Text write row index out of range", {} });
        }
    }
    try
    {
        std::unique_ptr<TextWriteRows> result(new TextWriteRows(semantic, arrayValue));
        const bool pathId = semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID;
        const bool asset = semantic == OVSTAGE_SEMANTIC_ASSET_PATH_ID;
        const bool identifier = semantic == OVSTAGE_SEMANTIC_TOKEN_ID ||
                                semantic == OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING || pathId || asset;
        // Scalar identifiers form one tensor across rows; every other layout uses one tensor per row.
        const size_t count = identifier && !arrayValue ? 1 : indices.size();
        result->m_shapes.resize(count);
        result->m_tensors.resize(count);
        result->m_bytes.resize(count);
        result->m_identifiers.resize(count);
        if (identifier && !arrayValue)
        {
            std::vector<std::string> selected;
            selected.reserve(indices.size());
            for (const auto index : indices)
            {
                selected.push_back((*strings)[index]);
            }
            result->m_identifiers[0] =
                asset ? encodeAssetPaths(dictionary, selected) : internIdentifiers(dictionary, selected, pathId);
        }
        for (size_t row = 0; row < count; ++row)
        {
            auto& tensor = result->m_tensors[row];
            tensor.device = { kDLCPU, 0 };
            tensor.ndim = 1;
            tensor.dtype = { kDLUInt, static_cast<uint8_t>(identifier ? 64 : 8), static_cast<uint16_t>(asset ? 2 : 1) };
            tensor.shape = &result->m_shapes[row];
            const auto index = indices[row];
            if (identifier)
            {
                if (arrayValue)
                {
                    result->m_identifiers[row] = asset ? encodeAssetPaths(dictionary, (*arrays)[index]) :
                                                         internIdentifiers(dictionary, (*arrays)[index], pathId);
                }
                tensor.data = result->m_identifiers[row].data();
                result->m_shapes[row] = static_cast<int64_t>(result->m_identifiers[row].size() / (asset ? 2 : 1));
            }
            else
            {
                result->m_bytes[row] = arrayValue ?
                                           encodeStringArray((*arrays)[index]) :
                                           std::vector<uint8_t>((*strings)[index].begin(), (*strings)[index].end());
                tensor.data = result->m_bytes[row].data();
                result->m_shapes[row] = static_cast<int64_t>(result->m_bytes[row].size());
            }
        }
        return result;
    }
    catch (const interfaces::Status& error)
    {
        return interfaces::Unexpected(error);
    }
}

ovstage_write_data_t TextWriteRows::data() const noexcept
{
    ovstage_write_data_t output{};
    output.tensors = m_tensors.data();
    output.tensor_count = static_cast<uint32_t>(m_tensors.size());
    output.semantic = m_semantic;
    const bool identifier =
        m_semantic == OVSTAGE_SEMANTIC_TOKEN_ID || m_semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID ||
        m_semantic == OVSTAGE_SEMANTIC_ASSET_PATH_ID || m_semantic == OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING;
    // Byte strings are always stored as one byte row per prim.
    output.is_array = !identifier || m_arrayValue;
    return output;
}

NumericWriteRows::NumericWriteRows(array::Array input, NumericWriteLayout layout)
    : m_input(std::move(input)),
      m_shape(static_cast<int64_t>(m_input.size() / layout.lanes)),
      m_tensor(array::toDLPackBorrowed(m_input)),
      m_layout(layout)
{
    m_tensor.ndim = 1;
    m_tensor.shape = &m_shape;
    m_tensor.strides = nullptr;
    m_tensor.dtype.lanes = layout.lanes;
}

interfaces::Result<std::unique_ptr<NumericWriteRows>> NumericWriteRows::create(array::Array input,
                                                                               size_t rowCount,
                                                                               std::optional<NumericWriteLayout> existing)
{
    const size_t inputRows = input.ndim() ? static_cast<size_t>(input.shape()[0]) : 1;
    if (rowCount != inputRows)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "Write row count must equal the number of paths", {} });
    }
    if (!existing && input.ndim() > 2)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "New attributes require scalar or one-dimensional rows", {} });
    }
    const auto layout = existing.value_or(NumericWriteLayout{ 1, input.ndim() == 2, OVSTAGE_SEMANTIC_NONE });
    if (!layout.lanes)
    {
        return interfaces::Unexpected(internal("Existing native numeric layout has no lanes"));
    }
    int64_t elements = 1;
    for (size_t dimension = 1; dimension < input.ndim(); ++dimension)
    {
        const auto size = input.shape()[static_cast<int64_t>(dimension)];
        if (size < 0 || (size && elements > std::numeric_limits<int64_t>::max() / size))
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Numeric row shape overflow", {} });
        }
        elements *= size;
    }
    if ((!layout.array && elements != layout.lanes) || (layout.array && elements % layout.lanes))
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "Numeric row shape does not match the stored layout", {} });
    }
    try
    {
        return std::unique_ptr<NumericWriteRows>(new NumericWriteRows(std::move(input), layout));
    }
    catch (const std::invalid_argument& error)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, error.what(), {} });
    }
}

interfaces::Result<void> NumericWriteRows::selectRows(std::vector<uint32_t> indices)
{
    const size_t rowCount = m_input.ndim() ? static_cast<size_t>(m_input.shape()[0]) : 1;
    if (indices.empty())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Empty write row selection", {} });
    }
    for (const auto index : indices)
    {
        if (index >= rowCount)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Write row index out of range", {} });
        }
    }
    if (!m_layout.array)
    {
        m_indices = std::move(indices);
        return {};
    }
    // Array rows use one descriptor per row, so selecting rows keeps the native packed-array partition.
    m_rowShape = m_shape / static_cast<int64_t>(rowCount);
    const size_t bytesPerRow = m_input.nbytes() / rowCount;
    m_rows.clear();
    m_rows.reserve(indices.size());
    for (const auto index : indices)
    {
        auto tensor = m_tensor;
        tensor.shape = &m_rowShape;
        tensor.byte_offset += index * bytesPerRow;
        m_rows.push_back(tensor);
    }
    return {};
}

ovstage_write_data_t NumericWriteRows::data() const noexcept
{
    ovstage_write_data_t output{};
    output.tensors = m_rows.empty() ? &m_tensor : m_rows.data();
    output.tensor_count = m_rows.empty() ? 1 : static_cast<uint32_t>(m_rows.size());
    if (!m_indices.empty())
    {
        output.index_map = m_indices.data();
        output.count = static_cast<uint32_t>(m_indices.size());
    }
    output.is_array = m_layout.array;
    output.semantic = m_layout.semantic;
    return output;
}

namespace
{
/** @brief Whether a stage read of a single prim (getPrimAttributeValues()) holds values of a native element type. */
bool isHeldElementType(DLDataType type)
{
    switch (type.code)
    {
    case kDLBool:
        return type.bits == 8;
    case kDLFloat:
        return type.bits == 16 || type.bits == 32 || type.bits == 64;
    case kDLInt:
    case kDLUInt:
        return type.bits == 8 || type.bits == 16 || type.bits == 32 || type.bits == 64;
    default:
        return false;
    }
}
} // namespace

bool readsAsStored(const isaacsim::common::ovstage::ReadColumnView& group)
{
    if (!isNumeric(group.semantic) || !group.data.tensors || !group.data.tensor_count || group.data.cuda_sync.stream ||
        group.data.cuda_sync.wait_event)
    {
        return false;
    }
    const auto type = group.data.tensors[0].dtype;
    if (!isHeldElementType(type))
    {
        return false;
    }
    for (size_t index = 0; index < group.data.tensor_count; ++index)
    {
        const auto& tensor = group.data.tensors[index];
        if (tensor.device.device_type != kDLCPU || tensor.byte_offset != 0 || tensor.dtype.code != type.code ||
            tensor.dtype.bits != type.bits || !describeBytes(tensor).compact)
        {
            return false;
        }
    }
    return true;
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
