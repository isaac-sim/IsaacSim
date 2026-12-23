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

#include "ValueTypes.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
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

namespace
{

/** @brief One USD value type and its native storage, without the array kind. */
struct Entry
{
    std::string name;
    DLDataType dtype;
    ovstage_attribute_semantic_t semantic;
};

const std::vector<Entry>& entries()
{
    static const std::vector<Entry> s_kEntries = []
    {
        std::vector<Entry> result{
            { "bool", { kDLBool, 8, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "uchar", { kDLUInt, 8, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "int", { kDLInt, 32, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "uint", { kDLUInt, 32, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "int64", { kDLInt, 64, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "uint64", { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "half", { kDLFloat, 16, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "float", { kDLFloat, 32, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "double", { kDLFloat, 64, 1 }, OVSTAGE_SEMANTIC_NONE },
            { "timecode", { kDLFloat, 64, 1 }, OVSTAGE_SEMANTIC_TIME_CODE },
            { "string", { kDLUInt, 8, 1 }, OVSTAGE_SEMANTIC_STRING },
            { "token", { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_TOKEN_ID },
            { "asset", { kDLUInt, 64, 2 }, OVSTAGE_SEMANTIC_ASSET_PATH_ID },
            { "pathExpression", { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING },
            { "matrix2d", { kDLFloat, 64, 4 }, OVSTAGE_SEMANTIC_MATRIX },
            { "matrix3d", { kDLFloat, 64, 9 }, OVSTAGE_SEMANTIC_MATRIX },
            { "matrix4d", { kDLFloat, 64, 16 }, OVSTAGE_SEMANTIC_MATRIX },
            { "frame4d", { kDLFloat, 64, 16 }, OVSTAGE_SEMANTIC_FRAME },
        };
        for (const uint16_t components : { 2, 3, 4 })
        {
            const auto suffix = std::to_string(components);
            result.push_back({ "int" + suffix, { kDLInt, 32, components }, OVSTAGE_SEMANTIC_NONE });
            result.push_back({ "half" + suffix, { kDLFloat, 16, components }, OVSTAGE_SEMANTIC_NONE });
            result.push_back({ "float" + suffix, { kDLFloat, 32, components }, OVSTAGE_SEMANTIC_NONE });
            result.push_back({ "double" + suffix, { kDLFloat, 64, components }, OVSTAGE_SEMANTIC_NONE });
        }
        // Floating-point types with a precision suffix: quaternions and the USD roles.
        const std::array<std::pair<char, uint8_t>, 3> precisions{ { { 'h', 16 }, { 'f', 32 }, { 'd', 64 } } };
        const std::array<std::pair<const char*, std::pair<uint16_t, ovstage_attribute_semantic_t>>, 8> roles{ {
            { "quat", { 4, OVSTAGE_SEMANTIC_QUATERNION } },
            { "point3", { 3, OVSTAGE_SEMANTIC_POINT } },
            { "vector3", { 3, OVSTAGE_SEMANTIC_VECTOR } },
            { "normal3", { 3, OVSTAGE_SEMANTIC_NORMAL } },
            { "color3", { 3, OVSTAGE_SEMANTIC_COLOR } },
            { "color4", { 4, OVSTAGE_SEMANTIC_COLOR } },
            { "texCoord2", { 2, OVSTAGE_SEMANTIC_TEXTURE_COORDINATE } },
            { "texCoord3", { 3, OVSTAGE_SEMANTIC_TEXTURE_COORDINATE } },
        } };
        for (const auto& [prefix, layout] : roles)
        {
            for (const auto& [letter, bits] : precisions)
            {
                result.push_back({ std::string(prefix) + letter, { kDLFloat, bits, layout.first }, layout.second });
            }
        }
        return result;
    }();
    return s_kEntries;
}

bool sameDtype(DLDataType a, DLDataType b)
{
    return a.code == b.code && a.bits == b.bits && a.lanes == b.lanes;
}

bool isRole(ovstage_attribute_semantic_t semantic)
{
    switch (semantic)
    {
    case OVSTAGE_SEMANTIC_POINT:
    case OVSTAGE_SEMANTIC_VECTOR:
    case OVSTAGE_SEMANTIC_NORMAL:
    case OVSTAGE_SEMANTIC_COLOR:
    case OVSTAGE_SEMANTIC_TEXTURE_COORDINATE:
        return true;
    default:
        return false;
    }
}

const Entry* findEntry(DLDataType dtype, ovstage_attribute_semantic_t semantic)
{
    for (const auto& entry : entries())
    {
        if (entry.semantic == semantic && sameDtype(entry.dtype, dtype))
        {
            return &entry;
        }
    }
    // A role without a USD type of that width is still its underlying type.
    return isRole(semantic) ? findEntry(dtype, OVSTAGE_SEMANTIC_NONE) : nullptr;
}

bool endsWith(std::string_view text, std::string_view suffix)
{
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

} // namespace

std::optional<ValueType> findValueType(std::string_view name)
{
    bool array = false;
    for (const std::string_view suffix : { std::string_view("[]"), std::string_view("_array") })
    {
        if (endsWith(name, suffix))
        {
            name.remove_suffix(suffix.size());
            array = true;
            break;
        }
    }
    for (const auto& entry : entries())
    {
        if (entry.name == name)
        {
            return ValueType{ entry.dtype, entry.semantic, array };
        }
    }
    return std::nullopt;
}

std::optional<std::string> nameValueType(const ValueType& type)
{
    const std::string suffix = type.array ? "_array" : "";
    if (type.stringIds)
    {
        return "string" + suffix;
    }
    // The OV Sim Data API carries prim paths and path expressions as strings.
    if (type.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID || type.semantic == OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING)
    {
        return "string" + suffix;
    }
    // USD population stores strings as dictionary ids in this layout, so it does not identify a uint64.
    if (type.semantic == OVSTAGE_SEMANTIC_NONE && sameDtype(type.dtype, { kDLUInt, 64, 1 }))
    {
        return std::nullopt;
    }
    const auto* entry = findEntry(type.dtype, type.semantic);
    return entry ? std::optional<std::string>(entry->name + suffix) : std::nullopt;
}

std::optional<std::string> usdValueTypeName(const ValueType& type)
{
    if (type.stringIds)
    {
        return type.array ? "string[]" : "string";
    }
    const auto* entry = findEntry(type.dtype, type.semantic);
    // Native byte strings are always arrays of bytes, so their array kind does not tell a string array.
    const bool array = type.array && type.semantic != OVSTAGE_SEMANTIC_STRING;
    return entry ? std::optional<std::string>(entry->name + (array ? "[]" : "")) : std::nullopt;
}

std::string underlyingTypeName(std::string_view name)
{
    std::string_view base = name;
    std::string_view suffix;
    if (endsWith(base, "_array"))
    {
        suffix = "_array";
        base.remove_suffix(suffix.size());
    }
    if (base == "frame4d")
    {
        return "matrix4d" + std::string(suffix);
    }
    for (const std::string_view prefix : { "point", "vector", "normal", "color", "texCoord" })
    {
        // A role is its prefix, a component count and a precision letter, such as color3f.
        if (base.size() == prefix.size() + 2 && base.substr(0, prefix.size()) == prefix)
        {
            const char components = base[prefix.size()];
            const char precision = base[prefix.size() + 1];
            const char* element = precision == 'f' ? "float" :
                                  precision == 'd' ? "double" :
                                  precision == 'h' ? "half" :
                                                     nullptr;
            if (element && components >= '2' && components <= '4')
            {
                return std::string(element) + components + std::string(suffix);
            }
        }
    }
    return std::string(name);
}

std::optional<std::string> apiTypeName(std::string_view name)
{
    if (!findValueType(name))
    {
        return std::nullopt;
    }
    if (endsWith(name, "[]"))
    {
        name.remove_suffix(2);
        return std::string(name) + "_array";
    }
    return std::string(name);
}

bool hasTypeRecord(std::string_view attribute)
{
    return !attribute.empty() && attribute.substr(0, 4) != "usd-" && attribute.find('-') == std::string_view::npos;
}

std::string typeRecordName(std::string_view attribute)
{
    return std::string(attribute) + std::string(g_kTypeRecordSuffix);
}

bool isTypeRecordName(std::string_view name)
{
    if (!endsWith(name, g_kTypeRecordSuffix))
    {
        return false;
    }
    name.remove_suffix(g_kTypeRecordSuffix.size());
    return hasTypeRecord(name);
}

bool isPinnedExtent(std::string_view attribute, const ValueType& stored)
{
    return attribute == g_kExtentAttribute && !stored.array && sameDtype(stored.dtype, { kDLFloat, 64, 6 });
}

ValueType pinnedExtentType()
{
    return { { kDLFloat, 32, 3 }, OVSTAGE_SEMANTIC_NONE, true };
}

common::array::Array presentPinnedExtent(const common::array::Array& stored)
{
    namespace array = common::array;
    if (stored.dtype() != array::Dtype::Float64() || stored.ndim() != 2 || stored.shape()[1] != 6)
    {
        throw std::invalid_argument("A pinned extent is stored as six doubles per prim");
    }
    const int64_t rows = stored.shape()[0];
    return stored.toDevice(array::Device::Cpu())
        .toDtype(array::Dtype::Float32())
        .reshape(array::Shape{ rows, int64_t{ 2 }, int64_t{ 3 } })
        .contiguous();
}

common::array::Array storePinnedExtent(const common::array::Array& values, size_t rowCount)
{
    namespace array = common::array;
    const auto rows = static_cast<int64_t>(rowCount);
    const auto& shape = values.shape();
    const bool points = values.ndim() == 3 && shape[1] == 2 && shape[2] == 3;
    const bool flat = values.ndim() == 2 && shape[1] == 6;
    // Numbers convert to doubles, as numeric values convert to any other stored type; bools are not numbers here.
    if (values.ndim() == 0 || shape[0] != rows || (!points && !flat) || values.dtype() == array::Dtype::Bool())
    {
        const auto count = std::to_string(rows);
        throw std::invalid_argument("Values of 'extent' must be numbers of shape (" + count +
                                    ", 2, 3), two points per prim, or (" + count + ", 6), but are " +
                                    values.dtype().toString() + " of shape " + shape.toString());
    }
    return values.toDevice(array::Device::Cpu())
        .toDtype(array::Dtype::Float64())
        .reshape(array::Shape{ rows, int64_t{ 6 } })
        .contiguous();
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
