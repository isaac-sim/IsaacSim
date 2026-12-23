// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

/**
 * @brief Gets the base of an attribute type name, without its @c _array suffix.
 * @param[in] typeName Type name in the OV Sim Data API naming, such as @c float3_array.
 * @return The name without the suffix, such as @c float3.
 */
inline std::string_view baseTypeName(std::string_view typeName)
{
    constexpr std::string_view arraySuffix = "_array";
    const bool isArray =
        typeName.size() > arraySuffix.size() && typeName.substr(typeName.size() - arraySuffix.size()) == arraySuffix;
    return isArray ? typeName.substr(0, typeName.size() - arraySuffix.size()) : typeName;
}

/**
 * @brief Gets the element type of a numeric attribute type.
 * @param[in] base Type name in the OV Sim Data API naming, without an `_array` suffix, such as @c float3 or
 *                 @c color3f.
 * @return The element kind, such as Float32 for @c color3f; no value for text or a name without one.
 */
inline std::optional<isaacsim::common::array::Dtype::Kind> valuesElementKind(std::string_view base)
{
    using Kind = isaacsim::common::array::Dtype::Kind;
    // Scalar and vector types are named by their element type and component count, such as "int64" or "int3"; the
    // others by their role and a precision letter, such as "color3f" or "matrix4d".
    static const std::unordered_map<std::string_view, Kind> s_kElements{
        { "bool", Kind::eBool },        { "uchar", Kind::eUInt8 },   { "int", Kind::eInt32 },
        { "uint", Kind::eUInt32 },      { "int64", Kind::eInt64 },   { "uint64", Kind::eUInt64 },
        { "half", Kind::eFloat16 },     { "float", Kind::eFloat32 }, { "double", Kind::eFloat64 },
        { "timecode", Kind::eFloat64 },
    };
    std::optional<Kind> kind;
    if (const auto found = s_kElements.find(base); found != s_kElements.end())
    {
        kind = found->second;
    }
    else if (const auto vector = s_kElements.find(base.substr(0, base.find_last_not_of("0123456789") + 1));
             vector != s_kElements.end())
    {
        kind = vector->second;
    }
    else if (!base.empty())
    {
        switch (base.back())
        {
        case 'h':
            kind = Kind::eFloat16;
            break;
        case 'f':
            kind = Kind::eFloat32;
            break;
        case 'd':
            kind = Kind::eFloat64;
            break;
        default:
            break;
        }
    }
    return kind;
}

/**
 * @brief Names an attribute type on values that can hold it.
 * @param[in] values   Values to write.
 * @param[in] typeName Type name in the OV Sim Data API naming, such as @c token, @c color3f or @c float3_array.
 * @return The values with the type named, or no value if they cannot hold it. Text holds a text type, one string per
 *         prim for a scalar and a list per prim for an array. Numbers hold a type whose element is of the same family
 *         (floating point, or integral) and can represent them, and are converted to its element dtype.
 */
inline std::optional<Values> nameValuesType(const Values& values, const std::string& typeName)
{
    const auto base = baseTypeName(typeName);
    const bool isArray = base.size() != typeName.size();
    const auto& storage = values.getStorage();
    if (base == "token" || base == "string" || base == "asset" || base == "pathExpression")
    {
        const bool fits = isArray ? std::holds_alternative<Values::NestedStringList>(storage) :
                                    std::holds_alternative<std::string>(storage) ||
                                        std::holds_alternative<Values::StringList>(storage);
        if (!fits)
        {
            return std::nullopt;
        }
        Values typed(values);
        typed.setTypeName(typeName);
        return typed;
    }
    const auto* numeric = std::get_if<isaacsim::common::array::Array>(&storage);
    if (!numeric)
    {
        return std::nullopt;
    }
    const auto kind = valuesElementKind(base);
    if (!kind)
    {
        return std::nullopt;
    }
    const isaacsim::common::array::Dtype element(*kind);
    const isaacsim::common::array::Dtype given = numeric->dtype();
    const bool sameFamily =
        given == element || (given.isFloating() && element.isFloating()) ||
        (given.isIntegral() && element.isIntegral() && given != isaacsim::common::array::Dtype::Bool() &&
         element != isaacsim::common::array::Dtype::Bool());
    if (!sameFamily)
    {
        return std::nullopt;
    }
    if (given == element)
    {
        Values typed(*numeric);
        typed.setTypeName(typeName);
        return typed;
    }
    const isaacsim::common::array::Array converted = numeric->toDtype(element);
    // Values the element cannot hold are refused rather than wrapped, truncated or overflowed to infinity.
    if (element.isIntegral())
    {
        const auto original = numeric->flatten().get<std::vector<int64_t>>();
        const auto back = converted.flatten().get<std::vector<int64_t>>();
        for (size_t index = 0; index < original.size(); ++index)
        {
            // Read as int64, a negative value is a negative signed one, or an unsigned one of 2^63 or more: neither
            // fits an element of the other signedness.
            if (original[index] != back[index] || (original[index] < 0 && given.isSigned() != element.isSigned()))
            {
                return std::nullopt;
            }
        }
    }
    else
    {
        const auto original = numeric->flatten().get<std::vector<double>>();
        const auto back = converted.flatten().get<std::vector<double>>();
        for (size_t index = 0; index < original.size(); ++index)
        {
            if (std::isfinite(original[index]) && !std::isfinite(back[index]))
            {
                return std::nullopt;
            }
        }
    }
    Values typed(converted);
    typed.setTypeName(typeName);
    return typed;
}

/**
 * @brief Names an attribute type on values that can hold it, as nameValuesType(), when the typed values keep the
 * values' shape: a type named on them is encoded per prim, so other numbers of rank three or more would be flattened.
 * @param[in] values   Values to write.
 * @param[in] typeName Type name in the OV Sim Data API naming, such as @c quatf_array or @c matrix4d.
 * @return The values with the type named; no value if they cannot hold it, or if they are numbers of rank three or more
 *         other than one value per prim whose last axis holds the type's components, an array per prim of such values,
 *         or square matrices, one per prim or an array per prim, such as (prims, 4, 4) for @c matrix4d.
 */
inline std::optional<Values> nameValuesTypeKeepingShape(const Values& values, const std::string& typeName)
{
    const auto* numeric = std::get_if<isaacsim::common::array::Array>(&values.getStorage());
    if (numeric && numeric->ndim() > 2)
    {
        const auto base = baseTypeName(typeName);
        const bool isArray = base.size() != typeName.size();
        // The components of one value: a quaternion's four, a matrix's square, or the count in a vector or role
        // name, such as "float3" or "color3f"; scalars, the 64-bit integers among them, have one.
        int64_t side = 0;
        int64_t components = 1;
        if (base.substr(0, 4) == "quat")
        {
            components = 4;
        }
        else if (base.substr(0, 6) == "matrix" && base.size() > 6 && base[6] >= '2' && base[6] <= '4')
        {
            side = base[6] - '0';
            components = side * side;
        }
        else if (const auto digit = base.find_first_of("234");
                 digit != std::string_view::npos && base != "int64" && base != "uint64")
        {
            components = base[digit] - '0';
        }
        const auto& shape = numeric->shape();
        // One axis per prim, one for the array's elements, and the components on the last axis or, for a matrix, on
        // the last two.
        const int64_t axes = 1 + (isArray ? 1 : 0);
        const auto ndim = static_cast<int64_t>(numeric->ndim());
        const bool vectors = ndim == axes + 1 && shape[axes] == components;
        const bool matrices = side > 0 && ndim == axes + 2 && shape[axes] == side && shape[axes + 1] == side;
        if (!vectors && !matrices)
        {
            return std::nullopt;
        }
    }
    return nameValuesType(values, typeName);
}

/**
 * @brief Whether naming an attribute type on values keeps their element type: text always, one numeric array when its
 * dtype is the type's element.
 * @param[in] values   Values to write.
 * @param[in] typeName Type name in the OV Sim Data API naming, such as @c color3f.
 * @return Whether the values are text, or one numeric array whose dtype is the element of @p typeName; false for a
 *         list of numeric arrays.
 */
inline bool keepsElementType(const Values& values, std::string_view typeName)
{
    if (std::holds_alternative<Values::ArrayList>(values.getStorage()))
    {
        return false;
    }
    const auto* numbers = std::get_if<isaacsim::common::array::Array>(&values.getStorage());
    if (!numbers)
    {
        return true;
    }
    const auto element = valuesElementKind(baseTypeName(typeName));
    return element && isaacsim::common::array::Dtype(*element) == numbers->dtype();
}

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
