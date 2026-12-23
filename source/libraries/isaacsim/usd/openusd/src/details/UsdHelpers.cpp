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

#include "UsdHelpers.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <pxr/base/gf/half.h>
#include <pxr/base/gf/matrix2d.h>
#include <pxr/base/gf/matrix3d.h>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/gf/quatd.h>
#include <pxr/base/gf/quatf.h>
#include <pxr/base/gf/quath.h>
#include <pxr/base/gf/rotation.h>
#include <pxr/base/gf/transform.h>
#include <pxr/base/gf/vec2d.h>
#include <pxr/base/gf/vec2f.h>
#include <pxr/base/gf/vec2h.h>
#include <pxr/base/gf/vec2i.h>
#include <pxr/base/gf/vec3d.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/gf/vec3h.h>
#include <pxr/base/gf/vec3i.h>
#include <pxr/base/gf/vec4d.h>
#include <pxr/base/gf/vec4f.h>
#include <pxr/base/gf/vec4h.h>
#include <pxr/base/gf/vec4i.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>
#include <pxr/base/vt/value.h>
#include <pxr/pxr.h>
#include <pxr/usd/sdf/assetPath.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/sdf/timeCode.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/common.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/timeCode.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include <pxr/usd/usdGeom/xformOp.h>
#include <pxr/usd/usdGeom/xformable.h>
#include <pxr/usd/usdUtils/stageCache.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace openusd
{
namespace details
{

namespace
{

// Copies the value held by a VtValue of type T; an empty or differently typed source leaves the default value.
template <typename T>
void getValue(const PXR_NS::VtValue& source, T* value)
{
    if (source.IsHolding<T>())
    {
        *value = source.UncheckedGet<T>();
    }
}

// ---------------------------------------------------------------------------
// asset
// ---------------------------------------------------------------------------

AttributeValue readAsset(const PXR_NS::VtValue& source)
{
    PXR_NS::SdfAssetPath assetPath;
    getValue(source, &assetPath);
    return assetPath.GetAssetPath();
}

AttributeValue readAssetArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<PXR_NS::SdfAssetPath> array;
    getValue(source, &array);
    std::vector<std::string> values;
    values.reserve(array.size());
    for (const auto& v : array)
    {
        values.push_back(v.GetAssetPath());
    }
    return values;
}

// ---------------------------------------------------------------------------
// half  (GfHalf -> float)
// ---------------------------------------------------------------------------

AttributeValue readGfHalf(const PXR_NS::VtValue& source)
{
    PXR_NS::GfHalf value{};
    getValue(source, &value);
    return array::Array(static_cast<float>(value));
}

AttributeValue readGfHalfArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<PXR_NS::GfHalf> vtArray;
    getValue(source, &vtArray);
    std::vector<float> values;
    values.reserve(vtArray.size());
    for (const auto& v : vtArray)
    {
        values.push_back(static_cast<float>(v));
    }
    return array::Array(values);
}

// ---------------------------------------------------------------------------
// string
// ---------------------------------------------------------------------------

AttributeValue readString(const PXR_NS::VtValue& source)
{
    std::string value;
    getValue(source, &value);
    return value;
}

AttributeValue readStringArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<std::string> array;
    getValue(source, &array);
    return std::vector<std::string>(array.begin(), array.end());
}

// ---------------------------------------------------------------------------
// token  (TfToken -> std::string)
// ---------------------------------------------------------------------------

AttributeValue readToken(const PXR_NS::VtValue& source)
{
    PXR_NS::TfToken value;
    getValue(source, &value);
    return value.GetString();
}

AttributeValue readTokenArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<PXR_NS::TfToken> array;
    getValue(source, &array);
    std::vector<std::string> values;
    values.reserve(array.size());
    for (const auto& v : array)
    {
        values.push_back(v.GetString());
    }
    return values;
}

// ---------------------------------------------------------------------------
// timecode  (SdfTimeCode -> double)
// ---------------------------------------------------------------------------

AttributeValue readTimeCode(const PXR_NS::VtValue& source)
{
    PXR_NS::SdfTimeCode value{};
    getValue(source, &value);
    return array::Array(value.GetValue());
}

AttributeValue readTimeCodeArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<PXR_NS::SdfTimeCode> vtArray;
    getValue(source, &vtArray);
    std::vector<double> values;
    values.reserve(vtArray.size());
    for (const auto& v : vtArray)
    {
        values.push_back(v.GetValue());
    }
    return array::Array(values);
}

// ---------------------------------------------------------------------------
// Generic read templates
// ---------------------------------------------------------------------------

template <typename T>
AttributeValue readScalar(const PXR_NS::VtValue& source)
{
    T value{};
    getValue(source, &value);
    return array::Array(value);
}

template <typename T>
AttributeValue readScalarArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<T> vtArray;
    getValue(source, &vtArray);
    return array::Array(std::vector<T>(vtArray.begin(), vtArray.end()));
}

// GfVecNT -> std::vector<ScalarT>; static_cast handles GfHalf -> float
template <typename GfVecT, typename ScalarT, int N>
AttributeValue readGfVector(const PXR_NS::VtValue& source)
{
    GfVecT v{};
    getValue(source, &v);
    std::vector<ScalarT> result;
    result.reserve(N);
    for (int i = 0; i < N; ++i)
    {
        result.push_back(static_cast<ScalarT>(v[i]));
    }
    return array::Array(result);
}

template <typename GfVecT, typename ScalarT, int N>
AttributeValue readGfVecArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<GfVecT> vtArray;
    getValue(source, &vtArray);
    std::vector<std::vector<ScalarT>> values;
    values.reserve(vtArray.size());
    for (const auto& v : vtArray)
    {
        std::vector<ScalarT> row;
        row.reserve(N);
        for (int i = 0; i < N; ++i)
        {
            row.push_back(static_cast<ScalarT>(v[i]));
        }
        values.push_back(std::move(row));
    }
    return array::Array(values).reshape(array::Shape({ static_cast<int64_t>(values.size()), int64_t{ N } }));
}

// GfMatrixNd -> std::vector<double> (row-major); all USD matrices are double
template <typename GfMatrixT, int N>
AttributeValue readGfMatrix(const PXR_NS::VtValue& source)
{
    GfMatrixT m{};
    getValue(source, &m);
    const double* data = m.GetArray();
    return array::Array(std::vector<double>(data, data + N * N));
}

template <typename GfMatrixT, int N>
AttributeValue readGfMatrixArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<GfMatrixT> vtArray;
    getValue(source, &vtArray);
    std::vector<std::vector<double>> values;
    values.reserve(vtArray.size());
    for (const auto& m : vtArray)
    {
        const double* data = m.GetArray();
        values.push_back(std::vector<double>(data, data + N * N));
    }
    return array::Array(values);
}

// GfQuat* -> std::vector<ScalarT> [ix, iy, iz, w]; static_cast handles GfHalf -> float
template <typename GfQuatT, typename ScalarT>
AttributeValue readGfQuaternion(const PXR_NS::VtValue& source)
{
    GfQuatT q{};
    getValue(source, &q);
    const auto& img = q.GetImaginary();
    return array::Array(std::vector<ScalarT>{ static_cast<ScalarT>(img[0]), static_cast<ScalarT>(img[1]),
                                              static_cast<ScalarT>(img[2]), static_cast<ScalarT>(q.GetReal()) });
}

template <typename GfQuatT, typename ScalarT>
AttributeValue readQuatArray(const PXR_NS::VtValue& source)
{
    PXR_NS::VtArray<GfQuatT> vtArray;
    getValue(source, &vtArray);
    std::vector<std::vector<ScalarT>> values;
    values.reserve(vtArray.size());
    for (const auto& q : vtArray)
    {
        const auto& img = q.GetImaginary();
        values.push_back({ static_cast<ScalarT>(img[0]), static_cast<ScalarT>(img[1]), static_cast<ScalarT>(img[2]),
                           static_cast<ScalarT>(q.GetReal()) });
    }
    return array::Array(values);
}

// clang-format off
const std::unordered_map<std::string, std::function<AttributeValue(const PXR_NS::VtValue&)>> g_kAttributeReaders = {
    { "asset",          readAsset },
    { "asset[]",        readAssetArray },

    { "bool",           readScalar<bool> },
    { "bool[]",         readScalarArray<bool> },

    { "double",         readScalar<double> },
    { "double[]",       readScalarArray<double> },

    { "float",          readScalar<float> },
    { "float[]",        readScalarArray<float> },

    { "half",           readGfHalf },
    { "half[]",         readGfHalfArray },

    { "int",            readScalar<int> },
    { "int[]",          readScalarArray<int> },

    { "int64",          readScalar<int64_t> },
    { "int64[]",        readScalarArray<int64_t> },

    { "uint",           readScalar<unsigned int> },
    { "uint[]",         readScalarArray<unsigned int> },

    { "uint64",         readScalar<uint64_t> },
    { "uint64[]",       readScalarArray<uint64_t> },

    { "uchar",          readScalar<unsigned char> },
    { "uchar[]",        readScalarArray<unsigned char> },

    { "string",         readString },
    { "string[]",       readStringArray },

    { "token",          readToken },
    { "token[]",        readTokenArray },

    { "timecode",       readTimeCode },
    { "timecode[]",     readTimeCodeArray },

    // GfVec2d
    { "double2",        readGfVector<PXR_NS::GfVec2d, double, 2> },
    { "texCoord2d",     readGfVector<PXR_NS::GfVec2d, double, 2> },
    { "double2[]",      readGfVecArray<PXR_NS::GfVec2d, double, 2> },
    { "texCoord2d[]",   readGfVecArray<PXR_NS::GfVec2d, double, 2> },

    // GfVec3d
    { "double3",        readGfVector<PXR_NS::GfVec3d, double, 3> },
    { "color3d",        readGfVector<PXR_NS::GfVec3d, double, 3> },
    { "normal3d",       readGfVector<PXR_NS::GfVec3d, double, 3> },
    { "point3d",        readGfVector<PXR_NS::GfVec3d, double, 3> },
    { "vector3d",       readGfVector<PXR_NS::GfVec3d, double, 3> },
    { "texCoord3d",     readGfVector<PXR_NS::GfVec3d, double, 3> },
    { "double3[]",      readGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "color3d[]",      readGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "normal3d[]",     readGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "point3d[]",      readGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "vector3d[]",     readGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "texCoord3d[]",   readGfVecArray<PXR_NS::GfVec3d, double, 3> },

    // GfVec4d
    { "double4",        readGfVector<PXR_NS::GfVec4d, double, 4> },
    { "color4d",        readGfVector<PXR_NS::GfVec4d, double, 4> },
    { "double4[]",      readGfVecArray<PXR_NS::GfVec4d, double, 4> },
    { "color4d[]",      readGfVecArray<PXR_NS::GfVec4d, double, 4> },

    // GfVec2f
    { "float2",         readGfVector<PXR_NS::GfVec2f, float, 2> },
    { "texCoord2f",     readGfVector<PXR_NS::GfVec2f, float, 2> },
    { "float2[]",       readGfVecArray<PXR_NS::GfVec2f, float, 2> },
    { "texCoord2f[]",   readGfVecArray<PXR_NS::GfVec2f, float, 2> },

    // GfVec3f
    { "float3",         readGfVector<PXR_NS::GfVec3f, float, 3> },
    { "color3f",        readGfVector<PXR_NS::GfVec3f, float, 3> },
    { "normal3f",       readGfVector<PXR_NS::GfVec3f, float, 3> },
    { "point3f",        readGfVector<PXR_NS::GfVec3f, float, 3> },
    { "vector3f",       readGfVector<PXR_NS::GfVec3f, float, 3> },
    { "texCoord3f",     readGfVector<PXR_NS::GfVec3f, float, 3> },
    { "float3[]",       readGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "color3f[]",      readGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "normal3f[]",     readGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "point3f[]",      readGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "vector3f[]",     readGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "texCoord3f[]",   readGfVecArray<PXR_NS::GfVec3f, float, 3> },

    // GfVec4f
    { "float4",         readGfVector<PXR_NS::GfVec4f, float, 4> },
    { "color4f",        readGfVector<PXR_NS::GfVec4f, float, 4> },
    { "float4[]",       readGfVecArray<PXR_NS::GfVec4f, float, 4> },
    { "color4f[]",      readGfVecArray<PXR_NS::GfVec4f, float, 4> },

    // GfVec2h
    { "half2",          readGfVector<PXR_NS::GfVec2h, float, 2> },
    { "texCoord2h",     readGfVector<PXR_NS::GfVec2h, float, 2> },
    { "half2[]",        readGfVecArray<PXR_NS::GfVec2h, float, 2> },
    { "texCoord2h[]",   readGfVecArray<PXR_NS::GfVec2h, float, 2> },

    // GfVec3h
    { "half3",          readGfVector<PXR_NS::GfVec3h, float, 3> },
    { "color3h",        readGfVector<PXR_NS::GfVec3h, float, 3> },
    { "normal3h",       readGfVector<PXR_NS::GfVec3h, float, 3> },
    { "point3h",        readGfVector<PXR_NS::GfVec3h, float, 3> },
    { "vector3h",       readGfVector<PXR_NS::GfVec3h, float, 3> },
    { "texCoord3h",     readGfVector<PXR_NS::GfVec3h, float, 3> },
    { "half3[]",        readGfVecArray<PXR_NS::GfVec3h, float, 3> },
    { "color3h[]",      readGfVecArray<PXR_NS::GfVec3h, float, 3> },
    { "normal3h[]",     readGfVecArray<PXR_NS::GfVec3h, float, 3> },
    { "point3h[]",      readGfVecArray<PXR_NS::GfVec3h, float, 3> },
    { "vector3h[]",     readGfVecArray<PXR_NS::GfVec3h, float, 3> },
    { "texCoord3h[]",   readGfVecArray<PXR_NS::GfVec3h, float, 3> },

    // GfVec4h
    { "half4",          readGfVector<PXR_NS::GfVec4h, float, 4> },
    { "color4h",        readGfVector<PXR_NS::GfVec4h, float, 4> },
    { "half4[]",        readGfVecArray<PXR_NS::GfVec4h, float, 4> },
    { "color4h[]",      readGfVecArray<PXR_NS::GfVec4h, float, 4> },

    // GfVec2i
    { "int2",           readGfVector<PXR_NS::GfVec2i, int, 2> },
    { "int2[]",         readGfVecArray<PXR_NS::GfVec2i, int, 2> },

    // GfVec3i
    { "int3",           readGfVector<PXR_NS::GfVec3i, int, 3> },
    { "int3[]",         readGfVecArray<PXR_NS::GfVec3i, int, 3> },

    // GfVec4i
    { "int4",           readGfVector<PXR_NS::GfVec4i, int, 4> },
    { "int4[]",         readGfVecArray<PXR_NS::GfVec4i, int, 4> },

    // GfMatrix2d
    { "matrix2d",       readGfMatrix<PXR_NS::GfMatrix2d, 2> },
    { "matrix2d[]",     readGfMatrixArray<PXR_NS::GfMatrix2d, 2> },

    // GfMatrix3d
    { "matrix3d",       readGfMatrix<PXR_NS::GfMatrix3d, 3> },
    { "matrix3d[]",     readGfMatrixArray<PXR_NS::GfMatrix3d, 3> },

    // GfMatrix4d
    { "matrix4d",       readGfMatrix<PXR_NS::GfMatrix4d, 4> },
    { "frame4d",        readGfMatrix<PXR_NS::GfMatrix4d, 4> },
    { "matrix4d[]",     readGfMatrixArray<PXR_NS::GfMatrix4d, 4> },
    { "frame4d[]",      readGfMatrixArray<PXR_NS::GfMatrix4d, 4> },

    // GfQuatd
    { "quatd",          readGfQuaternion<PXR_NS::GfQuatd, double> },
    { "quatd[]",        readQuatArray<PXR_NS::GfQuatd, double> },

    // GfQuatf
    { "quatf",          readGfQuaternion<PXR_NS::GfQuatf, float> },
    { "quatf[]",        readQuatArray<PXR_NS::GfQuatf, float> },

    // GfQuath
    { "quath",          readGfQuaternion<PXR_NS::GfQuath, float> },
    { "quath[]",        readQuatArray<PXR_NS::GfQuath, float> },
};
// clang-format on

// ---------------------------------------------------------------------------
// Validation / coercion helpers
// ---------------------------------------------------------------------------

// Returns the single element of an array value as T. Throws std::invalid_argument for a string or string-list value,
// and std::runtime_error if the array does not hold exactly one element.
template <typename T>
T parseNumericScalar(const AttributeValue& value, std::string_view typeName)
{
    if (std::holds_alternative<array::Array>(value))
    {
        return std::get<array::Array>(value).item<T>();
    }
    throw std::invalid_argument("Value type is not compatible with the required numeric scalar for " +
                                std::string(typeName));
}

// Returns an array value of at most one dimension as vector<T>, converting each element. Throws std::invalid_argument
// for a string or string-list value, and std::runtime_error if the array has more than one dimension.
template <typename T>
std::vector<T> parseNumericVector(const AttributeValue& value, std::string_view typeName)
{
    if (std::holds_alternative<array::Array>(value))
    {
        return std::get<array::Array>(value).get<std::vector<T>>();
    }
    throw std::invalid_argument("Value type is not compatible with the required numeric vector for " +
                                std::string(typeName));
}

// Returns an array value of at most two dimensions as vector<vector<T>>, converting each element. Throws
// std::invalid_argument for a string or string-list value, and std::runtime_error if the array has more than two
// dimensions.
template <typename T>
std::vector<std::vector<T>> parseNestedNumericVector(const AttributeValue& value, std::string_view typeName)
{
    if (std::holds_alternative<array::Array>(value))
    {
        return std::get<array::Array>(value).get<std::vector<std::vector<T>>>();
    }
    throw std::invalid_argument("Value type is not compatible with the required numeric nested vector for " +
                                std::string(typeName));
}

// Returns the value as the exact type T; throws std::invalid_argument on mismatch.
template <typename T>
const T& parseExactValue(const AttributeValue& value, std::string_view typeName)
{
    if (const auto* p = std::get_if<T>(&value))
    {
        return *p;
    }
    throw std::invalid_argument("Value type does not match the required attribute type for " + std::string(typeName));
}

// ---------------------------------------------------------------------------
// Value builders
// ---------------------------------------------------------------------------

PXR_NS::VtValue makeAsset(const AttributeValue& value, std::string_view typeName)
{
    return PXR_NS::VtValue(PXR_NS::SdfAssetPath(parseExactValue<std::string>(value, typeName)));
}

PXR_NS::VtValue makeAssetArray(const AttributeValue& value, std::string_view typeName)
{
    const auto& strings = parseExactValue<std::vector<std::string>>(value, typeName);
    PXR_NS::VtArray<PXR_NS::SdfAssetPath> array;
    array.reserve(strings.size());
    for (const auto& s : strings)
    {
        array.push_back(PXR_NS::SdfAssetPath(s));
    }
    return PXR_NS::VtValue(array);
}

PXR_NS::VtValue makeBool(const AttributeValue& value, std::string_view typeName)
{
    return PXR_NS::VtValue(parseNumericScalar<bool>(value, typeName));
}

PXR_NS::VtValue makeBoolArray(const AttributeValue& value, std::string_view typeName)
{
    const auto vec = parseNumericVector<bool>(value, typeName);
    PXR_NS::VtArray<bool> array;
    array.reserve(vec.size());
    for (bool b : vec)
    {
        array.push_back(b);
    }
    return PXR_NS::VtValue(array);
}

PXR_NS::VtValue makeGfHalf(const AttributeValue& value, std::string_view typeName)
{
    return PXR_NS::VtValue(PXR_NS::GfHalf(parseNumericScalar<float>(value, typeName)));
}

PXR_NS::VtValue makeGfHalfArray(const AttributeValue& value, std::string_view typeName)
{
    const auto vec = parseNumericVector<float>(value, typeName);
    PXR_NS::VtArray<PXR_NS::GfHalf> array;
    array.reserve(vec.size());
    for (float f : vec)
    {
        array.push_back(PXR_NS::GfHalf(f));
    }
    return PXR_NS::VtValue(array);
}

PXR_NS::VtValue makeString(const AttributeValue& value, std::string_view typeName)
{
    return PXR_NS::VtValue(parseExactValue<std::string>(value, typeName));
}

PXR_NS::VtValue makeStringArray(const AttributeValue& value, std::string_view typeName)
{
    const auto& vec = parseExactValue<std::vector<std::string>>(value, typeName);
    return PXR_NS::VtValue(PXR_NS::VtArray<std::string>(vec.begin(), vec.end()));
}

PXR_NS::VtValue makeToken(const AttributeValue& value, std::string_view typeName)
{
    return PXR_NS::VtValue(PXR_NS::TfToken(parseExactValue<std::string>(value, typeName)));
}

PXR_NS::VtValue makeTokenArray(const AttributeValue& value, std::string_view typeName)
{
    const auto& vec = parseExactValue<std::vector<std::string>>(value, typeName);
    PXR_NS::VtArray<PXR_NS::TfToken> array;
    array.reserve(vec.size());
    for (const auto& s : vec)
    {
        array.push_back(PXR_NS::TfToken(s));
    }
    return PXR_NS::VtValue(array);
}

PXR_NS::VtValue makeTimeCode(const AttributeValue& value, std::string_view typeName)
{
    return PXR_NS::VtValue(PXR_NS::SdfTimeCode(parseNumericScalar<double>(value, typeName)));
}

PXR_NS::VtValue makeTimeCodeArray(const AttributeValue& value, std::string_view typeName)
{
    const auto vec = parseNumericVector<double>(value, typeName);
    PXR_NS::VtArray<PXR_NS::SdfTimeCode> array;
    array.reserve(vec.size());
    for (double d : vec)
    {
        array.push_back(PXR_NS::SdfTimeCode(d));
    }
    return PXR_NS::VtValue(array);
}

template <typename T>
PXR_NS::VtValue makeNumericScalar(const AttributeValue& value, std::string_view typeName)
{
    return PXR_NS::VtValue(parseNumericScalar<T>(value, typeName));
}

template <typename T>
PXR_NS::VtValue makeNumericScalarArray(const AttributeValue& value, std::string_view typeName)
{
    const auto vec = parseNumericVector<T>(value, typeName);
    return PXR_NS::VtValue(PXR_NS::VtArray<T>(vec.begin(), vec.end()));
}

// GfVecNT scalar; ComponentT defaults to ScalarT (pass GfHalf for Vec*h)
template <typename GfVecT, typename ScalarT, int N, typename ComponentT = ScalarT>
PXR_NS::VtValue makeGfVector(const AttributeValue& value, std::string_view typeName)
{
    const auto v = parseNumericVector<ScalarT>(value, typeName);
    if (static_cast<int>(v.size()) != N)
    {
        throw std::invalid_argument("Expected " + std::to_string(N) + " elements for " + std::string(typeName));
    }
    if constexpr (N == 2)
    {
        return PXR_NS::VtValue(GfVecT(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1])));
    }
    else if constexpr (N == 3)
    {
        return PXR_NS::VtValue(
            GfVecT(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1]), static_cast<ComponentT>(v[2])));
    }
    else
    {
        return PXR_NS::VtValue(GfVecT(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1]),
                                      static_cast<ComponentT>(v[2]), static_cast<ComponentT>(v[3])));
    }
}

template <typename GfVecT, typename ScalarT, int N, typename ComponentT = ScalarT>
PXR_NS::VtValue makeGfVecArray(const AttributeValue& value, std::string_view typeName)
{
    const auto vecs = parseNestedNumericVector<ScalarT>(value, typeName);
    PXR_NS::VtArray<GfVecT> array;
    array.reserve(vecs.size());
    for (const auto& v : vecs)
    {
        if (static_cast<int>(v.size()) != N)
        {
            throw std::invalid_argument("Expected " + std::to_string(N) + " elements per entry for " +
                                        std::string(typeName));
        }
        if constexpr (N == 2)
        {
            array.push_back(GfVecT(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1])));
        }
        else if constexpr (N == 3)
        {
            array.push_back(
                GfVecT(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1]), static_cast<ComponentT>(v[2])));
        }
        else
        {
            array.push_back(GfVecT(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1]),
                                   static_cast<ComponentT>(v[2]), static_cast<ComponentT>(v[3])));
        }
    }
    return PXR_NS::VtValue(array);
}

// GfMatrixNd scalar; all USD matrices are double
template <typename GfMatrixT, int N>
PXR_NS::VtValue makeGfMatrix(const AttributeValue& value, std::string_view typeName)
{
    const auto v = parseNumericVector<double>(value, typeName);
    if (static_cast<int>(v.size()) != N * N)
    {
        throw std::invalid_argument("Expected " + std::to_string(N * N) + " elements (row-major) for " +
                                    std::string(typeName));
    }
    GfMatrixT m;
    for (int i = 0; i < N; ++i)
    {
        for (int j = 0; j < N; ++j)
        {
            m[i][j] = v[i * N + j];
        }
    }
    return PXR_NS::VtValue(m);
}

template <typename GfMatrixT, int N>
PXR_NS::VtValue makeGfMatrixArray(const AttributeValue& value, std::string_view typeName)
{
    const auto mats = parseNestedNumericVector<double>(value, typeName);
    PXR_NS::VtArray<GfMatrixT> array;
    array.reserve(mats.size());
    for (const auto& v : mats)
    {
        if (static_cast<int>(v.size()) != N * N)
        {
            throw std::invalid_argument("Expected " + std::to_string(N * N) + " elements (row-major) per " +
                                        std::string(typeName) + " entry");
        }
        GfMatrixT m;
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j)
            {
                m[i][j] = v[i * N + j];
            }
        }
        array.push_back(m);
    }
    return PXR_NS::VtValue(array);
}

// GfQuat scalar; input [ix, iy, iz, w], PXR ctor (real, imaginary)
template <typename GfQuatT, typename GfVec3T, typename ScalarT, typename ComponentT = ScalarT>
PXR_NS::VtValue makeGfQuaternion(const AttributeValue& value, std::string_view typeName)
{
    const auto v = parseNumericVector<ScalarT>(value, typeName);
    if (v.size() != 4)
    {
        throw std::invalid_argument("Expected 4 elements [ix, iy, iz, w] for " + std::string(typeName));
    }
    return PXR_NS::VtValue(
        GfQuatT(static_cast<ComponentT>(v[3]),
                GfVec3T(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1]), static_cast<ComponentT>(v[2]))));
}

template <typename GfQuatT, typename GfVec3T, typename ScalarT, typename ComponentT = ScalarT>
PXR_NS::VtValue makeGfQuatArray(const AttributeValue& value, std::string_view typeName)
{
    const auto quats = parseNestedNumericVector<ScalarT>(value, typeName);
    PXR_NS::VtArray<GfQuatT> array;
    array.reserve(quats.size());
    for (const auto& v : quats)
    {
        if (v.size() != 4)
        {
            throw std::invalid_argument("Expected 4 elements [ix, iy, iz, w] per " + std::string(typeName) + " entry");
        }
        array.push_back(GfQuatT(
            static_cast<ComponentT>(v[3]),
            GfVec3T(static_cast<ComponentT>(v[0]), static_cast<ComponentT>(v[1]), static_cast<ComponentT>(v[2]))));
    }
    return PXR_NS::VtValue(array);
}

// clang-format off
const std::unordered_map<
    std::string,
    std::function<PXR_NS::VtValue(const AttributeValue&, std::string_view)>> g_kAttributeWriters = {
    { "asset",          makeAsset },
    { "asset[]",        makeAssetArray },

    { "bool",           makeBool },
    { "bool[]",         makeBoolArray },

    { "double",         makeNumericScalar<double> },
    { "double[]",       makeNumericScalarArray<double> },

    { "float",          makeNumericScalar<float> },
    { "float[]",        makeNumericScalarArray<float> },

    { "half",           makeGfHalf },
    { "half[]",         makeGfHalfArray },

    { "int",            makeNumericScalar<int> },
    { "int[]",          makeNumericScalarArray<int> },

    { "int64",          makeNumericScalar<int64_t> },
    { "int64[]",        makeNumericScalarArray<int64_t> },

    { "uint",           makeNumericScalar<unsigned int> },
    { "uint[]",         makeNumericScalarArray<unsigned int> },

    { "uint64",         makeNumericScalar<uint64_t> },
    { "uint64[]",       makeNumericScalarArray<uint64_t> },

    { "uchar",          makeNumericScalar<unsigned char> },
    { "uchar[]",        makeNumericScalarArray<unsigned char> },

    { "string",         makeString },
    { "string[]",       makeStringArray },

    { "token",          makeToken },
    { "token[]",        makeTokenArray },

    { "timecode",       makeTimeCode },
    { "timecode[]",     makeTimeCodeArray },

    // GfVec2d
    { "double2",        makeGfVector<PXR_NS::GfVec2d, double, 2> },
    { "texCoord2d",     makeGfVector<PXR_NS::GfVec2d, double, 2> },
    { "double2[]",      makeGfVecArray<PXR_NS::GfVec2d, double, 2> },
    { "texCoord2d[]",   makeGfVecArray<PXR_NS::GfVec2d, double, 2> },

    // GfVec3d
    { "double3",        makeGfVector<PXR_NS::GfVec3d, double, 3> },
    { "color3d",        makeGfVector<PXR_NS::GfVec3d, double, 3> },
    { "normal3d",       makeGfVector<PXR_NS::GfVec3d, double, 3> },
    { "point3d",        makeGfVector<PXR_NS::GfVec3d, double, 3> },
    { "vector3d",       makeGfVector<PXR_NS::GfVec3d, double, 3> },
    { "texCoord3d",     makeGfVector<PXR_NS::GfVec3d, double, 3> },
    { "double3[]",      makeGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "color3d[]",      makeGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "normal3d[]",     makeGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "point3d[]",      makeGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "vector3d[]",     makeGfVecArray<PXR_NS::GfVec3d, double, 3> },
    { "texCoord3d[]",   makeGfVecArray<PXR_NS::GfVec3d, double, 3> },

    // GfVec4d
    { "double4",        makeGfVector<PXR_NS::GfVec4d, double, 4> },
    { "color4d",        makeGfVector<PXR_NS::GfVec4d, double, 4> },
    { "double4[]",      makeGfVecArray<PXR_NS::GfVec4d, double, 4> },
    { "color4d[]",      makeGfVecArray<PXR_NS::GfVec4d, double, 4> },

    // GfVec2f
    { "float2",         makeGfVector<PXR_NS::GfVec2f, float, 2> },
    { "texCoord2f",     makeGfVector<PXR_NS::GfVec2f, float, 2> },
    { "float2[]",       makeGfVecArray<PXR_NS::GfVec2f, float, 2> },
    { "texCoord2f[]",   makeGfVecArray<PXR_NS::GfVec2f, float, 2> },

    // GfVec3f
    { "float3",         makeGfVector<PXR_NS::GfVec3f, float, 3> },
    { "color3f",        makeGfVector<PXR_NS::GfVec3f, float, 3> },
    { "normal3f",       makeGfVector<PXR_NS::GfVec3f, float, 3> },
    { "point3f",        makeGfVector<PXR_NS::GfVec3f, float, 3> },
    { "vector3f",       makeGfVector<PXR_NS::GfVec3f, float, 3> },
    { "texCoord3f",     makeGfVector<PXR_NS::GfVec3f, float, 3> },
    { "float3[]",       makeGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "color3f[]",      makeGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "normal3f[]",     makeGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "point3f[]",      makeGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "vector3f[]",     makeGfVecArray<PXR_NS::GfVec3f, float, 3> },
    { "texCoord3f[]",   makeGfVecArray<PXR_NS::GfVec3f, float, 3> },

    // GfVec4f
    { "float4",         makeGfVector<PXR_NS::GfVec4f, float, 4> },
    { "color4f",        makeGfVector<PXR_NS::GfVec4f, float, 4> },
    { "float4[]",       makeGfVecArray<PXR_NS::GfVec4f, float, 4> },
    { "color4f[]",      makeGfVecArray<PXR_NS::GfVec4f, float, 4> },

    // GfVec2h
    { "half2",          makeGfVector<PXR_NS::GfVec2h, float, 2, PXR_NS::GfHalf> },
    { "texCoord2h",     makeGfVector<PXR_NS::GfVec2h, float, 2, PXR_NS::GfHalf> },
    { "half2[]",        makeGfVecArray<PXR_NS::GfVec2h, float, 2, PXR_NS::GfHalf> },
    { "texCoord2h[]",   makeGfVecArray<PXR_NS::GfVec2h, float, 2, PXR_NS::GfHalf> },

    // GfVec3h
    { "half3",          makeGfVector<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "color3h",        makeGfVector<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "normal3h",       makeGfVector<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "point3h",        makeGfVector<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "vector3h",       makeGfVector<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "texCoord3h",     makeGfVector<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "half3[]",        makeGfVecArray<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "color3h[]",      makeGfVecArray<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "normal3h[]",     makeGfVecArray<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "point3h[]",      makeGfVecArray<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "vector3h[]",     makeGfVecArray<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },
    { "texCoord3h[]",   makeGfVecArray<PXR_NS::GfVec3h, float, 3, PXR_NS::GfHalf> },

    // GfVec4h
    { "half4",          makeGfVector<PXR_NS::GfVec4h, float, 4, PXR_NS::GfHalf> },
    { "color4h",        makeGfVector<PXR_NS::GfVec4h, float, 4, PXR_NS::GfHalf> },
    { "half4[]",        makeGfVecArray<PXR_NS::GfVec4h, float, 4, PXR_NS::GfHalf> },
    { "color4h[]",      makeGfVecArray<PXR_NS::GfVec4h, float, 4, PXR_NS::GfHalf> },

    // GfVec2i
    { "int2",           makeGfVector<PXR_NS::GfVec2i, int, 2> },
    { "int2[]",         makeGfVecArray<PXR_NS::GfVec2i, int, 2> },

    // GfVec3i
    { "int3",           makeGfVector<PXR_NS::GfVec3i, int, 3> },
    { "int3[]",         makeGfVecArray<PXR_NS::GfVec3i, int, 3> },

    // GfVec4i
    { "int4",           makeGfVector<PXR_NS::GfVec4i, int, 4> },
    { "int4[]",         makeGfVecArray<PXR_NS::GfVec4i, int, 4> },

    // GfMatrix2d
    { "matrix2d",       makeGfMatrix<PXR_NS::GfMatrix2d, 2> },
    { "matrix2d[]",     makeGfMatrixArray<PXR_NS::GfMatrix2d, 2> },

    // GfMatrix3d
    { "matrix3d",       makeGfMatrix<PXR_NS::GfMatrix3d, 3> },
    { "matrix3d[]",     makeGfMatrixArray<PXR_NS::GfMatrix3d, 3> },

    // GfMatrix4d
    { "matrix4d",       makeGfMatrix<PXR_NS::GfMatrix4d, 4> },
    { "frame4d",        makeGfMatrix<PXR_NS::GfMatrix4d, 4> },
    { "matrix4d[]",     makeGfMatrixArray<PXR_NS::GfMatrix4d, 4> },
    { "frame4d[]",      makeGfMatrixArray<PXR_NS::GfMatrix4d, 4> },

    // GfQuatd
    { "quatd",          makeGfQuaternion<PXR_NS::GfQuatd, PXR_NS::GfVec3d, double> },
    { "quatd[]",        makeGfQuatArray<PXR_NS::GfQuatd, PXR_NS::GfVec3d, double> },

    // GfQuatf
    { "quatf",          makeGfQuaternion<PXR_NS::GfQuatf, PXR_NS::GfVec3f, float> },
    { "quatf[]",        makeGfQuatArray<PXR_NS::GfQuatf, PXR_NS::GfVec3f, float> },

    // GfQuath
    { "quath",          makeGfQuaternion<PXR_NS::GfQuath, PXR_NS::GfVec3h, float, PXR_NS::GfHalf> },
    { "quath[]",        makeGfQuatArray<PXR_NS::GfQuath, PXR_NS::GfVec3h, float, PXR_NS::GfHalf> },
};
// clang-format on

PXR_NS::GfMatrix4d getLocalTransform(const PXR_NS::UsdGeomXformable& xformable)
{
    PXR_NS::GfMatrix4d matrix(1.0);
    bool resetsXformStack = false;
    xformable.GetLocalTransformation(&matrix, &resetsXformStack, PXR_NS::UsdTimeCode::Default());
    return matrix;
}

} // namespace

int64_t getStageId(const PXR_NS::UsdStageRefPtr& stage)
{
    return static_cast<int64_t>(PXR_NS::UsdUtilsStageCache::Get().GetId(stage).ToLongInt());
}

PXR_NS::UsdStageRefPtr getStage(int64_t stageId, bool throwIfInvalid)
{
    PXR_NS::UsdStageCache& cache = PXR_NS::UsdUtilsStageCache::Get();
    PXR_NS::UsdStageCache::Id id = PXR_NS::UsdStageCache::Id::FromLongInt(stageId);
    PXR_NS::UsdStageRefPtr stage = cache.Find(id);
    if (!stage && throwIfInvalid)
    {
        throw std::invalid_argument("Invalid stage ID (" + std::to_string(stageId) + ")");
    }
    return stage;
}

PXR_NS::UsdPrim getPrimAtPath(const PXR_NS::UsdStageRefPtr& stage, const std::string& path, bool throwIfInvalid)
{
    if (!stage)
    {
        if (throwIfInvalid)
        {
            throw std::invalid_argument("Invalid stage");
        }
        return PXR_NS::UsdPrim();
    }
    if (!PXR_NS::SdfPath::IsValidPathString(path))
    {
        if (throwIfInvalid)
        {
            throw isaacsim::common::exceptions::PrimPathStringError(path);
        }
        return PXR_NS::UsdPrim();
    }
    PXR_NS::UsdPrim prim = stage->GetPrimAtPath(PXR_NS::SdfPath(path));
    if (throwIfInvalid && !prim.IsValid())
    {
        throw isaacsim::common::exceptions::PrimPathError(path);
    }
    return prim;
}

PXR_NS::UsdPrim getPrimAtPath(int64_t stageId, const std::string& path, bool throwIfInvalid)
{
    return getPrimAtPath(getStage(stageId, throwIfInvalid), path, throwIfInvalid);
}

AttributeValue toAttributeValue(const PXR_NS::VtValue& value, const std::string& typeName)
{
    const auto reader = g_kAttributeReaders.find(typeName);
    if (reader == g_kAttributeReaders.end())
    {
        throw std::invalid_argument("Unsupported value type: '" + typeName + "'");
    }
    return reader->second(value);
}

PXR_NS::VtValue toVtValue(const AttributeValue& value, const std::string& typeName)
{
    const auto writer = g_kAttributeWriters.find(typeName);
    if (writer == g_kAttributeWriters.end())
    {
        throw std::invalid_argument("Unsupported value type: '" + typeName + "'");
    }
    return writer->second(value, typeName);
}

AttributeValue getAttributeValue(const PXR_NS::UsdAttribute& attribute)
{
    PXR_NS::VtValue value;
    attribute.Get(&value);
    return toAttributeValue(value, attribute.GetTypeName().GetAsToken().GetString());
}

PXR_NS::UsdGeomXformable getXformableAtPath(int64_t stageId,
                                            const std::string& path,
                                            bool throwIfInvalid,
                                            bool throwIfXformOpOrderInvalid)
{
    PXR_NS::UsdGeomXformable xformable(getPrimAtPath(stageId, path, throwIfInvalid));
    if (!xformable)
    {
        if (throwIfInvalid)
        {
            throw std::invalid_argument("Prim at path '" + path + "' is not Xformable");
        }
    }
    if (throwIfXformOpOrderInvalid)
    {
        bool resetsXformStack = false;
        const std::vector<PXR_NS::UsdGeomXformOp> ops = xformable.GetOrderedXformOps(&resetsXformStack);
        if (ops.size() != 3 || ops[0].GetOpType() != PXR_NS::UsdGeomXformOp::TypeTranslate ||
            ops[1].GetOpType() != PXR_NS::UsdGeomXformOp::TypeOrient ||
            ops[2].GetOpType() != PXR_NS::UsdGeomXformOp::TypeScale)
        {
            std::string currentOps = "[";
            for (size_t i = 0; i < ops.size(); ++i)
            {
                if (i > 0)
                {
                    currentOps += ", ";
                }
                currentOps += ops[i].GetOpName().GetString();
            }
            currentOps += "]";
            throw std::invalid_argument(
                "Prim at path '" + path +
                "' does not have the canonical transform ops order [xformOp:translate, xformOp:orient, xformOp:scale] "
                "but instead has the following transform ops order: " +
                currentOps);
        }
    }
    return xformable;
}

PXR_NS::GfVec3d getXformLocalScale(const PXR_NS::UsdGeomXformable& xformable)
{
    PXR_NS::GfTransform transform(getLocalTransform(xformable));
    return transform.GetScale();
}

void setXformLocalScale(PXR_NS::UsdGeomXformable xformable, const PXR_NS::GfVec3d& scale)
{
    bool resetsXformStack = false;
    const std::vector<PXR_NS::UsdGeomXformOp> ops = xformable.GetOrderedXformOps(&resetsXformStack);
    ops[2].Set(scale);
}

std::pair<PXR_NS::GfVec3d, PXR_NS::GfQuatd> getXformLocalPose(const PXR_NS::UsdGeomXformable& xformable)
{
    PXR_NS::GfMatrix4d matrix = getLocalTransform(xformable);
    matrix.Orthonormalize();
    return { matrix.ExtractTranslation(), matrix.ExtractRotationQuat() };
}

void setXformLocalPose(PXR_NS::UsdGeomXformable xformable,
                       const std::optional<PXR_NS::GfVec3d>& translation,
                       const std::optional<PXR_NS::GfQuatd>& orientation)
{
    bool resetsXformStack = false;
    const std::vector<PXR_NS::UsdGeomXformOp> ops = xformable.GetOrderedXformOps(&resetsXformStack);
    if (translation.has_value())
    {
        ops[0].Set(*translation);
    }
    if (orientation.has_value())
    {
        ops[1].Set(orientation->GetNormalized());
    }
}

std::pair<PXR_NS::GfVec3d, PXR_NS::GfQuatd> getXformWorldPose(const PXR_NS::UsdGeomXformable& xformable)
{
    PXR_NS::GfMatrix4d matrix = xformable.ComputeLocalToWorldTransform(PXR_NS::UsdTimeCode::Default());
    matrix.Orthonormalize();
    return { matrix.ExtractTranslation(), matrix.ExtractRotationQuat() };
}

void setXformWorldPose(PXR_NS::UsdGeomXformable xformable,
                       const std::optional<PXR_NS::GfVec3d>& position,
                       const std::optional<PXR_NS::GfQuatd>& orientation)
{
    PXR_NS::GfMatrix4d worldMatrix = xformable.ComputeLocalToWorldTransform(PXR_NS::UsdTimeCode::Default());
    PXR_NS::GfTransform worldTransform(worldMatrix);
    if (position.has_value())
    {
        worldTransform.SetTranslation(*position);
    }
    if (orientation.has_value())
    {
        worldTransform.SetRotation(PXR_NS::GfRotation(orientation->GetNormalized()));
    }
    // Walk the full ancestor chain so that non-Xformable prims (e.g. Scope) that
    // inherit their world transform from above are handled correctly.
    PXR_NS::GfMatrix4d parentWorldMatrix(1.0);
    const PXR_NS::UsdPrim parent = xformable.GetPrim().GetParent();
    if (parent.IsValid() && !parent.IsPseudoRoot())
    {
        PXR_NS::UsdGeomXformCache xformCache(PXR_NS::UsdTimeCode::Default());
        parentWorldMatrix = xformCache.GetLocalToWorldTransform(parent);
    }
    bool resetsXformStack = false;
    const std::vector<PXR_NS::UsdGeomXformOp> ops = xformable.GetOrderedXformOps(&resetsXformStack);
    const PXR_NS::GfTransform localTransform(worldTransform.GetMatrix() * parentWorldMatrix.GetInverse());
    if (position.has_value())
    {
        ops[0].Set(localTransform.GetTranslation());
    }
    if (orientation.has_value())
    {
        ops[1].Set(localTransform.GetRotation().GetQuat());
    }
}

} // namespace details
} // namespace openusd
} // namespace usd
} // namespace isaacsim
