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

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>
#include <google/protobuf/repeated_field.h>
#include <google/protobuf/repeated_ptr_field.h>
#include <google/protobuf/unknown_field_set.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utf8_validity.h>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

namespace
{

namespace array = common::array;
namespace interfaces = common::interfaces;
namespace protobuf = google::protobuf;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using Kind = array::Dtype::Kind;

/** @brief How the values of a structural type are carried. */
enum class Form
{
    eNumber, ///< Numbers, one or several components per value.
    eText, ///< One string per value.
    eOpaque, ///< Binary data, which attribute values cannot hold.
};

/**
 * @brief A structural type of the protocol: the type a `packed_<name>` field, or `packed_<name>_array` for an array
 * value per prim, carries.
 */
struct StructuralType
{
    std::string_view name; ///< Type name, which is also the suffix of its packed field.
    Form form; ///< How values are carried.
    Kind kind; ///< Element type of numeric values.
    size_t components; ///< Numbers per value.
};

constexpr std::array<StructuralType, 32> g_kStructuralTypes{ {
    { "bool", Form::eNumber, Kind::eBool, 1 },        { "uchar", Form::eNumber, Kind::eUInt8, 1 },
    { "int", Form::eNumber, Kind::eInt32, 1 },        { "uint", Form::eNumber, Kind::eUInt32, 1 },
    { "int64", Form::eNumber, Kind::eInt64, 1 },      { "uint64", Form::eNumber, Kind::eUInt64, 1 },
    { "half", Form::eNumber, Kind::eFloat16, 1 },     { "float", Form::eNumber, Kind::eFloat32, 1 },
    { "double", Form::eNumber, Kind::eFloat64, 1 },   { "timecode", Form::eNumber, Kind::eFloat64, 1 },
    { "float2", Form::eNumber, Kind::eFloat32, 2 },   { "float3", Form::eNumber, Kind::eFloat32, 3 },
    { "float4", Form::eNumber, Kind::eFloat32, 4 },   { "double2", Form::eNumber, Kind::eFloat64, 2 },
    { "double3", Form::eNumber, Kind::eFloat64, 3 },  { "double4", Form::eNumber, Kind::eFloat64, 4 },
    { "int2", Form::eNumber, Kind::eInt32, 2 },       { "int3", Form::eNumber, Kind::eInt32, 3 },
    { "int4", Form::eNumber, Kind::eInt32, 4 },       { "half2", Form::eNumber, Kind::eFloat16, 2 },
    { "half3", Form::eNumber, Kind::eFloat16, 3 },    { "half4", Form::eNumber, Kind::eFloat16, 4 },
    { "quatf", Form::eNumber, Kind::eFloat32, 4 },    { "quatd", Form::eNumber, Kind::eFloat64, 4 },
    { "quath", Form::eNumber, Kind::eFloat16, 4 },    { "matrix2d", Form::eNumber, Kind::eFloat64, 4 },
    { "matrix3d", Form::eNumber, Kind::eFloat64, 9 }, { "matrix4d", Form::eNumber, Kind::eFloat64, 16 },
    { "string", Form::eText, Kind::eUInt8, 1 },       { "token", Form::eText, Kind::eUInt8, 1 },
    { "asset", Form::eText, Kind::eUInt8, 1 },        { "opaque", Form::eOpaque, Kind::eUInt8, 1 },
} };

/** @brief Semantic roles of the OV Sim Data API over floating-point tuples, with their component count. */
constexpr std::array<std::pair<std::string_view, size_t>, 7> g_kRoles{ {
    { "point3", 3 },
    { "vector3", 3 },
    { "normal3", 3 },
    { "color3", 3 },
    { "color4", 4 },
    { "texCoord2", 2 },
    { "texCoord3", 3 },
} };

/** @brief A type name resolved to its structural type. */
struct ResolvedType
{
    const StructuralType* type; ///< Structural type.
    bool array; ///< True for an array value per prim.
    std::optional<std::string> semantic; ///< Semantic type name, when it differs from the structural one.
};

interfaces::Status failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Status{ code, std::move(message), {} };
}

interfaces::Status invalid(std::string message)
{
    return failure(interfaces::StatusCode::eInvalidArgument, std::move(message));
}

interfaces::Status unsupported(std::string message)
{
    return failure(interfaces::StatusCode::eNotSupported, std::move(message));
}

const StructuralType* findStructural(std::string_view name)
{
    for (const auto& type : g_kStructuralTypes)
    {
        if (type.name == name)
        {
            return &type;
        }
    }
    return nullptr;
}

const StructuralType& structuralOfKind(Kind kind)
{
    for (const auto& type : g_kStructuralTypes)
    {
        // `double` precedes `timecode`, so untyped doubles stay doubles.
        if (type.form == Form::eNumber && type.components == 1 && type.kind == kind)
        {
            return type;
        }
    }
    throw unsupported("The World State protocol has no " + array::Dtype(kind).toString() + " values");
}

bool removeSuffix(std::string_view& text, std::string_view suffix)
{
    if (text.size() < suffix.size() || text.substr(text.size() - suffix.size()) != suffix)
    {
        return false;
    }
    text.remove_suffix(suffix.size());
    return true;
}

/** @brief Resolve an OV Sim Data API type name, such as `float3`, `color3f_array` or `frame4d`. */
std::optional<ResolvedType> resolveName(std::string_view name)
{
    std::string_view base = name;
    const bool isArray = removeSuffix(base, "_array");
    if (const auto* type = findStructural(base))
    {
        return ResolvedType{ type, isArray, std::nullopt };
    }
    if (base == "frame4d")
    {
        return ResolvedType{ findStructural("matrix4d"), isArray, std::string(name) };
    }
    if (base.empty())
    {
        return std::nullopt;
    }
    const char precision = base.back();
    base.remove_suffix(1);
    const std::string_view scalar = precision == 'h' ? "half" :
                                    precision == 'f' ? "float" :
                                    precision == 'd' ? "double" :
                                                       "";
    for (const auto& [role, components] : g_kRoles)
    {
        if (!scalar.empty() && role == base)
        {
            const auto structural = std::string(scalar) + std::to_string(components);
            return ResolvedType{ findStructural(structural), isArray, std::string(name) };
        }
    }
    return std::nullopt;
}

/**
 * @brief Resolve the type name of values to encode.
 * @details Also accepts the spellings an OVStage world-state write accepts: the USD array suffix `[]`, and
 * `pathExpression`, which OVStage reads back as `string`.
 */
ResolvedType resolveDeclared(const std::string& name)
{
    std::string_view base = name;
    const bool usdArray = removeSuffix(base, "[]");
    std::string spelled(base == "pathExpression" || base == "pathExpression_array" ?
                            "string" + std::string(base.substr(std::string_view("pathExpression").size())) :
                            std::string(base));
    if (usdArray)
    {
        spelled += "_array";
    }
    auto resolved = resolveName(spelled);
    if (!resolved)
    {
        throw invalid("Unknown value type '" + name + "'");
    }
    if (resolved->type->form == Form::eOpaque)
    {
        throw unsupported("Attribute values cannot hold opaque data");
    }
    return *std::move(resolved);
}

/** @brief The packed field of a column that carries a structural type. */
const protobuf::FieldDescriptor* packedField(const ResolvedType& type)
{
    const std::string name = "packed_" + std::string(type.type->name) + (type.array ? "_array" : "");
    const auto* field = wire::ValueColumn::descriptor()->FindFieldByName(name);
    if (!field)
    {
        throw failure(interfaces::StatusCode::eInternalError, "The World State protocol has no field " + name);
    }
    return field;
}

/** @brief The repeated `values` field that every packed and per-prim array message declares first. */
const protobuf::FieldDescriptor* valuesField(const protobuf::Message& message)
{
    return message.GetDescriptor()->FindFieldByNumber(1);
}

// ---------------------------------------------------------------------------
// Numeric packed fields
// ---------------------------------------------------------------------------

/** @brief Numbers stored as @p T that travel as a repeated field of @p Wire numbers. */
template <typename T, typename Wire>
struct Scalar
{
};

/** @brief Values of @p N numbers stored as @p T that travel as a message with a @p Wire field per component. */
template <typename T, typename Message, typename Wire, size_t N>
struct Tuple
{
    std::array<Wire (Message::*)() const, N> get; ///< Component getters, in component order.
    std::array<void (Message::*)(Wire), N> set; ///< Component setters, in component order.
};

/** @brief Matrices of @p N doubles that travel as a message holding its entries in one repeated field. */
template <size_t N>
struct Matrix
{
};

constexpr Tuple<float, wire::Vec2f, float, 2> g_kVec2f{ { &wire::Vec2f::x, &wire::Vec2f::y },
                                                        { &wire::Vec2f::set_x, &wire::Vec2f::set_y } };
constexpr Tuple<float, wire::Vec3f, float, 3> g_kVec3f{ { &wire::Vec3f::x, &wire::Vec3f::y, &wire::Vec3f::z },
                                                        { &wire::Vec3f::set_x, &wire::Vec3f::set_y,
                                                          &wire::Vec3f::set_z } };
constexpr Tuple<float, wire::Vec4f, float, 4> g_kVec4f{
    { &wire::Vec4f::x, &wire::Vec4f::y, &wire::Vec4f::z, &wire::Vec4f::w },
    { &wire::Vec4f::set_x, &wire::Vec4f::set_y, &wire::Vec4f::set_z, &wire::Vec4f::set_w }
};
constexpr Tuple<double, wire::Vec2d, double, 2> g_kVec2d{ { &wire::Vec2d::x, &wire::Vec2d::y },
                                                          { &wire::Vec2d::set_x, &wire::Vec2d::set_y } };
constexpr Tuple<double, wire::Vec3d, double, 3> g_kVec3d{ { &wire::Vec3d::x, &wire::Vec3d::y, &wire::Vec3d::z },
                                                          { &wire::Vec3d::set_x, &wire::Vec3d::set_y,
                                                            &wire::Vec3d::set_z } };
constexpr Tuple<double, wire::Vec4d, double, 4> g_kVec4d{
    { &wire::Vec4d::x, &wire::Vec4d::y, &wire::Vec4d::z, &wire::Vec4d::w },
    { &wire::Vec4d::set_x, &wire::Vec4d::set_y, &wire::Vec4d::set_z, &wire::Vec4d::set_w }
};
constexpr Tuple<int32_t, wire::Vec2i, int32_t, 2> g_kVec2i{ { &wire::Vec2i::x, &wire::Vec2i::y },
                                                            { &wire::Vec2i::set_x, &wire::Vec2i::set_y } };
constexpr Tuple<int32_t, wire::Vec3i, int32_t, 3> g_kVec3i{ { &wire::Vec3i::x, &wire::Vec3i::y, &wire::Vec3i::z },
                                                            { &wire::Vec3i::set_x, &wire::Vec3i::set_y,
                                                              &wire::Vec3i::set_z } };
constexpr Tuple<int32_t, wire::Vec4i, int32_t, 4> g_kVec4i{
    { &wire::Vec4i::x, &wire::Vec4i::y, &wire::Vec4i::z, &wire::Vec4i::w },
    { &wire::Vec4i::set_x, &wire::Vec4i::set_y, &wire::Vec4i::set_z, &wire::Vec4i::set_w }
};
// Half values travel as their raw bit pattern in uint32 fields.
constexpr Tuple<uint16_t, wire::Vec2h, uint32_t, 2> g_kVec2h{ { &wire::Vec2h::x, &wire::Vec2h::y },
                                                              { &wire::Vec2h::set_x, &wire::Vec2h::set_y } };
constexpr Tuple<uint16_t, wire::Vec3h, uint32_t, 3> g_kVec3h{ { &wire::Vec3h::x, &wire::Vec3h::y, &wire::Vec3h::z },
                                                              { &wire::Vec3h::set_x, &wire::Vec3h::set_y,
                                                                &wire::Vec3h::set_z } };
constexpr Tuple<uint16_t, wire::Vec4h, uint32_t, 4> g_kVec4h{
    { &wire::Vec4h::x, &wire::Vec4h::y, &wire::Vec4h::z, &wire::Vec4h::w },
    { &wire::Vec4h::set_x, &wire::Vec4h::set_y, &wire::Vec4h::set_z, &wire::Vec4h::set_w }
};
constexpr Tuple<float, wire::Quatf, float, 4> g_kQuatf{
    { &wire::Quatf::i, &wire::Quatf::j, &wire::Quatf::k, &wire::Quatf::r },
    { &wire::Quatf::set_i, &wire::Quatf::set_j, &wire::Quatf::set_k, &wire::Quatf::set_r }
};
constexpr Tuple<double, wire::Quatd, double, 4> g_kQuatd{
    { &wire::Quatd::i, &wire::Quatd::j, &wire::Quatd::k, &wire::Quatd::r },
    { &wire::Quatd::set_i, &wire::Quatd::set_j, &wire::Quatd::set_k, &wire::Quatd::set_r }
};
constexpr Tuple<uint16_t, wire::Quath, uint32_t, 4> g_kQuath{
    { &wire::Quath::i, &wire::Quath::j, &wire::Quath::k, &wire::Quath::r },
    { &wire::Quath::set_i, &wire::Quath::set_j, &wire::Quath::set_k, &wire::Quath::set_r }
};

/** @brief The accessors of one packed field of a column. */
template <typename Packed>
struct Arm
{
    const Packed& (wire::ValueColumn::*get)() const; ///< Reads the packed field.
    Packed* (wire::ValueColumn::*mutate)(); ///< Sets the packed field, making it the column's encoding.
};

template <typename Packed>
constexpr Arm<Packed> arm(const Packed& (wire::ValueColumn::*get)() const, Packed* (wire::ValueColumn::*mutate)())
{
    return Arm<Packed>{ get, mutate };
}

/**
 * @brief Call @p visit with the accessors of a numeric packed field, how its values travel, and whether it holds an
 * array value per prim.
 * @details The element type of each case is the one g_kStructuralTypes gives the field's structural type.
 */
template <typename Visit>
void visitNumbers(wire::ValueColumn::PackedCase field, Visit&& visit)
{
    using Column = wire::ValueColumn;
    const std::false_type one;
    const std::true_type many;
    switch (field)
    {
    case Column::kPackedBool:
        return visit(arm(&Column::packed_bool, &Column::mutable_packed_bool), Scalar<uint8_t, bool>{}, one);
    case Column::kPackedUchar:
        return visit(arm(&Column::packed_uchar, &Column::mutable_packed_uchar), Scalar<uint8_t, uint32_t>{}, one);
    case Column::kPackedInt:
        return visit(arm(&Column::packed_int, &Column::mutable_packed_int), Scalar<int32_t, int32_t>{}, one);
    case Column::kPackedUint:
        return visit(arm(&Column::packed_uint, &Column::mutable_packed_uint), Scalar<uint32_t, uint32_t>{}, one);
    case Column::kPackedInt64:
        return visit(arm(&Column::packed_int64, &Column::mutable_packed_int64), Scalar<int64_t, int64_t>{}, one);
    case Column::kPackedUint64:
        return visit(arm(&Column::packed_uint64, &Column::mutable_packed_uint64), Scalar<uint64_t, uint64_t>{}, one);
    case Column::kPackedHalf:
        return visit(arm(&Column::packed_half, &Column::mutable_packed_half), Scalar<uint16_t, uint32_t>{}, one);
    case Column::kPackedFloat:
        return visit(arm(&Column::packed_float, &Column::mutable_packed_float), Scalar<float, float>{}, one);
    case Column::kPackedDouble:
        return visit(arm(&Column::packed_double, &Column::mutable_packed_double), Scalar<double, double>{}, one);
    case Column::kPackedTimecode:
        return visit(arm(&Column::packed_timecode, &Column::mutable_packed_timecode), Scalar<double, double>{}, one);
    case Column::kPackedFloat2:
        return visit(arm(&Column::packed_float2, &Column::mutable_packed_float2), g_kVec2f, one);
    case Column::kPackedFloat3:
        return visit(arm(&Column::packed_float3, &Column::mutable_packed_float3), g_kVec3f, one);
    case Column::kPackedFloat4:
        return visit(arm(&Column::packed_float4, &Column::mutable_packed_float4), g_kVec4f, one);
    case Column::kPackedDouble2:
        return visit(arm(&Column::packed_double2, &Column::mutable_packed_double2), g_kVec2d, one);
    case Column::kPackedDouble3:
        return visit(arm(&Column::packed_double3, &Column::mutable_packed_double3), g_kVec3d, one);
    case Column::kPackedDouble4:
        return visit(arm(&Column::packed_double4, &Column::mutable_packed_double4), g_kVec4d, one);
    case Column::kPackedInt2:
        return visit(arm(&Column::packed_int2, &Column::mutable_packed_int2), g_kVec2i, one);
    case Column::kPackedInt3:
        return visit(arm(&Column::packed_int3, &Column::mutable_packed_int3), g_kVec3i, one);
    case Column::kPackedInt4:
        return visit(arm(&Column::packed_int4, &Column::mutable_packed_int4), g_kVec4i, one);
    case Column::kPackedHalf2:
        return visit(arm(&Column::packed_half2, &Column::mutable_packed_half2), g_kVec2h, one);
    case Column::kPackedHalf3:
        return visit(arm(&Column::packed_half3, &Column::mutable_packed_half3), g_kVec3h, one);
    case Column::kPackedHalf4:
        return visit(arm(&Column::packed_half4, &Column::mutable_packed_half4), g_kVec4h, one);
    case Column::kPackedQuatf:
        return visit(arm(&Column::packed_quatf, &Column::mutable_packed_quatf), g_kQuatf, one);
    case Column::kPackedQuatd:
        return visit(arm(&Column::packed_quatd, &Column::mutable_packed_quatd), g_kQuatd, one);
    case Column::kPackedQuath:
        return visit(arm(&Column::packed_quath, &Column::mutable_packed_quath), g_kQuath, one);
    case Column::kPackedMatrix2D:
        return visit(arm(&Column::packed_matrix2d, &Column::mutable_packed_matrix2d), Matrix<4>{}, one);
    case Column::kPackedMatrix3D:
        return visit(arm(&Column::packed_matrix3d, &Column::mutable_packed_matrix3d), Matrix<9>{}, one);
    case Column::kPackedMatrix4D:
        return visit(arm(&Column::packed_matrix4d, &Column::mutable_packed_matrix4d), Matrix<16>{}, one);
    case Column::kPackedBoolArray:
        return visit(arm(&Column::packed_bool_array, &Column::mutable_packed_bool_array), Scalar<uint8_t, bool>{}, many);
    case Column::kPackedUcharArray:
        return visit(
            arm(&Column::packed_uchar_array, &Column::mutable_packed_uchar_array), Scalar<uint8_t, uint32_t>{}, many);
    case Column::kPackedIntArray:
        return visit(arm(&Column::packed_int_array, &Column::mutable_packed_int_array), Scalar<int32_t, int32_t>{}, many);
    case Column::kPackedUintArray:
        return visit(
            arm(&Column::packed_uint_array, &Column::mutable_packed_uint_array), Scalar<uint32_t, uint32_t>{}, many);
    case Column::kPackedInt64Array:
        return visit(
            arm(&Column::packed_int64_array, &Column::mutable_packed_int64_array), Scalar<int64_t, int64_t>{}, many);
    case Column::kPackedUint64Array:
        return visit(arm(&Column::packed_uint64_array, &Column::mutable_packed_uint64_array),
                     Scalar<uint64_t, uint64_t>{}, many);
    case Column::kPackedHalfArray:
        return visit(
            arm(&Column::packed_half_array, &Column::mutable_packed_half_array), Scalar<uint16_t, uint32_t>{}, many);
    case Column::kPackedFloatArray:
        return visit(arm(&Column::packed_float_array, &Column::mutable_packed_float_array), Scalar<float, float>{}, many);
    case Column::kPackedDoubleArray:
        return visit(
            arm(&Column::packed_double_array, &Column::mutable_packed_double_array), Scalar<double, double>{}, many);
    case Column::kPackedTimecodeArray:
        return visit(arm(&Column::packed_timecode_array, &Column::mutable_packed_timecode_array),
                     Scalar<double, double>{}, many);
    case Column::kPackedFloat2Array:
        return visit(arm(&Column::packed_float2_array, &Column::mutable_packed_float2_array), g_kVec2f, many);
    case Column::kPackedFloat3Array:
        return visit(arm(&Column::packed_float3_array, &Column::mutable_packed_float3_array), g_kVec3f, many);
    case Column::kPackedFloat4Array:
        return visit(arm(&Column::packed_float4_array, &Column::mutable_packed_float4_array), g_kVec4f, many);
    case Column::kPackedDouble2Array:
        return visit(arm(&Column::packed_double2_array, &Column::mutable_packed_double2_array), g_kVec2d, many);
    case Column::kPackedDouble3Array:
        return visit(arm(&Column::packed_double3_array, &Column::mutable_packed_double3_array), g_kVec3d, many);
    case Column::kPackedDouble4Array:
        return visit(arm(&Column::packed_double4_array, &Column::mutable_packed_double4_array), g_kVec4d, many);
    case Column::kPackedInt2Array:
        return visit(arm(&Column::packed_int2_array, &Column::mutable_packed_int2_array), g_kVec2i, many);
    case Column::kPackedInt3Array:
        return visit(arm(&Column::packed_int3_array, &Column::mutable_packed_int3_array), g_kVec3i, many);
    case Column::kPackedInt4Array:
        return visit(arm(&Column::packed_int4_array, &Column::mutable_packed_int4_array), g_kVec4i, many);
    case Column::kPackedHalf2Array:
        return visit(arm(&Column::packed_half2_array, &Column::mutable_packed_half2_array), g_kVec2h, many);
    case Column::kPackedHalf3Array:
        return visit(arm(&Column::packed_half3_array, &Column::mutable_packed_half3_array), g_kVec3h, many);
    case Column::kPackedHalf4Array:
        return visit(arm(&Column::packed_half4_array, &Column::mutable_packed_half4_array), g_kVec4h, many);
    case Column::kPackedQuatfArray:
        return visit(arm(&Column::packed_quatf_array, &Column::mutable_packed_quatf_array), g_kQuatf, many);
    case Column::kPackedQuatdArray:
        return visit(arm(&Column::packed_quatd_array, &Column::mutable_packed_quatd_array), g_kQuatd, many);
    case Column::kPackedQuathArray:
        return visit(arm(&Column::packed_quath_array, &Column::mutable_packed_quath_array), g_kQuath, many);
    case Column::kPackedMatrix2DArray:
        return visit(arm(&Column::packed_matrix2d_array, &Column::mutable_packed_matrix2d_array), Matrix<4>{}, many);
    case Column::kPackedMatrix3DArray:
        return visit(arm(&Column::packed_matrix3d_array, &Column::mutable_packed_matrix3d_array), Matrix<9>{}, many);
    case Column::kPackedMatrix4DArray:
        return visit(arm(&Column::packed_matrix4d_array, &Column::mutable_packed_matrix4d_array), Matrix<16>{}, many);
    default:
        throw failure(interfaces::StatusCode::eInternalError,
                      "Value column field " + std::to_string(static_cast<int>(field)) + " carries no numbers");
    }
}

template <typename T>
T load(const std::byte* source)
{
    T value;
    std::memcpy(&value, source, sizeof(T));
    return value;
}

template <typename T>
void store(std::byte* target, T value)
{
    std::memcpy(target, &value, sizeof(T));
}

/** @brief Read a number that travels as @p Wire into its storage type, which may hold fewer bits. */
template <typename T, typename Wire>
T narrow(Wire value, std::string_view typeName)
{
    if constexpr (std::is_integral_v<T> && !std::is_same_v<Wire, bool> && sizeof(T) < sizeof(Wire))
    {
        // uchar and half travel in uint32 fields, as 0-255 and as a raw 16-bit pattern.
        if (value > std::numeric_limits<T>::max())
        {
            throw invalid("A '" + std::string(typeName) + "' value " + std::to_string(value) + " is out of range");
        }
    }
    return static_cast<T>(value);
}

// ---------------------------------------------------------------------------
// Encoding
// ---------------------------------------------------------------------------

/** @brief The size a repeated field reaches after @p count more entries, which protobuf counts as an `int`. */
int grownSize(int size, size_t count)
{
    if (count > static_cast<size_t>(std::numeric_limits<int>::max() - size))
    {
        throw unsupported("A value column holds at most " + std::to_string(std::numeric_limits<int>::max()) +
                          " entries per field");
    }
    return size + static_cast<int>(count);
}

/** @brief Append @p count numbers stored contiguously at @p source. */
template <typename T, typename Wire>
void put(protobuf::RepeatedField<Wire>& field, Scalar<T, Wire> /*how*/, const std::byte* source, size_t count)
{
    field.Reserve(grownSize(field.size(), count));
    // Fill the new entries through one pointer; adding them one at a time stores the field's size after every entry,
    // which keeps the compiler from vectorizing the copy of a large array such as an image.
    Wire* const target = field.AddNAlreadyReserved(static_cast<int>(count));
    for (size_t index = 0; index < count; ++index)
    {
        const T value = load<T>(source + index * sizeof(T));
        // Booleans are stored as bytes.
        target[index] = std::is_same_v<Wire, bool> ? Wire(value != 0) : static_cast<Wire>(value);
    }
}

/** @brief Append @p count values of @p N numbers each, stored contiguously at @p source. */
template <typename T, typename Message, typename Wire, size_t N>
void put(protobuf::RepeatedPtrField<Message>& field,
         const Tuple<T, Message, Wire, N>& tuple,
         const std::byte* source,
         size_t count)
{
    field.Reserve(grownSize(field.size(), count));
    for (size_t index = 0; index < count; ++index)
    {
        auto* value = field.Add();
        for (size_t component = 0; component < N; ++component)
        {
            (value->*tuple.set[component])(static_cast<Wire>(load<T>(source + (index * N + component) * sizeof(T))));
        }
    }
}

/** @brief Append @p count matrices of @p N doubles each, stored contiguously at @p source. */
template <typename Message, size_t N>
void put(protobuf::RepeatedPtrField<Message>& field, Matrix<N> /*how*/, const std::byte* source, size_t count)
{
    field.Reserve(grownSize(field.size(), count));
    for (size_t index = 0; index < count; ++index)
    {
        auto& entries = *field.Add()->mutable_values();
        entries.Reserve(static_cast<int>(N));
        for (size_t entry = 0; entry < N; ++entry)
        {
            entries.AddAlreadyReserved(load<double>(source + (index * N + entry) * sizeof(double)));
        }
    }
}

size_t product(const std::vector<int64_t>& shape, size_t first)
{
    size_t result = 1;
    for (size_t axis = first; axis < shape.size(); ++axis)
    {
        result *= static_cast<size_t>(shape[axis]);
    }
    return result;
}

void encodeNumbers(const interfaces::Values& values, const array::Array& input, wire::ValueColumn& column)
{
    const auto host = input.toDevice(array::Device::Cpu()).contiguous();
    const Kind kind = host.dtype().kind();
    const auto shape = host.shape().shape();
    ResolvedType type{};
    if (const auto& name = values.getTypeName())
    {
        type = resolveDeclared(*name);
        if (type.type->form != Form::eNumber)
        {
            throw invalid("Values of type '" + *name + "' must be text");
        }
        if (type.type->kind != kind)
        {
            throw invalid("Values of type '" + *name + "' have " + host.dtype().toString() + " elements");
        }
    }
    else
    {
        // As an untyped OVStage world-state write: a number per prim is a scalar, a row of numbers an array.
        if (shape.size() > 2)
        {
            throw invalid("Values of rank " + std::to_string(shape.size()) + " must name their type");
        }
        type = ResolvedType{ &structuralOfKind(kind), shape.size() == 2, std::nullopt };
    }

    const size_t rows = shape.empty() ? 1 : static_cast<size_t>(shape[0]);
    const size_t perRow = shape.empty() ? 1 : product(shape, 1);
    const size_t components = type.type->components;
    // As OVStage accepts on write, an array value per prim may hold its elements flattened into one axis, and a
    // one-component array of one element per prim may omit that axis.
    if (type.array ? perRow % components != 0 : perRow != components)
    {
        throw invalid("Values of shape " + host.shape().toString() + " do not hold one " +
                      (values.getTypeName() ? "'" + *values.getTypeName() + "'" : std::string("untyped")) +
                      " value per prim");
    }

    const size_t length = type.array ? perRow / components : 1;
    const size_t itemSize = host.dtype().size();
    const auto* data = static_cast<const std::byte*>(host.data());
    visitNumbers(
        static_cast<wire::ValueColumn::PackedCase>(packedField(type)->number()),
        [&](auto access, const auto& how, auto isArray)
        {
            auto& field = *(column.*access.mutate)()->mutable_values();
            if constexpr (decltype(isArray)::value)
            {
                field.Reserve(grownSize(0, rows));
                for (size_t row = 0; row < rows; ++row)
                {
                    put(*field.Add()->mutable_values(), how, data + row * length * components * itemSize, length);
                }
            }
            else
            {
                put(field, how, data, rows);
            }
        });
    if (type.semantic)
    {
        column.set_type_name(*type.semantic);
    }
}

/** @brief Check that a string can travel in a protocol `string` field, which must hold UTF-8. */
const std::string& utf8(const std::string& text)
{
    if (!utf8_range::IsStructurallyValid(text))
    {
        throw invalid("Text values must be UTF-8");
    }
    return text;
}

void encodeText(const interfaces::Values& values, const interfaces::Values::Storage& storage, wire::ValueColumn& column)
{
    const auto* list = std::get_if<interfaces::Values::StringList>(&storage);
    const auto* nested = std::get_if<interfaces::Values::NestedStringList>(&storage);
    const auto* single = std::get_if<std::string>(&storage);
    const bool isArray = nested != nullptr;
    ResolvedType type{ findStructural("string"), isArray, std::nullopt };
    if (const auto& name = values.getTypeName())
    {
        type = resolveDeclared(*name);
        if (type.type->form != Form::eText)
        {
            throw invalid("Values of type '" + *name + "' must be numeric");
        }
        if (type.array != isArray)
        {
            throw invalid("Values of type '" + *name + "' must hold " +
                          (type.array ? "a list of strings" : "one string") + " per prim");
        }
    }

    auto* packed = column.GetReflection()->MutableMessage(&column, packedField(type));
    const auto* reflection = packed->GetReflection();
    const auto* field = valuesField(*packed);
    if (single)
    {
        reflection->AddString(packed, field, utf8(*single));
    }
    else if (list)
    {
        for (const auto& value : *list)
        {
            reflection->AddString(packed, field, utf8(value));
        }
    }
    else
    {
        for (const auto& row : *nested)
        {
            auto* strings = reflection->AddMessage(packed, field);
            const auto* elements = valuesField(*strings);
            for (const auto& value : row)
            {
                strings->GetReflection()->AddString(strings, elements, utf8(value));
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Decoding
// ---------------------------------------------------------------------------

/** @brief Read every number of @p field, stored contiguously at @p target. */
template <typename T, typename Wire>
void take(const protobuf::RepeatedField<Wire>& field, Scalar<T, Wire> /*how*/, std::string_view typeName, std::byte* target)
{
    if constexpr (std::is_same_v<T, Wire>)
    {
        if (!field.empty())
        {
            std::memcpy(target, field.data(), static_cast<size_t>(field.size()) * sizeof(T));
        }
    }
    else
    {
        const Wire* const values = field.data();
        const size_t count = static_cast<size_t>(field.size());
        if constexpr (std::is_integral_v<T> && !std::is_same_v<Wire, bool> && sizeof(T) < sizeof(Wire))
        {
            // The largest value of an unsigned storage type has every bit set, so a value is out of range exactly when
            // it sets a higher bit. One pass over all values checks that; the per-value check below names the value.
            static_assert(std::is_unsigned_v<T> && std::is_unsigned_v<Wire>);
            Wire bits = 0;
            for (size_t index = 0; index < count; ++index)
            {
                bits |= values[index];
            }
            if (bits > std::numeric_limits<T>::max())
            {
                for (size_t index = 0; index < count; ++index)
                {
                    narrow<T>(values[index], typeName);
                }
            }
        }
        for (size_t index = 0; index < count; ++index)
        {
            store(target + index * sizeof(T), static_cast<T>(values[index]));
        }
    }
}

/** @brief Read every value of @p field as @p N contiguous numbers, stored contiguously at @p target. */
template <typename T, typename Message, typename Wire, size_t N>
void take(const protobuf::RepeatedPtrField<Message>& field,
          const Tuple<T, Message, Wire, N>& tuple,
          std::string_view typeName,
          std::byte* target)
{
    for (int index = 0; index < field.size(); ++index)
    {
        const auto& value = field.Get(index);
        std::byte* row = target + static_cast<size_t>(index) * N * sizeof(T);
        for (size_t component = 0; component < N; ++component)
        {
            store(row + component * sizeof(T), narrow<T>((value.*tuple.get[component])(), typeName));
        }
    }
}

/** @brief Read every matrix of @p field as @p N contiguous doubles, stored contiguously at @p target. */
template <typename Message, size_t N>
void take(const protobuf::RepeatedPtrField<Message>& field, Matrix<N> /*how*/, std::string_view typeName, std::byte* target)
{
    for (int index = 0; index < field.size(); ++index)
    {
        const auto& entries = field.Get(index).values();
        if (static_cast<size_t>(entries.size()) != N)
        {
            throw invalid("A '" + std::string(typeName) + "' value has " + std::to_string(entries.size()) +
                          " entries instead of " + std::to_string(N));
        }
        std::memcpy(target + static_cast<size_t>(index) * N * sizeof(double), entries.data(), N * sizeof(double));
    }
}

array::Array decodeNumbers(const wire::ValueColumn& column, const ResolvedType& type)
{
    const array::Dtype dtype(type.type->kind);
    const size_t itemSize = dtype.size();
    const size_t components = type.type->components;
    std::optional<array::Array> result;
    visitNumbers(
        column.packed_case(),
        [&](auto access, const auto& how, auto isArray)
        {
            const auto& field = (column.*access.get)().values();
            const auto rows = static_cast<size_t>(field.size());
            size_t length = 1;
            if constexpr (decltype(isArray)::value)
            {
                length = rows == 0 ? 0 : static_cast<size_t>(field.Get(0).values_size());
                for (const auto& list : field)
                {
                    if (static_cast<size_t>(list.values_size()) != length)
                    {
                        throw unsupported("Array values of different lengths cannot be held as one numeric array");
                    }
                }
            }
            const size_t rowBytes = length * components * itemSize;
            const size_t capacity = rows * rowBytes;
            std::shared_ptr<std::byte[]> buffer(new std::byte[capacity]);
            if constexpr (decltype(isArray)::value)
            {
                for (size_t row = 0; row < rows; ++row)
                {
                    take(field.Get(static_cast<int>(row)).values(), how, type.type->name, buffer.get() + row * rowBytes);
                }
            }
            else
            {
                take(field, how, type.type->name, buffer.get());
            }

            std::vector<int64_t> shape{ static_cast<int64_t>(rows) };
            if constexpr (decltype(isArray)::value)
            {
                shape.push_back(static_cast<int64_t>(length));
            }
            if (components > 1)
            {
                shape.push_back(static_cast<int64_t>(components));
            }
            result = array::Array::fromBuffer(std::move(buffer), capacity, array::Shape(shape), dtype);
        });
    return *std::move(result);
}

interfaces::Values::Storage decodeText(const protobuf::Message& packed, bool isArray)
{
    const auto* reflection = packed.GetReflection();
    const auto* field = valuesField(packed);
    const int rows = reflection->FieldSize(packed, field);
    if (!isArray)
    {
        interfaces::Values::StringList result;
        result.reserve(static_cast<size_t>(rows));
        for (int row = 0; row < rows; ++row)
        {
            result.push_back(reflection->GetRepeatedString(packed, field, row));
        }
        return result;
    }
    interfaces::Values::NestedStringList result;
    result.reserve(static_cast<size_t>(rows));
    for (int row = 0; row < rows; ++row)
    {
        const auto& list = reflection->GetRepeatedMessage(packed, field, row);
        const auto* elements = valuesField(list);
        const int count = list.GetReflection()->FieldSize(list, elements);
        auto& strings = result.emplace_back();
        strings.reserve(static_cast<size_t>(count));
        for (int element = 0; element < count; ++element)
        {
            strings.push_back(list.GetReflection()->GetRepeatedString(list, elements, element));
        }
    }
    return result;
}

interfaces::Values decode(const wire::ValueColumn& column)
{
    if (column.packed_case() == wire::ValueColumn::PACKED_NOT_SET)
    {
        if (column.GetReflection()->GetUnknownFields(column).field_count() > 0)
        {
            throw unsupported("The value column uses an encoding this protocol revision does not define");
        }
        throw invalid("The value column holds no values");
    }
    // The oneof case of a set field is its field number.
    const auto* field = wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(column.packed_case()));
    std::string_view name = field->name();
    name.remove_prefix(std::string_view("packed_").size());
    const bool isArray = removeSuffix(name, "_array");
    ResolvedType type{ findStructural(name), isArray, std::nullopt };
    if (!type.type)
    {
        throw failure(interfaces::StatusCode::eInternalError, "No structural type for " + std::string(field->name()));
    }
    if (type.type->form == Form::eOpaque)
    {
        throw unsupported("Attribute values cannot hold opaque data");
    }
    std::string typeName = std::string(type.type->name) + (isArray ? "_array" : "");
    if (column.has_type_name())
    {
        // A semantic type this library does not know reads as its structural type, as for a reader without
        // semantic support.
        if (const auto semantic = resolveName(column.type_name()))
        {
            if (semantic->type != type.type || semantic->array != isArray)
            {
                throw invalid("Semantic type '" + column.type_name() + "' does not describe a '" + typeName + "' column");
            }
            typeName = column.type_name();
        }
    }

    interfaces::Values values(interfaces::Values::StringList{});
    if (type.type->form == Form::eText)
    {
        values.getStorage() = decodeText(column.GetReflection()->GetMessage(column, field), isArray);
    }
    else
    {
        values.getStorage() = decodeNumbers(column, type);
    }
    values.setTypeName(std::move(typeName));
    return values;
}

} // namespace

interfaces::Result<void> encodeValues(const interfaces::Values& values, wire::ValueColumn& column)
{
    column.Clear();
    try
    {
        const auto& storage = values.getStorage();
        if (const auto* numbers = std::get_if<array::Array>(&storage))
        {
            encodeNumbers(values, *numbers, column);
        }
        else if (std::holds_alternative<interfaces::Values::ArrayList>(storage))
        {
            throw unsupported("Multi-array values have no World State encoding");
        }
        else
        {
            encodeText(values, storage, column);
        }
        return {};
    }
    catch (interfaces::Status& status)
    {
        column.Clear();
        return interfaces::Unexpected(std::move(status));
    }
    catch (const std::exception& error)
    {
        column.Clear();
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInternalError, error.what()));
    }
}

interfaces::Result<interfaces::Values> decodeValues(const wire::ValueColumn& column)
{
    try
    {
        return decode(column);
    }
    catch (interfaces::Status& status)
    {
        return interfaces::Unexpected(std::move(status));
    }
    catch (const std::exception& error)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInternalError, error.what()));
    }
}

interfaces::Result<interfaces::Values> decodeWrittenValues(const wire::ValueColumn& column)
{
    auto values = decodeValues(column);
    if (!values || column.has_type_name())
    {
        return values;
    }
    // The name of the arm encodeValues() gives untyped values of this storage: the plain type of their element, as an
    // array for a row of numbers.
    std::optional<std::string> plain;
    const auto& storage = values.getValue().getStorage();
    if (const auto* numbers = std::get_if<array::Array>(&storage); numbers && numbers->ndim() <= 2)
    {
        for (const auto& type : g_kStructuralTypes)
        {
            if (type.form == Form::eNumber && type.components == 1 && type.kind == numbers->dtype().kind())
            {
                plain = std::string(type.name) + (numbers->ndim() == 2 ? "_array" : "");
                break;
            }
        }
    }
    else if (std::holds_alternative<interfaces::Values::StringList>(storage))
    {
        plain = "string";
    }
    else if (std::holds_alternative<interfaces::Values::NestedStringList>(storage))
    {
        plain = "string_array";
    }
    if (plain && values.getValue().getTypeName() == plain)
    {
        values.getValue().setTypeName(std::nullopt);
    }
    return values;
}

interfaces::Result<void> encodeRows(const std::vector<array::Array>& rows,
                                    const std::optional<std::string>& typeName,
                                    wire::ValueColumn& column)
{
    column.Clear();
    for (const auto& row : rows)
    {
        // One prim: the row with a leading prim axis.
        std::vector<int64_t> shape{ 1 };
        const auto& rowShape = row.shape().shape();
        shape.insert(shape.end(), rowShape.begin(), rowShape.end());
        interfaces::Values one(row.reshape(array::Shape(shape)));
        one.setTypeName(typeName);
        wire::ValueColumn encoded;
        if (auto done = encodeValues(one, encoded); !done)
        {
            column.Clear();
            return done;
        }
        if (auto appended = appendRows(encoded, { 0 }, column); !appended)
        {
            column.Clear();
            return appended;
        }
    }
    return {};
}

std::optional<std::string> nameRowType(const array::Array& row)
{
    const auto& shape = row.shape().shape();
    if (shape.size() != 2)
    {
        return std::nullopt;
    }
    const Kind kind = row.dtype().kind();
    for (const auto& type : g_kStructuralTypes)
    {
        // The first match is the plain type, before a quaternion or a matrix of as many components, which decode alike.
        if (type.form == Form::eNumber && type.kind == kind && type.components == static_cast<size_t>(shape[1]))
        {
            return std::string(type.name) + "[]";
        }
    }
    return std::nullopt;
}

namespace
{

/** Rows of one shape share a decoded array, viewed per row; a row larger than this keeps a copy of its own. */
constexpr size_t g_kMaxSharedRowBytes = 64 * 1024;
/** Largest column, in encoded bytes, that decodes as one array; a larger one decodes in parts of about this size. */
constexpr size_t g_kMaxSharedDecodeBytes = 8 * 1024 * 1024;

interfaces::Result<std::vector<array::Array>> decodeRowsAtOnce(const wire::ValueColumn& column)
{
    const int count = rowCount(column);
    std::vector<array::Array> rows;
    rows.reserve(static_cast<size_t>(count));
    // Rows of one shape decode as one array, split into a view per row. A large row keeps a copy of its own, so holding
    // it does not hold the whole column.
    if (auto dense = decodeValues(column))
    {
        auto* numbers = std::get_if<array::Array>(&dense.getValue().getStorage());
        if (numbers && numbers->ndim() >= 1 && numbers->shape()[0] == count)
        {
            const bool shared = count == 0 || numbers->nbytes() / static_cast<size_t>(count) <= g_kMaxSharedRowBytes;
            for (int row = 0; row < count; ++row)
            {
                auto view = numbers->at(row);
                if (view.ndim() == 0)
                {
                    view = view.reshape(array::Shape({ 1 })); // a scalar is one element
                }
                rows.push_back(shared ? std::move(view) : view.copy());
            }
            return rows;
        }
    }
    for (int row = 0; row < count; ++row)
    {
        wire::ValueColumn one;
        if (auto appended = appendRows(column, { row }, one); !appended)
        {
            return interfaces::Unexpected(std::move(appended.getError()));
        }
        auto decoded = decodeValues(one);
        if (!decoded)
        {
            return interfaces::Unexpected(std::move(decoded.getError()));
        }
        const auto* numbers = std::get_if<array::Array>(&decoded.getValue().getStorage());
        if (!numbers)
        {
            return interfaces::Unexpected(failure(interfaces::StatusCode::eNotSupported, "Text values have no rows"));
        }
        // Without the prim axis; a scalar is one element.
        const std::vector<int64_t> full = numbers->shape().shape();
        std::vector<int64_t> shape(full.begin() + 1, full.end());
        if (shape.empty())
        {
            shape.push_back(1);
        }
        rows.push_back(numbers->reshape(array::Shape(shape)));
    }
    return rows;
}

} // namespace

interfaces::Result<std::vector<array::Array>> decodeRows(const wire::ValueColumn& column)
{
    // One decoded array of tens of megabytes costs more to allocate and fill than decoding the rows in parts, so a
    // large column decodes in parts of about g_kMaxSharedDecodeBytes, each shared by its rows.
    const int count = rowCount(column);
    const size_t encoded = column.ByteSizeLong();
    if (count <= 1 || encoded <= g_kMaxSharedDecodeBytes)
    {
        return decodeRowsAtOnce(column);
    }
    const auto rowsPerPart = static_cast<int>(
        std::max<size_t>(1, g_kMaxSharedDecodeBytes / std::max<size_t>(1, encoded / static_cast<size_t>(count))));
    std::vector<array::Array> rows;
    rows.reserve(static_cast<size_t>(count));
    std::vector<int> indices;
    for (int first = 0; first < count; first += rowsPerPart)
    {
        const int last = std::min(count, first + rowsPerPart);
        indices.resize(static_cast<size_t>(last - first));
        std::iota(indices.begin(), indices.end(), first);
        wire::ValueColumn part;
        if (auto appended = appendRows(column, indices, part); !appended)
        {
            return interfaces::Unexpected(std::move(appended.getError()));
        }
        auto decoded = decodeRowsAtOnce(part);
        if (!decoded)
        {
            return decoded;
        }
        for (auto& row : decoded.getValue())
        {
            rows.push_back(std::move(row));
        }
    }
    return rows;
}

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
