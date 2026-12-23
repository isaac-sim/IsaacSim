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

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <ovstage/ovstage.h>

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

/**
 * @brief Native storage of an attribute value type.
 * @details Native reads fold an element's components into its lanes, so `float3` is `{kDLFloat, 32, 3}`.
 */
struct ValueType
{
    /**
     * @brief Element type, with the components of one element as lanes.
     */
    DLDataType dtype;

    /**
     * @brief Native value semantic.
     */
    ovstage_attribute_semantic_t semantic;

    /**
     * @brief True for an array value per prim.
     */
    bool array;

    /**
     * @brief True for dictionary ids of `string` text under a declared name; only reads set it.
     */
    bool stringIds = false;
};

/**
 * @brief Find the native storage of a type name.
 * @details Accepts the OV Sim Data API spelling (`float3_array`) and the USD spelling (`float3[]`). The USD
 * `pathExpression` type is accepted too. `opaque` has no native storage of its own.
 * @param[in] name Type name.
 * @return The storage, or no value for an unknown or unsupported name.
 */
std::optional<ValueType> findValueType(std::string_view name);

/**
 * @brief Name a native storage in OV Sim Data API spelling, such as `color3f` or `token_array`.
 * @details Path expressions and relationship targets are named as strings, as the API carries paths. A `uint64`
 * without a semantic has no name: USD population stores `string` values the same way, as dictionary ids; a read names
 * the ids of a declared string name (ValueType::stringIds) `string`. A role
 * without a matching USD type, such as a two-component point, falls back to its underlying type.
 * @param[in] type Native storage; byte strings must already say whether they hold an array.
 * @return The name, or no value when native storage cannot tell the type.
 */
std::optional<std::string> nameValueType(const ValueType& type);

/**
 * @brief Name a native storage in USD spelling, such as `color3f[]` or `pathExpression`.
 * @param[in] type Native storage.
 * @return The USD value type name, or no value for a layout without one.
 */
std::optional<std::string> usdValueTypeName(const ValueType& type);

/**
 * @brief Remove a semantic role from an OV Sim Data API type name: `color3f` is `float3` and `frame4d_array` is
 * `matrix4d_array`.
 * @param[in] name Type name in OV Sim Data API spelling.
 * @return The underlying type name, or @p name itself when it has no role.
 */
std::string underlyingTypeName(std::string_view name);

/**
 * @brief Name a value type in OV Sim Data API spelling, the spelling of a type record.
 * @details Accepts what findValueType() accepts and replaces a USD `[]` array suffix with `_array`, so `float3[]` is
 * `float3_array` and `color3f` stays `color3f`.
 * @param[in] name Type name in OV Sim Data API or USD spelling.
 * @return The name, or no value for a name findValueType() does not know.
 */
std::optional<std::string> apiTypeName(std::string_view name);

/** @brief Suffix of the attribute that records the declared type of an attribute without a value. */
inline constexpr std::string_view g_kTypeRecordSuffix = "-type";

/**
 * @brief Check whether an attribute can carry a type record.
 * @details Names that start with `usd-` belong to prim structure, and names with a `-` could not be told apart from
 * another attribute's record, so neither has one.
 * @param[in] attribute Attribute name.
 * @return True for a nonempty name that neither starts with `usd-` nor contains `-`.
 */
bool hasTypeRecord(std::string_view attribute);

/**
 * @brief Name the type record of an attribute: the attribute name followed by g_kTypeRecordSuffix.
 * @param[in] attribute Attribute name, for which hasTypeRecord() is true.
 * @return The record name.
 */
std::string typeRecordName(std::string_view attribute);

/**
 * @brief Check whether a name is the type record of an attribute that can carry one.
 * @param[in] name Attribute name.
 * @return True when @p name ends in g_kTypeRecordSuffix and hasTypeRecord() is true for the rest.
 */
bool isTypeRecordName(std::string_view name);

/** @brief Name of the USD attribute that population can store in a pinned layout. */
inline constexpr std::string_view g_kExtentAttribute = "extent";

/**
 * @brief Check whether a stored value is an extent in the layout the rendering domain pins.
 * @details OVStage population stores a prim's USD `float3[]` `extent` as its two points, minimum then maximum, in
 * one fixed row of six doubles, the type the rendering domain populates it in, so that both domains agree on a
 * shared stage. No USD value type has six components, so this layout of `extent` identifies the pin; an extent
 * stored in any other layout, such as `float3[]`, is not pinned.
 * @param[in] attribute Attribute name.
 * @param[in] stored Native storage of the value.
 * @return True for `extent` stored as six fixed doubles.
 */
bool isPinnedExtent(std::string_view attribute, const ValueType& stored);

/**
 * @brief Native storage a pinned extent is presented in: USD `float3[]`, the type USD declares for `extent`.
 * @return The storage of a `float3[]` value.
 */
ValueType pinnedExtentType();

/**
 * @brief Convert stored rows of a pinned extent to the values USD reads: two float points per row.
 * @param[in] stored Rows of six doubles each, of shape (rows, 6), on any device.
 * @return Contiguous CPU float32 values of shape (rows, 2, 3).
 * @throws std::invalid_argument When @p stored does not hold six doubles per row.
 */
common::array::Array presentPinnedExtent(const common::array::Array& stored);

/**
 * @brief Convert extent values to the stored layout of a pinned extent, narrowing their precision as it needs.
 * @details Takes the points as USD reads them, of shape (rows, 2, 3), or the stored form, of shape (rows, 6), in
 * any numeric element type, converted to doubles.
 * @param[in] values Values to store, on any device.
 * @param[in] rowCount Number of prims written.
 * @return Contiguous CPU float64 rows of shape (rows, 6).
 * @throws std::invalid_argument When @p values are not numbers of one of those shapes for @p rowCount rows.
 */
common::array::Array storePinnedExtent(const common::array::Array& values, size_t rowCount);

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
