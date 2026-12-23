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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Export.h>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @brief Encode attribute values as a World State value column, one entry per prim.
 * @details Values that name their type are encoded as that type; a semantic type, such as `color3f` or
 * `point3f_array`, is encoded as its underlying structural type, such as `float3`, with the column's `type_name` set
 * to the semantic name. Values without a type name are encoded by their storage, following the rule
 * isaacsim::usd::ovstage::WorldState applies to an untyped write: one number per prim is a scalar, a row of numbers
 * per prim is a scalar array, a string per prim is a `string` and a list of strings per prim is a `string_array`.
 * As for that write, type names may also use the USD array suffix `[]`, and `pathExpression` is encoded as `string`.
 * Untyped `uint64` values are encoded as numbers; an OVStage read returns USD strings and tokens that way too, so
 * name text types before encoding values read from a populated stage. The untyped rule is the one OVStage applies to
 * a new attribute. A structural type name is not set in `type_name`, so such a column is the same as for untyped
 * values: decodeValues() names it with its structural type, untyped `[N, 3]` floats as `float_array`, which a `float3`
 * attribute rejects, and decodeWrittenValues() leaves it untyped. Set `type_name` for a structural type that the
 * reader must check.
 *
 * Numeric values must have one row per prim, as isaacsim::usd::ovstage::WorldState reads them: a scalar is `[N]`,
 * a tuple or quaternion `[N, k]`, a matrix `[N, k * k]` or `[N, k, k]`, and an array value per prim adds an element
 * axis after the prim axis, such as `[N, length, 3]` for `float3_array`; the elements of an array value may also be
 * flattened into that axis, as `[N, length * 3]`. Rows are never broadcast or split: a column carries no prim
 * count, so send one row per prim even where OVStage would broadcast a value to an existing attribute. Every array
 * value of a column therefore has the same length. A zero-dimensional array is one row: one scalar, or one array of one
 * element for a one-component array type. Quaternions keep their storage order, the imaginary components followed by
 * the real one, which is the component order of the protocol. CUDA values are copied to the host.
 *
 * @param[in] values Values to encode.
 * @param[out] column Column to replace; it is cleared first, and is left cleared when encoding fails.
 * @return Success; StatusCode::eNotSupported for multi-array values, opaque values, or an element type the protocol
 * cannot carry, such as `int16`; or StatusCode::eInvalidArgument for an unknown type name, values whose storage,
 * element type or shape does not match their type name, or text that is not UTF-8.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<void> encodeValues(
    const common::interfaces::Values& values, nvidia::omniverse::simulation::worldstate::v1::ValueColumn& column);

/**
 * @brief Decode a World State value column into attribute values, one per prim.
 * @details The result has the layout encodeValues() accepts and names its type: the column's semantic `type_name`
 * when it has one this library knows, otherwise the structural type of the column. A semantic name this library does
 * not know is dropped in favor of the structural type, as the protocol allows a reader without semantic support to
 * do. Text columns decode to one string, or one list of strings, per prim. Unlike an OVStage read, which leaves
 * `uint64` values unnamed, a `uint64` column is named `uint64`, as the protocol states its type.
 *
 * @param[in] column Column to decode.
 * @return The values; StatusCode::eNotSupported for an opaque column, a column whose encoding this protocol revision
 * does not define, or array values of different lengths, which numeric values cannot hold; or
 * StatusCode::eInvalidArgument for a column without values, a matrix with the wrong number of entries, a `uchar` or
 * `half` value outside its 8 or 16 bits, or a semantic type name whose underlying type differs from the column's.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<common::interfaces::Values> decodeValues(
    const nvidia::omniverse::simulation::worldstate::v1::ValueColumn& column);

/**
 * @brief Decode a written World State value column as its writer gave it: untyped unless the writer named a type.
 * @details Decodes as decodeValues() does, except that a column without `type_name` in the arm encodeValues() gives
 * untyped values, `packed_<element>` or `packed_<element>_array` of a one-component type for numbers and
 * `packed_string` or `packed_string_array` for text, decodes without a type name, as host code writes such values.
 * The arm's name would declare a type the writer never named, which a stored matrix, tuple, role or token refuses
 * during a run. Any other arm, such as a tuple, a tuple array, a matrix, `timecode`, `token` or `asset`, keeps its
 * name, which carries more than the values' layout, and so does a type the column names that this library knows, also
 * a structural one; an unknown semantic name decodes as the structural type, as for decodeValues(). A
 * tuple array keeps its name also when the writer inferred it from the values' shape, as nameRowType() names untyped
 * numbers of rank three, as the wire cannot tell the two apart; so a participant's client infers no name, as a
 * refusal would fail its step.
 *
 * @param[in] column Column a client or participant wrote.
 * @return The values; or the failure of decodeValues().
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<common::interfaces::Values> decodeWrittenValues(
    const nvidia::omniverse::simulation::worldstate::v1::ValueColumn& column);

/**
 * @brief Encode numeric rows of possibly different shapes into a World State value column, one row per prim.
 * @details Each row is encoded as encodeValues() encodes one prim's value with @p typeName, so rows of an array type
 * may have different lengths, which the protocol's per-prim array values carry. A row of rank zero or one element of
 * a scalar type is a scalar.
 *
 * @param[in] rows Rows, one per prim, as isaacsim::common::interfaces::AttributeTable holds them.
 * @param[in] typeName Declared type of every row, or no value for the structural type of each row.
 * @param[out] column Column to replace; it is cleared first, and is left cleared when encoding fails.
 * @return Success, or the failure of encodeValues() for a row; StatusCode::eInvalidArgument if the rows encode to
 * different types.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<void> encodeRows(
    const std::vector<common::array::Array>& rows,
    const std::optional<std::string>& typeName,
    nvidia::omniverse::simulation::worldstate::v1::ValueColumn& column);

/**
 * @brief Name the structural type that carries a row of numbers without a declared type in the row's own shape.
 * @details encodeRows() without a type name carries a row of rank zero or one as a scalar or an array of numbers, and
 * needs a name for a row of a higher rank. A row of shape (K, C) is an array of K values of C components, such as
 * `float3[]` for float32 (K, 3), `matrix4d[]` for float64 (K, 16), as matrices decode, and `int[]` for int32 (K, 1),
 * which decodes without its unit axis.
 *
 * @param[in] row Row of one prim, as isaacsim::common::interfaces::AttributeTable holds it.
 * @return The type name, with the USD array suffix; no value for a row of a rank other than two, or one that no
 * structural type carries, such as int64 tuples.
 */
ISAACSIM_PROTOCOL_OVSIM_API std::optional<std::string> nameRowType(const common::array::Array& row);

/**
 * @brief Decode a numeric World State value column into one array per prim, each with its own shape.
 * @details Each prim's value decodes as decodeValues() decodes a column of that one prim, without the prim axis; a
 * scalar is one element, `[1]`. Unlike decodeValues(), array values of different lengths decode.
 *
 * @param[in] column Column to decode.
 * @return The rows; StatusCode::eNotSupported for a text column, or the failure of decodeValues() for a row.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<std::vector<common::array::Array>> decodeRows(
    const nvidia::omniverse::simulation::worldstate::v1::ValueColumn& column);

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
