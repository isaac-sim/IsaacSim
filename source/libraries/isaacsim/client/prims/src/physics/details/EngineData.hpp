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

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{
namespace details
{

namespace array = isaacsim::common::array;

/**
 * @brief Read integer metadata shared by all wrapped entities, such as a count or an operation shape.
 * @return The integers of the first entity.
 */
std::vector<int64_t> readIntegerMetadata(const prims::Prim& prims, std::string_view name);

/**
 * @brief Expand optional indices into bounds-checked positions. Negative indices count from the end.
 * @param[in] indices Indices to expand. If omitted, every position is selected in order.
 * @param[in] count   Number of positions.
 * @param[in] label   Name of the indexed elements, used in error messages.
 * @return The positions.
 * @throws std::out_of_range if an index is out of range.
 */
std::vector<int64_t> resolveIndices(const std::optional<array::Array>& indices, int64_t count, const std::string& label);

/**
 * @brief Select columns (axis 1) of a batched array.
 * @param[in] data          Array of shape @c (N, C, ...).
 * @param[in] columnIndices Columns to select. If omitted, @p data is returned unchanged.
 * @param[in] label         Name of the indexed elements, used in error messages.
 * @return Array of shape @c (N, M, ...), where @c M is the number of selected columns.
 */
array::Array selectColumns(const array::Array& data,
                           const std::optional<array::Array>& columnIndices,
                           const std::string& label);

/**
 * @brief Select one component (axis 2) of a batched array.
 * @param[in] data      Array of shape @c (N, C, K).
 * @param[in] component Component to select, in @c [0, K).
 * @return Array of shape @c (N, C).
 */
array::Array selectComponent(const array::Array& data, int64_t component);

/**
 * @brief Write values into columns (axis 1) of a batched array, or into one component (axis 2) of those columns.
 * @details @p values is broadcast to @c (N, M, ...), or to @c (N, M) when a component is given, where @c M is the
 *          number of selected columns; an input holding exactly that many elements is reshaped instead. Values are
 *          cast to the dtype of @p destination. A @p destination that is not writeable is replaced by a copy first.
 * @param[in,out] destination   Array of shape @c (N, C, ...), or @c (N, C, K) when a component is given.
 * @param[in]     columnIndices Columns to write. If omitted, every column is written.
 * @param[in]     values        Values to write.
 * @param[in]     label         Name of the indexed elements, used in error messages.
 * @param[in]     component     Component to write. If omitted, whole columns are written.
 * @throws std::invalid_argument if @p destination has too few dimensions, or @p values cannot be broadcast.
 * @throws std::out_of_range if a column index is out of range.
 */
void scatterColumns(array::Array& destination,
                    const std::optional<array::Array>& columnIndices,
                    const array::Array& values,
                    const std::string& label,
                    const std::optional<int64_t>& component = std::nullopt);

/**
 * @brief Split an array along its last axis into the columns before and after @p index.
 * @details The parts are independent, C-contiguous copies, so they do not alias an engine read buffer that the
 *          next read reuses.
 * @pre @p data has at least one dimension, and @p index is not greater than its last dimension, as for the engine
 *      buffers split at fixed indices by the callers. The preconditions are not checked.
 */
std::vector<array::Array> splitArray(const array::Array& data, size_t index);

/**
 * @brief Join arrays that agree on every dimension but the last along their last axis.
 * @details The arrays may have any layout, and are transferred to the device of the first array, which is where the
 *          result is allocated.
 * @pre @p arrays is not empty, and its arrays share a dtype and every dimension but the last, as the parts that
 *      @ref splitArray returns or freshly built @c (N, 3) components do. The preconditions are not checked.
 */
array::Array joinArrays(const std::vector<array::Array>& arrays);

/** @brief Write world positions, xyzw orientations, or both as rows of 3, 4, or 7 components. */
void writeWorldPoseField(const prims::Prim& prims,
                         const std::string& field,
                         int64_t count,
                         const std::optional<array::Array>& positions,
                         const std::optional<array::Array>& orientations,
                         const std::optional<array::Array>& indices,
                         const std::string& rotationFormat);

/**
 * @brief Read a context field and split its last axis at @p splitIndex, such as a pose into position and
 *        orientation.
 * @details The field is read in an engine's layout, with rows of @p rowShape, also where the context holds it as a
 *          flat scalar array per prim, such as a `float[]` attribute.
 * @param[in] rowShape      Shape of one row, such as `{7}` for a pose; a -1 stands for any number of columns, as in
 *                          `{-1, 7}` for link poses.
 * @param[in] columnIndices Columns (axis 1) to select from each part, such as links. If omitted, all are returned.
 * @param[in] label         Name of the indexed columns, used in error messages.
 * @param[in] columnCountName Name of the context metadata holding the number of columns, such as
 *                            `articulation:num-links`, checked where the columns come from a flat array per prim. If
 *                            empty, any number is accepted.
 * @return The parts before and after @p splitIndex.
 * @throws interfaces::StatusError if the context cannot supply the field, or its rows do not have @p rowShape or the
 *         number of columns in @p columnCountName.
 */
std::tuple<array::Array, array::Array> readSplitField(const prims::Prim& prims,
                                                      std::string_view name,
                                                      const std::vector<int64_t>& rowShape,
                                                      size_t splitIndex,
                                                      const std::optional<array::Array>& indices,
                                                      const std::optional<array::Array>& columnIndices = std::nullopt,
                                                      const std::string& label = "",
                                                      std::string_view columnCountName = {});

/**
 * @brief Overwrite the defined parts of a context field split at @p splitIndex, keeping the current values of the
 *        others.
 * @details The parts are laid out as readSplitField() reads them, and the field is written in the layout the context
 *          read it in.
 * @param[in] rowShape      Shape of one row, as for readSplitField().
 * @param[in] first         Values of the part before @p splitIndex. Optional.
 * @param[in] second        Values of the part after @p splitIndex. Optional.
 * @param[in] columnIndices Columns (axis 1) to write, such as links. If omitted, all are written.
 * @param[in] label         Name of the indexed columns, used in error messages.
 * @param[in] columnCountName Name of the metadata holding the number of columns, as for readSplitField().
 * @throws interfaces::StatusError if the context cannot supply the field, or a selected row does not have
 *         @p rowShape or the number of columns in @p columnCountName.
 */
void writeSplitField(const prims::Prim& prims,
                     std::string_view name,
                     const std::vector<int64_t>& rowShape,
                     size_t splitIndex,
                     const std::optional<array::Array>& first,
                     const std::optional<array::Array>& second,
                     const std::optional<array::Array>& indices,
                     const std::optional<array::Array>& columnIndices = std::nullopt,
                     const std::string& label = "",
                     std::string_view columnCountName = {});

/**
 * @brief Reorder quaternions from the context's @c xyzw order to the requested order.
 * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz".
 */
array::Array fromXyzw(const array::Array& orientations, const std::string& rotationFormat);

/**
 * @brief Reorder quaternions from the given order to the context's @c xyzw order.
 * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz".
 */
array::Array toXyzw(const array::Array& orientations, const std::string& rotationFormat);

} // namespace details
} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
