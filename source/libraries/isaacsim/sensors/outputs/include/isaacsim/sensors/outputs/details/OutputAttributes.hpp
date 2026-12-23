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

/**
 * @file
 * @brief Names of the runtime attributes that hold the current result of a sensor output on its RenderVar, which the
 * sensor participant writes and readOutputFrames() reads.
 *
 * @details
 * Each RenderVar that a sensor publishes to carries one current frame. The publication service owns the common frame
 * attributes under `sensor:frame:`. The fields of the AOV that the RenderVar requests are under
 * `sensor:output:<sourceName>:`. A field stores its values in a `value` attribute and, when native storage does not
 * keep its dimensions, its logical shape in a `shape` attribute.
 */

#pragma once

#include <isaacsim/sensors/outputs/Export.h>

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace isaacsim
{
namespace sensors
{
namespace outputs
{
namespace details
{

/** @brief Version of the output attribute contract, stored in #g_kFrameSchemaVersionAttribute. */
inline constexpr uint32_t g_kOutputSchemaVersion = 1;

/** @brief uint32: version of the output attribute contract. */
inline constexpr char g_kFrameSchemaVersionAttribute[] = "sensor:frame:schemaVersion";

/**
 * @brief bool: whether the current frame is a complete, valid measurement.
 *
 * @details False after a failed measurement, a frame that fails validation, or a reset. When it is false, only
 * #g_kFrameIdAttribute and this attribute are meaningful.
 */
inline constexpr char g_kFrameValidAttribute[] = "sensor:frame:valid";

/**
 * @brief uint64: identity of the current publication.
 *
 * @details The publication service increases it by one for each publication of the stream, including invalidations.
 * It does not restart while the participant publishes the stream, and it resumes from the value on the stage when a
 * participant starts.
 */
inline constexpr char g_kFrameIdAttribute[] = "sensor:frame:frameId";

/** @brief int64: start of the measurement, in simulation nanoseconds. */
inline constexpr char g_kFrameStartTimeAttribute[] = "sensor:frame:frameStartTime";

/** @brief int64: end of the measurement, in simulation nanoseconds. */
inline constexpr char g_kFrameEndTimeAttribute[] = "sensor:frame:frameEndTime";

/** @brief Prefix of the AOV field attributes. */
inline constexpr char g_kOutputPrefix[] = "sensor:output:";

/** @brief Suffix of the attribute that holds the values of a field. */
inline constexpr char g_kValueSuffix[] = "value";

/** @brief Suffix of the int64 array attribute that holds the logical dimensions of a field. */
inline constexpr char g_kShapeSuffix[] = "shape";

/**
 * @brief The `shape` value of a field that has no data in the current frame.
 *
 * @details A shape attribute that holds the single dimension `-1` marks missing data. It is metadata, not a tensor
 * dimension. A valid empty field instead has at least one zero dimension, such as `[0, 3]`.
 */
inline constexpr int64_t g_kMissingDimension = -1;

/**
 * @brief Encode a source or field name as one attribute namespace component.
 *
 * @details
 * A name that is a valid identifier (an ASCII letter or underscore, then ASCII letters, digits, or underscores) and
 * does not start with `_e_` is its own encoding. Any other name is encoded as `_e_` followed by the lowercase
 * hexadecimal digits of its bytes. decodeName() reverses the encoding.
 *
 * @param[in] name Name to encode. It may be empty.
 *
 * @return The namespace component.
 */
ISAACSIM_SENSORS_OUTPUTS_API std::string encodeName(std::string_view name);

/**
 * @brief Decode a namespace component that encodeName() produced.
 *
 * @param[in] component Namespace component.
 *
 * @return The name, or no value if @p component is not an encoding that encodeName() can produce.
 */
ISAACSIM_SENSORS_OUTPUTS_API std::optional<std::string> decodeName(std::string_view component);

/**
 * @brief Name the attribute of one AOV field.
 *
 * @details
 * The attribute is `sensor:output:<sourceName>:<field>:<suffix>`, with both names encoded by encodeName(). An empty
 * @p field names the field of a simple output, whose single tensor is the whole AOV:
 * `sensor:output:<sourceName>:<suffix>`.
 *
 * @param[in] sourceName The `sourceName` of the RenderVar, which identifies the AOV.
 * @param[in] field Name of the field within the AOV, or empty for a simple output.
 * @param[in] suffix #g_kValueSuffix or #g_kShapeSuffix.
 *
 * @return The attribute name.
 */
ISAACSIM_SENSORS_OUTPUTS_API std::string outputAttribute(std::string_view sourceName,
                                                         std::string_view field,
                                                         std::string_view suffix);

} // namespace details
} // namespace outputs
} // namespace sensors
} // namespace isaacsim
