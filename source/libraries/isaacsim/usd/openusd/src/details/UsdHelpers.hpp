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
#include <pxr/base/gf/quatd.h>
#include <pxr/base/gf/vec3d.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/value.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/xformable.h>
#include <pxr/usd/usdUtils/stageCache.h>

#include <cstdint>
#include <optional>
#include <string>
#include <utility>

namespace isaacsim
{
namespace usd
{
namespace openusd
{
namespace details
{

namespace array = isaacsim::common::array;
using AttributeValue = std::variant<std::string, std::vector<std::string>, array::Array>;

/**
 * @brief Gets the stage cache identifier of a stage.
 * @param[in] stage Stage to look up.
 * @return Identifier of @p stage in the stage cache, or -1 if the cache does not hold it.
 */
int64_t getStageId(const PXR_NS::UsdStageRefPtr& stage);

/**
 * @brief Gets a stage from the stage cache.
 * @param[in] stageId Stage cache identifier.
 * @param[in] throwIfInvalid Whether to throw instead of returning a null stage.
 * @return The stage, or a null reference if the cache does not hold @p stageId and @p throwIfInvalid is false.
 * @throws std::invalid_argument If @p throwIfInvalid is true and the cache does not hold @p stageId.
 */
PXR_NS::UsdStageRefPtr getStage(int64_t stageId, bool throwIfInvalid = false);

/**
 * @brief Gets the prim at a path on a stage.
 * @param[in] stage Stage to query.
 * @param[in] path SdfPath string of the prim.
 * @param[in] throwIfInvalid Whether to throw instead of returning an invalid prim.
 * @return The prim, or an invalid prim if @p stage is null, @p path is not a valid SdfPath string, or no prim exists
 *         there, and @p throwIfInvalid is false.
 * @throws std::invalid_argument If @p throwIfInvalid is true and @p stage is null.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p throwIfInvalid is true and @p path is not a valid
 *         SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If @p throwIfInvalid is true and no prim exists at @p path.
 */
PXR_NS::UsdPrim getPrimAtPath(const PXR_NS::UsdStageRefPtr& stage, const std::string& path, bool throwIfInvalid = false);

/**
 * @brief Gets the prim at a path on a cached stage.
 * @param[in] stageId Stage cache identifier.
 * @param[in] path SdfPath string of the prim.
 * @param[in] throwIfInvalid Whether to throw instead of returning an invalid prim.
 * @return The prim, or an invalid prim if the stage or prim is not found and @p throwIfInvalid is false.
 * @throws std::invalid_argument If @p throwIfInvalid is true and the cache does not hold @p stageId.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p throwIfInvalid is true and @p path is not a valid
 *         SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If @p throwIfInvalid is true and no prim exists at @p path.
 */
PXR_NS::UsdPrim getPrimAtPath(int64_t stageId, const std::string& path, bool throwIfInvalid = false);

/**
 * @brief Converts a USD value to its array or string form, given the USD value type name (e.g. "float3[]").
 * @details An empty value, or one holding another type, converts as the type's default value.
 * @param[in] value USD value to convert.
 * @param[in] typeName USD value type name of @p value.
 * @return A string for asset, string, and token types, a string list for their array types, and an array otherwise.
 * @throws std::invalid_argument if the type name is not supported.
 */
AttributeValue toAttributeValue(const PXR_NS::VtValue& value, const std::string& typeName);

/**
 * @brief Converts an array or string value to a USD value of the given USD value type name (e.g. "float3[]").
 * @param[in] value Value to convert.
 * @param[in] typeName USD value type name to convert to.
 * @return USD value holding the type named by @p typeName.
 * @throws std::invalid_argument if the type name is not supported or the value does not match it.
 * @throws std::runtime_error if a numeric value has more dimensions than the type takes, or a scalar type gets a value
 *         that is not a single element.
 */
PXR_NS::VtValue toVtValue(const AttributeValue& value, const std::string& typeName);

/**
 * @brief Reads the default-time value of an attribute.
 * @param[in] attribute Attribute to read.
 * @return Value converted as by toAttributeValue().
 * @throws std::invalid_argument if the attribute's value type is not supported.
 */
AttributeValue getAttributeValue(const PXR_NS::UsdAttribute& attribute);

/**
 * @brief Gets the prim at a path as an Xformable.
 * @param[in] stageId Stage cache identifier.
 * @param[in] path SdfPath string of the prim.
 * @param[in] throwIfInvalid Whether to throw if the stage or prim is not found or the prim is not Xformable.
 * @param[in] throwIfXformOpOrderInvalid Whether to throw if the transform ops are not exactly
 *            [xformOp:translate, xformOp:orient, xformOp:scale] types in that order.
 * @return The Xformable, which is invalid if the prim is not Xformable and no exception is thrown.
 * @throws std::invalid_argument If @p throwIfInvalid is true and the cache does not hold @p stageId or the prim is not
 *         Xformable, or if @p throwIfXformOpOrderInvalid is true and the transform ops order differs.
 * @throws isaacsim::common::exceptions::PrimPathStringError If @p throwIfInvalid is true and @p path is not a valid
 *         SdfPath string.
 * @throws isaacsim::common::exceptions::PrimPathError If @p throwIfInvalid is true and no prim exists at @p path.
 */
PXR_NS::UsdGeomXformable getXformableAtPath(int64_t stageId,
                                            const std::string& path,
                                            bool throwIfInvalid = true,
                                            bool throwIfXformOpOrderInvalid = true);

/**
 * @brief Gets the scale of an Xformable's default-time local transform.
 * @param[in] xformable Xformable to query.
 * @return Local scale.
 */
PXR_NS::GfVec3d getXformLocalScale(const PXR_NS::UsdGeomXformable& xformable);

/**
 * @brief Writes the scale op of an Xformable.
 * @param[in] xformable Xformable with the canonical transform ops order.
 * @param[in] scale Scale to write.
 * @pre The third ordered transform op of @p xformable is its scale op.
 */
void setXformLocalScale(PXR_NS::UsdGeomXformable xformable, const PXR_NS::GfVec3d& scale);

/**
 * @brief Gets the translation and rotation of an Xformable's default-time local transform.
 * @param[in] xformable Xformable to query.
 * @return Pair of (translation, orientation) of the orthonormalized local transform.
 */
std::pair<PXR_NS::GfVec3d, PXR_NS::GfQuatd> getXformLocalPose(const PXR_NS::UsdGeomXformable& xformable);

/**
 * @brief Writes the translate and orient ops of an Xformable.
 * @param[in] xformable Xformable with the canonical transform ops order.
 * @param[in] translation Translation to write, or nullopt to keep the current one.
 * @param[in] orientation Orientation to write after normalization, or nullopt to keep the current one.
 * @pre The first two ordered transform ops of @p xformable are its translate and orient ops.
 */
void setXformLocalPose(PXR_NS::UsdGeomXformable xformable,
                       const std::optional<PXR_NS::GfVec3d>& translation,
                       const std::optional<PXR_NS::GfQuatd>& orientation);

/**
 * @brief Gets the translation and rotation of an Xformable's default-time world transform.
 * @param[in] xformable Xformable to query.
 * @return Pair of (position, orientation) of the orthonormalized world transform.
 */
std::pair<PXR_NS::GfVec3d, PXR_NS::GfQuatd> getXformWorldPose(const PXR_NS::UsdGeomXformable& xformable);

/**
 * @brief Writes the translate and orient ops of an Xformable so that it reaches a world pose.
 * @details The requested world pose is converted to the local frame of the prim's parent.
 * @param[in] xformable Xformable with the canonical transform ops order.
 * @param[in] position World position to reach, or nullopt to keep the current translate op.
 * @param[in] orientation World orientation to reach, or nullopt to keep the current orient op.
 * @pre The first two ordered transform ops of @p xformable are its translate and orient ops.
 */
void setXformWorldPose(PXR_NS::UsdGeomXformable xformable,
                       const std::optional<PXR_NS::GfVec3d>& position,
                       const std::optional<PXR_NS::GfQuatd>& orientation);

} // namespace details
} // namespace openusd
} // namespace usd
} // namespace isaacsim
