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

#include "GeneratedAttributes.hpp"

#include "ArticulationAttributes.hpp"
#include "AttributeLayout.hpp"
#include "UsdOperations.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/details/ArticulationAttributes.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace usd
{
namespace details
{

namespace
{

namespace interfaces = isaacsim::common::interfaces;

constexpr std::string_view g_kPrimType = "usd-prim-type";
constexpr std::string_view g_kParent = "usd-parent";
constexpr std::string_view g_kChildren = "usd-children";
constexpr std::string_view g_kSchemas = "usd-schemas";
constexpr std::string_view g_kLocalTranslation = "xform:local:translation";
constexpr std::string_view g_kLocalOrientation = "xform:local:orientation";
constexpr std::string_view g_kLocalScale = "xform:local:scale";
constexpr std::string_view g_kWorldPosition = "xform:world:position";
constexpr std::string_view g_kWorldOrientation = "xform:world:orientation";
constexpr std::string_view g_kResetOpOrder = "xform:op-order:reset";
/** @brief Prefix of the transform attributes that a USD context generates. */
constexpr std::string_view g_kTransformPrefix = "xform:";
// OVStage's transform storage, generated from the transform ops on the OpenUSD backend.
constexpr std::string_view g_kLocalMatrix = "omni:xform";
constexpr std::string_view g_kWorldMatrix = "omni:fabric:worldMatrix";
constexpr std::string_view g_kResetXformStack = "omni:resetXformStack";

constexpr std::string_view g_kPseudoRoot = "/";

/**
 * @brief Collects one string per path, using a fixed value for the pseudo-root.
 */
template <class Read>
interfaces::Values::StringList readStrings(const std::vector<std::string>& paths, Read&& read)
{
    interfaces::Values::StringList values;
    values.reserve(paths.size());
    for (const auto& path : paths)
    {
        values.push_back(path == g_kPseudoRoot ? std::string() : read(path));
    }
    return values;
}

/**
 * @brief Collects one string list per path.
 */
template <class Read>
interfaces::Values::NestedStringList readStringLists(const std::vector<std::string>& paths, Read&& read)
{
    interfaces::Values::NestedStringList values;
    values.reserve(paths.size());
    for (const auto& path : paths)
    {
        values.push_back(read(path));
    }
    return values;
}

const isaacsim::common::array::Array& getNumeric(const interfaces::Values& values, std::string_view attribute)
{
    const auto* numeric = std::get_if<isaacsim::common::array::Array>(&values.getStorage());
    if (!numeric)
    {
        throw std::invalid_argument("Attribute '" + std::string(attribute) + "' requires numeric values");
    }
    return *numeric;
}

} // namespace

bool isGeneratedAttribute(std::string_view attribute, Backend backend)
{
    if (attribute == g_kLocalMatrix || attribute == g_kWorldMatrix || attribute == g_kResetXformStack)
    {
        return backend == Backend::eOpenUsd;
    }
    return isArticulationAttribute(attribute) || attribute == g_kPrimType || attribute == g_kParent ||
           attribute == g_kChildren || attribute == g_kSchemas || attribute == g_kLocalTranslation ||
           attribute == g_kLocalOrientation || attribute == g_kLocalScale || attribute == g_kWorldPosition ||
           attribute == g_kWorldOrientation || attribute == g_kResetOpOrder;
}

bool isGeneratedTransform(std::string_view attribute)
{
    return attribute.substr(0, g_kTransformPrefix.size()) == g_kTransformPrefix &&
           isGeneratedAttribute(attribute, Backend::eOvStage);
}

bool isConvertedForRun(std::string_view attribute)
{
    return !interfaces::details::authoredMassField(attribute).empty() ||
           interfaces::details::isPackedWorldPose(attribute) || isArticulationAttribute(attribute) ||
           isGeneratedTransform(attribute);
}

interfaces::Values readGeneratedAttribute(const UsdOperations& operations,
                                          int64_t stageId,
                                          const std::vector<std::string>& paths,
                                          std::string_view attribute)
{
    if (isArticulationAttribute(attribute))
    {
        return readArticulationAttribute(operations, stageId, paths, attribute);
    }
    if (attribute == g_kPrimType)
    {
        return readStrings(paths, [&](const std::string& path) { return operations.getTypeName(stageId, path); });
    }
    if (attribute == g_kParent)
    {
        return readStrings(paths, [&](const std::string& path) { return operations.getParent(stageId, path); });
    }
    if (attribute == g_kChildren)
    {
        return readStringLists(paths, [&](const std::string& path) { return operations.getChildren(stageId, path); });
    }
    if (attribute == g_kSchemas)
    {
        return readStringLists(
            paths, [&](const std::string& path)
            { return path == g_kPseudoRoot ? std::vector<std::string>() : operations.getAppliedSchemas(stageId, path); });
    }
    if (attribute == g_kLocalScale)
    {
        return operations.getXformLocalScales(stageId, paths);
    }
    if (attribute == g_kLocalTranslation || attribute == g_kLocalOrientation)
    {
        auto [translations, orientations] = operations.getXformLocalPoses(stageId, paths);
        return attribute == g_kLocalTranslation ? std::move(translations) : std::move(orientations);
    }
    if (attribute == g_kWorldPosition || attribute == g_kWorldOrientation)
    {
        auto [positions, orientations] = operations.getXformWorldPoses(stageId, paths);
        return attribute == g_kWorldPosition ? std::move(positions) : std::move(orientations);
    }
    // The OVStage transform attributes are generated on the OpenUSD backend only (see isGeneratedAttribute()).
    if (attribute == g_kLocalMatrix)
    {
        return isaacsim::usd::openusd::getXformLocalMatrices(stageId, paths);
    }
    if (attribute == g_kWorldMatrix)
    {
        return isaacsim::usd::openusd::getXformWorldMatrices(stageId, paths);
    }
    if (attribute == g_kResetXformStack)
    {
        const auto resets = isaacsim::usd::openusd::getXformResetXformStacks(stageId, paths);
        // One flag per row, as OVStage reads a scalar attribute.
        return isaacsim::common::array::Array(resets).reshape(
            isaacsim::common::array::Shape({ static_cast<int64_t>(resets.size()), int64_t{ 1 } }));
    }
    throw std::invalid_argument("Attribute '" + std::string(attribute) + "' is write-only");
}

void writeGeneratedAttribute(const UsdOperations& operations,
                             int64_t stageId,
                             const std::vector<std::string>& paths,
                             std::string_view attribute,
                             const interfaces::Values& values)
{
    if (isArticulationAttribute(attribute))
    {
        writeArticulationAttribute(operations, stageId, paths, attribute, values);
        return;
    }
    if (attribute == g_kResetOpOrder)
    {
        // The written values only trigger the reset.
        for (const auto& path : paths)
        {
            operations.resetXformOpProperties(stageId, path);
        }
        return;
    }
    if (attribute == g_kLocalMatrix)
    {
        isaacsim::usd::openusd::setXformLocalMatrices(
            stageId, paths, broadcastRows(getNumeric(values, attribute), 16, paths.size()));
        return;
    }
    if (attribute == g_kResetXformStack)
    {
        // A single flag is broadcast to every path, as the other transform attributes broadcast a single value.
        const auto flags = broadcastRows(getNumeric(values, attribute), 1, paths.size());
        isaacsim::usd::openusd::setXformResetXformStacks(stageId, paths, flags.flatten().get<std::vector<bool>>());
        return;
    }
    const bool orientation = attribute == g_kLocalOrientation || attribute == g_kWorldOrientation;
    const bool pose = orientation || attribute == g_kLocalTranslation || attribute == g_kWorldPosition;
    if (!pose && attribute != g_kLocalScale)
    {
        throw std::invalid_argument("Attribute '" + std::string(attribute) + "' is read-only");
    }
    const auto rows = broadcastRows(getNumeric(values, attribute), orientation ? 4 : 3, paths.size());
    if (attribute == g_kLocalScale)
    {
        operations.setXformLocalScales(stageId, paths, rows);
        return;
    }
    const std::optional<isaacsim::common::array::Array> position =
        orientation ? std::nullopt : std::optional<isaacsim::common::array::Array>(rows);
    const std::optional<isaacsim::common::array::Array> rotation =
        orientation ? std::optional<isaacsim::common::array::Array>(rows) : std::nullopt;
    if (attribute == g_kLocalTranslation || attribute == g_kLocalOrientation)
    {
        operations.setXformLocalPoses(stageId, paths, position, rotation);
    }
    else
    {
        operations.setXformWorldPoses(stageId, paths, position, rotation);
    }
}

} // namespace details
} // namespace usd
} // namespace context
} // namespace isaacsim
