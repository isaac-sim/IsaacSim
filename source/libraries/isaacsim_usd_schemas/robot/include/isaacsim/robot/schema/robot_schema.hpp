// SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include <pxr/base/gf/half.h>
#include <pxr/base/tf/diagnostic.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>
#include <pxr/base/vt/value.h>
#include <pxr/pxr.h>
#include <pxr/usd/sdf/attributeSpec.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/listOp.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/sdf/primSpec.h>
#include <pxr/usd/sdf/propertySpec.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/common.h>
#include <pxr/usd/usd/editTarget.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/primTypeInfo.h>
#include <pxr/usd/usd/relationship.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usd/tokens.h>
#include <pxr/usd/usdPhysics/articulationRootAPI.h>
#include <pxr/usd/usdPhysics/fixedJoint.h>
#include <pxr/usd/usdPhysics/joint.h>
#include <pxr/usd/usdPhysics/prismaticJoint.h>
#include <pxr/usd/usdPhysics/revoluteJoint.h>
#include <pxr/usd/usdPhysics/rigidBodyAPI.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// Naming exceptions preserve the established schema API for Python and existing C++ callers.

namespace isaacsim
{
namespace robot
{
namespace schema
{

/**
 * @enum Classes
 * @brief Enumeration of Isaac robot schema API class types.
 * @details
 * Defines the available schema API classes that can be applied to USD prims
 * for robot definition and configuration.
 */
// NOLINTBEGIN(readability-identifier-naming)
enum class Classes
{
    /** @brief The robot applied API schema. */
    ROBOT_API,
    /** @brief The robot-link applied API schema. */
    LINK_API,
    /** @brief The deprecated reference-point applied API schema. */
    REFERENCE_POINT_API,
    /** @brief The site applied API schema. */
    SITE_API,
    /** @brief The robot-joint applied API schema. */
    JOINT_API,
    /** @brief The surface-gripper typed schema. */
    SURFACE_GRIPPER,
    /** @brief The attachment-point applied API schema. */
    ATTACHMENT_POINT_API,
    /** @brief The named-pose typed schema. */
    NAMED_POSE
};
// NOLINTEND(readability-identifier-naming)

/**
 * @enum Attributes
 * @brief Enumeration of Isaac robot schema attribute types.
 * @details
 * Defines the available attribute types that can be set on prims with
 * robot schema APIs applied.
 */
// NOLINTBEGIN(readability-identifier-naming)
enum class Attributes
{
    /** @brief The robot description. */
    DESCRIPTION,
    /** @brief The robot namespace. */
    NAMESPACE,
    /** @brief The robot type. */
    ROBOT_TYPE,
    /** @brief The robot asset license. */
    LICENSE,
    /** @brief The robot asset version. */
    VERSION,
    /** @brief The robot asset source. */
    SOURCE,
    /** @brief The robot asset changelog. */
    CHANGELOG,
    /** @brief The link name override. */
    NAME_OVERRIDE,
    /** @brief The reference-point description. */
    REFERENCE_DESCRIPTION,
    /** @brief The site or attachment-point forward axis. */
    FORWARD_AXIS,
    /** @brief The joint name override. */
    JOINT_NAME_OVERRIDE,
    /** @brief The joint degree-of-freedom offset operation order. */
    DOF_OFFSET_OP_ORDER,
    /** @brief The per-axis joint actuator flags. */
    ACTUATOR,
    /** @brief The surface-gripper status. */
    STATUS,
    /** @brief The surface-gripper retry interval. */
    RETRY_INTERVAL,
    /** @brief The surface-gripper shear force limit. */
    SHEAR_FORCE_LIMIT,
    /** @brief The surface-gripper coaxial force limit. */
    COAXIAL_FORCE_LIMIT,
    /** @brief The surface-gripper maximum grip distance. */
    MAX_GRIP_DISTANCE,
    /** @brief The attachment-point clearance offset. */
    CLEARANCE_OFFSET,
    /** @brief Whether a named pose is valid. */
    POSE_VALID,
    /** @brief The joint values of a named pose. */
    POSE_JOINT_VALUES,
    /** @brief The per-joint fixed flags of a named pose. */
    POSE_JOINT_FIXED,
};
// NOLINTEND(readability-identifier-naming)

/**
 * @enum Relations
 * @brief Enumeration of Isaac robot schema relationship types.
 * @details
 * Defines the available relationship types that connect prims in the
 * robot schema hierarchy.
 */
// NOLINTBEGIN(readability-identifier-naming)
enum class Relations
{
    /** @brief The links that belong to a robot. */
    ROBOT_LINKS,
    /** @brief The joints that belong to a robot. */
    ROBOT_JOINTS,
    /** @brief The attachment points associated with a surface gripper. */
    ATTACHMENT_POINTS,
    /** @brief The objects held by a surface gripper. */
    GRIPPED_OBJECTS,
    /** @brief The named poses of a robot. */
    NAMED_POSES,
    /** @brief The start link of a named pose. */
    POSE_START_LINK,
    /** @brief The end link of a named pose. */
    POSE_END_LINK,
    /** @brief The joints of a named pose. */
    POSE_JOINTS
};
// NOLINTEND(readability-identifier-naming)

/**
 * @enum DofOffsetOpOrder
 * @brief Enumeration of degree-of-freedom offset operation order types.
 * @details
 * Specifies the order of translation and rotation operations for
 * multi-axis joint DOF offsets.
 */
// NOLINTBEGIN(readability-identifier-naming)
enum class DofOffsetOpOrder
{
    /** @brief Translation along the x-axis. */
    TransX,
    /** @brief Translation along the y-axis. */
    TransY,
    /** @brief Translation along the z-axis. */
    TransZ,
    /** @brief Rotation about the x-axis. */
    RotX,
    /** @brief Rotation about the y-axis. */
    RotY,
    /** @brief Rotation about the z-axis. */
    RotZ
};
// NOLINTEND(readability-identifier-naming)

/** @brief Common prefix token for Isaac schema attributes. */
// NOLINTNEXTLINE(readability-identifier-naming)
const std::string _attrPrefix = "isaac";

/** @brief Array of schema class name strings indexed by Classes enum. */
// NOLINTNEXTLINE(readability-identifier-naming)
const std::string classNames[] = { "IsaacRobotAPI", "IsaacLinkAPI",        "IsaacReferencePointAPI",  "IsaacSiteAPI",
                                   "IsaacJointAPI", "IsaacSurfaceGripper", "IsaacAttachmentPointAPI", "IsaacNamedPose" };

/**
 * @brief Get the TfToken for a schema class.
 *
 * @param[in] name The Classes enum value to convert.
 * @return pxr::TfToken Token representing the class name.
 */
inline const pxr::TfToken className(Classes name)
{
    return pxr::TfToken(classNames[static_cast<std::size_t>(name)]);
}

namespace custom
{
/**
 * @struct hash
 * @brief Hash function object for enum types.
 * @details
 * Provides a hash function for enum types by casting them to @c std::size_t.
 * This allows enums to be used as keys in unordered containers.
 *
 * @tparam E The enum type to hash.
 */
template <typename E>
// NOLINTNEXTLINE(readability-identifier-naming)
struct hash
{
    /**
     * @brief Hash function operator for enum values.
     * @details
     * Converts an enum value to its underlying integer representation
     * and casts it to @c std::size_t for use as a hash value.
     *
     * @param[in] e The enum value to hash.
     * @return Hash value for the enum.
     */
    std::size_t operator()(const E& e) const
    {
        return static_cast<std::size_t>(e);
    }
};
} // namespace custom

/**
 * @brief Map of attribute enum values to their token names and value types.
 * @details
 * Associates each Attributes enum value with its corresponding USD attribute
 * token name, without the @c isaac: prefix (see getAttributeName()), and SDF value type.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
const std::unordered_map<Attributes, std::pair<pxr::TfToken, pxr::SdfValueTypeName>> attributeNames = {
    { Attributes::DESCRIPTION, { pxr::TfToken("description"), pxr::SdfValueTypeNames->String } },
    { Attributes::NAMESPACE, { pxr::TfToken("namespace"), pxr::SdfValueTypeNames->String } },
    { Attributes::ROBOT_TYPE, { pxr::TfToken("robotType"), pxr::SdfValueTypeNames->Token } },
    { Attributes::LICENSE, { pxr::TfToken("license"), pxr::SdfValueTypeNames->Token } },
    { Attributes::VERSION, { pxr::TfToken("version"), pxr::SdfValueTypeNames->String } },
    { Attributes::SOURCE, { pxr::TfToken("source"), pxr::SdfValueTypeNames->String } },
    { Attributes::CHANGELOG, { pxr::TfToken("changelog"), pxr::SdfValueTypeNames->StringArray } },
    { Attributes::NAME_OVERRIDE, { pxr::TfToken("nameOverride"), pxr::SdfValueTypeNames->String } },
    { Attributes::REFERENCE_DESCRIPTION, { pxr::TfToken("Description"), pxr::SdfValueTypeNames->String } },
    { Attributes::FORWARD_AXIS, { pxr::TfToken("forwardAxis"), pxr::SdfValueTypeNames->Token } },
    { Attributes::JOINT_NAME_OVERRIDE, { pxr::TfToken("NameOverride"), pxr::SdfValueTypeNames->String } },
    { Attributes::DOF_OFFSET_OP_ORDER, { pxr::TfToken("physics:DofOffsetOpOrder"), pxr::SdfValueTypeNames->TokenArray } },
    { Attributes::ACTUATOR, { pxr::TfToken("actuator"), pxr::SdfValueTypeNames->BoolArray } },
    { Attributes::STATUS, { pxr::TfToken("status"), pxr::SdfValueTypeNames->Token } },
    { Attributes::RETRY_INTERVAL, { pxr::TfToken("retryInterval"), pxr::SdfValueTypeNames->Float } },
    { Attributes::SHEAR_FORCE_LIMIT, { pxr::TfToken("shearForceLimit"), pxr::SdfValueTypeNames->Float } },
    { Attributes::COAXIAL_FORCE_LIMIT, { pxr::TfToken("coaxialForceLimit"), pxr::SdfValueTypeNames->Float } },
    { Attributes::MAX_GRIP_DISTANCE, { pxr::TfToken("maxGripDistance"), pxr::SdfValueTypeNames->Float } },
    { Attributes::CLEARANCE_OFFSET, { pxr::TfToken("clearanceOffset"), pxr::SdfValueTypeNames->Float } },
    { Attributes::POSE_VALID, { pxr::TfToken("robot:pose:valid"), pxr::SdfValueTypeNames->Bool } },
    { Attributes::POSE_JOINT_VALUES, { pxr::TfToken("robot:pose:jointValues"), pxr::SdfValueTypeNames->FloatArray } },
    { Attributes::POSE_JOINT_FIXED, { pxr::TfToken("robot:pose:jointFixed"), pxr::SdfValueTypeNames->BoolArray } }
};

/**
 * @brief Map of relationship enum values to their token names.
 * @details
 * Associates each Relations enum value with its corresponding USD
 * relationship token name.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
const std::unordered_map<Relations, pxr::TfToken> relationNames = {
    { Relations::ROBOT_LINKS, pxr::TfToken(_attrPrefix + ":physics:robotLinks") },
    { Relations::ROBOT_JOINTS, pxr::TfToken(_attrPrefix + ":physics:robotJoints") },
    { Relations::ATTACHMENT_POINTS, pxr::TfToken(_attrPrefix + ":attachmentPoints") },
    { Relations::GRIPPED_OBJECTS, pxr::TfToken(_attrPrefix + ":grippedObjects") },
    { Relations::NAMED_POSES, pxr::TfToken(_attrPrefix + ":robot:namedPoses") },
    { Relations::POSE_START_LINK, pxr::TfToken(_attrPrefix + ":robot:pose:startLink") },
    { Relations::POSE_END_LINK, pxr::TfToken(_attrPrefix + ":robot:pose:endLink") },
    { Relations::POSE_JOINTS, pxr::TfToken(_attrPrefix + ":robot:pose:joints") }
};

/**
 * @brief Get the full attribute name token for an attribute type.
 *
 * @param[in] attr The Attributes enum value.
 * @return pxr::TfToken Full attribute name token with prefix.
 */
inline pxr::TfToken getAttributeName(Attributes attr)
{
    return pxr::TfToken(_attrPrefix + ":" + attributeNames.at(attr).first.GetString());
}

namespace details
{
/// @cond INTERNAL

/**
 * @brief Check whether a robot schema API is applied to a prim.
 * @details
 * Reads the applied API schemas of the prim's type info instead of calling UsdPrim::HasAPI, which only
 * recognizes schemas whose plugin is registered. The result is the same as the Python helpers, which register
 * the robot schema plugin on import and read the unregistered IsaacReferencePointAPI the same way.
 *
 * @param[in] prim The prim to check.
 * @param[in] schema The applied API schema class.
 * @return bool True if the composed @c apiSchemas of @p prim lists the schema.
 */
inline bool hasAppliedSchema(const pxr::UsdPrim& prim, Classes schema)
{
    if (!prim)
    {
        return false;
    }
    const pxr::TfTokenVector& applied = prim.GetPrimTypeInfo().GetAppliedAPISchemas();
    return std::find(applied.begin(), applied.end(), className(schema)) != applied.end();
}

/**
 * @brief Apply a robot schema API to a prim unless it is already applied.
 * @details
 * Like the Python @c _apply_api helper, the edit target is not changed when the API is already applied in
 * any layer or when @p prim is an instance proxy, which cannot be edited.
 *
 * @param[in,out] prim The prim to update.
 * @param[in] schema The applied API schema class.
 * @return bool True if the API is applied after the call; false when, for example, @p prim is an instance proxy.
 */
inline bool applySchema(pxr::UsdPrim& prim, Classes schema)
{
    if (!prim)
    {
        return false;
    }
    if (!prim.IsInstanceProxy() && !hasAppliedSchema(prim, schema))
    {
        prim.AddAppliedSchema(className(schema));
    }
    return hasAppliedSchema(prim, schema);
}

/**
 * @brief Return the first target of a joint body relationship, ignoring ExcludeFromArticulation.
 *
 * @param[in] jointPrim Joint prim to query.
 * @param[in] bodyIndex Body relationship index (0 or 1).
 * @return pxr::SdfPath The first target, or an empty path when the prim is not a joint, the index is not
 *         0 or 1, or the relationship has no targets.
 */
inline pxr::SdfPath getJointBodyTarget(const pxr::UsdPrim& jointPrim, int bodyIndex)
{
    pxr::UsdPhysicsJoint joint(jointPrim);
    if (!joint || (bodyIndex != 0 && bodyIndex != 1))
    {
        return pxr::SdfPath();
    }
    const pxr::UsdRelationship relation = bodyIndex == 0 ? joint.GetBody0Rel() : joint.GetBody1Rel();
    pxr::SdfPathVector targets;
    if (!relation || !relation.GetTargets(&targets) || targets.empty())
    {
        return pxr::SdfPath();
    }
    return targets.front();
}

/// @endcond
} // namespace details

/**
 * @brief Obtain the path of a joint body relationship.
 * @details
 * Reads Body0 or Body1 from a joint while respecting the
 * exclude-from-articulation flag.
 *
 * @param[in] jointPrim Joint prim to query.
 * @param[in] bodyIndex Body relationship index (0 or 1).
 *
 * @return pxr::SdfPath Target path or empty path if unavailable.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline pxr::SdfPath GetJointBodyRelationship(const pxr::UsdPrim& jointPrim, int bodyIndex)
{
    pxr::UsdPhysicsJoint joint(jointPrim);
    if (!joint)
    {
        return pxr::SdfPath();
    }

    bool exclude = false;
    pxr::UsdAttribute excludeAttr = joint.GetExcludeFromArticulationAttr();
    if (excludeAttr && excludeAttr.Get(&exclude) && exclude)
    {
        return pxr::SdfPath();
    }
    return details::getJointBodyTarget(jointPrim, bodyIndex);
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline std::pair<pxr::UsdPrim, pxr::UsdPrim> PopulateRobotSchemaFromArticulation(
    const pxr::UsdStagePtr& stage, pxr::UsdPrim& robotPrim, pxr::UsdPrim articulationPrim = pxr::UsdPrim());

/**
 * @brief Apply the IsaacRobotAPI schema to a prim.
 * @details
 * Adds the robot API applied schema unless it is already applied, then populates the robot schema
 * relationships from any articulation found under the prim (see PopulateRobotSchemaFromArticulation()).
 * Instance proxies are left unchanged with a warning because they cannot be edited.
 *
 * @param[in,out] prim The prim to apply the API to.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void ApplyRobotAPI(pxr::UsdPrim& prim)
{
    if (prim.IsInstanceProxy())
    {
        // TF_WARN expands to unqualified OpenUSD names.
        using namespace PXR_NS;
        TF_WARN("ApplyRobotAPI skipped '%s': instance proxies cannot be edited.", prim.GetPath().GetText());
        return;
    }
    details::applySchema(prim, Classes::ROBOT_API);
    pxr::UsdStageWeakPtr stageWeak = prim.GetStage();
    pxr::UsdStagePtr stage = stageWeak;
    if (stage)
    {
        PopulateRobotSchemaFromArticulation(stage, prim);
    }
}

/**
 * @brief Apply the IsaacLinkAPI schema to a prim unless it is already applied.
 *
 * @param[in,out] prim The prim to apply the API to.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void ApplyLinkAPI(pxr::UsdPrim& prim)
{
    details::applySchema(prim, Classes::LINK_API);
}

/**
 * @brief Apply the IsaacSiteAPI schema to a prim unless it is already applied.
 *
 * @param[in,out] prim The prim to apply the API to.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void ApplySiteAPI(pxr::UsdPrim& prim)
{
    details::applySchema(prim, Classes::SITE_API);
}

/**
 * @brief Apply the IsaacSiteAPI schema to a prim (deprecated alias of ApplySiteAPI).
 * @deprecated Deprecated since 6.0.0. Use ApplySiteAPI instead. Prints a warning to stderr on each call.
 *
 * @param[in,out] prim The prim to apply the API to.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void ApplyReferencePointAPI(pxr::UsdPrim& prim)
{
    std::fprintf(stderr, "Warning: ApplyReferencePointAPI is deprecated. Use ApplySiteAPI instead.\n");
    ApplySiteAPI(prim);
}

/**
 * @brief Apply the IsaacJointAPI schema to a prim unless it is already applied.
 *
 * @param[in,out] prim The prim to apply the API to.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void ApplyJointAPI(pxr::UsdPrim& prim)
{
    details::applySchema(prim, Classes::JOINT_API);
}

/**
 * @brief Create a Surface Gripper prim.
 * @details
 * Defines a prim with the IsaacSurfaceGripper type at the specified path and, like the Python helper,
 * creates its status, shear force limit, coaxial force limit, maximum grip distance, and retry interval
 * attributes and its attachment points and gripped objects relationships, all non-custom and without values.
 *
 * @param[in] stage The USD stage to create the prim in.
 * @param[in] primPath The path where to create the prim.
 * @return pxr::UsdPrim The created Surface Gripper prim, or an invalid prim when @p stage is null.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline pxr::UsdPrim CreateSurfaceGripper(pxr::UsdStagePtr stage, const std::string& primPath)
{
    if (!stage)
    {
        return pxr::UsdPrim();
    }
    pxr::UsdPrim prim = stage->DefinePrim(pxr::SdfPath(primPath), className(Classes::SURFACE_GRIPPER));
    if (!prim)
    {
        return prim;
    }
    for (const Attributes attribute : { Attributes::STATUS, Attributes::SHEAR_FORCE_LIMIT, Attributes::COAXIAL_FORCE_LIMIT,
                                        Attributes::MAX_GRIP_DISTANCE, Attributes::RETRY_INTERVAL })
    {
        prim.CreateAttribute(getAttributeName(attribute), attributeNames.at(attribute).second, false);
    }
    for (const Relations relation : { Relations::ATTACHMENT_POINTS, Relations::GRIPPED_OBJECTS })
    {
        prim.CreateRelationship(relationNames.at(relation), false);
    }
    return prim;
}

/**
 * @brief Apply the IsaacAttachmentPointAPI schema to a prim unless it is already applied.
 *
 * @param[in,out] prim The prim to apply the API to.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void ApplyAttachmentPointAPI(pxr::UsdPrim& prim)
{
    details::applySchema(prim, Classes::ATTACHMENT_POINT_API);
}

/**
 * @brief Create a Named Pose prim.
 * @details
 * Defines a prim with the IsaacNamedPose type at the specified path and, like the Python helper, creates
 * its valid, joint values, and joint fixed attributes and its start link, end link, and joints
 * relationships, all custom and without values.
 *
 * @param[in] stage The USD stage to create the prim in.
 * @param[in] primPath The path where to create the prim.
 * @return pxr::UsdPrim The created Named Pose prim, or an invalid prim when @p stage is null.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline pxr::UsdPrim CreateNamedPose(const pxr::UsdStagePtr& stage, const std::string& primPath)
{
    if (!stage)
    {
        return pxr::UsdPrim();
    }
    pxr::UsdPrim prim = stage->DefinePrim(pxr::SdfPath(primPath), className(Classes::NAMED_POSE));
    if (!prim)
    {
        return prim;
    }
    for (const Attributes attribute :
         { Attributes::POSE_VALID, Attributes::POSE_JOINT_VALUES, Attributes::POSE_JOINT_FIXED })
    {
        prim.CreateAttribute(getAttributeName(attribute), attributeNames.at(attribute).second, true);
    }
    for (const Relations relation : { Relations::POSE_START_LINK, Relations::POSE_END_LINK, Relations::POSE_JOINTS })
    {
        prim.CreateRelationship(relationNames.at(relation), true);
    }
    return prim;
}

namespace details
{
/**
 * @brief Check if a joint prim is a single-DOF or zero-DOF joint.
 * @details
 * Revolute and prismatic joints have one degree of freedom and fixed joints have none, so a DOF
 * order is not meaningful for them.
 *
 * @param[in] jointPrim The joint prim to check.
 * @return bool True if the joint is a revolute, prismatic, or fixed joint (or derives from one).
 */
inline bool isSingleDofJoint(const pxr::UsdPrim& jointPrim)
{
    return jointPrim.IsA<pxr::UsdPhysicsRevoluteJoint>() || jointPrim.IsA<pxr::UsdPhysicsPrismaticJoint>() ||
           jointPrim.IsA<pxr::UsdPhysicsFixedJoint>();
}

/**
 * @brief Descriptor for deprecated DOF (Degree of Freedom) attributes.
 * @details This struct holds information about deprecated joint DOF offset attributes
 * that were used in previous versions of the Isaac physics system.
 */
struct DeprecatedDofAttributeDescriptor
{
    /** @brief The USD attribute name token for the deprecated DOF offset. */
    pxr::TfToken attributeName;
    /** @brief Human-readable name for the DOF axis (e.g., "TransX", "RotY"). */
    std::string tokenName;
};

/** @brief Descriptors for the deprecated per-axis DOF offset attributes, in fallback sort order. */
inline const std::array<DeprecatedDofAttributeDescriptor, 6> g_kDeprecatedDofAttributes = {
    DeprecatedDofAttributeDescriptor{ pxr::TfToken("isaac:physics:Tr_X:DoFOffset"), "TransX" },
    DeprecatedDofAttributeDescriptor{ pxr::TfToken("isaac:physics:Tr_Y:DoFOffset"), "TransY" },
    DeprecatedDofAttributeDescriptor{ pxr::TfToken("isaac:physics:Tr_Z:DoFOffset"), "TransZ" },
    DeprecatedDofAttributeDescriptor{ pxr::TfToken("isaac:physics:Rot_X:DoFOffset"), "RotX" },
    DeprecatedDofAttributeDescriptor{ pxr::TfToken("isaac:physics:Rot_Y:DoFOffset"), "RotY" },
    DeprecatedDofAttributeDescriptor{ pxr::TfToken("isaac:physics:Rot_Z:DoFOffset"), "RotZ" }
};

/// @cond INTERNAL

/**
 * @brief An authored deprecated DOF offset.
 */
struct DeprecatedDofValue
{
    /** @brief Index of the attribute in g_kDeprecatedDofAttributes, used to break ties between equal offsets. */
    std::size_t descriptorIndex;
    /** @brief The authored DOF offset. */
    int64_t offset;
};

/**
 * @brief Collect the authored deprecated DOF offsets of a joint prim.
 * @details
 * An attribute is skipped when it has no authored value or when its value cannot be converted to an integer.
 * Integer values are used as they are; floating-point values are truncated, and NaN, infinite, and
 * out-of-range values are skipped. Unlike the Python helper, which applies @c int() to the value, a string or
 * token offset such as "3" is skipped. Joint limits are not consulted.
 *
 * @param[in] jointPrim The joint prim to collect offsets from.
 * @return std::vector<DeprecatedDofValue> The authored offsets in g_kDeprecatedDofAttributes order, or an empty
 *         vector when there are none.
 */
inline std::vector<DeprecatedDofValue> collectDeprecatedDofValues(const pxr::UsdPrim& jointPrim)
{
    std::vector<DeprecatedDofValue> values;
    for (std::size_t index = 0; index < g_kDeprecatedDofAttributes.size(); ++index)
    {
        pxr::UsdAttribute attribute = jointPrim.GetAttribute(g_kDeprecatedDofAttributes[index].attributeName);
        if (!attribute || !attribute.HasAuthoredValueOpinion())
        {
            continue;
        }

        pxr::VtValue value;
        if (!attribute.Get(&value))
        {
            continue;
        }
        if (value.IsHolding<float>() || value.IsHolding<double>() || value.IsHolding<pxr::GfHalf>())
        {
            const double offset = value.Cast<double>().UncheckedGet<double>();
            // The range check is false for NaN; 2^63 itself is out of range.
            if (!(offset >= -9223372036854775808.0 && offset < 9223372036854775808.0))
            {
                continue;
            }
            values.push_back(DeprecatedDofValue{ index, static_cast<int64_t>(offset) });
            continue;
        }
        const pxr::VtValue offset = pxr::VtValue::Cast<int64_t>(value);
        if (offset.IsEmpty())
        {
            continue;
        }
        values.push_back(DeprecatedDofValue{ index, offset.UncheckedGet<int64_t>() });
    }
    return values;
}

/**
 * @brief Remove deprecated DOF offset attributes from the edit target.
 * @details
 * Only the attribute specs that the edit target holds for the joint are removed, at the spec path the edit
 * target maps the joint to; opinions in other layers are left in place.
 *
 * @param[in] jointPrim The joint prim whose deprecated attributes are removed.
 * @param[in] values The offsets whose attributes are removed.
 */
inline void removeDeprecatedDofAttributes(const pxr::UsdPrim& jointPrim, const std::vector<DeprecatedDofValue>& values)
{
    const pxr::UsdStagePtr stage = jointPrim.GetStage();
    if (values.empty() || !stage)
    {
        return;
    }
    const pxr::SdfPrimSpecHandle primSpec = stage->GetEditTarget().GetPrimSpecForScenePath(jointPrim.GetPath());
    if (!primSpec)
    {
        return;
    }
    for (const auto& value : values)
    {
        const pxr::SdfPath attributePath =
            primSpec->GetPath().AppendProperty(g_kDeprecatedDofAttributes[value.descriptorIndex].attributeName);
        if (const pxr::SdfAttributeSpecHandle attributeSpec = primSpec->GetLayer()->GetAttributeAtPath(attributePath))
        {
            primSpec->RemoveProperty(attributeSpec);
        }
    }
}

/// @endcond

/**
 * @brief Update deprecated joint DOF order attributes.
 * @details
 * Migrates the deprecated per-axis DoFOffset attributes (for example @c isaac:physics:Rot_X:DoFOffset) of a
 * physics joint to the @c isaac:physics:DofOffsetOpOrder token array, matching the Python
 * @c UpdateDeprecatedJointDofOrder helper:
 *
 * - When the joint is a revolute, prismatic, or fixed joint, no DOF order is authored; the deprecated
 *   attributes are only removed.
 * - When @c isaac:physics:DofOffsetOpOrder already holds a non-empty authored value, its tokens are stably
 *   re-sorted: tokens with a deprecated offset first, by offset and then by axis (TransX, TransY, TransZ, RotX,
 *   RotY, RotZ), then the other tokens in their existing order. Axes that have a deprecated offset but are not
 *   in the existing order are not added.
 * - Otherwise the order is built from the deprecated offsets alone, sorted by offset and then by axis.
 *
 * Every authored offset is migrated, whatever the axis limits, and the order is written even when it already
 * holds that value. After a successful write, the deprecated attributes are removed from the edit target
 * (see removeDeprecatedDofAttributes()). If the replacement cannot be authored, the deprecated attributes
 * are retained.
 *
 * @param[in,out] jointPrim The joint prim to update.
 * @return bool True if the joint is a physics joint with at least one authored deprecated offset that can be read
 *         as an integer and any required replacement write succeeds; false otherwise.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline bool UpdateDeprecatedJointDofOrder(pxr::UsdPrim& jointPrim)
{
    if (!jointPrim || !jointPrim.IsA<pxr::UsdPhysicsJoint>())
    {
        return false;
    }

    const std::vector<DeprecatedDofValue> deprecatedValues = collectDeprecatedDofValues(jointPrim);
    if (deprecatedValues.empty())
    {
        return false;
    }

    if (isSingleDofJoint(jointPrim))
    {
        removeDeprecatedDofAttributes(jointPrim, deprecatedValues);
        return true;
    }

    const pxr::TfToken attributeToken = getAttributeName(Attributes::DOF_OFFSET_OP_ORDER);
    pxr::UsdAttribute dofAttribute = jointPrim.GetAttribute(attributeToken);
    pxr::VtTokenArray existingTokens;
    if (dofAttribute && dofAttribute.HasAuthoredValueOpinion() && !dofAttribute.Get(&existingTokens))
    {
        existingTokens.clear();
    }

    // Sort key: (0, offset, axis index) for a token with a deprecated offset; (1, index of the token's first
    // occurrence, 0) for any other token, so those keep their relative order after the others.
    using SortKey = std::tuple<int, int64_t, std::size_t>;
    std::vector<std::pair<SortKey, pxr::TfToken>> entries;
    if (!existingTokens.empty())
    {
        for (const pxr::TfToken& token : existingTokens)
        {
            const auto hasToken = [&token](const DeprecatedDofValue& value)
            { return g_kDeprecatedDofAttributes[value.descriptorIndex].tokenName == token; };
            const auto deprecated = std::find_if(deprecatedValues.begin(), deprecatedValues.end(), hasToken);
            if (deprecated != deprecatedValues.end())
            {
                entries.emplace_back(SortKey{ 0, deprecated->offset, deprecated->descriptorIndex }, token);
                continue;
            }
            const auto firstIndex = static_cast<int64_t>(
                std::find(existingTokens.begin(), existingTokens.end(), token) - existingTokens.begin());
            entries.emplace_back(SortKey{ 1, firstIndex, 0 }, token);
        }
    }
    else
    {
        for (const auto& value : deprecatedValues)
        {
            entries.emplace_back(SortKey{ 0, value.offset, value.descriptorIndex },
                                 pxr::TfToken(g_kDeprecatedDofAttributes[value.descriptorIndex].tokenName));
        }
    }
    std::stable_sort(
        entries.begin(), entries.end(), [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

    pxr::VtTokenArray orderedTokens;
    orderedTokens.reserve(entries.size());
    for (const auto& entry : entries)
    {
        orderedTokens.push_back(entry.second);
    }

    if (!dofAttribute)
    {
        dofAttribute =
            jointPrim.CreateAttribute(attributeToken, attributeNames.at(Attributes::DOF_OFFSET_OP_ORDER).second, false);
    }
    if (!dofAttribute || !dofAttribute.Set(orderedTokens))
    {
        return false;
    }

    removeDeprecatedDofAttributes(jointPrim, deprecatedValues);
    return true;
}

/// @cond INTERNAL

/**
 * @brief Migrate a joint-only legacy @c isaac:nameOverride opinion owned by the edit target.
 * @details
 * Matches the Python @c _migrate_joint_name_override helper. Prims without IsaacJointAPI, or that also have
 * IsaacLinkAPI, are left alone, as is a legacy property that the edit target does not hold. Otherwise:
 *
 * - When @c isaac:NameOverride has an authored value, the legacy property is removed.
 * - Otherwise a time-sampled legacy property is left untouched, a legacy declaration without a default value
 *   is removed, and a legacy default value (including a value block) is copied to @c isaac:NameOverride
 *   before the legacy property is removed.
 *
 * @param[in,out] prim The prim to migrate.
 */
inline void migrateJointNameOverride(pxr::UsdPrim& prim)
{
    if (!hasAppliedSchema(prim, Classes::JOINT_API) || hasAppliedSchema(prim, Classes::LINK_API))
    {
        return;
    }
    const pxr::TfToken legacyName = getAttributeName(Attributes::NAME_OVERRIDE);
    const pxr::UsdAttribute legacy = prim.GetAttribute(legacyName);
    const pxr::UsdStagePtr stage = prim.GetStage();
    if (!legacy || !stage)
    {
        return;
    }
    const pxr::SdfPropertySpecHandle spec = stage->GetEditTarget().GetPropertySpecForScenePath(legacy.GetPath());
    if (!spec)
    {
        // A referenced or weaker layer owns this property; that layer is not changed.
        return;
    }
    const pxr::TfToken canonicalName = getAttributeName(Attributes::JOINT_NAME_OVERRIDE);
    const pxr::UsdAttribute canonical = prim.GetAttribute(canonicalName);
    if (!canonical || !canonical.HasAuthoredValueOpinion())
    {
        if (!spec->GetLayer()->ListTimeSamplesForPath(spec->GetPath()).empty())
        {
            return;
        }
        if (spec->HasDefaultValue())
        {
            const pxr::VtValue value = spec->GetDefaultValue();
            if (!value.IsEmpty())
            {
                const pxr::UsdAttribute replacement = prim.CreateAttribute(
                    canonicalName, attributeNames.at(Attributes::JOINT_NAME_OVERRIDE).second, false);
                if (!replacement || !replacement.Set(value))
                {
                    return;
                }
            }
        }
    }
    prim.RemoveProperty(legacyName);
}

/**
 * @brief Return whether a path is equal to or below another path, compared as strings.
 *
 * @param[in] path The path to test.
 * @param[in] root The candidate ancestor path.
 * @return bool True if @p path equals @p root or starts with @p root followed by "/".
 */
inline bool isAtOrBelow(const std::string& path, const std::string& root)
{
    return path == root ||
           (path.size() > root.size() && path.compare(0, root.size(), root) == 0 && path[root.size()] == '/');
}

/**
 * @brief The sub-robots below a robot prim.
 */
struct SubRobots
{
    /** @brief Sub-robot paths in prim order. */
    std::vector<std::string> ordered;
    /** @brief The same paths, for lookup. */
    std::unordered_set<std::string> paths;

    /**
     * @brief Return the deepest sub-robot that contains a path.
     *
     * @param[in] path The path to look up.
     * @return std::string The sub-robot path, or an empty string when no sub-robot contains @p path.
     */
    std::string owning(const std::string& path) const
    {
        std::string best;
        for (const auto& subRobot : ordered)
        {
            if (isAtOrBelow(path, subRobot) && subRobot.size() > best.size())
            {
                best = subRobot;
            }
        }
        return best;
    }
};

/**
 * @brief Collect the prims below a robot prim, excluding the robot prim itself, that have IsaacRobotAPI.
 *
 * @param[in] robotPrim The robot prim.
 * @return SubRobots The sub-robots in prim order.
 */
inline SubRobots collectSubRobots(const pxr::UsdPrim& robotPrim)
{
    SubRobots subRobots;
    const pxr::SdfPath robotPath = robotPrim.GetPath();
    for (const pxr::UsdPrim& prim : pxr::UsdPrimRange(robotPrim))
    {
        if (prim.GetPath() != robotPath && hasAppliedSchema(prim, Classes::ROBOT_API))
        {
            subRobots.ordered.push_back(prim.GetPath().GetString());
            subRobots.paths.insert(subRobots.ordered.back());
        }
    }
    return subRobots;
}

/**
 * @brief Find the prim with UsdPhysicsArticulationRootAPI at or below a prim, skipping sub-robot subtrees.
 *
 * @param[in] prim The prim to search from.
 * @param[in] subRobots Sub-robots whose subtrees are not searched.
 * @return pxr::UsdPrim The first prim found in prim order, or an invalid prim.
 */
inline pxr::UsdPrim findArticulationRoot(const pxr::UsdPrim& prim, const SubRobots& subRobots)
{
    if (prim.HasAPI<pxr::UsdPhysicsArticulationRootAPI>())
    {
        return prim;
    }
    pxr::UsdPrimRange range(prim);
    for (auto iterator = range.begin(); iterator != range.end(); ++iterator)
    {
        if (subRobots.paths.count(iterator->GetPath().GetString()) != 0)
        {
            iterator.PruneChildren();
            continue;
        }
        if (iterator->HasAPI<pxr::UsdPhysicsArticulationRootAPI>())
        {
            return *iterator;
        }
    }
    return pxr::UsdPrim();
}

/**
 * @brief Replace a relationship's targets with a prepend list.
 * @details
 * Matches the Python @c _set_targets_as_prepend helper: the targets are cleared without removing the spec and
 * re-added at the front of the prepend list, so stronger layers compose with the targets instead of
 * replacing them.
 *
 * @param[in] relationship The relationship to rewrite.
 * @param[in] targets The ordered targets.
 */
inline void setTargetsAsPrepend(const pxr::UsdRelationship& relationship, const pxr::SdfPathVector& targets)
{
    relationship.ClearTargets(false);
    for (auto iterator = targets.rbegin(); iterator != targets.rend(); ++iterator)
    {
        relationship.AddTarget(*iterator, pxr::UsdListPositionFrontOfPrependList);
    }
}

/**
 * @brief Joints keyed by the path of a body they connect, with the body index, in first-seen order.
 */
struct BodyJoints
{
    /** @brief Body paths in the order they were first seen. */
    std::vector<std::string> order;
    /** @brief For each body path, the joints that connect it and the body index it has in each joint. */
    std::unordered_map<std::string, std::vector<std::pair<pxr::UsdPrim, int>>> joints;

    /**
     * @brief Record that a joint connects a body.
     *
     * @param[in] body The body path.
     * @param[in] joint The joint prim.
     * @param[in] bodyIndex The body index (0 or 1) of @p body in @p joint.
     */
    void add(const std::string& body, const pxr::UsdPrim& joint, int bodyIndex)
    {
        auto [iterator, inserted] = joints.try_emplace(body);
        if (inserted)
        {
            order.push_back(body);
        }
        iterator->second.emplace_back(joint, bodyIndex);
    }

    /**
     * @brief Return the joints that connect a body.
     *
     * @param[in] body The body path.
     * @return const std::vector<std::pair<pxr::UsdPrim, int>>& The joints and body indices, possibly empty.
     */
    const std::vector<std::pair<pxr::UsdPrim, int>>& at(const std::string& body) const
    {
        static const std::vector<std::pair<pxr::UsdPrim, int>> s_kEmpty;
        const auto iterator = joints.find(body);
        return iterator == joints.end() ? s_kEmpty : iterator->second;
    }
};

/**
 * @brief Discover a robot's links and joints from its articulation without changing the stage.
 * @details
 * Matches the Python @c _discover_articulation_prims helper used by GetAllRobotLinks() and
 * GetAllRobotJoints(): starting at the robot's articulation root (outside sub-robots), a breadth-first walk
 * over the physics joints below @p robotPrim that are outside sub-robots collects the rigid bodies it reaches
 * and the joints it crosses. Sub-robot internals are skipped. When the articulation root is a joint, its
 * body0 target (or body1) is the start link and the joint is listed first.
 *
 * @param[in] stage The stage containing the robot.
 * @param[in] robotPrim The robot prim.
 * @return std::pair<std::vector<pxr::UsdPrim>, std::vector<pxr::UsdPrim>> The links and joints in walk order;
 *         both are empty when there is no articulation root.
 */
inline std::pair<std::vector<pxr::UsdPrim>, std::vector<pxr::UsdPrim>> discoverArticulationPrims(
    const pxr::UsdStagePtr& stage, const pxr::UsdPrim& robotPrim)
{
    if (!stage || !robotPrim)
    {
        return {};
    }
    const SubRobots subRobots = collectSubRobots(robotPrim);
    const pxr::UsdPrim articulationRoot = findArticulationRoot(robotPrim, subRobots);
    if (!articulationRoot)
    {
        return {};
    }

    std::vector<pxr::UsdPrim> articulationJoints;
    for (const pxr::UsdPrim& prim : pxr::UsdPrimRange(robotPrim))
    {
        if (prim.IsA<pxr::UsdPhysicsJoint>() && subRobots.owning(prim.GetPath().GetString()).empty())
        {
            articulationJoints.push_back(prim);
        }
    }

    pxr::UsdPrim rootLink = articulationRoot;
    pxr::UsdPrim rootJoint;
    if (articulationRoot.IsA<pxr::UsdPhysicsJoint>())
    {
        rootJoint = articulationRoot;
        pxr::SdfPath candidate = GetJointBodyRelationship(rootJoint, 0);
        if (candidate.IsEmpty())
        {
            candidate = GetJointBodyRelationship(rootJoint, 1);
        }
        if (!candidate.IsEmpty())
        {
            rootLink = stage->GetPrimAtPath(candidate);
        }
    }
    if (!rootLink)
    {
        return { {}, rootJoint ? std::vector<pxr::UsdPrim>{ rootJoint } : std::vector<pxr::UsdPrim>{} };
    }

    const std::string rootLinkKey = rootLink.GetPath().GetString();
    BodyJoints bodyJoints;
    for (const auto& joint : articulationJoints)
    {
        for (int bodyIndex = 0; bodyIndex < 2; ++bodyIndex)
        {
            const pxr::SdfPath body = GetJointBodyRelationship(joint, bodyIndex);
            if (body.IsEmpty())
            {
                continue;
            }
            bodyJoints.add(body.GetString(), joint, bodyIndex);
            if (!rootJoint && body.GetString() == rootLinkKey)
            {
                rootJoint = joint;
            }
        }
    }

    std::deque<pxr::UsdPrim> queue{ rootLink };
    std::unordered_set<std::string> visitedLinks;
    std::unordered_set<std::string> visitedJoints;
    std::vector<pxr::UsdPrim> orderedLinks;
    std::vector<pxr::UsdPrim> orderedJoints;
    if (rootJoint)
    {
        orderedJoints.push_back(rootJoint);
        visitedJoints.insert(rootJoint.GetPath().GetString());
    }
    while (!queue.empty())
    {
        const pxr::UsdPrim linkPrim = queue.front();
        queue.pop_front();
        const std::string linkKey = linkPrim.GetPath().GetString();
        if (!visitedLinks.insert(linkKey).second || !subRobots.owning(linkKey).empty())
        {
            continue;
        }
        if (linkPrim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
        {
            orderedLinks.push_back(linkPrim);
        }
        for (const auto& [joint, bodyIndex] : bodyJoints.at(linkKey))
        {
            if (visitedJoints.insert(joint.GetPath().GetString()).second)
            {
                orderedJoints.push_back(joint);
            }
            const pxr::SdfPath other = GetJointBodyRelationship(joint, 1 - bodyIndex);
            if (other.IsEmpty() || visitedLinks.count(other.GetString()) != 0)
            {
                continue;
            }
            if (pxr::UsdPrim otherPrim = stage->GetPrimAtPath(other))
            {
                queue.push_back(otherPrim);
            }
        }
    }
    return { orderedLinks, orderedJoints };
}

/**
 * @brief The result of an articulation graph walk.
 */
struct ArticulationGraph
{
    /** @brief The link the walk started from; may be invalid. */
    pxr::UsdPrim rootLink;
    /** @brief The joint attached to the root link; may be invalid. */
    pxr::UsdPrim rootJoint;
    /** @brief The rigid-body links and sub-robots, in discovery order. */
    std::vector<pxr::UsdPrim> links;
    /** @brief The joints and sub-robots, in discovery order. */
    std::vector<pxr::UsdPrim> joints;
};

/**
 * @brief Walk a robot's articulation graph and apply IsaacLinkAPI and IsaacJointAPI.
 * @details
 * Matches the Python @c _discover_articulation_graph helper with its default options (depth-first, no
 * site detection, no root link override):
 *
 * - The articulation root is the first prim with UsdPhysicsArticulationRootAPI at or below
 *   @p articulationPrim, outside sub-robots; @p robotPrim is searched instead when @p articulationPrim is
 *   invalid or is or is inside a sub-robot, and is the root when the search finds none.
 * - Every physics joint below @p robotPrim is considered, except joints whose bodies are both inside
 *   sub-robots.
 * - When the articulation root is a joint, its body0 (or body1) target is the root link. When the root link is
 *   not a rigid body, the rigid body that is most often body0 and least often body1 is used instead, the
 *   shallower path winning a tie.
 * - The walk is depth-first. Each rigid body reached gets IsaacLinkAPI and each joint crossed gets
 *   IsaacJointAPI. A body inside a sub-robot adds the sub-robot prim to both lists, once, and the walk does
 *   not enter it.
 * - Joints the walk does not reach are then added with their rigid-body ends, provided the APIs can be
 *   applied, and sub-robots that are still not listed are appended in prim order.
 *
 * @param[in] stage The stage containing the robot.
 * @param[in] robotPrim The robot prim.
 * @param[in] articulationPrim Optional prim to search for the articulation root instead of @p robotPrim.
 * @return ArticulationGraph The walk result.
 */
inline ArticulationGraph discoverArticulationGraph(const pxr::UsdStagePtr& stage,
                                                   const pxr::UsdPrim& robotPrim,
                                                   const pxr::UsdPrim& articulationPrim)
{
    ArticulationGraph graph;
    const SubRobots subRobots = collectSubRobots(robotPrim);

    // The search skips sub-robots, whose articulation roots belong to them. An articulation prim that is or is
    // inside a sub-robot belongs to that robot too, so the robot's own root is searched for instead.
    const bool useArticulationPrim = articulationPrim && subRobots.owning(articulationPrim.GetPath().GetString()).empty();
    pxr::UsdPrim articulationRoot = findArticulationRoot(useArticulationPrim ? articulationPrim : robotPrim, subRobots);
    if (!articulationRoot)
    {
        // Assets without an articulation root use the robot prim; the fallback sweeps in
        // PopulateRobotSchemaFromArticulation() then find their joints and rigid bodies.
        articulationRoot = robotPrim;
    }

    std::vector<pxr::UsdPrim> articulationJoints;
    for (const pxr::UsdPrim& prim : pxr::UsdPrimRange(robotPrim))
    {
        if (!prim.IsA<pxr::UsdPhysicsJoint>())
        {
            continue;
        }
        // A joint belongs to the parent robot unless every body it has is inside a sub-robot.
        bool inParent = false;
        for (int bodyIndex = 0; bodyIndex < 2; ++bodyIndex)
        {
            const pxr::SdfPath body = GetJointBodyRelationship(prim, bodyIndex);
            inParent = inParent || (!body.IsEmpty() && subRobots.owning(body.GetString()).empty());
        }
        if (inParent)
        {
            articulationJoints.push_back(prim);
        }
    }

    pxr::UsdPrim rootLink = articulationRoot;
    if (articulationRoot.IsA<pxr::UsdPhysicsJoint>())
    {
        graph.rootJoint = articulationRoot;
        pxr::SdfPath candidate = GetJointBodyRelationship(articulationRoot, 0);
        if (candidate.IsEmpty())
        {
            candidate = GetJointBodyRelationship(articulationRoot, 1);
        }
        if (!candidate.IsEmpty())
        {
            rootLink = stage->GetPrimAtPath(candidate);
        }
    }
    if (!rootLink)
    {
        return graph;
    }

    std::string rootLinkKey = rootLink.GetPath().GetString();
    BodyJoints bodyJoints;
    for (const auto& joint : articulationJoints)
    {
        for (int bodyIndex = 0; bodyIndex < 2; ++bodyIndex)
        {
            const pxr::SdfPath body = GetJointBodyRelationship(joint, bodyIndex);
            if (body.IsEmpty())
            {
                continue;
            }
            bodyJoints.add(body.GetString(), joint, bodyIndex);
            if (!graph.rootJoint && body.GetString() == rootLinkKey)
            {
                graph.rootJoint = joint;
            }
        }
    }

    if (!rootLink.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
    {
        // The articulation root is a grouping prim: score each rigid body +1 per body0 and -1 per body1.
        std::unordered_map<std::string, int> scores;
        for (const auto& joint : articulationJoints)
        {
            const pxr::SdfPath body0 = GetJointBodyRelationship(joint, 0);
            const pxr::SdfPath body1 = GetJointBodyRelationship(joint, 1);
            if (!body0.IsEmpty())
            {
                ++scores[body0.GetString()];
            }
            if (!body1.IsEmpty())
            {
                --scores[body1.GetString()];
            }
        }
        std::string bestPath;
        int bestScore = 0;
        std::ptrdiff_t bestDepth = 0;
        for (const auto& bodyPath : bodyJoints.order)
        {
            if (!subRobots.owning(bodyPath).empty())
            {
                continue;
            }
            const pxr::UsdPrim candidate = stage->GetPrimAtPath(pxr::SdfPath(bodyPath));
            if (!candidate || !candidate.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
            {
                continue;
            }
            const int score = scores[bodyPath];
            const auto depth = std::count(bodyPath.begin(), bodyPath.end(), '/');
            if (bestPath.empty() || score > bestScore || (score == bestScore && depth < bestDepth))
            {
                bestPath = bodyPath;
                bestScore = score;
                bestDepth = depth;
            }
        }
        if (!bestPath.empty())
        {
            rootLink = stage->GetPrimAtPath(pxr::SdfPath(bestPath));
            rootLinkKey = bestPath;
        }
    }
    graph.rootLink = rootLink;

    std::unordered_set<std::string> visitedLinks;
    std::unordered_set<std::string> visitedJoints;
    // Lists a sub-robot once, in both lists, the first time the walk reaches it.
    const auto addSubRobot = [&](const std::string& subRobot)
    {
        if (!visitedLinks.insert(subRobot).second)
        {
            return;
        }
        if (pxr::UsdPrim subRobotPrim = stage->GetPrimAtPath(pxr::SdfPath(subRobot)))
        {
            graph.links.push_back(subRobotPrim);
            graph.joints.push_back(subRobotPrim);
        }
    };

    if (graph.rootJoint)
    {
        graph.joints.push_back(graph.rootJoint);
        visitedJoints.insert(graph.rootJoint.GetPath().GetString());
        applySchema(graph.rootJoint, Classes::JOINT_API);
    }

    std::vector<pxr::UsdPrim> stack{ rootLink };
    while (!stack.empty())
    {
        pxr::UsdPrim linkPrim = stack.back();
        stack.pop_back();
        const std::string linkKey = linkPrim.GetPath().GetString();
        if (!visitedLinks.insert(linkKey).second)
        {
            continue;
        }
        if (linkPrim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
        {
            applySchema(linkPrim, Classes::LINK_API);
            graph.links.push_back(linkPrim);
        }

        std::vector<pxr::UsdPrim> neighbours;
        for (auto [joint, bodyIndex] : bodyJoints.at(linkKey))
        {
            if (visitedJoints.insert(joint.GetPath().GetString()).second)
            {
                applySchema(joint, Classes::JOINT_API);
                graph.joints.push_back(joint);
            }
            const pxr::SdfPath other = GetJointBodyRelationship(joint, 1 - bodyIndex);
            if (other.IsEmpty())
            {
                continue;
            }
            const std::string otherKey = other.GetString();
            const std::string subRobot = subRobots.owning(otherKey);
            if (!subRobot.empty())
            {
                addSubRobot(subRobot);
                continue;
            }
            if (visitedLinks.count(otherKey) != 0)
            {
                continue;
            }
            if (pxr::UsdPrim otherPrim = stage->GetPrimAtPath(other))
            {
                neighbours.push_back(otherPrim);
            }
        }
        // Push in reverse so that the first neighbour is visited first.
        stack.insert(stack.end(), neighbours.rbegin(), neighbours.rend());
    }

    // Recover joints and rigid bodies of components the walk cannot reach, for example behind a fixed joint
    // that a converter collapsed into a non-rigid frame.
    for (pxr::UsdPrim joint : articulationJoints)
    {
        const std::string jointKey = joint.GetPath().GetString();
        if (visitedJoints.count(jointKey) != 0 || !applySchema(joint, Classes::JOINT_API))
        {
            continue;
        }
        graph.joints.push_back(joint);
        visitedJoints.insert(jointKey);
        for (int bodyIndex = 0; bodyIndex < 2; ++bodyIndex)
        {
            const pxr::SdfPath body = GetJointBodyRelationship(joint, bodyIndex);
            if (body.IsEmpty())
            {
                continue;
            }
            const std::string bodyKey = body.GetString();
            const std::string subRobot = subRobots.owning(bodyKey);
            if (!subRobot.empty())
            {
                addSubRobot(subRobot);
                continue;
            }
            if (visitedLinks.count(bodyKey) != 0)
            {
                continue;
            }
            pxr::UsdPrim bodyPrim = stage->GetPrimAtPath(body);
            if (!bodyPrim || !bodyPrim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>() || !applySchema(bodyPrim, Classes::LINK_API))
            {
                continue;
            }
            visitedLinks.insert(bodyKey);
            graph.links.push_back(bodyPrim);
        }
    }

    // Sub-robots that no joint reaches are still listed, at the end.
    for (const auto& subRobot : subRobots.ordered)
    {
        addSubRobot(subRobot);
    }
    return graph;
}

/// @endcond
} // namespace details

/**
 * @brief Update deprecated schemas on a robot prim hierarchy.
 * @details
 * Traverses the robot prim and its descendants and, like the Python @c UpdateDeprecatedSchemas helper:
 *
 * - Migrates joint-only legacy @c isaac:nameOverride opinions held by the edit target to
 *   @c isaac:NameOverride (see details::migrateJointNameOverride()).
 * - Replaces IsaacReferencePointAPI with IsaacSiteAPI in the @c apiSchemas list op that the edit target holds
 *   for the prim, at the spec path the edit target maps the prim to. The replacement takes the deprecated
 *   item's place in each list, or the deprecated item is dropped when the list already holds IsaacSiteAPI; the
 *   other fields of the list op, such as deleted items, are kept.
 * - Migrates the deprecated DOF offsets of prims with IsaacJointAPI, in any layer, with
 *   details::UpdateDeprecatedJointDofOrder().
 *
 * Referenced and other non-edit-target layers are not changed.
 *
 * @param[in,out] robotPrim The robot prim to update.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void UpdateDeprecatedSchemas(pxr::UsdPrim& robotPrim)
{
    if (!robotPrim)
    {
        return;
    }

    pxr::UsdStageWeakPtr stageWeak = robotPrim.GetStage();
    pxr::UsdStagePtr stage = stageWeak;
    if (!stage)
    {
        return;
    }
    const pxr::UsdEditTarget editTarget = stage->GetEditTarget();

    const pxr::TfToken referencePointToken = className(Classes::REFERENCE_POINT_API);
    const pxr::TfToken siteToken = className(Classes::SITE_API);
    // Replaces the reference point API with the site API in one list and returns whether the list changed.
    const auto replaceReferencePoint = [&](pxr::SdfTokenListOp::ItemVector& items)
    {
        const auto found = std::find(items.begin(), items.end(), referencePointToken);
        if (found == items.end())
        {
            return false;
        }
        if (std::find(items.begin(), items.end(), siteToken) != items.end())
        {
            items.erase(std::remove(items.begin(), items.end(), referencePointToken), items.end());
        }
        else
        {
            std::replace(items.begin(), items.end(), referencePointToken, siteToken);
        }
        return true;
    };

    for (pxr::UsdPrim prim : pxr::UsdPrimRange(robotPrim))
    {
        details::migrateJointNameOverride(prim);

        const pxr::SdfPrimSpecHandle primSpec = editTarget.GetPrimSpecForScenePath(prim.GetPath());
        const pxr::VtValue apiSchemasValue = primSpec ? primSpec->GetInfo(pxr::UsdTokens->apiSchemas) : pxr::VtValue();
        if (apiSchemasValue.IsHolding<pxr::SdfTokenListOp>())
        {
            pxr::SdfTokenListOp apiSchemas = apiSchemasValue.UncheckedGet<pxr::SdfTokenListOp>();
            bool updated = false;
            for (const pxr::SdfListOpType type :
                 { pxr::SdfListOpTypePrepended, pxr::SdfListOpTypeAppended, pxr::SdfListOpTypeExplicit,
                   pxr::SdfListOpTypeAdded, pxr::SdfListOpTypeOrdered })
            {
                // Setting an explicit list makes the list op explicit, so explicit items are only read from
                // an explicit list op.
                if (type == pxr::SdfListOpTypeExplicit && !apiSchemas.IsExplicit())
                {
                    continue;
                }
                pxr::SdfTokenListOp::ItemVector items = apiSchemas.GetItems(type);
                if (replaceReferencePoint(items))
                {
                    apiSchemas.SetItems(items, type);
                    updated = true;
                }
            }
            if (updated)
            {
                primSpec->SetInfo(pxr::UsdTokens->apiSchemas, pxr::VtValue(apiSchemas));
            }
        }

        if (details::hasAppliedSchema(prim, Classes::JOINT_API))
        {
            details::UpdateDeprecatedJointDofOrder(prim);
        }
    }
}

/**
 * @brief Populate robot schema data from a physics articulation.
 * @details
 * Matches the Python @c PopulateRobotSchemaFromArticulation helper with its default options (depth-first
 * traversal, no site detection):
 *
 * - details::discoverArticulationGraph() walks the articulation and applies IsaacLinkAPI and IsaacJointAPI.
 * - When the walk finds no joints, every physics joint below @p robotPrim that accepts IsaacJointAPI is
 *   added. When it then still finds no links or no joints, every rigid body below @p robotPrim gets
 *   IsaacLinkAPI and is added.
 * - The robot's links relationship is set to the prims with IsaacLinkAPI, IsaacSiteAPI, or IsaacRobotAPI and
 *   its joints relationship to the prims with IsaacJointAPI or IsaacRobotAPI, in discovery order. Both are
 *   written as prepend lists that replace the targets the edit target held before (see
 *   details::setTargetsAsPrepend()).
 *
 * @param[in] stage Stage containing the articulation.
 * @param[in,out] robotPrim Robot prim that stores the relationships.
 * @param[in] articulationPrim Optional prim at or above the prim that has the
 *            UsdPhysicsArticulationRootAPI applied.
 *
 * @return std::pair<pxr::UsdPrim, pxr::UsdPrim> Root link prim and root joint prim. Both are invalid when
 *         @p stage or @p robotPrim is invalid. Without an articulation root the root link is @p robotPrim or
 *         the best-scoring rigid body. The root joint is the articulation root prim when it is a joint,
 *         otherwise the first joint whose body0 or body1 targets the root link; it is invalid when there is
 *         none.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::pair<pxr::UsdPrim, pxr::UsdPrim> PopulateRobotSchemaFromArticulation(const pxr::UsdStagePtr& stage,
                                                                                 pxr::UsdPrim& robotPrim,
                                                                                 pxr::UsdPrim articulationPrim)
{
    if (!stage || !robotPrim)
    {
        return { pxr::UsdPrim(), pxr::UsdPrim() };
    }

    details::ArticulationGraph graph = details::discoverArticulationGraph(stage, robotPrim, articulationPrim);

    // Fallback sweeps for assets the walk cannot follow, such as rigid-body-only vehicles or instanced
    // compositions.
    if (graph.joints.empty())
    {
        std::unordered_set<std::string> visited;
        for (pxr::UsdPrim prim : pxr::UsdPrimRange(robotPrim))
        {
            if (prim.IsA<pxr::UsdPhysicsJoint>() && details::applySchema(prim, Classes::JOINT_API) &&
                visited.insert(prim.GetPath().GetString()).second)
            {
                graph.joints.push_back(prim);
            }
        }
    }
    if (graph.links.empty() || graph.joints.empty())
    {
        std::unordered_set<std::string> visited;
        for (const auto& link : graph.links)
        {
            visited.insert(link.GetPath().GetString());
        }
        for (pxr::UsdPrim prim : pxr::UsdPrimRange(robotPrim))
        {
            if (!prim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
            {
                continue;
            }
            details::applySchema(prim, Classes::LINK_API);
            if (visited.insert(prim.GetPath().GetString()).second)
            {
                graph.links.push_back(prim);
            }
        }
    }

    pxr::SdfPathVector linkTargets;
    for (const auto& prim : graph.links)
    {
        if (details::hasAppliedSchema(prim, Classes::LINK_API) || details::hasAppliedSchema(prim, Classes::SITE_API) ||
            details::hasAppliedSchema(prim, Classes::ROBOT_API))
        {
            linkTargets.push_back(prim.GetPath());
        }
    }
    pxr::SdfPathVector jointTargets;
    for (const auto& prim : graph.joints)
    {
        if (details::hasAppliedSchema(prim, Classes::JOINT_API) || details::hasAppliedSchema(prim, Classes::ROBOT_API))
        {
            jointTargets.push_back(prim.GetPath());
        }
    }
    details::setTargetsAsPrepend(
        robotPrim.CreateRelationship(relationNames.at(Relations::ROBOT_LINKS), true), linkTargets);
    details::setTargetsAsPrepend(
        robotPrim.CreateRelationship(relationNames.at(Relations::ROBOT_JOINTS), true), jointTargets);

    return { graph.rootLink, graph.rootJoint };
}

} // namespace schema
} // namespace robot
} // namespace isaacsim
