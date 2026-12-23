// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "robot_schema.hpp"

#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/gf/quatd.h>
#include <pxr/base/gf/quatf.h>
#include <pxr/base/gf/vec3d.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/vt/types.h>
#include <pxr/pxr.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/relationship.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usd/timeCode.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include <pxr/usd/usdPhysics/joint.h>
#include <pxr/usd/usdPhysics/rigidBodyAPI.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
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

namespace details
{
/// @cond INTERNAL

/**
 * @brief Collect prims by walking a robot's relationship, like the Python @c _collect_robot_prims helper.
 * @details
 * A prim without IsaacRobotAPI is collected when @p include accepts it. A robot prim is read through
 * @p relation: each target that @p include accepts is collected, and each other target that @p descend accepts
 * is walked recursively. Every prim is visited at most once, so cyclic relationships terminate.
 *
 * @param[in] stage The stage containing the prims.
 * @param[in] prim The prim to start from.
 * @param[in] relation The relationship to walk.
 * @param[in] include Whether a prim is collected.
 * @param[in] descend Whether a target that is not collected is walked.
 * @param[in,out] visited Paths already visited.
 * @param[in,out] collected The collected prims, in relationship order.
 */
inline void collectRobotPrims(const pxr::UsdStagePtr& stage,
                              const pxr::UsdPrim& prim,
                              Relations relation,
                              const std::function<bool(const pxr::UsdPrim&)>& include,
                              const std::function<bool(const pxr::UsdPrim&)>& descend,
                              std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash>& visited,
                              std::vector<pxr::UsdPrim>& collected)
{
    if (!prim || !visited.insert(prim.GetPath()).second)
    {
        return;
    }
    // A robot prim is read through its relationship even when it also matches, for example a robot prim that
    // is also its own root link.
    if (!hasAppliedSchema(prim, Classes::ROBOT_API))
    {
        if (include(prim))
        {
            collected.push_back(prim);
        }
        return;
    }
    const pxr::UsdRelationship relationship = prim.GetRelationship(relationNames.at(relation));
    pxr::SdfPathVector targets;
    if (!relationship || !relationship.GetTargets(&targets))
    {
        return;
    }
    for (const auto& target : targets)
    {
        const pxr::UsdPrim child = stage->GetPrimAtPath(target);
        if (!child)
        {
            continue;
        }
        if (include(child))
        {
            collected.push_back(child);
        }
        else if (descend(child))
        {
            collectRobotPrims(stage, child, relation, include, descend, visited, collected);
        }
    }
}

/**
 * @brief Append the prims of @p discovered that are not in @p prims.
 *
 * @param[in,out] prims The prims to extend.
 * @param[in] discovered The candidate prims, in order.
 */
inline void appendMissing(std::vector<pxr::UsdPrim>& prims, const std::vector<pxr::UsdPrim>& discovered)
{
    std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash> paths;
    for (const auto& prim : prims)
    {
        paths.insert(prim.GetPath());
    }
    for (const auto& prim : discovered)
    {
        if (paths.insert(prim.GetPath()).second)
        {
            prims.push_back(prim);
        }
    }
}

/// @endcond
} // namespace details

/**
 * @brief Gather all joint prims of a robot.
 * @details
 * Matches the Python @c GetAllRobotJoints helper. When @p robotLinkPrim has IsaacRobotAPI, the targets of its
 * @c isaac:physics:robotJoints relationship that have IsaacJointAPI are collected in order; when
 * @p parseNestedRobots is true, targets with IsaacRobotAPI are read the same way, recursively. Otherwise
 * @p robotLinkPrim itself is returned when it has IsaacJointAPI. Joints that the robot's articulation reaches
 * (see details::discoverArticulationPrims()) but that the relationship misses are appended at the end. When
 * neither finds any, a robot prim that is itself a joint is returned on its own. Unlike the Python helper, no
 * warning is logged for missed joints.
 *
 * @param[in] stage Stage that owns the prims.
 * @param[in] robotLinkPrim Prim that anchors the traversal.
 * @param[in] parseNestedRobots Whether to read the joints of nested robots.
 *
 * @return std::vector<pxr::UsdPrim> Collection of joint prims.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::vector<pxr::UsdPrim> GetAllRobotJoints(const pxr::UsdStagePtr& stage,
                                                   const pxr::UsdPrim& robotLinkPrim,
                                                   bool parseNestedRobots = true)
{
    std::vector<pxr::UsdPrim> joints;
    if (!stage || !robotLinkPrim)
    {
        return joints;
    }
    const auto include = [](const pxr::UsdPrim& prim) { return details::hasAppliedSchema(prim, Classes::JOINT_API); };
    std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash> visited;
    details::collectRobotPrims(
        stage, robotLinkPrim, Relations::ROBOT_JOINTS, include,
        [parseNestedRobots](const pxr::UsdPrim& prim)
        { return parseNestedRobots && details::hasAppliedSchema(prim, Classes::ROBOT_API); },
        visited, joints);
    details::appendMissing(joints, details::discoverArticulationPrims(stage, robotLinkPrim).second);
    if (joints.empty() && include(robotLinkPrim))
    {
        // A robot with no listed or discovered joints that is itself a joint is its own joint.
        joints.push_back(robotLinkPrim);
    }
    return joints;
}

/**
 * @brief Gather all link prims of a robot.
 * @details
 * Matches the Python @c GetAllRobotLinks helper. When @p robotLinkPrim has IsaacRobotAPI, the targets of its
 * @c isaac:physics:robotLinks relationship that have IsaacLinkAPI (or, when @p includeReferencePoints is true,
 * IsaacSiteAPI or IsaacReferencePointAPI) are collected in order, and targets with IsaacRobotAPI are read the
 * same way, recursively. Otherwise @p robotLinkPrim itself is returned when it qualifies. Rigid bodies that the
 * robot's articulation reaches (see details::discoverArticulationPrims()) but that the relationship misses are
 * appended at the end. When neither finds any, a robot prim that is itself a link (such as a single-body robot)
 * is returned on its own. Unlike the Python helper, no warning is logged for missed links or for reference
 * points.
 *
 * @param[in] stage Stage that owns the prims.
 * @param[in] robotLinkPrim Prim that anchors the traversal.
 * @param[in] includeReferencePoints Includes site and reference point prims as links.
 *
 * @return std::vector<pxr::UsdPrim> Collection of link prims.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::vector<pxr::UsdPrim> GetAllRobotLinks(const pxr::UsdStagePtr& stage,
                                                  const pxr::UsdPrim& robotLinkPrim,
                                                  bool includeReferencePoints = false)
{
    std::vector<pxr::UsdPrim> links;
    if (!stage || !robotLinkPrim)
    {
        return links;
    }
    const auto include = [includeReferencePoints](const pxr::UsdPrim& prim)
    {
        return details::hasAppliedSchema(prim, Classes::LINK_API) ||
               (includeReferencePoints && (details::hasAppliedSchema(prim, Classes::SITE_API) ||
                                           details::hasAppliedSchema(prim, Classes::REFERENCE_POINT_API)));
    };
    std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash> visited;
    details::collectRobotPrims(
        stage, robotLinkPrim, Relations::ROBOT_LINKS, include,
        [](const pxr::UsdPrim& prim) { return details::hasAppliedSchema(prim, Classes::ROBOT_API); }, visited, links);
    details::appendMissing(links, details::discoverArticulationPrims(stage, robotLinkPrim).first);
    if (links.empty() && include(robotLinkPrim))
    {
        // A single-body robot with no listed or discovered links that is itself a link is its own link.
        links.push_back(robotLinkPrim);
    }
    return links;
}

/**
 * @brief Collect every prim in a robot's subtree that applies an Isaac robot-schema API.
 * @details
 * Descends `robotPrim` (depth-first prim-tree order) and returns prims tagged with any of:
 * `IsaacRobotAPI` (nested sub-robots), `IsaacLinkAPI`, `IsaacJointAPI`, `IsaacSiteAPI`,
 * `IsaacReferencePointAPI`. Callers filter by API as needed. The APIs are read from the composed
 * `apiSchemas` metadata, so the robot schema plugin does not need to be registered.
 *
 * This is a pure schema query — it does not assign frame relationships, parent links,
 * or any consumer-specific semantics; consumers reconstruct those from the returned prims.
 *
 * @param[in] stage Stage that owns the prims.
 * @param[in] robotPrim Prim whose subtree to walk (caller typically passes an
 *                      `IsaacRobotAPI`-bearing prim).
 *
 * @return Prims in depth-first descent order. Empty on invalid input or no
 *         schema-tagged descendants.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::vector<pxr::UsdPrim> GetAllRobotComponents(const pxr::UsdStagePtr& stage, const pxr::UsdPrim& robotPrim)
{
    std::vector<pxr::UsdPrim> components;
    if (!stage || !robotPrim)
    {
        return components;
    }
    const std::array<Classes, 5> isaacApis = { Classes::ROBOT_API, Classes::LINK_API, Classes::JOINT_API,
                                               Classes::SITE_API, Classes::REFERENCE_POINT_API };
    for (const pxr::UsdPrim& descendant : pxr::UsdPrimRange(robotPrim))
    {
        if (std::any_of(isaacApis.begin(), isaacApis.end(),
                        [&descendant](Classes api) { return details::hasAppliedSchema(descendant, api); }))
        {
            components.push_back(descendant);
        }
    }
    return components;
}

/**
 * @brief Return the named pose prims of a robot.
 * @details
 * Matches the Python @c GetAllNamedPoses helper.
 *
 * @param[in] stage Stage that owns the prims.
 * @param[in] robotPrim The robot prim.
 * @return std::vector<pxr::UsdPrim> The valid targets of @c isaac:robot:namedPoses, in order; empty when
 *         @p robotPrim does not have IsaacRobotAPI.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::vector<pxr::UsdPrim> GetAllNamedPoses(const pxr::UsdStagePtr& stage, const pxr::UsdPrim& robotPrim)
{
    std::vector<pxr::UsdPrim> poses;
    if (!stage || !robotPrim || !details::hasAppliedSchema(robotPrim, Classes::ROBOT_API))
    {
        return poses;
    }
    const pxr::UsdRelationship relationship = robotPrim.GetRelationship(relationNames.at(Relations::NAMED_POSES));
    pxr::SdfPathVector targets;
    if (!relationship || !relationship.GetTargets(&targets))
    {
        return poses;
    }
    for (const auto& target : targets)
    {
        if (pxr::UsdPrim prim = stage->GetPrimAtPath(target))
        {
            poses.push_back(prim);
        }
    }
    return poses;
}

namespace details
{
/// @cond INTERNAL

/**
 * @brief Return the first target of a relationship of a prim.
 *
 * @param[in] prim The prim.
 * @param[in] relation The relationship.
 * @return pxr::SdfPath The first target, or an empty path.
 */
inline pxr::SdfPath getFirstTarget(const pxr::UsdPrim& prim, Relations relation)
{
    pxr::SdfPathVector targets;
    if (!prim)
    {
        return pxr::SdfPath();
    }
    const pxr::UsdRelationship relationship = prim.GetRelationship(relationNames.at(relation));
    if (!relationship || !relationship.GetTargets(&targets) || targets.empty())
    {
        return pxr::SdfPath();
    }
    return targets.front();
}

/**
 * @brief Read the value of an attribute of a prim.
 *
 * @tparam T The value type.
 * @param[in] prim The prim.
 * @param[in] attribute The attribute.
 * @return std::optional<T> The value, or std::nullopt when the attribute does not exist or has no value of
 *         type @p T.
 */
template <typename T>
std::optional<T> getAttributeValue(const pxr::UsdPrim& prim, Attributes attribute)
{
    T value;
    const pxr::UsdAttribute usdAttribute = prim ? prim.GetAttribute(getAttributeName(attribute)) : pxr::UsdAttribute();
    if (!usdAttribute || !usdAttribute.Get(&value))
    {
        return std::nullopt;
    }
    return value;
}

/// @endcond
} // namespace details

/**
 * @brief Get the start link of a named pose.
 *
 * @param[in] namedPosePrim The named pose prim.
 * @return pxr::SdfPath The first target of @c isaac:robot:pose:startLink, or an empty path.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline pxr::SdfPath GetNamedPoseStartLink(const pxr::UsdPrim& namedPosePrim)
{
    return details::getFirstTarget(namedPosePrim, Relations::POSE_START_LINK);
}

/**
 * @brief Get the end link of a named pose.
 *
 * @param[in] namedPosePrim The named pose prim.
 * @return pxr::SdfPath The first target of @c isaac:robot:pose:endLink, or an empty path.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline pxr::SdfPath GetNamedPoseEndLink(const pxr::UsdPrim& namedPosePrim)
{
    return details::getFirstTarget(namedPosePrim, Relations::POSE_END_LINK);
}

/**
 * @brief Get the joints of a named pose.
 *
 * @param[in] namedPosePrim The named pose prim.
 * @return pxr::SdfPathVector The targets of @c isaac:robot:pose:joints, in order.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline pxr::SdfPathVector GetNamedPoseJoints(const pxr::UsdPrim& namedPosePrim)
{
    pxr::SdfPathVector targets;
    if (namedPosePrim)
    {
        if (const pxr::UsdRelationship relationship =
                namedPosePrim.GetRelationship(relationNames.at(Relations::POSE_JOINTS)))
        {
            relationship.GetTargets(&targets);
        }
    }
    return targets;
}

/**
 * @brief Get the joint values of a named pose.
 *
 * @param[in] namedPosePrim The named pose prim.
 * @return std::optional<pxr::VtFloatArray> The value of @c isaac:robot:pose:jointValues, or std::nullopt.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::optional<pxr::VtFloatArray> GetNamedPoseJointValues(const pxr::UsdPrim& namedPosePrim)
{
    return details::getAttributeValue<pxr::VtFloatArray>(namedPosePrim, Attributes::POSE_JOINT_VALUES);
}

/**
 * @brief Get the per-joint fixed flags of a named pose.
 *
 * @param[in] namedPosePrim The named pose prim.
 * @return std::optional<pxr::VtBoolArray> The value of @c isaac:robot:pose:jointFixed, or std::nullopt.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::optional<pxr::VtBoolArray> GetNamedPoseJointFixed(const pxr::UsdPrim& namedPosePrim)
{
    return details::getAttributeValue<pxr::VtBoolArray>(namedPosePrim, Attributes::POSE_JOINT_FIXED);
}

/**
 * @brief Get whether a named pose is valid.
 *
 * @param[in] namedPosePrim The named pose prim.
 * @return std::optional<bool> The value of @c isaac:robot:pose:valid, or std::nullopt.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::optional<bool> GetNamedPoseValid(const pxr::UsdPrim& namedPosePrim)
{
    return details::getAttributeValue<bool>(namedPosePrim, Attributes::POSE_VALID);
}

/**
 * @brief Build a child-link to parent-link path map from an `IsaacRobotAPI` prim.
 * @details
 * Walks `isaac:physics:robotJoints` rel targets; for each joint, reads `body0` (parent)
 * and `body1` (child) via `GetJointBodyRelationship` and records `body1 -> body0`.
 * Links not referenced as any joint's `body1` (the articulation-root link) do not appear
 * in the returned map — callers should treat absence as "parents to world / outer scope".
 *
 * @param[in] stage Stage that owns the prims.
 * @param[in] robotPrim The `IsaacRobotAPI`-bearing prim (caller should verify this).
 *
 * @return Map of `child_link_path` -> `parent_link_path`; empty if no robotJoints rel.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::unordered_map<std::string, std::string> GetRobotLinkParentMap(const pxr::UsdStagePtr& stage,
                                                                          const pxr::UsdPrim& robotPrim)
{
    std::unordered_map<std::string, std::string> parentMap;
    if (!stage || !robotPrim)
    {
        return parentMap;
    }
    pxr::UsdRelationship robotJointsRel = robotPrim.GetRelationship(relationNames.at(Relations::ROBOT_JOINTS));
    if (!robotJointsRel)
    {
        return parentMap;
    }
    pxr::SdfPathVector jointPaths;
    robotJointsRel.GetTargets(&jointPaths);
    for (const auto& jointPath : jointPaths)
    {
        pxr::UsdPrim jointPrim = stage->GetPrimAtPath(jointPath);
        if (!jointPrim)
        {
            continue;
        }
        pxr::SdfPath body0Path = GetJointBodyRelationship(jointPrim, 0);
        pxr::SdfPath body1Path = GetJointBodyRelationship(jointPrim, 1);
        if (body0Path.IsEmpty() || body1Path.IsEmpty())
        {
            continue;
        }
        parentMap[body1Path.GetString()] = body0Path.GetString();
    }
    return parentMap;
}

/**
 * @class RobotLinkNode
 * @brief Node representation for the robot kinematic tree.
 * @details
 * Stores the prim metadata, parent relationship, outgoing child links, and
 * the joint that attaches the node to its parent.
 */
class RobotLinkNode
{
public:
    /**
     * @brief Construct a node for a given prim.
     *
     * @param[in] prim Prim represented by this node.
     * @param[in] parent Parent node in the tree. The node keeps only a weak reference, so
     *            getParent() returns nullptr once the parent is destroyed; the caller must
     *            keep the parent alive, for example by holding the tree root.
     * @param[in] joint Joint that connects the parent to this node.
     */
    RobotLinkNode(const pxr::UsdPrim& prim = pxr::UsdPrim(),
                  const std::shared_ptr<RobotLinkNode>& parent = nullptr,
                  const pxr::UsdPrim& joint = pxr::UsdPrim())
        : m_prim(prim), m_parent(parent), m_jointToParent(joint)
    {
        if (m_prim)
        {
            m_path = m_prim.GetPath();
            m_name = m_prim.GetName().GetString();
        }
    }

    /**
     * @brief Add a child node.
     *
     * @param[in] child Node to append.
     */
    void addChild(const std::shared_ptr<RobotLinkNode>& child)
    {
        m_children.push_back(child);
    }

    /**
     * @brief Record a joint connected to this link.
     *
     * @param[in] joint Joint prim to store.
     */
    void addJoint(const pxr::UsdPrim& joint)
    {
        m_joints.push_back(joint);
    }

    /**
     * @brief Access the prim associated with this node.
     *
     * @return const pxr::UsdPrim& Referenced prim.
     */
    const pxr::UsdPrim& getPrim() const
    {
        return m_prim;
    }

    /**
     * @brief Access the prim path.
     *
     * @return const pxr::SdfPath& Referenced path.
     */
    const pxr::SdfPath& getPath() const
    {
        return m_path;
    }

    /**
     * @brief Access the prim name.
     *
     * @return const std::string& Prim name.
     */
    const std::string& getName() const
    {
        return m_name;
    }

    /**
     * @brief Get the parent node.
     *
     * @return std::shared_ptr<RobotLinkNode> Parent node, or nullptr when the node has no
     *         parent or the parent has been destroyed.
     */
    std::shared_ptr<RobotLinkNode> getParent() const
    {
        return m_parent.lock();
    }

    /**
     * @brief Access the children list.
     *
     * @return const std::vector<std::shared_ptr<RobotLinkNode>>& Child nodes.
     */
    const std::vector<std::shared_ptr<RobotLinkNode>>& getChildren() const
    {
        return m_children;
    }

    /**
     * @brief Access the joints connected at this node.
     *
     * @return const std::vector<pxr::UsdPrim>& Stored joints.
     */
    const std::vector<pxr::UsdPrim>& getJoints() const
    {
        return m_joints;
    }

    /**
     * @brief Get the joint that connects this node to its parent.
     *
     * @return const pxr::UsdPrim& Joint prim.
     */
    const pxr::UsdPrim& getJointToParent() const
    {
        return m_jointToParent;
    }

private:
    pxr::UsdPrim m_prim;
    pxr::SdfPath m_path;
    std::string m_name;
    std::weak_ptr<RobotLinkNode> m_parent;
    std::vector<std::shared_ptr<RobotLinkNode>> m_children;
    std::vector<pxr::UsdPrim> m_joints;
    pxr::UsdPrim m_jointToParent;
};

/**
 * @brief Print the link tree to stdout.
 * @details
 * Recursively prints the node names, indenting two spaces per level.
 *
 * @param[in] root Root node to print.
 * @param[in] indent Current indentation width.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline void PrintRobotTree(const std::shared_ptr<RobotLinkNode>& root, std::size_t indent = 0)
{
    if (!root)
    {
        return;
    }

    std::cout << std::string(indent, ' ') << root->getName() << std::endl;
    for (const auto& child : root->getChildren())
    {
        PrintRobotTree(child, indent + 2);
    }
}

/**
 * @brief Compute a joint pose relative to the robot prim.
 * @details
 * Matches the Python @c GetJointPose helper. The joint frame is the joint's local frame on body0
 * (@c localPos0 / @c localRot0) composed with body0's world transform, expressed in the robot's frame. When
 * body0 is not set, has no prim, or has no local frame value, body1 and its local frame are used instead.
 * Joints excluded from the articulation are handled like any other joint.
 *
 * @param[in] robotPrim Robot prim used as the frame of reference.
 * @param[in] jointPrim Joint prim to evaluate.
 *
 * @return std::optional<pxr::GfMatrix4d> Pose matrix when available.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::optional<pxr::GfMatrix4d> GetJointPose(const pxr::UsdPrim& robotPrim, const pxr::UsdPrim& jointPrim)
{
    if (!robotPrim || !jointPrim)
    {
        return std::nullopt;
    }

    pxr::UsdPhysicsJoint joint(jointPrim);
    if (!joint)
    {
        return std::nullopt;
    }

    pxr::UsdStageWeakPtr stageWeak = jointPrim.GetStage();
    pxr::UsdStagePtr stage = stageWeak;
    if (!stage)
    {
        return std::nullopt;
    }

    pxr::UsdGeomXformCache cache(pxr::UsdTimeCode::Default());
    const pxr::GfMatrix4d robotInverse = cache.GetLocalToWorldTransform(robotPrim).GetInverse();

    for (int bodyIndex = 0; bodyIndex < 2; ++bodyIndex)
    {
        const pxr::SdfPath bodyPath = details::getJointBodyTarget(jointPrim, bodyIndex);
        const pxr::UsdPrim bodyPrim = bodyPath.IsEmpty() ? pxr::UsdPrim() : stage->GetPrimAtPath(bodyPath);
        if (!bodyPrim)
        {
            continue;
        }
        pxr::GfVec3f translate(0.0f);
        pxr::GfQuatf rotation(1.0f);
        const pxr::UsdAttribute translateAttr = bodyIndex == 0 ? joint.GetLocalPos0Attr() : joint.GetLocalPos1Attr();
        const pxr::UsdAttribute rotateAttr = bodyIndex == 0 ? joint.GetLocalRot0Attr() : joint.GetLocalRot1Attr();
        if (!translateAttr || !rotateAttr || !translateAttr.Get(&translate) || !rotateAttr.Get(&rotation))
        {
            continue;
        }
        pxr::GfMatrix4d localMatrix(1.0);
        localMatrix.SetTranslate(pxr::GfVec3d(translate));
        localMatrix.SetRotateOnly(pxr::GfQuatd(rotation));
        // USD matrices act on row vectors, so a frame local to the body is composed as local * body.
        return localMatrix * cache.GetLocalToWorldTransform(bodyPrim) * robotInverse;
    }

    return std::nullopt;
}

/**
 * @brief Split links before and after a joint.
 * @details
 * Matches the Python @c GetLinksFromJoint helper. The joint splits the tree in two: the links after the joint
 * are the joint's child link followed by its descendants in depth-first order, and the links before the joint
 * are every other link: the joint's parent link, the parent link's other branches, then each ancestor link
 * followed by its other branches. A link is listed once, on one side. Nodes without a valid prim are skipped.
 *
 * @param[in] root Root of the robot tree.
 * @param[in] jointPrim Joint to evaluate.
 *
 * @return std::pair<std::vector<pxr::UsdPrim>, std::vector<pxr::UsdPrim>> The links before and after the
 *         joint. Both are empty when @p root or @p jointPrim is invalid, or when no node in the tree is
 *         attached by @p jointPrim.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::pair<std::vector<pxr::UsdPrim>, std::vector<pxr::UsdPrim>> GetLinksFromJoint(
    const std::shared_ptr<RobotLinkNode>& root, const pxr::UsdPrim& jointPrim)
{
    if (!root || !jointPrim)
    {
        return { {}, {} };
    }

    std::function<std::shared_ptr<RobotLinkNode>(const std::shared_ptr<RobotLinkNode>&)> findNodeWithJoint =
        [&](const std::shared_ptr<RobotLinkNode>& node) -> std::shared_ptr<RobotLinkNode>
    {
        if (!node)
        {
            return nullptr;
        }
        if (node->getJointToParent() == jointPrim)
        {
            return node;
        }
        for (const auto& child : node->getChildren())
        {
            auto result = findNodeWithJoint(child);
            if (result)
            {
                return result;
            }
        }
        return nullptr;
    };

    const auto contains = [](const std::vector<pxr::UsdPrim>& prims, const pxr::UsdPrim& prim)
    { return std::find(prims.begin(), prims.end(), prim) != prims.end(); };

    // Appends the node's link and its descendants, depth first, skipping links in either list.
    std::function<void(const std::shared_ptr<RobotLinkNode>&, std::vector<pxr::UsdPrim>&, const std::vector<pxr::UsdPrim>&)>
        collectForwardLinks = [&](const std::shared_ptr<RobotLinkNode>& node, std::vector<pxr::UsdPrim>& collected,
                                  const std::vector<pxr::UsdPrim>& excluded)
    {
        if (!node)
        {
            return;
        }
        const pxr::UsdPrim& prim = node->getPrim();
        if (prim && !contains(collected, prim) && !contains(excluded, prim))
        {
            collected.push_back(prim);
        }
        for (const auto& child : node->getChildren())
        {
            collectForwardLinks(child, collected, excluded);
        }
    };

    auto nodeAfterJoint = findNodeWithJoint(root);
    if (!nodeAfterJoint)
    {
        return { {}, {} };
    }

    std::vector<pxr::UsdPrim> forwardLinks;
    collectForwardLinks(nodeAfterJoint, forwardLinks, {});

    // Walk up from the joint's parent link, adding each link and the branches of its other children.
    std::vector<pxr::UsdPrim> backwardLinks;
    auto previous = nodeAfterJoint;
    for (auto current = nodeAfterJoint->getParent(); current; previous = current, current = current->getParent())
    {
        const pxr::UsdPrim& prim = current->getPrim();
        if (prim && !contains(backwardLinks, prim) && !contains(forwardLinks, prim))
        {
            backwardLinks.push_back(prim);
        }
        for (const auto& child : current->getChildren())
        {
            if (child != previous)
            {
                collectForwardLinks(child, backwardLinks, forwardLinks);
            }
        }
    }
    return { backwardLinks, forwardLinks };
}

namespace details
{
/// @cond INTERNAL

/**
 * @brief Collect the links and joints inside every sub-robot of a robot.
 * @details
 * Matches the Python @c _collect_sub_robot_kinematics helper: for each prim below @p robotPrim with
 * IsaacRobotAPI, its prims with IsaacLinkAPI are collected, or its rigid bodies when it has none, and its
 * prims with IsaacJointAPI, or its physics joints when it has none. Joints excluded from the articulation are
 * skipped.
 *
 * @param[in] robotPrim The robot prim.
 * @return std::pair<std::vector<pxr::UsdPrim>, std::vector<pxr::UsdPrim>> The sub-robot links and joints.
 */
inline std::pair<std::vector<pxr::UsdPrim>, std::vector<pxr::UsdPrim>> collectSubRobotKinematics(const pxr::UsdPrim& robotPrim)
{
    std::vector<pxr::UsdPrim> links;
    std::vector<pxr::UsdPrim> joints;
    std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash> seenLinks;
    std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash> seenJoints;
    for (const auto& subRobotPath : collectSubRobots(robotPrim).ordered)
    {
        const pxr::UsdPrim subRobot = robotPrim.GetStage()->GetPrimAtPath(pxr::SdfPath(subRobotPath));
        std::vector<pxr::UsdPrim> taggedLinks;
        std::vector<pxr::UsdPrim> rigidBodies;
        std::vector<pxr::UsdPrim> taggedJoints;
        std::vector<pxr::UsdPrim> rawJoints;
        for (const pxr::UsdPrim& prim : pxr::UsdPrimRange(subRobot))
        {
            if (hasAppliedSchema(prim, Classes::LINK_API))
            {
                taggedLinks.push_back(prim);
            }
            else if (prim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
            {
                rigidBodies.push_back(prim);
            }
            if (hasAppliedSchema(prim, Classes::JOINT_API))
            {
                taggedJoints.push_back(prim);
            }
            else if (prim.IsA<pxr::UsdPhysicsJoint>())
            {
                rawJoints.push_back(prim);
            }
        }
        for (const auto& link : taggedLinks.empty() ? rigidBodies : taggedLinks)
        {
            if (seenLinks.insert(link.GetPath()).second)
            {
                links.push_back(link);
            }
        }
        for (const auto& joint : taggedJoints.empty() ? rawJoints : taggedJoints)
        {
            bool exclude = false;
            const pxr::UsdPhysicsJoint physicsJoint(joint);
            const pxr::UsdAttribute excludeAttr =
                physicsJoint ? physicsJoint.GetExcludeFromArticulationAttr() : pxr::UsdAttribute();
            if (!(excludeAttr && excludeAttr.Get(&exclude) && exclude) && seenJoints.insert(joint.GetPath()).second)
            {
                joints.push_back(joint);
            }
        }
    }
    return { links, joints };
}

/// @endcond
} // namespace details

/**
 * @brief Build a RobotLinkNode tree from a robot prim.
 * @details
 * Matches the Python @c GenerateRobotLinkTree helper. The links and joints are those of GetAllRobotLinks() and
 * GetAllRobotJoints(), followed by the links and joints inside sub-robots. The first link is the root. From
 * each link, depth first, every joint not yet crossed that has the link as one body adds the joint's other
 * body as a child, unless that body is already in the tree (a loop-closing joint) or is not one of the links.
 * Each link therefore appears once.
 *
 * @param[in] stage Stage that owns the prims.
 * @param[in] robotLinkPrim Root prim representing the robot.
 *
 * @return std::shared_ptr<RobotLinkNode> Tree root or nullptr on failure.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
inline std::shared_ptr<RobotLinkNode> GenerateRobotLinkTree(const pxr::UsdStagePtr& stage,
                                                            const pxr::UsdPrim& robotLinkPrim)
{
    if (!stage || !robotLinkPrim)
    {
        return nullptr;
    }

    std::vector<pxr::UsdPrim> allLinks = GetAllRobotLinks(stage, robotLinkPrim);
    std::vector<pxr::UsdPrim> allJoints = GetAllRobotJoints(stage, robotLinkPrim);
    const auto [subRobotLinks, subRobotJoints] = details::collectSubRobotKinematics(robotLinkPrim);
    details::appendMissing(allLinks, subRobotLinks);
    details::appendMissing(allJoints, subRobotJoints);
    if (allLinks.empty())
    {
        return nullptr;
    }

    auto root = std::make_shared<RobotLinkNode>(allLinks.front());

    std::array<std::unordered_map<pxr::SdfPath, std::vector<pxr::UsdPrim>, pxr::SdfPath::Hash>, 2> jointsPerBody;
    for (const auto& link : allLinks)
    {
        jointsPerBody[0].emplace(link.GetPath(), std::vector<pxr::UsdPrim>());
        jointsPerBody[1].emplace(link.GetPath(), std::vector<pxr::UsdPrim>());
    }
    for (const auto& joint : allJoints)
    {
        for (int bodyIndex = 0; bodyIndex < 2; ++bodyIndex)
        {
            const auto iterator = jointsPerBody[bodyIndex].find(GetJointBodyRelationship(joint, bodyIndex));
            if (iterator != jointsPerBody[bodyIndex].end())
            {
                iterator->second.push_back(joint);
            }
        }
    }

    std::vector<std::shared_ptr<RobotLinkNode>> stack = { root };
    std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash> processedJoints;
    std::unordered_set<pxr::SdfPath, pxr::SdfPath::Hash> treeLinks = { root->getPath() };
    while (!stack.empty())
    {
        auto current = stack.back();
        stack.pop_back();
        for (int bodyIndex = 0; bodyIndex < 2; ++bodyIndex)
        {
            const auto iterator = jointsPerBody[bodyIndex].find(current->getPath());
            if (iterator == jointsPerBody[bodyIndex].end())
            {
                continue;
            }
            for (const auto& joint : iterator->second)
            {
                if (!processedJoints.insert(joint.GetPath()).second)
                {
                    continue;
                }
                // The other body of the joint is the child link in a parent-to-child traversal.
                const pxr::SdfPath childPath = GetJointBodyRelationship(joint, 1 - bodyIndex);
                if (childPath.IsEmpty() || jointsPerBody[0].count(childPath) == 0 || !treeLinks.insert(childPath).second)
                {
                    continue;
                }
                auto childNode = std::make_shared<RobotLinkNode>(stage->GetPrimAtPath(childPath), current, joint);
                current->addJoint(joint);
                current->addChild(childNode);
                stack.push_back(childNode);
            }
        }
    }

    return root;
}

} // namespace schema
} // namespace robot
} // namespace isaacsim
