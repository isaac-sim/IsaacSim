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

// The header-only robot schema helpers have no native test target of their own; this suite links the same OpenUSD.
// The robot schema plugin is not registered here, so these tests also check that the helpers work without it.
// The expected results of the scenarios below are what the Python helpers in usd.schema.isaac.robot_schema produce
// for the same stages.

#include <doctest/doctest.h>
#include <isaacsim/robot/schema/robot_schema.hpp>
#include <isaacsim/robot/schema/utils.hpp>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/gf/quatf.h>
#include <pxr/base/gf/vec3d.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/tf/callContext.h>
#include <pxr/base/tf/diagnosticMgr.h>
#include <pxr/base/tf/errorMark.h>
#include <pxr/base/tf/status.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/tf/warning.h>
#include <pxr/base/vt/types.h>
#include <pxr/base/vt/value.h>
#include <pxr/usd/pcp/node.h>
#include <pxr/usd/sdf/declareHandles.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/listOp.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/sdf/schema.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/usd/common.h>
#include <pxr/usd/usd/editTarget.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usd/tokens.h>
#include <pxr/usd/usdGeom/xformable.h>
#include <pxr/usd/usdPhysics/articulationRootAPI.h>
#include <pxr/usd/usdPhysics/joint.h>
#include <pxr/usd/usdPhysics/rigidBodyAPI.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace schema = isaacsim::robot::schema;

namespace
{

class ScopedWarningCapture final : public pxr::TfDiagnosticMgr::Delegate
{
public:
    ScopedWarningCapture()
    {
        pxr::TfDiagnosticMgr::GetInstance().AddDelegate(this);
    }

    ~ScopedWarningCapture() override
    {
        pxr::TfDiagnosticMgr::GetInstance().RemoveDelegate(this);
    }

    ScopedWarningCapture(const ScopedWarningCapture&) = delete;
    ScopedWarningCapture& operator=(const ScopedWarningCapture&) = delete;

    void IssueStatus(const pxr::TfStatus&) override
    {
    }

    void IssueWarning(const pxr::TfWarning& warning) override
    {
        messages.push_back(warning.GetCommentary());
    }

    void IssueError(const pxr::TfError&) override
    {
    }

    void IssueFatalError(const pxr::TfCallContext&, const std::string&) override
    {
        _UnhandledAbort();
    }

    std::vector<std::string> messages;
};

std::vector<std::string> toPaths(const std::vector<pxr::UsdPrim>& prims)
{
    std::vector<std::string> paths;
    paths.reserve(prims.size());
    for (const auto& prim : prims)
    {
        paths.push_back(prim.GetPath().GetString());
    }
    return paths;
}

std::vector<std::string> toPaths(const pxr::SdfPathVector& sdfPaths)
{
    std::vector<std::string> paths;
    for (const auto& path : sdfPaths)
    {
        paths.push_back(path.GetString());
    }
    return paths;
}

std::vector<std::string> targets(const pxr::UsdPrim& prim, schema::Relations relation)
{
    pxr::SdfPathVector paths;
    if (const pxr::UsdRelationship relationship = prim.GetRelationship(schema::relationNames.at(relation)))
    {
        relationship.GetTargets(&paths);
    }
    return toPaths(paths);
}

std::vector<std::string> primsWithApi(const pxr::UsdPrim& root, schema::Classes api)
{
    std::vector<std::string> paths;
    for (const pxr::UsdPrim& prim : pxr::UsdPrimRange(root))
    {
        if (schema::details::hasAppliedSchema(prim, api))
        {
            paths.push_back(prim.GetPath().GetString());
        }
    }
    return paths;
}

std::vector<std::string> flatten(const std::shared_ptr<schema::RobotLinkNode>& node)
{
    if (!node)
    {
        return {};
    }
    std::vector<std::string> paths = { node->getPath().GetString() };
    for (const auto& child : node->getChildren())
    {
        const auto childPaths = flatten(child);
        paths.insert(paths.end(), childPaths.begin(), childPaths.end());
    }
    return paths;
}

std::string exportRootLayer(const pxr::UsdStageRefPtr& stage)
{
    std::string text;
    stage->GetRootLayer()->ExportToString(&text);
    return text;
}

pxr::UsdStageRefPtr openUsda(const std::string& text)
{
    pxr::SdfLayerRefPtr layer = pxr::SdfLayer::CreateAnonymous(".usda");
    REQUIRE(layer->ImportFromString("#usda 1.0\n" + text));
    return pxr::UsdStage::Open(layer);
}

const pxr::TfToken g_kDofOrderName("isaac:physics:DofOffsetOpOrder");

const std::map<std::string, std::string> g_kOffsetNames = {
    { "TransX", "isaac:physics:Tr_X:DoFOffset" }, { "TransY", "isaac:physics:Tr_Y:DoFOffset" },
    { "TransZ", "isaac:physics:Tr_Z:DoFOffset" }, { "RotX", "isaac:physics:Rot_X:DoFOffset" },
    { "RotY", "isaac:physics:Rot_Y:DoFOffset" },  { "RotZ", "isaac:physics:Rot_Z:DoFOffset" },
};

// Defines /Joint with int deprecated DOF offsets and, when given, an authored DofOffsetOpOrder.
pxr::UsdPrim defineJoint(const pxr::UsdStageRefPtr& stage,
                         const std::string& typeName,
                         const std::vector<std::pair<std::string, int>>& offsets,
                         const std::optional<std::vector<std::string>>& existingOrder = std::nullopt)
{
    pxr::UsdPrim joint = stage->DefinePrim(pxr::SdfPath("/Joint"), pxr::TfToken(typeName));
    for (const auto& [axis, offset] : offsets)
    {
        joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at(axis)), pxr::SdfValueTypeNames->Int).Set(offset);
    }
    if (existingOrder)
    {
        pxr::VtTokenArray tokens;
        for (const auto& token : *existingOrder)
        {
            tokens.push_back(pxr::TfToken(token));
        }
        joint.CreateAttribute(g_kDofOrderName, pxr::SdfValueTypeNames->TokenArray, false).Set(tokens);
    }
    return joint;
}

std::vector<std::string> dofOrder(const pxr::UsdPrim& joint)
{
    pxr::VtTokenArray tokens;
    joint.GetAttribute(g_kDofOrderName).Get(&tokens);
    return std::vector<std::string>(tokens.begin(), tokens.end());
}

// Axes whose deprecated offset attribute still has an authored value, in TransX..RotZ order.
std::vector<std::string> authoredOffsets(const pxr::UsdPrim& joint)
{
    std::vector<std::string> axes;
    for (const char* axis : { "TransX", "TransY", "TransZ", "RotX", "RotY", "RotZ" })
    {
        if (joint.GetAttribute(pxr::TfToken(g_kOffsetNames.at(axis))).HasAuthoredValue())
        {
            axes.emplace_back(axis);
        }
    }
    return axes;
}

// A stage, and the results the Python helpers give for it.
struct Scenario
{
    const char* name;
    const char* usda;
    // The articulation prim passed to PopulateRobotSchemaFromArticulation, or empty.
    const char* articulation;
    std::vector<std::string> componentsBeforePopulate;
    std::vector<std::string> linksBeforePopulate;
    std::vector<std::string> linksWithSitesBeforePopulate;
    std::vector<std::string> jointsBeforePopulate;
    std::string rootLink;
    std::string rootJoint;
    std::vector<std::string> links;
    std::vector<std::string> joints;
    std::vector<std::string> linkApi;
    std::vector<std::string> jointApi;
    std::vector<std::string> tree;
};

const std::vector<Scenario> g_kScenarios = {
    { "branching",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
    def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "A1" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsJoint "jA" {
        rel physics:body0 = </R>
        rel physics:body1 = </R/A>
    }
    def PhysicsJoint "jB" {
        rel physics:body0 = </R>
        rel physics:body1 = </R/B>
    }
    def PhysicsJoint "jA1" {
        rel physics:body0 = </R/A>
        rel physics:body1 = </R/A1>
    }
}
)usda",
      "",
      { "/R" },
      { "/R", "/R/A", "/R/B", "/R/A1" },
      { "/R", "/R/A", "/R/B", "/R/A1" },
      { "/R/jA", "/R/jB", "/R/jA1" },
      "/R",
      "/R/jA",
      { "/R", "/R/A", "/R/A1", "/R/B" },
      { "/R/jA", "/R/jB", "/R/jA1" },
      { "/R", "/R/A", "/R/B", "/R/A1" },
      { "/R/jA", "/R/jB", "/R/jA1" },
      { "/R", "/R/A", "/R/A1", "/R/B" } },
    { "sub_robot",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
    def Xform "Arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsJoint "j_arm" {
        rel physics:body0 = </R>
        rel physics:body1 = </R/Arm>
    }
    def Xform "Sub" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI"]) {
        def Xform "Finger" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def PhysicsJoint "j_finger" {
            rel physics:body0 = </R/Sub>
            rel physics:body1 = </R/Sub/Finger>
        }
    }
    def PhysicsJoint "j_sub" {
        rel physics:body0 = </R/Arm>
        rel physics:body1 = </R/Sub/Finger>
    }
    def Xform "Z_Unreached" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    def Xform "A_Unreached" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
}
)usda",
      "",
      { "/R", "/R/Sub", "/R/Z_Unreached", "/R/A_Unreached" },
      { "/R", "/R/Arm" },
      { "/R", "/R/Arm" },
      { "/R/j_arm", "/R/j_sub" },
      "/R",
      "/R/j_arm",
      { "/R", "/R/Arm", "/R/Sub", "/R/Z_Unreached", "/R/A_Unreached" },
      { "/R/j_arm", "/R/j_sub", "/R/Sub", "/R/Z_Unreached", "/R/A_Unreached" },
      { "/R", "/R/Arm" },
      { "/R/j_arm", "/R/j_sub" },
      { "/R", "/R/Arm", "/R/Sub/Finger", "/R/Sub" } },
    { "non_rigid_and_recovery",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
    def Xform "Arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "Ghost" {
            def Xform "Hand" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
                def Xform "Finger" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
            }
        }
    }
    def Xform "NoBody" {}
    def Scope "Physics" {
        def PhysicsJoint "arm_joint" {
            rel physics:body0 = </R>
            rel physics:body1 = </R/Arm>
        }
        def PhysicsJoint "no_body_joint" {
            rel physics:body0 = </R/Arm>
            rel physics:body1 = </R/NoBody>
        }
        def PhysicsFixedJoint "hand_joint" {
            rel physics:body0 = </R/Arm/Ghost>
            rel physics:body1 = </R/Arm/Ghost/Hand>
        }
        def PhysicsPrismaticJoint "finger_joint" {
            rel physics:body0 = </R/Arm/Ghost/Hand>
            rel physics:body1 = </R/Arm/Ghost/Hand/Finger>
        }
    }
}
)usda",
      "",
      { "/R" },
      { "/R", "/R/Arm" },
      { "/R", "/R/Arm" },
      { "/R/Physics/arm_joint", "/R/Physics/no_body_joint" },
      "/R",
      "/R/Physics/arm_joint",
      { "/R", "/R/Arm", "/R/Arm/Ghost/Hand", "/R/Arm/Ghost/Hand/Finger" },
      { "/R/Physics/arm_joint", "/R/Physics/no_body_joint", "/R/Physics/hand_joint", "/R/Physics/finger_joint" },
      { "/R", "/R/Arm", "/R/Arm/Ghost/Hand", "/R/Arm/Ghost/Hand/Finger" },
      { "/R/Physics/arm_joint", "/R/Physics/no_body_joint", "/R/Physics/hand_joint", "/R/Physics/finger_joint" },
      { "/R", "/R/Arm" } },
    { "no_articulation_root",
      R"usda(
def Xform "R" {
    def Xform "link0" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "link1" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Scope "joints" {
        def PhysicsRevoluteJoint "j0" {
            rel physics:body0 = </R/link0>
            rel physics:body1 = </R/link1>
        }
    }
}
)usda",
      "",
      { "/R" },
      {},
      {},
      {},
      "/R/link0",
      "",
      { "/R/link0", "/R/link1" },
      { "/R/joints/j0" },
      { "/R/link0", "/R/link1" },
      { "/R/joints/j0" },
      { "/R/link0", "/R/link1" } },
    { "rigid_bodies_only",
      R"usda(
def Xform "R" {
    def Xform "link_0" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "link_1" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
}
)usda",
      "",
      { "/R" },
      {},
      {},
      {},
      "/R",
      "",
      { "/R/link_0", "/R/link_1" },
      {},
      { "/R/link_0", "/R/link_1" },
      {},
      { "/R/link_0" } },
    { "grouping_root",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def Xform "Tool" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsJoint "j_tool" {
        rel physics:body0 = </R/Arm>
        rel physics:body1 = </R/Tool>
    }
    def PhysicsJoint "j_arm" {
        rel physics:body0 = </R/Base>
        rel physics:body1 = </R/Arm>
    }
}
)usda",
      "",
      { "/R" },
      {},
      {},
      {},
      "/R/Base",
      "",
      { "/R/Base", "/R/Arm", "/R/Tool" },
      { "/R/j_arm", "/R/j_tool" },
      { "/R/Tool", "/R/Arm", "/R/Base" },
      { "/R/j_tool", "/R/j_arm" },
      { "/R/Base", "/R/Arm", "/R/Tool" } },
    { "joint_root",
      R"usda(
def Xform "R" {
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsJoint "j_link" {
        rel physics:body0 = </R/Base>
        rel physics:body1 = </R/Link>
    }
    def PhysicsFixedJoint "root_joint" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
        rel physics:body1 = </R/Base>
    }
}
)usda",
      "",
      { "/R" },
      { "/R/Base", "/R/Link" },
      { "/R/Base", "/R/Link" },
      { "/R/root_joint", "/R/j_link" },
      "/R/Base",
      "/R/root_joint",
      { "/R/Base", "/R/Link" },
      { "/R/root_joint", "/R/j_link" },
      { "/R/Base", "/R/Link" },
      { "/R/j_link", "/R/root_joint" },
      { "/R/Base", "/R/Link" } },
    { "stale_targets",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
    custom rel isaac:physics:robotLinks = [</R/Stale>, </R>]
    def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Stale" (prepend apiSchemas = ["IsaacLinkAPI"]) {}
    def PhysicsJoint "jA" {
        rel physics:body0 = </R>
        rel physics:body1 = </R/A>
    }
}
)usda",
      "",
      { "/R", "/R/Stale" },
      { "/R/Stale", "/R", "/R/A" },
      { "/R/Stale", "/R", "/R/A" },
      { "/R/jA" },
      "/R",
      "/R/jA",
      { "/R", "/R/A" },
      { "/R/jA" },
      { "/R", "/R/A", "/R/Stale" },
      { "/R/jA" },
      { "/R", "/R/A" } },
    { "single_body",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacLinkAPI"]) {
    def Xform "Site" (prepend apiSchemas = ["IsaacSiteAPI"]) {}
    def Xform "Old" (prepend apiSchemas = ["IsaacReferencePointAPI"]) {}
}
)usda",
      "",
      { "/R", "/R/Site", "/R/Old" },
      { "/R" },
      { "/R" },
      {},
      "/R",
      "",
      { "/R" },
      {},
      { "/R" },
      {},
      { "/R" } },
    { "sub_robot_root_first",
      R"usda(
def Xform "R" {
    def Xform "A_Sub" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI", "PhysicsArticulationRootAPI"]) {}
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
        def Xform "L" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    }
    def PhysicsJoint "j" {
        rel physics:body0 = </R/Base>
        rel physics:body1 = </R/Base/L>
    }
}
)usda",
      "",
      { "/R", "/R/A_Sub" },
      { "/R/Base", "/R/Base/L" },
      { "/R/Base", "/R/Base/L" },
      { "/R/j" },
      "/R/Base",
      "/R/j",
      { "/R/Base", "/R/Base/L", "/R/A_Sub" },
      { "/R/j", "/R/A_Sub" },
      { "/R/Base", "/R/Base/L" },
      { "/R/j" },
      { "/R/Base", "/R/Base/L" } },
    { "articulation_inside_sub_robot",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
    def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsJoint "jA" {
        rel physics:body0 = </R>
        rel physics:body1 = </R/A>
    }
    def Xform "Sub" (prepend apiSchemas = ["IsaacRobotAPI"]) {
        def Xform "Inner" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    }
    def PhysicsJoint "jSub" {
        rel physics:body0 = </R/A>
        rel physics:body1 = </R/Sub/Inner>
    }
}
)usda",
      "/R/Sub/Inner",
      { "/R", "/R/Sub" },
      { "/R", "/R/A" },
      { "/R", "/R/A" },
      { "/R/jA", "/R/jSub" },
      "/R",
      "/R/jA",
      { "/R", "/R/A", "/R/Sub" },
      { "/R/jA", "/R/jSub", "/R/Sub" },
      { "/R", "/R/A" },
      { "/R/jA", "/R/jSub" },
      { "/R", "/R/A", "/R/Sub/Inner" } },
    { "instanced_body",
      R"usda(
def Xform "Prototype" {
    def Xform "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
}
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
    def Xform "Inst" (
        instanceable = true
        prepend references = </Prototype>
    ) {}
    def PhysicsJoint "j" {
        rel physics:body0 = </R>
        rel physics:body1 = </R/Inst/B>
    }
}
)usda",
      "",
      { "/R" },
      { "/R", "/R/Inst/B" },
      { "/R", "/R/Inst/B" },
      { "/R/j" },
      "/R",
      "/R/j",
      { "/R" },
      { "/R/j" },
      { "/R" },
      { "/R/j" },
      { "/R", "/R/Inst/B" } },
    { "single_body_empty_relationship",
      R"usda(
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacLinkAPI"]) {
    custom rel isaac:physics:robotLinks = []
}
)usda",
      "",
      { "/R" },
      { "/R" },
      { "/R" },
      {},
      "/R",
      "",
      { "/R" },
      {},
      { "/R" },
      {},
      { "/R" } },
    { "empty_relationship_with_articulation",
      R"usda(
def Xform "R" (prepend apiSchemas = ["IsaacLinkAPI"]) {
    custom rel isaac:physics:robotLinks = []
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
        def Xform "L" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    }
    def PhysicsJoint "j" {
        rel physics:body0 = </R/Base>
        rel physics:body1 = </R/Base/L>
    }
}
)usda",
      "",
      { "/R" },
      { "/R/Base", "/R/Base/L" },
      { "/R/Base", "/R/Base/L" },
      { "/R/j" },
      "/R/Base",
      "/R/j",
      { "/R/Base", "/R/Base/L" },
      { "/R/j" },
      { "/R", "/R/Base", "/R/Base/L" },
      { "/R/j" },
      { "/R/Base", "/R/Base/L" } },
    { "articulation_is_sub_robot",
      R"usda(
def Xform "R" {
    def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    def PhysicsJoint "j" {
        rel physics:body0 = </R/A>
        rel physics:body1 = </R/B>
    }
    def Xform "Sub" (prepend apiSchemas = ["IsaacRobotAPI"]) {
        def Xform "Inner" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    }
}
)usda",
      "/R/Sub",
      { "/R", "/R/Sub" },
      { "/R/B", "/R/A" },
      { "/R/B", "/R/A" },
      { "/R/j" },
      "/R/B",
      "/R/j",
      { "/R/B", "/R/A", "/R/Sub" },
      { "/R/j", "/R/Sub" },
      { "/R/A", "/R/B" },
      { "/R/j" },
      { "/R/B", "/R/A" } },
    { "articulation_ancestor_of_sub_robot",
      R"usda(
def Xform "R" {
    def Xform "A_Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    def Xform "Group" {
        def Xform "A_Sub" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI", "PhysicsArticulationRootAPI"]) {}
        def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
            def Xform "L" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        }
        def PhysicsJoint "j" {
            rel physics:body0 = </R/Group/Base>
            rel physics:body1 = </R/Group/Base/L>
        }
    }
}
)usda",
      "/R/Group",
      { "/R", "/R/Group/A_Sub" },
      { "/R/A_Other" },
      { "/R/A_Other" },
      {},
      "/R/Group/Base",
      "/R/Group/j",
      { "/R/Group/Base", "/R/Group/Base/L", "/R/Group/A_Sub" },
      { "/R/Group/j", "/R/Group/A_Sub" },
      { "/R/Group/Base", "/R/Group/Base/L" },
      { "/R/Group/j" },
      { "/R/Group/Base", "/R/Group/Base/L" } },
};

} // namespace

TEST_SUITE("RobotSchemaHeaders")
{
    TEST_CASE("Populating, collecting, and building the link tree match the Python helpers")
    {
        for (const auto& scenario : g_kScenarios)
        {
            CAPTURE(scenario.name);
            pxr::UsdStageRefPtr stage = openUsda(scenario.usda);
            pxr::UsdPrim robot = stage->GetPrimAtPath(pxr::SdfPath("/R"));
            robot.AddAppliedSchema(schema::className(schema::Classes::ROBOT_API));

            CHECK_EQ(toPaths(schema::GetAllRobotComponents(stage, robot)), scenario.componentsBeforePopulate);
            CHECK_EQ(toPaths(schema::GetAllRobotLinks(stage, robot)), scenario.linksBeforePopulate);
            CHECK_EQ(toPaths(schema::GetAllRobotLinks(stage, robot, true)), scenario.linksWithSitesBeforePopulate);
            CHECK_EQ(toPaths(schema::GetAllRobotJoints(stage, robot)), scenario.jointsBeforePopulate);

            const pxr::UsdPrim articulation = *scenario.articulation != '\0' ?
                                                  stage->GetPrimAtPath(pxr::SdfPath(scenario.articulation)) :
                                                  pxr::UsdPrim();
            // Populating never authors to instance proxies, so it posts no USD errors.
            pxr::TfErrorMark errors;
            const auto [rootLink, rootJoint] = schema::PopulateRobotSchemaFromArticulation(stage, robot, articulation);
            CHECK(errors.IsClean());
            CHECK_EQ(rootLink ? rootLink.GetPath().GetString() : std::string(), scenario.rootLink);
            CHECK_EQ(rootJoint ? rootJoint.GetPath().GetString() : std::string(), scenario.rootJoint);
            CHECK_EQ(targets(robot, schema::Relations::ROBOT_LINKS), scenario.links);
            CHECK_EQ(targets(robot, schema::Relations::ROBOT_JOINTS), scenario.joints);
            CHECK_EQ(primsWithApi(robot, schema::Classes::LINK_API), scenario.linkApi);
            CHECK_EQ(primsWithApi(robot, schema::Classes::JOINT_API), scenario.jointApi);
            CHECK_EQ(flatten(schema::GenerateRobotLinkTree(stage, robot)), scenario.tree);

            // The relationships are prepend lists that replace earlier targets, so a second run changes nothing.
            const pxr::SdfPathListOp linksSpec = stage->GetRootLayer()
                                                     ->GetRelationshipAtPath(pxr::SdfPath("/R.isaac:physics:robotLinks"))
                                                     ->GetInfo(pxr::SdfFieldKeys->TargetPaths)
                                                     .Get<pxr::SdfPathListOp>();
            CHECK_FALSE(linksSpec.IsExplicit());
            CHECK_EQ(toPaths(linksSpec.GetPrependedItems()), scenario.links);
            const std::string before = exportRootLayer(stage);
            schema::PopulateRobotSchemaFromArticulation(stage, robot, articulation);
            CHECK_EQ(exportRootLayer(stage), before);
        }
    }

    TEST_CASE("ApplyRobotAPI populates the relationships of a robot")
    {
        const Scenario& scenario = g_kScenarios.front();
        pxr::UsdStageRefPtr stage = openUsda(scenario.usda);
        pxr::UsdPrim robot = stage->GetPrimAtPath(pxr::SdfPath("/R"));

        schema::ApplyRobotAPI(robot);

        CHECK(schema::details::hasAppliedSchema(robot, schema::Classes::ROBOT_API));
        CHECK_EQ(targets(robot, schema::Relations::ROBOT_LINKS), scenario.links);
        CHECK_EQ(targets(robot, schema::Relations::ROBOT_JOINTS), scenario.joints);
    }

    TEST_CASE("ApplyRobotAPI leaves instance proxies unchanged")
    {
        for (bool sourceHasRobotApi : { false, true })
        {
            CAPTURE(sourceHasRobotApi);
            pxr::UsdStageRefPtr source = pxr::UsdStage::CreateInMemory();
            source->DefinePrim(pxr::SdfPath("/Asset"), pxr::TfToken("Xform"));
            pxr::UsdPrim sourceRobot = source->DefinePrim(pxr::SdfPath("/Asset/Robot"), pxr::TfToken("Xform"));
            if (sourceHasRobotApi)
            {
                sourceRobot.AddAppliedSchema(schema::className(schema::Classes::ROBOT_API));
            }
            pxr::UsdPrim sourceLink = source->DefinePrim(pxr::SdfPath("/Asset/Robot/Link"), pxr::TfToken("Xform"));
            pxr::UsdPhysicsRigidBodyAPI::Apply(sourceLink);
            pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
            pxr::UsdPrim instance = stage->DefinePrim(pxr::SdfPath("/Instance"));
            instance.GetReferences().AddReference(source->GetRootLayer()->GetIdentifier(), pxr::SdfPath("/Asset"));
            instance.SetInstanceable(true);
            pxr::UsdPrim robot = stage->GetPrimAtPath(pxr::SdfPath("/Instance/Robot"));
            REQUIRE(robot.IsInstanceProxy());
            const std::string before = exportRootLayer(stage);
            const std::string sourceBefore = exportRootLayer(source);
            pxr::TfErrorMark errors;
            ScopedWarningCapture warnings;

            schema::ApplyRobotAPI(robot);

            CHECK(errors.IsClean());
            errors.Clear();
            REQUIRE_EQ(warnings.messages.size(), 1);
            CHECK_NE(warnings.messages.front().find("ApplyRobotAPI"), std::string::npos);
            CHECK_NE(warnings.messages.front().find("/Instance/Robot"), std::string::npos);
            CHECK_NE(warnings.messages.front().find("instance proxies cannot be edited"), std::string::npos);
            CHECK_EQ(exportRootLayer(stage), before);
            CHECK_EQ(exportRootLayer(source), sourceBefore);
            CHECK_EQ(schema::details::hasAppliedSchema(robot, schema::Classes::ROBOT_API), sourceHasRobotApi);
        }
    }

    TEST_CASE("Applying an API that a weaker layer already applies leaves the edit target alone")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
        pxr::SdfLayerRefPtr subLayer = pxr::SdfLayer::CreateAnonymous();
        stage->GetRootLayer()->InsertSubLayerPath(subLayer->GetIdentifier());
        stage->SetEditTarget(pxr::UsdEditTarget(subLayer));
        pxr::UsdPrim prim = stage->DefinePrim(pxr::SdfPath("/Link"), pxr::TfToken("Xform"));
        schema::ApplyLinkAPI(prim);
        stage->SetEditTarget(pxr::UsdEditTarget(stage->GetRootLayer()));
        stage->OverridePrim(pxr::SdfPath("/Link"));

        schema::ApplyLinkAPI(prim);
        schema::ApplyJointAPI(prim);

        const auto apiSchemas = stage->GetRootLayer()
                                    ->GetPrimAtPath(pxr::SdfPath("/Link"))
                                    ->GetInfo(pxr::UsdTokens->apiSchemas)
                                    .Get<pxr::SdfTokenListOp>();
        CHECK_EQ(apiSchemas.GetPrependedItems(), pxr::SdfTokenListOp::ItemVector{ pxr::TfToken("IsaacJointAPI") });
        CHECK_EQ(primsWithApi(prim, schema::Classes::LINK_API), std::vector<std::string>{ "/Link" });
    }

    TEST_CASE("UpdateDeprecatedJointDofOrder matches the Python helper")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();

        SUBCASE("Offsets on axes without limits are migrated and the deprecated attributes removed")
        {
            pxr::UsdPrim joint = defineJoint(stage, "PhysicsJoint", { { "TransX", 1 }, { "RotX", 0 }, { "RotZ", 1 } });
            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "RotX", "TransX", "RotZ" }));
            CHECK(authoredOffsets(joint).empty());
            // Nothing is left to migrate.
            CHECK_FALSE(schema::details::UpdateDeprecatedJointDofOrder(joint));
        }

        SUBCASE("A spherical joint without limits is migrated")
        {
            pxr::UsdPrim joint = defineJoint(stage, "PhysicsSphericalJoint", { { "RotX", 1 }, { "RotY", 0 } });
            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "RotY", "RotX" }));
        }

        SUBCASE("An existing order is re-sorted with tokens without offsets last, without adding axes")
        {
            // RotY has an offset but is not in the existing order, so it is not added.
            pxr::UsdPrim joint = defineJoint(stage, "PhysicsJoint", { { "TransX", 3 }, { "RotX", 0 }, { "RotY", 2 } },
                                             std::vector<std::string>{ "RotZ", "TransX", "RotX" });
            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "RotX", "TransX", "RotZ" }));
            CHECK(authoredOffsets(joint).empty());
        }

        SUBCASE("Duplicate tokens and negative offsets in an existing order")
        {
            pxr::UsdPrim joint = defineJoint(stage, "PhysicsJoint", { { "TransX", -1 }, { "RotX", 5 } },
                                             std::vector<std::string>{ "RotZ", "RotX", "TransY", "RotZ", "TransX" });
            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "TransX", "RotX", "RotZ", "RotZ", "TransY" }));
        }

        SUBCASE("An empty existing order is built from the offsets")
        {
            pxr::UsdPrim joint =
                defineJoint(stage, "PhysicsJoint", { { "TransX", 1 }, { "RotX", 0 } }, std::vector<std::string>{});
            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "RotX", "TransX" }));
        }

        SUBCASE("Single-DOF and fixed joints only lose the deprecated attributes")
        {
            for (const char* typeName : { "PhysicsRevoluteJoint", "PhysicsPrismaticJoint", "PhysicsFixedJoint" })
            {
                CAPTURE(typeName);
                pxr::UsdPrim joint = defineJoint(stage, typeName, { { "TransX", 1 }, { "RotX", 0 } });
                CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
                CHECK_FALSE(joint.GetAttribute(g_kDofOrderName));
                CHECK(authoredOffsets(joint).empty());
                stage->RemovePrim(joint.GetPath());
            }
        }

        SUBCASE("Prims that are not physics joints are left alone")
        {
            // PhysicsD6Joint is not a registered schema type, so the prim is not a UsdPhysicsJoint.
            for (const char* typeName : { "Xform", "PhysicsD6Joint" })
            {
                CAPTURE(typeName);
                pxr::UsdPrim prim = defineJoint(stage, typeName, { { "TransX", 1 }, { "RotX", 0 } });
                CHECK_FALSE(schema::details::UpdateDeprecatedJointDofOrder(prim));
                CHECK_FALSE(prim.GetAttribute(g_kDofOrderName));
                CHECK_EQ(authoredOffsets(prim), (std::vector<std::string>{ "TransX", "RotX" }));
                stage->RemovePrim(prim.GetPath());
            }
        }

        SUBCASE("Float offsets are truncated, wide integer offsets kept, and non-finite offsets skipped")
        {
            // Truncation gives RotX and TransX the offset 1, so the axis order breaks the tie; rounding would put
            // RotX first. TransY's offset does not fit in an int. TransZ's offset does not fit in an int64_t.
            pxr::UsdPrim joint = stage->DefinePrim(pxr::SdfPath("/Joint"), pxr::TfToken("PhysicsJoint"));
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("RotX")), pxr::SdfValueTypeNames->Float).Set(1.2f);
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("TransX")), pxr::SdfValueTypeNames->Float).Set(1.9f);
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("TransY")), pxr::SdfValueTypeNames->Int64)
                .Set(int64_t{ 3000000000 });
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("RotY")), pxr::SdfValueTypeNames->Float)
                .Set(std::numeric_limits<float>::infinity());
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("RotZ")), pxr::SdfValueTypeNames->Double).Set(std::nan(""));
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("TransZ")), pxr::SdfValueTypeNames->Double).Set(1e30);
            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "TransX", "RotX", "TransY" }));
            // Skipped offsets are not migrated, so they are not removed either.
            CHECK_EQ(authoredOffsets(joint), (std::vector<std::string>{ "TransZ", "RotY", "RotZ" }));
        }

        SUBCASE("Only the edit target loses the deprecated attributes")
        {
            pxr::SdfLayerRefPtr subLayer = pxr::SdfLayer::CreateAnonymous();
            stage->GetRootLayer()->InsertSubLayerPath(subLayer->GetIdentifier());
            stage->SetEditTarget(pxr::UsdEditTarget(subLayer));
            pxr::UsdPrim joint = defineJoint(stage, "PhysicsJoint", { { "RotX", 0 } });
            stage->SetEditTarget(pxr::UsdEditTarget(stage->GetRootLayer()));
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("TransX")), pxr::SdfValueTypeNames->Int).Set(1);

            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "RotX", "TransX" }));
            CHECK_EQ(authoredOffsets(joint), (std::vector<std::string>{ "RotX" }));
            // The offset in the sublayer is still there, so every call migrates again.
            CHECK(schema::details::UpdateDeprecatedJointDofOrder(joint));
        }
    }

    TEST_CASE("Failed joint DOF order migration preserves deprecated offsets")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
        pxr::UsdPrim joint = defineJoint(stage, "PhysicsSphericalJoint", { { "RotX", 2 }, { "RotY", 1 } });
        schema::ApplyJointAPI(joint);
        joint.CreateAttribute(g_kDofOrderName, pxr::SdfValueTypeNames->Int).Set(123);
        const std::string before = exportRootLayer(stage);
        pxr::TfErrorMark errors;

        SUBCASE("Direct migration reports failure")
        {
            CHECK_FALSE(schema::details::UpdateDeprecatedJointDofOrder(joint));
        }

        SUBCASE("Hierarchy migration preserves the source properties")
        {
            schema::UpdateDeprecatedSchemas(joint);
        }

        CHECK_FALSE(errors.IsClean());
        errors.Clear();
        CHECK_EQ(exportRootLayer(stage), before);
        CHECK_EQ(authoredOffsets(joint), (std::vector<std::string>{ "RotX", "RotY" }));
    }

    TEST_CASE("UpdateDeprecatedSchemas rewrites only the edit target's apiSchemas")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
        pxr::SdfLayerHandle rootLayer = stage->GetRootLayer();
        pxr::UsdPrim robot = stage->DefinePrim(pxr::SdfPath("/Robot"), pxr::TfToken("Xform"));
        const pxr::TfToken referencePoint("IsaacReferencePointAPI");
        const pxr::TfToken site("IsaacSiteAPI");
        const pxr::TfToken other("OtherAPI");
        const auto apiSchemas = [&rootLayer](const char* path)
        {
            return rootLayer->GetPrimAtPath(pxr::SdfPath(path))
                ->GetInfo(pxr::UsdTokens->apiSchemas)
                .Get<pxr::SdfTokenListOp>();
        };
        const auto setApiSchemas = [&](const char* path, const pxr::SdfTokenListOp& listOp)
        {
            stage->DefinePrim(pxr::SdfPath(path), pxr::TfToken("Xform"));
            rootLayer->GetPrimAtPath(pxr::SdfPath(path))->SetInfo(pxr::UsdTokens->apiSchemas, pxr::VtValue(listOp));
        };

        SUBCASE("The replacement takes the deprecated item's place and other fields are kept")
        {
            pxr::SdfTokenListOp listOp;
            listOp.SetPrependedItems({ referencePoint, other });
            listOp.SetDeletedItems({ pxr::TfToken("RemovedAPI") });
            setApiSchemas("/Robot/A", listOp);
            pxr::SdfTokenListOp withSite;
            withSite.SetAppendedItems({ other, referencePoint, site });
            setApiSchemas("/Robot/B", withSite);

            schema::UpdateDeprecatedSchemas(robot);

            CHECK_EQ(apiSchemas("/Robot/A").GetPrependedItems(), (pxr::SdfTokenListOp::ItemVector{ site, other }));
            CHECK_EQ(apiSchemas("/Robot/A").GetDeletedItems(),
                     pxr::SdfTokenListOp::ItemVector{ pxr::TfToken("RemovedAPI") });
            CHECK_EQ(apiSchemas("/Robot/B").GetAppendedItems(), (pxr::SdfTokenListOp::ItemVector{ other, site }));
        }

        SUBCASE("Added and ordered items are migrated too")
        {
            pxr::SdfTokenListOp listOp;
            listOp.SetAddedItems({ referencePoint });
            listOp.SetOrderedItems({ other, referencePoint });
            setApiSchemas("/Robot/A", listOp);

            schema::UpdateDeprecatedSchemas(robot);

            CHECK_EQ(apiSchemas("/Robot/A").GetAddedItems(), pxr::SdfTokenListOp::ItemVector{ site });
            CHECK_EQ(apiSchemas("/Robot/A").GetOrderedItems(), (pxr::SdfTokenListOp::ItemVector{ other, site }));
        }

        SUBCASE("An explicit list op stays explicit")
        {
            setApiSchemas("/Robot/A", pxr::SdfTokenListOp::CreateExplicit({ referencePoint, other }));

            schema::UpdateDeprecatedSchemas(robot);

            CHECK(apiSchemas("/Robot/A").IsExplicit());
            CHECK_EQ(apiSchemas("/Robot/A").GetExplicitItems(), (pxr::SdfTokenListOp::ItemVector{ site, other }));
        }

        SUBCASE("A joint whose joint API is in a weaker layer has its edit-target offsets migrated")
        {
            pxr::SdfLayerRefPtr subLayer = pxr::SdfLayer::CreateAnonymous();
            rootLayer->InsertSubLayerPath(subLayer->GetIdentifier());
            stage->SetEditTarget(pxr::UsdEditTarget(subLayer));
            pxr::UsdPrim joint = stage->DefinePrim(pxr::SdfPath("/Robot/Joint"), pxr::TfToken("PhysicsJoint"));
            schema::ApplyJointAPI(joint);
            stage->SetEditTarget(pxr::UsdEditTarget(rootLayer));
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("RotY")), pxr::SdfValueTypeNames->Int).Set(1);
            joint.CreateAttribute(pxr::TfToken(g_kOffsetNames.at("RotX")), pxr::SdfValueTypeNames->Int).Set(0);

            schema::UpdateDeprecatedSchemas(robot);

            CHECK_EQ(dofOrder(joint), (std::vector<std::string>{ "RotX", "RotY" }));
            CHECK(authoredOffsets(joint).empty());
        }

        SUBCASE("An edit target mapped through a reference edits the referenced layer")
        {
            pxr::SdfLayerRefPtr asset = pxr::SdfLayer::CreateAnonymous(".usda");
            REQUIRE(asset->ImportFromString(R"usda(#usda 1.0
def Xform "Asset" {
    def Xform "Site" (prepend apiSchemas = ["IsaacReferencePointAPI"]) {}
}
)usda"));
            pxr::UsdPrim referencing = stage->DefinePrim(pxr::SdfPath("/World/Robot"));
            referencing.GetReferences().AddReference(asset->GetIdentifier(), pxr::SdfPath("/Asset"));
            const pxr::PcpNodeRef referenceNode = *referencing.GetPrimIndex().GetRootNode().GetChildrenRange().first;
            stage->SetEditTarget(pxr::UsdEditTarget(asset, referenceNode));

            schema::UpdateDeprecatedSchemas(referencing);

            CHECK_EQ(asset->GetPrimAtPath(pxr::SdfPath("/Asset/Site"))
                         ->GetInfo(pxr::UsdTokens->apiSchemas)
                         .Get<pxr::SdfTokenListOp>()
                         .GetPrependedItems(),
                     pxr::SdfTokenListOp::ItemVector{ site });
        }
    }

    TEST_CASE("UpdateDeprecatedSchemas migrates joint name overrides like the Python helper")
    {
        const pxr::TfToken legacyName("isaac:nameOverride");
        const pxr::TfToken canonicalName("isaac:NameOverride");
        const auto defineJointWithApi = [](const pxr::UsdStageRefPtr& stage, const char* path)
        {
            pxr::UsdPrim joint = stage->DefinePrim(pxr::SdfPath(path), pxr::TfToken("PhysicsRevoluteJoint"));
            schema::ApplyJointAPI(joint);
            return joint;
        };

        SUBCASE("Legacy, canonical, and both values")
        {
            struct Case
            {
                std::optional<std::string> legacy;
                std::optional<std::string> canonical;
                std::string expected;
            };
            for (const Case& testCase : std::vector<Case>{ { "legacy", std::nullopt, "legacy" },
                                                           { std::nullopt, "canonical", "canonical" },
                                                           { "legacy", "canonical", "canonical" },
                                                           { "legacy", "", "" },
                                                           { "", std::nullopt, "" } })
            {
                CAPTURE(testCase.expected);
                pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
                pxr::UsdPrim robot = stage->DefinePrim(pxr::SdfPath("/Robot"), pxr::TfToken("Xform"));
                pxr::UsdPrim joint = defineJointWithApi(stage, "/Robot/Joint");
                if (testCase.legacy)
                {
                    joint.CreateAttribute(legacyName, pxr::SdfValueTypeNames->String).Set(*testCase.legacy);
                }
                if (testCase.canonical)
                {
                    joint.CreateAttribute(canonicalName, pxr::SdfValueTypeNames->String).Set(*testCase.canonical);
                }

                schema::UpdateDeprecatedSchemas(robot);

                CHECK_FALSE(joint.HasAttribute(legacyName));
                std::string name;
                CHECK(joint.GetAttribute(canonicalName).Get(&name));
                CHECK_EQ(name, testCase.expected);
                const std::string snapshot = exportRootLayer(stage);
                schema::UpdateDeprecatedSchemas(robot);
                CHECK_EQ(exportRootLayer(stage), snapshot);
            }
        }

        SUBCASE("A prim with the link API keeps its name")
        {
            pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
            pxr::UsdPrim prim = defineJointWithApi(stage, "/Link");
            schema::ApplyLinkAPI(prim);
            prim.CreateAttribute(legacyName, pxr::SdfValueTypeNames->String).Set(std::string("link_name"));
            const std::string before = exportRootLayer(stage);

            schema::UpdateDeprecatedSchemas(prim);

            CHECK_EQ(exportRootLayer(stage), before);
        }

        SUBCASE("An incompatible canonical declaration preserves the legacy name")
        {
            pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
            pxr::UsdPrim joint = defineJointWithApi(stage, "/Joint");
            joint.CreateAttribute(legacyName, pxr::SdfValueTypeNames->String).Set(std::string("legacy"));
            joint.CreateAttribute(canonicalName, pxr::SdfValueTypeNames->Int);
            const std::string before = exportRootLayer(stage);
            pxr::TfErrorMark errors;

            schema::UpdateDeprecatedSchemas(joint);

            CHECK_FALSE(errors.IsClean());
            errors.Clear();
            CHECK_EQ(exportRootLayer(stage), before);
        }

        SUBCASE("A canonical relationship preserves the legacy name")
        {
            pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
            pxr::UsdPrim joint = defineJointWithApi(stage, "/Joint");
            joint.CreateAttribute(legacyName, pxr::SdfValueTypeNames->String).Set(std::string("legacy"));
            joint.CreateRelationship(canonicalName).SetTargets({ pxr::SdfPath("/Retained") });
            const std::string before = exportRootLayer(stage);
            pxr::TfErrorMark errors;

            schema::UpdateDeprecatedSchemas(joint);

            CHECK_FALSE(errors.IsClean());
            errors.Clear();
            CHECK_EQ(exportRootLayer(stage), before);
        }

        SUBCASE("A legacy name in a referenced layer is left alone")
        {
            pxr::UsdStageRefPtr source = pxr::UsdStage::CreateInMemory();
            pxr::UsdPrim sourceJoint = defineJointWithApi(source, "/Joint");
            sourceJoint.CreateAttribute(legacyName, pxr::SdfValueTypeNames->String).Set(std::string("legacy"));
            pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
            pxr::UsdPrim target = stage->DefinePrim(pxr::SdfPath("/Referenced"));
            target.GetReferences().AddReference(source->GetRootLayer()->GetIdentifier(), pxr::SdfPath("/Joint"));
            const std::string snapshot = exportRootLayer(source);

            schema::UpdateDeprecatedSchemas(target);

            CHECK_EQ(exportRootLayer(source), snapshot);
            CHECK_FALSE(stage->GetRootLayer()->GetAttributeAtPath(pxr::SdfPath("/Referenced.isaac:NameOverride")));
        }

        SUBCASE("A blocked legacy name is migrated as a block and a time-sampled one is left alone")
        {
            pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
            pxr::UsdPrim joint = defineJointWithApi(stage, "/Joint");
            joint.CreateAttribute(legacyName, pxr::SdfValueTypeNames->String).Block();

            schema::UpdateDeprecatedSchemas(joint);

            CHECK(stage->GetRootLayer()
                      ->GetAttributeAtPath(pxr::SdfPath("/Joint.isaac:NameOverride"))
                      ->GetDefaultValue()
                      .IsHolding<pxr::SdfValueBlock>());

            joint.RemoveProperty(canonicalName);
            joint.CreateAttribute(legacyName, pxr::SdfValueTypeNames->String).Set(std::string("animated"), 1.0);
            const std::string before = exportRootLayer(stage);
            schema::UpdateDeprecatedSchemas(joint);
            CHECK_EQ(exportRootLayer(stage), before);
        }
    }

    TEST_CASE("GetJointPose composes the joint frame with its body's world transform")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
        pxr::UsdPrim robot = stage->DefinePrim(pxr::SdfPath("/Robot"), pxr::TfToken("Xform"));
        pxr::UsdGeomXformable body(stage->DefinePrim(pxr::SdfPath("/Robot/Body"), pxr::TfToken("Xform")));
        body.AddTranslateOp().Set(pxr::GfVec3d(0.0, 0.0, 5.0));
        body.AddRotateZOp().Set(90.0f);
        const auto defineBodyJoint = [&stage](const char* path, int bodyIndex)
        {
            pxr::UsdPhysicsJoint joint = pxr::UsdPhysicsJoint::Define(stage, pxr::SdfPath(path));
            (bodyIndex == 0 ? joint.CreateBody0Rel() : joint.CreateBody1Rel()).SetTargets({ pxr::SdfPath("/Robot/Body") });
            (bodyIndex == 0 ? joint.CreateLocalPos0Attr() : joint.CreateLocalPos1Attr()).Set(pxr::GfVec3f(1.0f, 0.0f, 0.0f));
            (bodyIndex == 0 ? joint.CreateLocalRot0Attr() : joint.CreateLocalRot1Attr()).Set(pxr::GfQuatf(1.0f));
            return joint;
        };
        const auto checkTranslation = [&robot](const pxr::UsdPrim& joint)
        {
            const auto pose = schema::GetJointPose(robot, joint);
            REQUIRE(pose);
            // The local x offset is rotated onto +y by the body's rotation.
            const pxr::GfVec3d translation = pose->ExtractTranslation();
            CHECK(translation[0] == doctest::Approx(0.0).epsilon(1e-5));
            CHECK(translation[1] == doctest::Approx(1.0).epsilon(1e-5));
            CHECK(translation[2] == doctest::Approx(5.0).epsilon(1e-5));
        };

        SUBCASE("Body0 and body1 frames give the same pose")
        {
            checkTranslation(defineBodyJoint("/Robot/j0", 0).GetPrim());
            checkTranslation(defineBodyJoint("/Robot/j1", 1).GetPrim());
        }

        SUBCASE("A joint excluded from the articulation still has a pose")
        {
            pxr::UsdPhysicsJoint joint = defineBodyJoint("/Robot/j", 0);
            joint.CreateExcludeFromArticulationAttr().Set(true);
            checkTranslation(joint.GetPrim());
        }
    }

    TEST_CASE("GetLinksFromJoint splits the generated tree in two")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
        pxr::UsdPrim robot = stage->DefinePrim(pxr::SdfPath("/R"), pxr::TfToken("Xform"));
        robot.AddAppliedSchema(schema::className(schema::Classes::ROBOT_API));
        // Builds the robot from link names and (joint, body0, body1) triples, in relationship order.
        const auto build = [&](const std::vector<std::string>& links,
                               const std::vector<std::tuple<std::string, std::string, std::string>>& joints)
        {
            pxr::SdfPathVector linkPaths;
            for (const auto& name : links)
            {
                pxr::UsdPrim link = stage->DefinePrim(pxr::SdfPath("/R/" + name), pxr::TfToken("Xform"));
                schema::ApplyLinkAPI(link);
                linkPaths.push_back(link.GetPath());
            }
            pxr::SdfPathVector jointPaths;
            for (const auto& [name, body0, body1] : joints)
            {
                pxr::UsdPhysicsJoint joint = pxr::UsdPhysicsJoint::Define(stage, pxr::SdfPath("/R/" + name));
                joint.CreateBody0Rel().SetTargets({ pxr::SdfPath("/R/" + body0) });
                joint.CreateBody1Rel().SetTargets({ pxr::SdfPath("/R/" + body1) });
                pxr::UsdPrim jointPrim = joint.GetPrim();
                schema::ApplyJointAPI(jointPrim);
                jointPaths.push_back(jointPrim.GetPath());
            }
            robot.CreateRelationship(schema::relationNames.at(schema::Relations::ROBOT_LINKS)).SetTargets(linkPaths);
            robot.CreateRelationship(schema::relationNames.at(schema::Relations::ROBOT_JOINTS)).SetTargets(jointPaths);
            return schema::GenerateRobotLinkTree(stage, robot);
        };
        const auto split = [&stage](const std::shared_ptr<schema::RobotLinkNode>& root, const std::string& joint)
        {
            const auto [before, after] =
                schema::GetLinksFromJoint(root, stage->GetPrimAtPath(pxr::SdfPath("/R/" + joint)));
            return std::make_pair(toPaths(before), toPaths(after));
        };

        SUBCASE("The parent link's other branches are before the joint")
        {
            const auto root = build({ "B", "A", "C" }, { { "j1", "B", "A" }, { "j2", "B", "C" } });
            CHECK_EQ(split(root, "j1"),
                     std::make_pair(std::vector<std::string>{ "/R/B", "/R/C" }, std::vector<std::string>{ "/R/A" }));
        }

        SUBCASE("Walking up, each ancestor is followed by its other branches")
        {
            const auto root = build({ "Base", "A", "B", "C", "S1", "S2", "S3" }, { { "jA", "Base", "A" },
                                                                                   { "jS1", "Base", "S1" },
                                                                                   { "jB", "A", "B" },
                                                                                   { "jS2", "A", "S2" },
                                                                                   { "jC", "B", "C" },
                                                                                   { "jS3", "B", "S3" } });
            CHECK_EQ(split(root, "jC"),
                     std::make_pair(std::vector<std::string>{ "/R/B", "/R/S3", "/R/A", "/R/S2", "/R/Base", "/R/S1" },
                                    std::vector<std::string>{ "/R/C" }));
        }

        SUBCASE("A closed loop lists each link once")
        {
            const auto root =
                build({ "Base", "A", "B", "D" },
                      { { "j1", "Base", "A" }, { "j2", "Base", "B" }, { "j3", "A", "D" }, { "j4", "B", "D" } });
            auto paths = flatten(root);
            std::sort(paths.begin(), paths.end());
            CHECK_EQ(paths, (std::vector<std::string>{ "/R/A", "/R/B", "/R/Base", "/R/D" }));
            auto [before, after] = split(root, "j2");
            before.insert(before.end(), after.begin(), after.end());
            std::sort(before.begin(), before.end());
            CHECK_EQ(before, (std::vector<std::string>{ "/R/A", "/R/B", "/R/Base", "/R/D" }));
        }

        SUBCASE("A body that is not a link adds no node")
        {
            stage->DefinePrim(pxr::SdfPath("/R/Frame"), pxr::TfToken("Xform"));
            const auto root = build({ "Base" }, { { "j1", "Base", "Frame" } });
            CHECK_EQ(flatten(root), std::vector<std::string>{ "/R/Base" });
        }
    }

    TEST_CASE("GetAllRobotLinks and GetAllRobotJoints read every robot link and joint")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
        pxr::UsdPrim robot = stage->DefinePrim(pxr::SdfPath("/R"), pxr::TfToken("Xform"));
        robot.AddAppliedSchema(schema::className(schema::Classes::ROBOT_API));
        const auto setLinks = [&robot](const pxr::SdfPathVector& paths)
        { robot.CreateRelationship(schema::relationNames.at(schema::Relations::ROBOT_LINKS)).SetTargets(paths); };

        SUBCASE("A robot prim that is also a link is read through its relationship")
        {
            schema::ApplyLinkAPI(robot);
            pxr::UsdPrim link = stage->DefinePrim(pxr::SdfPath("/R/L"), pxr::TfToken("Xform"));
            schema::ApplyLinkAPI(link);
            setLinks({ robot.GetPath(), link.GetPath() });
            CHECK_EQ(toPaths(schema::GetAllRobotLinks(stage, robot)), (std::vector<std::string>{ "/R", "/R/L" }));
        }

        SUBCASE("Invalid input gives empty lists")
        {
            schema::ApplyLinkAPI(robot);
            schema::ApplyJointAPI(robot);
            for (const auto& [inputStage, prim] : std::vector<std::pair<pxr::UsdStagePtr, pxr::UsdPrim>>{
                     { stage, pxr::UsdPrim() },
                     { stage, stage->GetPrimAtPath(pxr::SdfPath("/Missing")) },
                     { nullptr, robot } })
            {
                CHECK(schema::GetAllRobotLinks(inputStage, prim).empty());
                CHECK(schema::GetAllRobotJoints(inputStage, prim).empty());
            }
        }

        SUBCASE("A robot prim that is a joint is its own joint only without joints")
        {
            schema::ApplyJointAPI(robot);
            CHECK_EQ(toPaths(schema::GetAllRobotJoints(stage, robot)), std::vector<std::string>{ "/R" });

            pxr::UsdPrim joint = pxr::UsdPhysicsJoint::Define(stage, pxr::SdfPath("/R/j")).GetPrim();
            schema::ApplyJointAPI(joint);
            robot.CreateRelationship(schema::relationNames.at(schema::Relations::ROBOT_JOINTS))
                .SetTargets({ joint.GetPath() });
            CHECK_EQ(toPaths(schema::GetAllRobotJoints(stage, robot)), std::vector<std::string>{ "/R/j" });

            // A joint that only articulation discovery finds also keeps the robot prim out.
            robot.GetRelationship(schema::relationNames.at(schema::Relations::ROBOT_JOINTS)).SetTargets({});
            pxr::UsdPrim base = stage->DefinePrim(pxr::SdfPath("/R/Base"), pxr::TfToken("Xform"));
            pxr::UsdPhysicsRigidBodyAPI::Apply(base);
            pxr::UsdPhysicsArticulationRootAPI::Apply(base);
            pxr::UsdPhysicsRigidBodyAPI::Apply(stage->DefinePrim(pxr::SdfPath("/R/L"), pxr::TfToken("Xform")));
            pxr::UsdPhysicsJoint discovered(joint);
            discovered.CreateBody0Rel().SetTargets({ pxr::SdfPath("/R/Base") });
            discovered.CreateBody1Rel().SetTargets({ pxr::SdfPath("/R/L") });
            CHECK_EQ(toPaths(schema::GetAllRobotJoints(stage, robot)), std::vector<std::string>{ "/R/j" });
        }

        SUBCASE("Sites are included on request")
        {
            pxr::UsdPrim link = stage->DefinePrim(pxr::SdfPath("/R/L"), pxr::TfToken("Xform"));
            schema::ApplyLinkAPI(link);
            pxr::UsdPrim site = stage->DefinePrim(pxr::SdfPath("/R/L/Site"), pxr::TfToken("Xform"));
            schema::ApplySiteAPI(site);
            setLinks({ link.GetPath(), site.GetPath() });
            CHECK_EQ(toPaths(schema::GetAllRobotLinks(stage, robot)), std::vector<std::string>{ "/R/L" });
            CHECK_EQ(toPaths(schema::GetAllRobotLinks(stage, robot, true)),
                     (std::vector<std::string>{ "/R/L", "/R/L/Site" }));
        }

        SUBCASE("Nested robots are read once, even when relationships form a cycle")
        {
            pxr::UsdPrim nested = stage->DefinePrim(pxr::SdfPath("/R/Nested"), pxr::TfToken("Xform"));
            nested.AddAppliedSchema(schema::className(schema::Classes::ROBOT_API));
            pxr::UsdPrim link = stage->DefinePrim(pxr::SdfPath("/R/Nested/L"), pxr::TfToken("Xform"));
            schema::ApplyLinkAPI(link);
            setLinks({ nested.GetPath() });
            nested.CreateRelationship(schema::relationNames.at(schema::Relations::ROBOT_LINKS))
                .SetTargets({ link.GetPath(), robot.GetPath() });
            CHECK_EQ(toPaths(schema::GetAllRobotLinks(stage, robot)), std::vector<std::string>{ "/R/Nested/L" });
        }
    }

    TEST_CASE("GetAllRobotComponents reads the schemas without the robot schema plugin")
    {
        pxr::UsdStageRefPtr stage = openUsda(R"usda(
def Xform "R" (prepend apiSchemas = ["IsaacRobotAPI"]) {
    def Xform "L" (prepend apiSchemas = ["IsaacLinkAPI"]) {
        def Xform "Site" (prepend apiSchemas = ["IsaacSiteAPI"]) {}
        def Xform "Plain" {}
    }
    def PhysicsJoint "j" (prepend apiSchemas = ["IsaacJointAPI"]) {}
    def Xform "Old" (prepend apiSchemas = ["IsaacReferencePointAPI"]) {}
}
)usda");
        CHECK_EQ(toPaths(schema::GetAllRobotComponents(stage, stage->GetPrimAtPath(pxr::SdfPath("/R")))),
                 (std::vector<std::string>{ "/R", "/R/L", "/R/L/Site", "/R/j", "/R/Old" }));
    }

    TEST_CASE("Named poses and surface grippers")
    {
        pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();

        SUBCASE("CreateNamedPose creates the pose properties and the getters read them")
        {
            pxr::UsdPrim pose = schema::CreateNamedPose(stage, "/R/Pose");
            REQUIRE(pose);
            CHECK_EQ(pose.GetTypeName(), pxr::TfToken("IsaacNamedPose"));
            CHECK_FALSE(schema::GetNamedPoseValid(pose));
            CHECK_FALSE(schema::GetNamedPoseJointValues(pose));
            CHECK_FALSE(schema::GetNamedPoseJointFixed(pose));
            CHECK(schema::GetNamedPoseStartLink(pose).IsEmpty());
            CHECK(schema::GetNamedPoseEndLink(pose).IsEmpty());
            CHECK(schema::GetNamedPoseJoints(pose).empty());

            pose.GetAttribute(schema::getAttributeName(schema::Attributes::POSE_VALID)).Set(true);
            pose.GetAttribute(schema::getAttributeName(schema::Attributes::POSE_JOINT_VALUES))
                .Set(pxr::VtFloatArray{ 0.5f, -1.0f });
            pose.GetAttribute(schema::getAttributeName(schema::Attributes::POSE_JOINT_FIXED))
                .Set(pxr::VtBoolArray{ true, false });
            pose.GetRelationship(schema::relationNames.at(schema::Relations::POSE_START_LINK))
                .SetTargets({ pxr::SdfPath("/R/Base") });
            pose.GetRelationship(schema::relationNames.at(schema::Relations::POSE_END_LINK))
                .SetTargets({ pxr::SdfPath("/R/Tool") });
            pose.GetRelationship(schema::relationNames.at(schema::Relations::POSE_JOINTS))
                .SetTargets({ pxr::SdfPath("/R/j1"), pxr::SdfPath("/R/j0") });

            CHECK_EQ(schema::GetNamedPoseValid(pose), std::optional<bool>(true));
            CHECK_EQ(*schema::GetNamedPoseJointValues(pose), (pxr::VtFloatArray{ 0.5f, -1.0f }));
            CHECK_EQ(*schema::GetNamedPoseJointFixed(pose), (pxr::VtBoolArray{ true, false }));
            CHECK_EQ(schema::GetNamedPoseStartLink(pose), pxr::SdfPath("/R/Base"));
            CHECK_EQ(schema::GetNamedPoseEndLink(pose), pxr::SdfPath("/R/Tool"));
            CHECK_EQ(toPaths(schema::GetNamedPoseJoints(pose)), (std::vector<std::string>{ "/R/j1", "/R/j0" }));
        }

        SUBCASE("GetAllNamedPoses reads the robot's named poses relationship")
        {
            pxr::UsdPrim robot = stage->DefinePrim(pxr::SdfPath("/R"), pxr::TfToken("Xform"));
            schema::CreateNamedPose(stage, "/R/Home");
            robot.CreateRelationship(schema::relationNames.at(schema::Relations::NAMED_POSES))
                .SetTargets({ pxr::SdfPath("/R/Home"), pxr::SdfPath("/R/Missing") });
            // Without the robot API there are no named poses.
            CHECK(schema::GetAllNamedPoses(stage, robot).empty());
            robot.AddAppliedSchema(schema::className(schema::Classes::ROBOT_API));
            CHECK_EQ(toPaths(schema::GetAllNamedPoses(stage, robot)), std::vector<std::string>{ "/R/Home" });
        }

        SUBCASE("CreateSurfaceGripper creates the gripper properties")
        {
            pxr::UsdPrim gripper = schema::CreateSurfaceGripper(stage, "/Gripper");
            REQUIRE(gripper);
            for (const auto attribute : { schema::Attributes::STATUS, schema::Attributes::SHEAR_FORCE_LIMIT,
                                          schema::Attributes::COAXIAL_FORCE_LIMIT,
                                          schema::Attributes::MAX_GRIP_DISTANCE, schema::Attributes::RETRY_INTERVAL })
            {
                const pxr::UsdAttribute usdAttribute = gripper.GetAttribute(schema::getAttributeName(attribute));
                CHECK(usdAttribute);
                CHECK_FALSE(usdAttribute.IsCustom());
            }
            CHECK(gripper.GetRelationship(schema::relationNames.at(schema::Relations::ATTACHMENT_POINTS)));
            CHECK(gripper.GetRelationship(schema::relationNames.at(schema::Relations::GRIPPED_OBJECTS)));
            CHECK_FALSE(schema::CreateSurfaceGripper(nullptr, "/Other"));
        }
    }
}
