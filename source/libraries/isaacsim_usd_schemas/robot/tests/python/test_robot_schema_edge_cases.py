# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Edge-case tests for the robot schema utilities: layered stages, branching trees, and malformed input."""

from __future__ import annotations

import math
import unittest

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
from usd.schema.isaac import robot_schema
from usd.schema.isaac.robot_schema import utils as robot_utils

_DOF_ORDER = "isaac:physics:DofOffsetOpOrder"


def _paths(prims: list[Usd.Prim]) -> list[str]:
    return [str(prim.GetPath()) for prim in prims]


def _rigid_body(stage: Usd.Stage, path: str) -> Usd.Prim:
    prim = UsdGeom.Xform.Define(stage, path).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    return prim


def _open_usda(text: str) -> Usd.Stage:
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.ImportFromString("#usda 1.0\n" + text)
    return Usd.Stage.Open(layer)


def _targets(prim: Usd.Prim, relation: robot_schema.Relations) -> list[str]:
    return [str(path) for path in prim.GetRelationship(relation.name).GetTargets()]


def _joint(stage: Usd.Stage, path: str, body0: str | None, body1: str | None) -> Usd.Prim:
    joint = UsdPhysics.Joint.Define(stage, path)
    if body0:
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
    if body1:
        joint.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
    return joint.GetPrim()


class TestJointPose(unittest.TestCase):
    """GetJointPose composes the joint frame with its body's world transform."""

    def setUp(self) -> None:
        """Create a robot at the origin and a body rotated 90 degrees about Z and raised 5 units."""
        self._stage = Usd.Stage.CreateInMemory()
        self._robot = UsdGeom.Xform.Define(self._stage, "/Robot").GetPrim()
        body = UsdGeom.Xform.Define(self._stage, "/Robot/Body")
        body.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 5.0))
        body.AddRotateZOp().Set(90.0)

    def _assert_translation(self, joint_prim: Usd.Prim, expected: tuple[float, float, float]) -> None:
        pose = robot_utils.GetJointPose(self._robot, joint_prim)
        self.assertIsNotNone(pose)
        for actual, wanted in zip(pose.ExtractTranslation(), expected, strict=True):
            self.assertAlmostEqual(actual, wanted, places=5)

    def test_body0_and_body1_frames_agree(self) -> None:
        """The same local frame gives the same pose whether it is authored on body0 or body1."""
        joint0 = UsdPhysics.Joint(_joint(self._stage, "/Robot/j0", "/Robot/Body", None))
        joint0.CreateLocalPos0Attr().Set(Gf.Vec3f(1.0, 0.0, 0.0))
        joint0.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        joint1 = UsdPhysics.Joint(_joint(self._stage, "/Robot/j1", None, "/Robot/Body"))
        joint1.CreateLocalPos1Attr().Set(Gf.Vec3f(1.0, 0.0, 0.0))
        joint1.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

        # The local x offset is rotated onto +y by the body's rotation.
        self._assert_translation(joint0.GetPrim(), (0.0, 1.0, 5.0))
        self._assert_translation(joint1.GetPrim(), (0.0, 1.0, 5.0))

    def test_joint_excluded_from_articulation_has_a_pose(self) -> None:
        """A joint excluded from the articulation still has a pose."""
        joint = UsdPhysics.Joint(_joint(self._stage, "/Robot/j", "/Robot/Body", None))
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(1.0, 0.0, 0.0))
        joint.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.CreateExcludeFromArticulationAttr().Set(True)

        self._assert_translation(joint.GetPrim(), (0.0, 1.0, 5.0))


class TestDeprecatedDofOrder(unittest.TestCase):
    """UpdateDeprecatedJointDofOrder tolerates malformed offsets and keeps unknown tokens last."""

    def setUp(self) -> None:
        """Create an empty stage."""
        self._stage = Usd.Stage.CreateInMemory()

    def test_non_finite_float_offsets_are_skipped(self) -> None:
        """Infinite and NaN offsets are skipped instead of raising."""
        joint = _joint(self._stage, "/Joint", None, None)
        joint.CreateAttribute("isaac:physics:Rot_X:DoFOffset", Sdf.ValueTypeNames.Float).Set(math.inf)
        joint.CreateAttribute("isaac:physics:Rot_Y:DoFOffset", Sdf.ValueTypeNames.Float).Set(math.nan)
        joint.CreateAttribute("isaac:physics:Rot_Z:DoFOffset", Sdf.ValueTypeNames.Int).Set(0)

        self.assertTrue(robot_utils.UpdateDeprecatedJointDofOrder(joint))
        self.assertEqual(list(joint.GetAttribute(_DOF_ORDER).Get()), ["RotZ"])

    def test_tokens_without_offsets_stay_after_tokens_with_offsets(self) -> None:
        """Tokens of an existing order that have no deprecated offset keep their order at the end."""
        joint = _joint(self._stage, "/Joint", None, None)
        joint.CreateAttribute(_DOF_ORDER, Sdf.ValueTypeNames.TokenArray, False).Set(["TransZ", "RotY", "RotX"])
        joint.CreateAttribute("isaac:physics:Rot_X:DoFOffset", Sdf.ValueTypeNames.Int).Set(5)
        joint.CreateAttribute("isaac:physics:Rot_Y:DoFOffset", Sdf.ValueTypeNames.Int).Set(-1)

        self.assertTrue(robot_utils.UpdateDeprecatedJointDofOrder(joint))
        self.assertEqual(list(joint.GetAttribute(_DOF_ORDER).Get()), ["RotY", "RotX", "TransZ"])


class TestUpdateDeprecatedSchemas(unittest.TestCase):
    """UpdateDeprecatedSchemas edits only the edit target and keeps the rest of the list op."""

    def test_list_op_fields_and_item_position_are_kept(self) -> None:
        """The replacement takes the deprecated item's place and deleted items are kept."""
        stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
        site = UsdGeom.Xform.Define(stage, "/Robot/Site").GetPrim()
        api_schemas = Sdf.TokenListOp.Create(prependedItems=["IsaacReferencePointAPI", "OtherAPI"])
        api_schemas.deletedItems = ["RemovedAPI"]
        stage.GetRootLayer().GetPrimAtPath("/Robot/Site").SetInfo("apiSchemas", api_schemas)

        robot_utils.UpdateDeprecatedSchemas(robot)

        result = stage.GetRootLayer().GetPrimAtPath(site.GetPath()).GetInfo("apiSchemas")
        self.assertEqual(list(result.prependedItems), ["IsaacSiteAPI", "OtherAPI"])
        self.assertEqual(list(result.deletedItems), ["RemovedAPI"])

    def test_added_and_ordered_items_are_migrated(self) -> None:
        """Added and ordered items are migrated like the other lists."""
        stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
        UsdGeom.Xform.Define(stage, "/Robot/Site")
        api_schemas = Sdf.TokenListOp()
        api_schemas.addedItems = ["IsaacReferencePointAPI"]
        api_schemas.orderedItems = ["OtherAPI", "IsaacReferencePointAPI"]
        stage.GetRootLayer().GetPrimAtPath("/Robot/Site").SetInfo("apiSchemas", api_schemas)

        robot_utils.UpdateDeprecatedSchemas(robot)

        result = stage.GetRootLayer().GetPrimAtPath("/Robot/Site").GetInfo("apiSchemas")
        self.assertEqual(list(result.addedItems), ["IsaacSiteAPI"])
        self.assertEqual(list(result.orderedItems), ["OtherAPI", "IsaacSiteAPI"])

    def test_joint_api_from_a_weaker_layer_still_migrates_offsets(self) -> None:
        """A joint whose IsaacJointAPI is authored in a weaker layer has its edit-target offsets migrated."""
        stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
        joint = _joint(stage, "/Robot/Joint", None, None)
        robot_schema.ApplyJointAPI(joint)
        stage.SetEditTarget(stage.GetSessionLayer())
        joint.CreateAttribute("isaac:physics:Rot_Y:DoFOffset", Sdf.ValueTypeNames.Int).Set(1)
        joint.CreateAttribute("isaac:physics:Rot_X:DoFOffset", Sdf.ValueTypeNames.Int).Set(0)

        robot_utils.UpdateDeprecatedSchemas(robot)

        self.assertEqual(list(joint.GetAttribute(_DOF_ORDER).Get()), ["RotX", "RotY"])
        self.assertFalse(joint.GetAttribute("isaac:physics:Rot_X:DoFOffset").HasAuthoredValue())

    def test_edit_target_mapped_through_a_reference(self) -> None:
        """With an edit target that maps into a referenced layer, the referenced spec is migrated."""
        asset = Sdf.Layer.CreateAnonymous("asset.usda")
        asset_stage = Usd.Stage.Open(asset)
        UsdGeom.Xform.Define(asset_stage, "/Asset")
        UsdGeom.Xform.Define(asset_stage, "/Asset/Site").GetPrim().AddAppliedSchema("IsaacReferencePointAPI")

        stage = Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/World/Robot")
        robot.GetReferences().AddReference(asset.identifier, "/Asset")
        reference_node = robot.GetPrimIndex().rootNode.children[0]
        stage.SetEditTarget(Usd.EditTarget(asset, reference_node))

        robot_utils.UpdateDeprecatedSchemas(robot)

        result = asset.GetPrimAtPath("/Asset/Site").GetInfo("apiSchemas")
        self.assertEqual(list(result.prependedItems), ["IsaacSiteAPI"])


class TestLinkTree(unittest.TestCase):
    """GenerateRobotLinkTree and GetLinksFromJoint on branching and looped robots."""

    def setUp(self) -> None:
        """Create an empty stage."""
        self._stage = Usd.Stage.CreateInMemory()

    def _robot(self, links: list[str], joints: list[tuple[str, str, str]]) -> Usd.Prim:
        robot = UsdGeom.Xform.Define(self._stage, "/R").GetPrim()
        robot_schema.ApplyRobotAPI(robot)
        link_paths = []
        for name in links:
            prim = self._stage.GetPrimAtPath(f"/R/{name}") or _rigid_body(self._stage, f"/R/{name}")
            robot_schema.ApplyLinkAPI(prim)
            link_paths.append(prim.GetPath())
        joint_paths = []
        for name, body0, body1 in joints:
            prim = _joint(self._stage, f"/R/{name}", f"/R/{body0}", f"/R/{body1}")
            robot_schema.ApplyJointAPI(prim)
            joint_paths.append(prim.GetPath())
        robot.GetRelationship(robot_schema.Relations.ROBOT_LINKS.name).SetTargets(link_paths)
        robot.GetRelationship(robot_schema.Relations.ROBOT_JOINTS.name).SetTargets(joint_paths)
        return robot

    @staticmethod
    def _flatten(node: robot_utils.RobotLinkNode) -> list[str]:
        result = [str(node.path)]
        for child in node.children:
            result += TestLinkTree._flatten(child)
        return result

    def test_joint_splits_a_branching_tree_in_two(self) -> None:
        """Every link is on exactly one side of a joint, including the parent link's other branches."""
        self._robot(["B", "A", "C"], [("j1", "B", "A"), ("j2", "B", "C")])
        root = robot_utils.GenerateRobotLinkTree(self._stage, self._stage.GetPrimAtPath("/R"))

        before, after = robot_utils.GetLinksFromJoint(root, self._stage.GetPrimAtPath("/R/j1"))

        self.assertEqual(_paths(before), ["/R/B", "/R/C"])
        self.assertEqual(_paths(after), ["/R/A"])

    def test_deep_tree_lists_ancestors_and_their_branches(self) -> None:
        """Walking up, each ancestor is followed by its other branches."""
        self._robot(
            ["Base", "A", "B", "C", "S1", "S2", "S3"],
            [
                ("jA", "Base", "A"),
                ("jS1", "Base", "S1"),
                ("jB", "A", "B"),
                ("jS2", "A", "S2"),
                ("jC", "B", "C"),
                ("jS3", "B", "S3"),
            ],
        )
        root = robot_utils.GenerateRobotLinkTree(self._stage, self._stage.GetPrimAtPath("/R"))

        before, after = robot_utils.GetLinksFromJoint(root, self._stage.GetPrimAtPath("/R/jC"))

        self.assertEqual(_paths(before), ["/R/B", "/R/S3", "/R/A", "/R/S2", "/R/Base", "/R/S1"])
        self.assertEqual(_paths(after), ["/R/C"])

    def test_loop_closing_joint_adds_no_duplicate_link(self) -> None:
        """A closed loop lists each link once."""
        self._robot(
            ["Base", "A", "B", "D"], [("j1", "Base", "A"), ("j2", "Base", "B"), ("j3", "A", "D"), ("j4", "B", "D")]
        )

        root = robot_utils.GenerateRobotLinkTree(self._stage, self._stage.GetPrimAtPath("/R"))

        flattened = self._flatten(root)
        self.assertEqual(sorted(flattened), ["/R/A", "/R/B", "/R/Base", "/R/D"])
        before, after = robot_utils.GetLinksFromJoint(root, self._stage.GetPrimAtPath("/R/j2"))
        self.assertEqual(sorted(_paths(before) + _paths(after)), ["/R/A", "/R/B", "/R/Base", "/R/D"])

    def test_body_that_is_not_a_link_adds_no_node(self) -> None:
        """A joint to a prim that is not a robot link does not add that prim to the tree."""
        self._robot(["Base"], [("j1", "Base", "Frame")])
        UsdGeom.Xform.Define(self._stage, "/R/Frame")

        root = robot_utils.GenerateRobotLinkTree(self._stage, self._stage.GetPrimAtPath("/R"))

        self.assertEqual(self._flatten(root), ["/R/Base"])

    def test_missing_robot_prim_returns_none(self) -> None:
        """The default robot prim argument returns None instead of raising."""
        self.assertIsNone(robot_utils.GenerateRobotLinkTree(self._stage))


class TestRobotLinkCollection(unittest.TestCase):
    """GetAllRobotLinks and RecalculateRobotSchema keep every robot link."""

    def setUp(self) -> None:
        """Create an empty stage."""
        self._stage = Usd.Stage.CreateInMemory()

    def test_robot_prim_that_is_also_a_link_reads_its_relationship(self) -> None:
        """A robot prim with LinkAPI returns all of its links, not just itself."""
        robot = _rigid_body(self._stage, "/R")
        robot_schema.ApplyRobotAPI(robot)
        robot_schema.ApplyLinkAPI(robot)
        link = _rigid_body(self._stage, "/R/L")
        robot_schema.ApplyLinkAPI(link)
        robot.GetRelationship(robot_schema.Relations.ROBOT_LINKS.name).SetTargets([robot.GetPath(), link.GetPath()])

        self.assertEqual(_paths(robot_utils.GetAllRobotLinks(self._stage, robot)), ["/R", "/R/L"])

    def test_single_body_robot_is_its_own_link(self) -> None:
        """A robot prim with LinkAPI and no links relationship is its own link and tree."""
        robot = _rigid_body(self._stage, "/R")
        robot.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
        robot_schema.ApplyLinkAPI(robot)

        self.assertEqual(_paths(robot_utils.GetAllRobotLinks(self._stage, robot)), ["/R"])
        self.assertEqual(TestLinkTree._flatten(robot_utils.GenerateRobotLinkTree(self._stage, robot)), ["/R"])

    def test_single_body_robot_with_an_empty_relationship_is_its_own_link(self) -> None:
        """An empty links relationship, as authored by ApplyRobotAPI, still makes the robot prim its own link."""
        robot = _rigid_body(self._stage, "/R")
        robot.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
        robot_schema.ApplyLinkAPI(robot)
        robot.CreateRelationship(robot_schema.Relations.ROBOT_LINKS.name, custom=True).SetTargets([])

        self.assertEqual(_paths(robot_utils.GetAllRobotLinks(self._stage, robot)), ["/R"])

    def test_robot_link_with_an_empty_relationship_uses_its_articulation(self) -> None:
        """A robot prim with LinkAPI but an empty relationship lists its articulation's links, not only itself."""
        stage = _open_usda("""
def Xform "R" (prepend apiSchemas = ["IsaacRobotAPI", "IsaacLinkAPI"]) {
    custom rel isaac:physics:robotLinks = []
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
        def Xform "L" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    }
    def PhysicsJoint "j" {
        rel physics:body0 = </R/Base>
        rel physics:body1 = </R/Base/L>
    }
}
""")
        robot = stage.GetPrimAtPath("/R")

        self.assertEqual(_paths(robot_utils.GetAllRobotLinks(stage, robot)), ["/R/Base", "/R/Base/L"])
        self.assertEqual(
            TestLinkTree._flatten(robot_utils.GenerateRobotLinkTree(stage, robot)), ["/R/Base", "/R/Base/L"]
        )

    def test_invalid_input_returns_no_prims(self) -> None:
        """A missing stage or a missing or invalid prim gives empty lists, as in C++."""
        robot = UsdGeom.Xform.Define(self._stage, "/R").GetPrim()
        robot.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
        robot_schema.ApplyLinkAPI(robot)
        robot_schema.ApplyJointAPI(robot)
        for stage, prim in (
            (self._stage, None),
            (self._stage, Usd.Prim()),
            (self._stage, self._stage.GetPrimAtPath("/Missing")),
            (None, robot),
        ):
            with self.subTest(stage=stage, prim=prim):
                self.assertEqual(robot_utils.GetAllRobotLinks(stage, prim), [])
                self.assertEqual(robot_utils.GetAllRobotJoints(stage, prim), [])

    def test_robot_prim_that_is_a_joint_is_its_own_joint_only_without_joints(self) -> None:
        """A robot prim with JointAPI is its own joint only when no joint is listed or discovered."""
        robot = UsdGeom.Xform.Define(self._stage, "/R").GetPrim()
        robot.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
        robot_schema.ApplyJointAPI(robot)
        self.assertEqual(_paths(robot_utils.GetAllRobotJoints(self._stage, robot)), ["/R"])

        joint = _joint(self._stage, "/R/j", None, None)
        robot_schema.ApplyJointAPI(joint)
        robot.CreateRelationship(robot_schema.Relations.ROBOT_JOINTS.name, custom=True).SetTargets([joint.GetPath()])
        self.assertEqual(_paths(robot_utils.GetAllRobotJoints(self._stage, robot)), ["/R/j"])

        # A joint that only articulation discovery finds also keeps the robot prim out.
        robot.GetRelationship(robot_schema.Relations.ROBOT_JOINTS.name).SetTargets([])
        base = _rigid_body(self._stage, "/R/Base")
        UsdPhysics.ArticulationRootAPI.Apply(base)
        _rigid_body(self._stage, "/R/L")
        _joint(self._stage, "/R/j", "/R/Base", "/R/L")
        self.assertEqual(_paths(robot_utils.GetAllRobotJoints(self._stage, robot)), ["/R/j"])

    def test_reference_points_are_found_without_a_registered_schema(self) -> None:
        """The unregistered IsaacReferencePointAPI is read from the prim type info."""
        robot = UsdGeom.Xform.Define(self._stage, "/R").GetPrim()
        robot.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
        link = _rigid_body(self._stage, "/R/L")
        robot_schema.ApplyLinkAPI(link)
        old = UsdGeom.Xform.Define(self._stage, "/R/L/Old").GetPrim()
        old.AddAppliedSchema(robot_schema.Classes.REFERENCE_POINT_API.value)
        robot.GetRelationship(robot_schema.Relations.ROBOT_LINKS.name).SetTargets([link.GetPath(), old.GetPath()])

        self.assertEqual(_paths(robot_utils.GetAllRobotComponents(self._stage, robot)), ["/R", "/R/L", "/R/L/Old"])
        self.assertEqual(_paths(robot_utils.GetAllRobotLinks(self._stage, robot)), ["/R/L"])
        with self.assertLogs(robot_utils.logger, level="WARNING") as logs:
            self.assertEqual(_paths(robot_utils.GetAllRobotLinks(self._stage, robot, True)), ["/R/L", "/R/L/Old"])
        self.assertTrue(any("/R/L/Old has ReferencePointAPI" in message for message in logs.output))
        self.assertEqual(robot_utils._detect_sites_for_link(link), [])

    def test_articulation_root_inside_a_sub_robot_is_skipped(self) -> None:
        """Discovery uses the robot's own articulation root even when a sub-robot's root comes first."""
        robot = UsdGeom.Xform.Define(self._stage, "/R").GetPrim()
        robot.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
        sub = _rigid_body(self._stage, "/R/A_Sub")
        sub.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
        UsdPhysics.ArticulationRootAPI.Apply(sub)
        base = _rigid_body(self._stage, "/R/Base")
        UsdPhysics.ArticulationRootAPI.Apply(base)
        _rigid_body(self._stage, "/R/Base/L")
        _joint(self._stage, "/R/Base/j", "/R/Base", "/R/Base/L")

        self.assertEqual(_paths(robot_utils.GetAllRobotLinks(self._stage, robot)), ["/R/Base", "/R/Base/L"])

    def test_populate_skips_a_sub_robot_articulation_root(self) -> None:
        """Populating uses the robot's own articulation root even when a sub-robot's root comes first."""
        stage = _open_usda("""
def Xform "R" (prepend apiSchemas = ["IsaacRobotAPI"]) {
    def Xform "A_Sub" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI", "PhysicsArticulationRootAPI"]) {}
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
        def Xform "L" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    }
    def PhysicsJoint "j" {
        rel physics:body0 = </R/Base>
        rel physics:body1 = </R/Base/L>
    }
}
""")
        robot = stage.GetPrimAtPath("/R")

        root_link, _ = robot_utils.PopulateRobotSchemaFromArticulation(stage, robot)

        self.assertEqual(str(root_link.GetPath()), "/R/Base")
        self.assertEqual(_targets(robot, robot_schema.Relations.ROBOT_LINKS), ["/R/Base", "/R/Base/L", "/R/A_Sub"])

    def test_articulation_prim_inside_a_sub_robot_uses_the_robot_root(self) -> None:
        """An articulation prim inside a sub-robot gives the same result as no articulation prim."""
        stage = _open_usda("""
def Xform "R" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI", "IsaacRobotAPI"]) {
    def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsJoint "jA" {
        rel physics:body0 = </R>
        rel physics:body1 = </R/A>
    }
    def Xform "Sub" (prepend apiSchemas = ["IsaacRobotAPI"]) {
        def Xform "Inner" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    }
}
""")
        robot = stage.GetPrimAtPath("/R")

        root_link, _ = robot_utils.PopulateRobotSchemaFromArticulation(
            stage, robot, stage.GetPrimAtPath("/R/Sub/Inner")
        )

        self.assertEqual(str(root_link.GetPath()), "/R")
        self.assertEqual(_targets(robot, robot_schema.Relations.ROBOT_LINKS), ["/R", "/R/A", "/R/Sub"])
        self.assertFalse(stage.GetPrimAtPath("/R/Sub/Inner").HasAPI(robot_schema.Classes.LINK_API.value))

    def test_articulation_prim_that_is_a_sub_robot_uses_the_robot_root(self) -> None:
        """Passing the sub-robot itself as the articulation prim also uses the robot's own articulation root."""
        stage = _open_usda("""
def Xform "R" (prepend apiSchemas = ["IsaacRobotAPI"]) {
    def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    def PhysicsJoint "j" {
        rel physics:body0 = </R/A>
        rel physics:body1 = </R/B>
    }
    def Xform "Sub" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
}
""")
        robot = stage.GetPrimAtPath("/R")

        root_link, _ = robot_utils.PopulateRobotSchemaFromArticulation(stage, robot, stage.GetPrimAtPath("/R/Sub"))

        self.assertEqual(str(root_link.GetPath()), "/R/B")

    def test_articulation_prim_search_skips_sub_robots(self) -> None:
        """An articulation prim that contains a sub-robot finds its own root, not the sub-robot's."""
        stage = _open_usda("""
def Xform "R" (prepend apiSchemas = ["IsaacRobotAPI"]) {
    def Xform "A_Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    def Xform "Group" {
        def Xform "A_Sub" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI", "PhysicsArticulationRootAPI"]) {}
        def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
    }
}
""")
        robot = stage.GetPrimAtPath("/R")

        root_link, _ = robot_utils.PopulateRobotSchemaFromArticulation(stage, robot, stage.GetPrimAtPath("/R/Group"))

        self.assertEqual(str(root_link.GetPath()), "/R/Group/Base")

    def test_unreachable_sub_robots_are_listed_in_prim_order(self) -> None:
        """Sub-robots that no joint reaches are appended in prim order, not name or hash order."""
        robot = _rigid_body(self._stage, "/R")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        # Eight names, so that a set or hash order matching the prim order by chance is unlikely.
        names = ["Z_Sub", "A_Sub", "M_Sub", "C_Sub", "Y_Sub", "B_Sub", "K_Sub", "D_Sub"]
        for name in names:
            UsdGeom.Xform.Define(self._stage, f"/R/{name}").GetPrim().AddAppliedSchema(
                robot_schema.Classes.ROBOT_API.value
            )
        robot.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)

        robot_utils.PopulateRobotSchemaFromArticulation(self._stage, robot)

        self.assertEqual(_targets(robot, robot_schema.Relations.ROBOT_LINKS), ["/R"] + [f"/R/{name}" for name in names])

    def test_apply_robot_api_skips_instance_proxy(self) -> None:
        """Leave instance proxies unchanged, including those that already have the Robot API."""
        for already_applied in (False, True):
            with self.subTest(already_applied=already_applied):
                stage = Usd.Stage.CreateInMemory()
                UsdGeom.Xform.Define(stage, "/Prototype")
                source = UsdGeom.Xform.Define(stage, "/Prototype/Robot").GetPrim()
                if already_applied:
                    source.AddAppliedSchema(robot_schema.Classes.ROBOT_API.value)
                instance = UsdGeom.Xform.Define(stage, "/Instance").GetPrim()
                instance.GetReferences().AddInternalReference("/Prototype")
                instance.SetInstanceable(True)
                proxy = stage.GetPrimAtPath("/Instance/Robot")
                self.assertTrue(proxy.IsInstanceProxy())
                before = stage.GetRootLayer().ExportToString()

                with self.assertLogs(robot_schema.__name__, level="WARNING") as warnings:
                    robot_schema.ApplyRobotAPI(proxy)

                self.assertEqual(len(warnings.records), 1)
                self.assertEqual(
                    warnings.records[0].getMessage(),
                    "ApplyRobotAPI skipped '/Instance/Robot': instance proxies cannot be edited.",
                )
                self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_populate_skips_instance_proxies(self) -> None:
        """A rigid body inside an instance cannot be edited, so it is left out instead of raising."""
        prototype = UsdGeom.Xform.Define(self._stage, "/Prototype").GetPrim()
        _rigid_body(self._stage, "/Prototype/B")
        robot = _rigid_body(self._stage, "/R")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        instance = UsdGeom.Xform.Define(self._stage, "/R/Inst").GetPrim()
        instance.GetReferences().AddInternalReference(prototype.GetPath())
        instance.SetInstanceable(True)
        _joint(self._stage, "/R/j", "/R", "/R/Inst/B")

        robot_schema.ApplyRobotAPI(robot)

        self.assertEqual(_targets(robot, robot_schema.Relations.ROBOT_LINKS), ["/R"])
        self.assertEqual(_targets(robot, robot_schema.Relations.ROBOT_JOINTS), ["/R/j"])

    def test_recalculate_keeps_sites_but_not_links_inside_sub_robots(self) -> None:
        """Existing sites and reference points inside a sub-robot stay robot links; links inside one belong to it."""
        robot = _rigid_body(self._stage, "/R")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        _rigid_body(self._stage, "/R/A")
        _joint(self._stage, "/R/j", "/R", "/R/A")
        grip = UsdGeom.Xform.Define(self._stage, "/R/Grip").GetPrim()
        tcp = UsdGeom.Xform.Define(self._stage, "/R/Grip/TCP").GetPrim()
        old = UsdGeom.Xform.Define(self._stage, "/R/Grip/Old").GetPrim()
        old.AddAppliedSchema(robot_schema.Classes.REFERENCE_POINT_API.value)
        finger = UsdGeom.Xform.Define(self._stage, "/R/Grip/Finger").GetPrim()
        robot_schema.ApplyRobotAPI(robot)
        robot_schema.ApplyRobotAPI(grip)
        robot_schema.ApplySiteAPI(tcp)
        robot_schema.ApplyLinkAPI(finger)
        links = robot.GetRelationship(robot_schema.Relations.ROBOT_LINKS.name)
        links.SetTargets(
            [robot.GetPath(), Sdf.Path("/R/A"), grip.GetPath(), tcp.GetPath(), old.GetPath(), finger.GetPath()]
        )

        robot_utils.RecalculateRobotSchema(self._stage, robot)

        self.assertEqual(
            [str(path) for path in links.GetTargets()], ["/R", "/R/A", "/R/Grip", "/R/Grip/TCP", "/R/Grip/Old"]
        )

    def test_recalculate_keeps_existing_links_without_a_rigid_body(self) -> None:
        """An existing robot link that carries LinkAPI but no rigid body is kept."""
        robot = _rigid_body(self._stage, "/R")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        link = _rigid_body(self._stage, "/R/L")
        _joint(self._stage, "/R/j", "/R", "/R/L")
        robot_schema.ApplyRobotAPI(robot)
        frame = UsdGeom.Xform.Define(self._stage, "/R/Frame").GetPrim()
        robot_schema.ApplyLinkAPI(frame)
        links = robot.GetRelationship(robot_schema.Relations.ROBOT_LINKS.name)
        links.SetTargets([robot.GetPath(), link.GetPath(), frame.GetPath()])

        robot_utils.RecalculateRobotSchema(self._stage, robot)

        self.assertEqual([str(path) for path in links.GetTargets()], ["/R", "/R/L", "/R/Frame"])


class TestSiteDetection(unittest.TestCase):
    """Site detection skips prims that cannot or should not become sites."""

    def setUp(self) -> None:
        """Create an empty stage."""
        self._stage = Usd.Stage.CreateInMemory()

    def test_robot_schema_prims_and_named_poses_are_not_sites(self) -> None:
        """Childless Xforms that are links, joints, robots, or named poses are not sites."""
        link = _rigid_body(self._stage, "/Link")
        robot_schema.ApplyLinkAPI(UsdGeom.Xform.Define(self._stage, "/Link/OtherLink").GetPrim())
        robot_schema.ApplyRobotAPI(UsdGeom.Xform.Define(self._stage, "/Link/SubRobot").GetPrim())
        robot_schema.CreateNamedPose(self._stage, "/Link/Pose")
        UsdGeom.Xform.Define(self._stage, "/Link/Site")

        self.assertEqual(_paths(robot_utils._detect_sites_for_link(link)), ["/Link/Site"])

    def test_instance_proxies_are_skipped(self) -> None:
        """Children of an instanced link cannot be edited and are not detected as sites."""
        UsdGeom.Xform.Define(self._stage, "/Prototype")
        UsdGeom.Xform.Define(self._stage, "/Prototype/Site")
        robot = UsdGeom.Xform.Define(self._stage, "/R").GetPrim()
        link = _rigid_body(self._stage, "/R/Link")
        link.GetReferences().AddInternalReference("/Prototype")
        link.SetInstanceable(True)
        robot_schema.ApplyRobotAPI(robot)
        robot_schema.ApplyLinkAPI(link)

        all_sites, sites_by_parent = robot_utils.DetectAndApplySites(self._stage, robot)

        self.assertEqual(all_sites, [])
        self.assertEqual(sites_by_parent, {})
