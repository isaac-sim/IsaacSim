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

"""Tests for the minimal PINK URDF export graph."""

import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
from isaacsim.replicator.teleop.controllers.pink_urdf_export import (
    _collect_minimal_urdf_graph,
    _export_urdf,
    _resolve_converter_root,
    _write_minimal_urdf,
)
from pxr import Gf, Sdf, UsdPhysics


class TestPinkUrdfExport(omni.kit.test.AsyncTestCase):
    """Characterize procedural kinematic-graph collection."""

    async def setUp(self) -> None:
        """Create a fresh procedural stage."""
        await app_utils.update_app_async()
        await stage_utils.create_new_stage_async()
        await app_utils.update_app_async()

    async def tearDown(self) -> None:
        """Close the procedural stage."""
        stage_utils.close_stage()
        await app_utils.update_app_async()
        while stage_utils.is_stage_loading():
            await app_utils.update_app_async()

    def test_floating_root_body_exports_sibling_links_without_external_mount(self) -> None:
        """A floating arm exports its chain, not the chassis supporting it."""
        stage = stage_utils.get_current_stage()
        robot_path = "/World/Robot"
        base_path = f"{robot_path}/Base"
        tip_path = f"{robot_path}/Tip"
        chassis_path = "/World/Chassis"
        for path in (robot_path, base_path, tip_path, chassis_path):
            stage_utils.define_prim(path, "Xform")
        base = stage.GetPrimAtPath(base_path)
        UsdPhysics.RigidBodyAPI.Apply(base)
        UsdPhysics.ArticulationRootAPI.Apply(base)
        shoulder = UsdPhysics.RevoluteJoint.Define(stage, f"{robot_path}/joints/shoulder")
        shoulder.CreateBody0Rel().SetTargets([Sdf.Path(base_path)])
        shoulder.CreateBody1Rel().SetTargets([Sdf.Path(tip_path)])
        mount = UsdPhysics.FixedJoint.Define(stage, f"{robot_path}/root_joint")
        mount.CreateBody0Rel().SetTargets([Sdf.Path(chassis_path)])
        mount.CreateBody1Rel().SetTargets([Sdf.Path(base_path)])
        mount.CreateExcludeFromArticulationAttr(True)

        export_root = _resolve_converter_root(stage, base_path)
        self.assertEqual(export_root, robot_path)
        root, links, joints, _ = _collect_minimal_urdf_graph(stage, export_root)
        self.assertEqual(root, base_path)
        self.assertEqual(links, [base_path, tip_path])
        self.assertEqual([joint["prim_path"] for joint in joints], [str(shoulder.GetPath())])
        self.assertEqual(_resolve_converter_root(stage, robot_path), robot_path)
        self.assertEqual(_resolve_converter_root(stage, str(mount.GetPath())), robot_path)

        # Resolving a body directly beneath a shared container must not select
        # an unrelated anchored robot just because its root joint is in scope.
        other_path = f"{robot_path}/OtherBase"
        stage_utils.define_prim(other_path, "Xform")
        other_anchor = UsdPhysics.FixedJoint.Define(stage, f"{robot_path}/other_anchor")
        other_anchor.CreateBody1Rel().SetTargets([Sdf.Path(other_path)])
        root, links, joints, _ = _collect_minimal_urdf_graph(stage, export_root, root_body_path=base_path)
        self.assertEqual(root, base_path)
        self.assertEqual(links, [base_path, tip_path])
        self.assertEqual([joint["prim_path"] for joint in joints], [str(shoulder.GetPath())])

    def test_collects_nested_in_scope_joint_graph(self) -> None:
        """Nested joints are collected while out-of-scope targets are ignored."""
        stage = stage_utils.get_current_stage()
        root_path = "/World/Robot"
        base_path = f"{root_path}/Base"
        arm_path = f"{root_path}/Arm"
        tool_path = f"{root_path}/Tool"
        outside_path = "/World/Outside"

        for path in (root_path, base_path, arm_path, tool_path, outside_path):
            stage_utils.define_prim(path, "Xform")

        root_joint = UsdPhysics.FixedJoint.Define(stage, f"{root_path}/joints/root")
        root_joint.GetBody1Rel().SetTargets([Sdf.Path(base_path)])

        shoulder_path = f"{root_path}/joints/shoulder"
        shoulder = UsdPhysics.RevoluteJoint.Define(stage, shoulder_path)
        shoulder.GetBody0Rel().SetTargets([Sdf.Path(base_path)])
        shoulder.GetBody1Rel().SetTargets([Sdf.Path(arm_path)])

        tool_joint_path = f"{root_path}/assembly/wrist/joints/tool"
        tool_joint = UsdPhysics.PrismaticJoint.Define(stage, tool_joint_path)
        tool_joint.GetBody0Rel().SetTargets([Sdf.Path(arm_path)])
        tool_joint.GetBody1Rel().SetTargets([Sdf.Path(tool_path)])

        ignored = UsdPhysics.FixedJoint.Define(stage, f"{root_path}/joints/outside")
        ignored.GetBody0Rel().SetTargets([Sdf.Path(tool_path)])
        ignored.GetBody1Rel().SetTargets([Sdf.Path(outside_path)])

        root_link_path, link_paths, joints, link_names = _collect_minimal_urdf_graph(stage, root_path)

        self.assertEqual(root_link_path, base_path)
        self.assertEqual(link_paths, [base_path, arm_path, tool_path])
        self.assertEqual([joint["prim_path"] for joint in joints], [shoulder_path, tool_joint_path])
        self.assertEqual([joint["joint_type"] for joint in joints], ["revolute", "prismatic"])
        self.assertEqual(
            link_names,
            {
                arm_path: "Robot_Arm",
                base_path: "Robot_Base",
                tool_path: "Robot_Tool",
            },
        )

    def test_both_joint_frames_survive_urdf_export(self) -> None:
        """Exported FK agrees with USD at multiple positions and orientations."""
        stage = stage_utils.get_current_stage()
        for path in ("/World/Robot", "/World/Robot/Base", "/World/Robot/Tip"):
            stage_utils.define_prim(path, "Xform")
        parent_position = Gf.Vec3f(0.5, -0.2, 0.3)
        child_position = Gf.Vec3f(0.1, 0.07, -0.05)
        parent_rotation = Gf.Rotation(Gf.Vec3d(1, 2, 3).GetNormalized(), 37.0)
        child_rotation = Gf.Rotation(Gf.Vec3d(3, -1, 2).GetNormalized(), -29.0)

        for joint_schema in (UsdPhysics.RevoluteJoint, UsdPhysics.PrismaticJoint, UsdPhysics.FixedJoint):
            with self.subTest(joint_type=joint_schema.__name__):
                stage.RemovePrim("/World/Robot/Joint")
                joint = joint_schema.Define(stage, "/World/Robot/Joint")
                joint.CreateBody0Rel().SetTargets([Sdf.Path("/World/Robot/Base")])
                joint.CreateBody1Rel().SetTargets([Sdf.Path("/World/Robot/Tip")])
                joint.CreateLocalPos0Attr(parent_position)
                joint.CreateLocalRot0Attr(Gf.Quatf(parent_rotation.GetQuat()))
                joint.CreateLocalPos1Attr(child_position)
                joint.CreateLocalRot1Attr(Gf.Quatf(child_rotation.GetQuat()))
                if joint_schema is not UsdPhysics.FixedJoint:
                    joint.CreateAxisAttr("Z")

                _, links, joints, names = _collect_minimal_urdf_graph(stage, "/World/Robot")
                with tempfile.TemporaryDirectory() as directory:
                    path = str(Path(directory) / "robot.urdf")
                    _write_minimal_urdf(path, "robot", links, joints, names)
                    exported = ET.parse(path).getroot()
                exported_joints = exported.findall("joint")
                self.assertEqual(len(exported_joints), 2)
                moving = next(item for item in exported_joints if item.attrib["name"] == joints[0]["joint_name"])
                offset = next(item for item in exported_joints if item is not moving)
                self.assertEqual(moving.find("child").attrib["link"], offset.find("parent").attrib["link"])
                self.assertEqual(offset.find("child").attrib["link"], names["/World/Robot/Tip"])

                parent_frame = Gf.Matrix4d(1.0).SetRotate(parent_rotation)
                parent_frame.SetTranslateOnly(Gf.Vec3d(parent_position))
                child_frame = Gf.Matrix4d(1.0).SetRotate(child_rotation)
                child_frame.SetTranslateOnly(Gf.Vec3d(child_position))
                for coordinate in (0.0, 0.4, -0.6):
                    motion = np.eye(4)
                    if joint_schema is UsdPhysics.RevoluteJoint:
                        motion[:3, :3] = np.asarray(
                            Gf.Matrix3d(Gf.Rotation(Gf.Vec3d(0, 0, 1), np.degrees(coordinate)))
                        ).T
                    elif joint_schema is UsdPhysics.PrismaticJoint:
                        motion[2, 3] = coordinate
                    expected = np.asarray(parent_frame).T @ motion @ np.linalg.inv(np.asarray(child_frame).T)
                    actual = _urdf_origin_matrix(moving) @ motion @ _urdf_origin_matrix(offset)
                    np.testing.assert_allclose(actual, expected, atol=1e-7)

    def test_unsupported_joint_types_are_rejected(self) -> None:
        """Unsupported joints on the root-to-EE chain cannot silently become fixed."""
        stage = stage_utils.get_current_stage()
        for path in ("/World/Robot", "/World/Robot/Base", "/World/Robot/Tip"):
            stage_utils.define_prim(path, "Xform")
        for joint_schema in (UsdPhysics.SphericalJoint, UsdPhysics.Joint):
            stage.RemovePrim("/World/Robot/Joint")
            joint = joint_schema.Define(stage, "/World/Robot/Joint")
            joint.CreateBody0Rel().SetTargets([Sdf.Path("/World/Robot/Base")])
            joint.CreateBody1Rel().SetTargets([Sdf.Path("/World/Robot/Tip")])
            with self.assertRaisesRegex(RuntimeError, "does not support.*World/Robot/Joint"):
                _collect_minimal_urdf_graph(stage, "/World/Robot", ee_link_path="/World/Robot/Tip")

    def test_off_chain_unsupported_hand_joints_do_not_block_arm_export(self) -> None:
        """The EE chain stays movable while spherical or D6 hand joints are fixed."""
        stage = stage_utils.get_current_stage()
        root_path = "/World/Robot"
        base_path, tool_path, finger_path = (f"{root_path}/{name}" for name in ("Base", "Tool", "Finger"))
        for path in (root_path, base_path, tool_path, finger_path):
            stage_utils.define_prim(path, "Xform")
        arm_joint = UsdPhysics.RevoluteJoint.Define(stage, f"{root_path}/arm/joint")
        arm_joint.CreateBody0Rel().SetTargets([Sdf.Path(base_path)])
        arm_joint.CreateBody1Rel().SetTargets([Sdf.Path(tool_path)])
        # Identical leaf names require selecting the chain by full prim paths.
        hand_joint_path = f"{root_path}/hand/joint"
        for joint_schema in (UsdPhysics.SphericalJoint, UsdPhysics.Joint):
            with self.subTest(joint_type=joint_schema.__name__):
                stage.RemovePrim(hand_joint_path)
                hand_joint = joint_schema.Define(stage, hand_joint_path)
                hand_joint.CreateBody0Rel().SetTargets([Sdf.Path(tool_path)])
                hand_joint.CreateBody1Rel().SetTargets([Sdf.Path(finger_path)])
                _, _, joints, _ = _collect_minimal_urdf_graph(stage, root_path, ee_link_path=tool_path)
                by_path = {joint["prim_path"]: joint for joint in joints}
                self.assertEqual(by_path[str(arm_joint.GetPath())]["joint_type"], "revolute")
                self.assertEqual(by_path[hand_joint_path]["joint_type"], "fixed")

                urdf_path, _, _ = _export_urdf(root_path, ee_link_path=tool_path)
                self.addCleanup(shutil.rmtree, Path(urdf_path).parent)
                exported = ET.parse(urdf_path).getroot()
                types = {joint.attrib["name"]: joint.attrib["type"] for joint in exported.findall("joint")}
                self.assertEqual(types[by_path[str(arm_joint.GetPath())]["joint_name"]], "revolute")
                self.assertEqual(types[by_path[hand_joint_path]["joint_name"]], "fixed")

                # Moving the EE beyond that same joint makes it part of the
                # required chain, even when it is absent from the arm DOF list.
                with self.assertRaisesRegex(RuntimeError, "does not support.*Robot/hand/joint"):
                    _export_urdf(root_path, ee_link_path=finger_path)
                with self.assertRaisesRegex(RuntimeError, "No root-to-EE chain"):
                    _export_urdf(root_path, ee_link_path=f"{root_path}/Missing")


def _urdf_origin_matrix(joint: ET.Element) -> np.ndarray:
    """Interpret URDF's fixed-axis XYZ origin convention independently of USD."""
    origin = joint.find("origin")
    roll, pitch, yaw = (float(value) for value in origin.attrib["rpy"].split())
    cr, cp, cy = np.cos([roll, pitch, yaw])
    sr, sp, sy = np.sin([roll, pitch, yaw])
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    matrix[:3, 3] = [float(value) for value in origin.attrib["xyz"].split()]
    return matrix
