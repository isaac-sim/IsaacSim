# SPDX-FileCopyrightText: Copyright (c) 2023-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verify merged URDF frames in USD and negative-pitch fixed-joint merging on import."""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.kit.test
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from pxr import Gf, Usd, UsdGeom, UsdPhysics

FRAMES_URDF = """<robot name="frames">
  <link name="base_link">
    <inertial><mass value="2"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision>
  </link>
  <link name="arm">
    <inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <collision><geometry><box size="0.04 0.04 0.3"/></geometry></collision>
  </link>
  <link name="camera_link">
    <inertial><mass value="0.1"/><inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/></inertial>
    <visual><geometry><box size="0.02 0.05 0.02"/></geometry></visual>
    <collision><geometry><box size="0.02 0.05 0.02"/></geometry></collision>
  </link>
  <link name="tool0"/>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/><child link="arm"/><origin xyz="0 0 0.05" rpy="0.1 0.2 0.3"/>
    <axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" effort="10" velocity="5"/>
  </joint>
  <joint name="camera_joint" type="fixed" {flag}>
    <parent link="arm"/><child link="camera_link"/><origin xyz="0.03 0 0.2" rpy="0.4 -0.2 0.3"/>
  </joint>
  <joint name="tool0_joint" type="fixed">
    <parent link="camera_link"/><child link="tool0"/><origin xyz="0.01 0.02 0.1" rpy="-0.2 0.3 0.2"/>
  </joint>
</robot>"""


def import_urdf(
    test: unittest.TestCase, source: Path, output: Path, *, merge: bool, transform: bool = False
) -> Usd.Stage:
    """Import a URDF file and select its PhysX physics variant.

    Args:
        test: Test case that reports a failed stage open.
        source: URDF file to import.
        output: New directory for the USD output.
        merge: Whether to merge fixed joints.
        transform: Whether to run the asset transformer profile.

    Returns:
        The opened output stage.
    """
    output.mkdir()
    path = URDFImporter(
        URDFImporterConfig(
            urdf_path=str(source),
            usd_path=str(output),
            merge_fixed_joints=merge,
            run_asset_transformer=transform,
        )
    ).import_urdf()
    stage = Usd.Stage.Open(path)
    test.assertIsNotNone(stage)
    physics = stage.GetDefaultPrim().GetVariantSets().GetVariantSet("Physics")
    for variant in physics.GetVariantNames():
        if variant.lower() == "physx":
            physics.SetVariantSelection(variant)
            break
    return stage


def named_prims(stage: Usd.Stage) -> dict[str, Usd.Prim]:
    """Map each prim name on the stage to its prim.

    Args:
        stage: Stage to traverse.

    Returns:
        Prims keyed by name.
    """
    return {prim.GetName(): prim for prim in stage.Traverse()}


def assert_frame_poses(test: unittest.TestCase, stage: Usd.Stage, reference: Usd.Stage) -> None:
    """Check the merged frames keep the world poses of an unmerged import.

    Args:
        test: Test case used for assertions.
        stage: Stage imported with merged fixed joints.
        reference: Stage imported without merging.
    """
    prims = named_prims(stage)
    original = named_prims(reference)
    for name in ("camera_link", "tool0"):
        with test.subTest(frame=name):
            test.assertIn(name, prims)
            actual = UsdGeom.Xformable(prims[name]).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            expected = UsdGeom.Xformable(original[name]).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            np.testing.assert_allclose(np.array(actual), np.array(expected), atol=1e-6)


def assert_merged_physics(test: unittest.TestCase, stage: Usd.Stage) -> None:
    """Check merged frames are massless sites under the surviving body, with no duplicated physics.

    Args:
        test: Test case used for assertions.
        stage: Stage imported with merged fixed joints.
    """
    prims = named_prims(stage)
    for name in ("camera_link", "tool0"):
        prim = prims[name]
        test.assertTrue(prim.IsA(UsdGeom.Xform))
        test.assertTrue(prim.HasAPI("IsaacSiteAPI"))
        test.assertFalse(prim.HasAPI(UsdPhysics.RigidBodyAPI))
        test.assertEqual(prim.GetParent(), prims["arm"])
        test.assertFalse(any(child.IsA(UsdGeom.Gprim) for child in Usd.PrimRange(prim)))
    bodies = [prim for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    test.assertEqual({prim.GetName() for prim in bodies}, {"base_link", "arm"})
    test.assertAlmostEqual(UsdPhysics.MassAPI(prims["arm"]).GetMassAttr().Get(), 1.1, places=5)
    test.assertEqual(sum(prim.IsA(UsdPhysics.RevoluteJoint) for prim in stage.Traverse()), 1)
    test.assertFalse(
        any(
            prim.IsA(UsdPhysics.FixedJoint) and prim.GetName() in ("camera_joint", "tool0_joint")
            for prim in stage.Traverse()
        )
    )


class TestMergedFramesImport(omni.kit.test.AsyncTestCase):
    """Preserve semantic frame names without retaining unnecessary physics bodies."""

    async def test_merged_frames_keep_poses_without_duplicating_physics(self) -> None:
        """Retain translated and rotated chain frames without duplicating geometry or mass."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
            directory = Path(temporary)
            source = directory / "frames.urdf"
            source.write_text(FRAMES_URDF.format(flag=""))
            reference = import_urdf(self, source, directory / "reference", merge=False)
            merged = import_urdf(self, source, directory / "merged", merge=True)
            assert_frame_poses(self, merged, reference)
            assert_merged_physics(self, merged)
            self.assertEqual(
                sum(prim.IsA(UsdGeom.Gprim) for prim in merged.Traverse()),
                sum(prim.IsA(UsdGeom.Gprim) for prim in reference.Traverse()),
            )

    async def test_default_profile_preserves_merged_frames(self) -> None:
        """Keep merged frames when the importer packages the default physics variants."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
            directory = Path(temporary)
            source = directory / "frames.urdf"
            source.write_text(FRAMES_URDF.format(flag=""))
            reference = import_urdf(self, source, directory / "reference", merge=False)
            merged = import_urdf(self, source, directory / "merged", merge=True, transform=True)
            assert_frame_poses(self, merged, reference)
            assert_merged_physics(self, merged)

    async def test_dont_collapse_keeps_camera_body(self) -> None:
        """Keep a protected massive link and fixed physics joint while retaining adjacent sites."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
            directory = Path(temporary)
            source = directory / "frames.urdf"
            source.write_text(FRAMES_URDF.format(flag='dont_collapse="true"'))
            reference = import_urdf(self, source, directory / "reference", merge=False)
            merged = import_urdf(self, source, directory / "merged", merge=True)
            assert_frame_poses(self, merged, reference)
            prims = named_prims(merged)
            self.assertTrue(prims["camera_link"].HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertAlmostEqual(UsdPhysics.MassAPI(prims["camera_link"]).GetMassAttr().Get(), 0.1)
            self.assertAlmostEqual(UsdPhysics.MassAPI(prims["arm"]).GetMassAttr().Get(), 1.0)
            self.assertTrue(prims["camera_joint"].IsA(UsdPhysics.FixedJoint))
            self.assertTrue(prims["tool0"].HasAPI("IsaacSiteAPI"))
            self.assertFalse(prims["tool0"].HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertEqual(prims["tool0"].GetParent(), prims["camera_link"])


class TestURDFImportGimbalLock(omni.kit.test.AsyncTestCase):
    """Preserve poses when fixed-joint merging meets a pitch of negative pi/2."""

    async def test_import_merge_fixed_joints_preserves_negative_pitch_pose(self) -> None:
        """Accept the reported URDF and preserve the arm and collider poses when merging."""
        from urdf_usd_converter._impl.urdf_parser.parser import URDFParser

        manager = omni.kit.app.get_app().get_extension_manager()
        extension_path = manager.get_extension_path(manager.get_enabled_extension_id("isaacsim.asset.importer.urdf"))
        urdf_path = Path(extension_path, "data", "urdf", "tests", "gimbal_lock.urdf")
        parser = URDFParser(urdf_path)
        parser.parse()
        poses = []
        centers = []
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as directory:
            for merge in (False, True):
                with self.subTest(merge_fixed_joints=merge):
                    config = URDFImporterConfig(
                        urdf_path=str(urdf_path),
                        usd_path=os.path.join(directory, str(merge)),
                        merge_fixed_joints=merge,
                        run_asset_transformer=False,
                    )
                    stage = Usd.Stage.Open(URDFImporter(config).import_urdf())
                    arm = next(prim for prim in stage.Traverse() if prim.GetName() == "arm")
                    pose = UsdGeom.Xformable(arm).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                    np.testing.assert_allclose(pose.TransformDir(Gf.Vec3d(0, 0, 1)), [-1, 0, 0], atol=1e-7)
                    collider = next(prim for prim in Usd.PrimRange(arm) if prim.HasAPI(UsdPhysics.CollisionAPI))
                    purposes = [
                        UsdGeom.Tokens.default_,
                        UsdGeom.Tokens.guide,
                        UsdGeom.Tokens.proxy,
                        UsdGeom.Tokens.render,
                    ]
                    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes)
                    center = bounds.ComputeWorldBound(collider).ComputeAlignedRange().GetMidpoint()
                    np.testing.assert_allclose(center, [-0.2, 0, 0.1], atol=1e-7)
                    poses.append(np.array(pose))
                    centers.append(np.array(center))
        np.testing.assert_allclose(poses[0], poses[1], atol=1e-7)
        np.testing.assert_allclose(centers[0], centers[1], atol=1e-7)
