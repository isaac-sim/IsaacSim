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

"""Verify merged URDF frames in USD and through URDF export and reimport."""

from __future__ import annotations

import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from pxr import Usd, UsdGeom, UsdPhysics

_FRAMES_URDF = """<robot name="frames">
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


class TestMergedFramesImport(unittest.TestCase):
    """Preserve semantic frame names without retaining unnecessary physics bodies."""

    def _import(self, source: Path, output: Path, *, merge: bool, transform: bool = False) -> Usd.Stage:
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
        self.assertIsNotNone(stage)
        physics = stage.GetDefaultPrim().GetVariantSets().GetVariantSet("Physics")
        for variant in physics.GetVariantNames():
            if variant.lower() == "physx":
                physics.SetVariantSelection(variant)
                break
        return stage

    @staticmethod
    def _named_prims(stage: Usd.Stage) -> dict[str, Usd.Prim]:
        return {prim.GetName(): prim for prim in stage.Traverse()}

    def _assert_frame_poses(self, stage: Usd.Stage, reference: Usd.Stage) -> None:
        prims = self._named_prims(stage)
        original = self._named_prims(reference)
        for name in ("camera_link", "tool0"):
            with self.subTest(frame=name):
                self.assertIn(name, prims)
                actual = UsdGeom.Xformable(prims[name]).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                expected = UsdGeom.Xformable(original[name]).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                np.testing.assert_allclose(np.array(actual), np.array(expected), atol=1e-6)

    def _assert_merged_physics(self, stage: Usd.Stage) -> None:
        prims = self._named_prims(stage)
        for name in ("camera_link", "tool0"):
            prim = prims[name]
            self.assertTrue(prim.IsA(UsdGeom.Xform))
            self.assertTrue(prim.HasAPI("IsaacSiteAPI"))
            self.assertFalse(prim.HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertEqual(prim.GetParent(), prims["arm"])
            self.assertFalse(any(child.IsA(UsdGeom.Gprim) for child in Usd.PrimRange(prim)))
        bodies = [prim for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
        self.assertEqual({prim.GetName() for prim in bodies}, {"base_link", "arm"})
        self.assertAlmostEqual(UsdPhysics.MassAPI(prims["arm"]).GetMassAttr().Get(), 1.1, places=5)
        self.assertEqual(sum(prim.IsA(UsdPhysics.RevoluteJoint) for prim in stage.Traverse()), 1)
        self.assertFalse(
            any(
                prim.IsA(UsdPhysics.FixedJoint) and prim.GetName() in ("camera_joint", "tool0_joint")
                for prim in stage.Traverse()
            )
        )

    def test_merged_frames_survive_export_and_reimport(self) -> None:
        """Retain translated and rotated chain frames without duplicating geometry or mass."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
            directory = Path(temporary)
            source = directory / "frames.urdf"
            source.write_text(_FRAMES_URDF.format(flag=""))
            reference = self._import(source, directory / "reference", merge=False)
            merged = self._import(source, directory / "merged", merge=True)
            self._assert_frame_poses(merged, reference)
            self._assert_merged_physics(merged)
            self.assertEqual(
                sum(prim.IsA(UsdGeom.Gprim) for prim in merged.Traverse()),
                sum(prim.IsA(UsdGeom.Gprim) for prim in reference.Traverse()),
            )
            exported_path = directory / "exported.urdf"
            UsdToUrdfConverter(merged).convert(str(exported_path))
            exported = ET.parse(exported_path).getroot()
            for name in ("camera_link", "tool0"):
                link = exported.find(f"link[@name='{name}']")
                self.assertIsNotNone(link)
                self.assertEqual(len(link), 0)
                joint = next(joint for joint in exported.findall("joint") if joint.find("child").get("link") == name)
                self.assertEqual(joint.get("type"), "fixed")
                self.assertEqual(joint.find("parent").get("link"), "arm")
            reimported = self._import(exported_path, directory / "reimported", merge=True)
            self._assert_frame_poses(reimported, reference)
            self._assert_merged_physics(reimported)

    def test_default_profile_preserves_merged_frames(self) -> None:
        """Keep merged frames when the importer packages the default physics variants."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
            directory = Path(temporary)
            source = directory / "frames.urdf"
            source.write_text(_FRAMES_URDF.format(flag=""))
            reference = self._import(source, directory / "reference", merge=False)
            merged = self._import(source, directory / "merged", merge=True, transform=True)
            self._assert_frame_poses(merged, reference)
            self._assert_merged_physics(merged)

    def test_dont_collapse_keeps_camera_body(self) -> None:
        """Keep a protected massive link and fixed physics joint while retaining adjacent sites."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
            directory = Path(temporary)
            source = directory / "frames.urdf"
            source.write_text(_FRAMES_URDF.format(flag='dont_collapse="true"'))
            reference = self._import(source, directory / "reference", merge=False)
            merged = self._import(source, directory / "merged", merge=True)
            self._assert_frame_poses(merged, reference)
            prims = self._named_prims(merged)
            self.assertTrue(prims["camera_link"].HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertAlmostEqual(UsdPhysics.MassAPI(prims["camera_link"]).GetMassAttr().Get(), 0.1)
            self.assertAlmostEqual(UsdPhysics.MassAPI(prims["arm"]).GetMassAttr().Get(), 1.0)
            self.assertTrue(prims["camera_joint"].IsA(UsdPhysics.FixedJoint))
            self.assertTrue(prims["tool0"].HasAPI("IsaacSiteAPI"))
            self.assertFalse(prims["tool0"].HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertEqual(prims["tool0"].GetParent(), prims["camera_link"])
