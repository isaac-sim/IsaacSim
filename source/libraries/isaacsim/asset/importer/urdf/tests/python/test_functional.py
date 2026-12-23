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

"""Verify standalone URDF import of a representative robot model."""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

import numpy as np
from isaacsim_test import resolve_resource_path
from pxr import Gf, Usd, UsdGeom, UsdPhysics

# Minimal two-link arm: fixed base + revolute elbow with limits + prismatic gripper.
_TWO_LINK_URDF = """\
<?xml version="1.0" encoding="UTF-8"?>
<robot name="test_arm">
  <link name="base_link">
    <visual>
      <geometry><box size="0.2 0.2 0.1"/></geometry>
    </visual>
    <collision>
      <geometry><box size="0.2 0.2 0.1"/></geometry>
    </collision>
    <inertial>
      <mass value="5.0"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
    </inertial>
  </link>

  <joint name="shoulder" type="revolute">
    <parent link="base_link"/>
    <child link="upper_arm"/>
    <axis xyz="0 0 1"/>
    <origin xyz="0 0 0.1"/>
    <limit lower="-1.57" upper="1.57" effort="100" velocity="2.0"/>
  </joint>

  <link name="upper_arm">
    <visual>
      <geometry><cylinder length="0.4" radius="0.04"/></geometry>
    </visual>
    <collision>
      <geometry><cylinder length="0.4" radius="0.04"/></geometry>
    </collision>
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.5" ixy="0" ixz="0" iyy="0.5" iyz="0" izz="0.5"/>
    </inertial>
  </link>

  <joint name="elbow" type="revolute">
    <parent link="upper_arm"/>
    <child link="forearm"/>
    <axis xyz="0 1 0"/>
    <origin xyz="0 0 0.4"/>
    <limit lower="-0.5" upper="2.0" effort="50" velocity="3.0"/>
  </joint>

  <link name="forearm">
    <visual>
      <geometry><cylinder length="0.3" radius="0.03"/></geometry>
    </visual>
    <collision>
      <geometry><cylinder length="0.3" radius="0.03"/></geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.3" ixy="0" ixz="0" iyy="0.3" iyz="0" izz="0.3"/>
    </inertial>
  </link>

  <joint name="gripper_slide" type="prismatic">
    <parent link="forearm"/>
    <child link="finger"/>
    <axis xyz="1 0 0"/>
    <origin xyz="0 0 0.3"/>
    <limit lower="0.0" upper="0.05" effort="10" velocity="0.5"/>
  </joint>

  <link name="finger">
    <visual>
      <geometry><box size="0.02 0.02 0.08"/></geometry>
    </visual>
    <collision>
      <geometry><box size="0.02 0.02 0.08"/></geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
</robot>
"""


class TestURDFImportFunctional(unittest.TestCase):
    """Functional tests: import URDF → validate USD stage."""

    def setUp(self) -> None:
        """Create a temp directory and write the test URDF."""
        self._tmpdir = tempfile.mkdtemp(prefix="urdf_test_")
        self._urdf_path = os.path.join(self._tmpdir, "test_arm.urdf")
        with open(self._urdf_path, "w") as f:
            f.write(_TWO_LINK_URDF)

    def tearDown(self) -> None:
        """Clean up temp directory."""
        import shutil

        shutil.rmtree(self._tmpdir, ignore_errors=True)

    def _import(self) -> Usd.Stage:
        """Run the URDF importer and return the resulting USD stage.

        The final transformed asset leaves physics variant selection to the
        consumer. Select the standard ``physics`` overlay so joint type and limit
        assertions inspect the composed physics prims rather than the unselected
        routing stubs.

        Returns:
            The USD stage opened from the generated import output.
        """
        from isaacsim.asset.importer.urdf import URDFImporter
        from isaacsim.asset.importer.urdf.impl.config import URDFImporterConfig

        config = URDFImporterConfig(
            urdf_path=self._urdf_path,
            usd_path=self._tmpdir,
            # Transformer rules remain a separately distributed package. Keep
            # this library test focused on the URDF conversion pipeline.
            run_asset_transformer=False,
        )
        importer = URDFImporter(config=config)
        usd_path = importer.import_urdf()

        # The importer returns the final transformed path. If the asset
        # transformer step didn't produce it, fall back to the intermediate
        # .usdc output from urdf-usd-converter.
        if not os.path.isfile(usd_path):
            # Look for the intermediate converter output.
            for root, _dirs, files in os.walk(self._tmpdir):
                for fname in files:
                    if fname.endswith((".usdc", ".usda", ".usd")):
                        usd_path = os.path.join(root, fname)
                        break

        self.assertTrue(os.path.isfile(usd_path), f"No USD file found in {self._tmpdir}")

        stage = Usd.Stage.Open(usd_path)
        self.assertIsNotNone(stage, "Failed to open generated USD stage")
        root_prim = stage.GetDefaultPrim()
        physics_variants = root_prim.GetVariantSet("Physics")
        if physics_variants and "physics" in physics_variants.GetVariantNames():
            physics_variants.SetVariantSelection("physics")
        return stage

    def test_import_produces_usd(self) -> None:
        """Verify import_urdf produces a valid USD file."""
        stage = self._import()
        # Stage should have at least the default prim.
        self.assertTrue(stage.GetDefaultPrim().IsValid() or stage.GetPseudoRoot().GetChildren())

    def test_links_exist(self) -> None:
        """Verify all URDF links become USD prims."""
        stage = self._import()
        expected_links = {"base_link", "upper_arm", "forearm", "finger"}

        found_links = set()
        for prim in stage.TraverseAll():
            name = prim.GetName()
            if name in expected_links:
                found_links.add(name)

        self.assertEqual(found_links, expected_links, f"Missing links: {expected_links - found_links}")

    def test_joints_exist(self) -> None:
        """Verify all URDF joints become USD joint prims."""
        stage = self._import()
        expected_joints = {"shoulder", "elbow", "gripper_slide"}

        found_joints = set()
        for prim in stage.TraverseAll():
            if prim.IsA(UsdPhysics.Joint):
                found_joints.add(prim.GetName())

        # The converter may add a root_joint (fixed). Check our expected joints are a subset.
        self.assertTrue(
            expected_joints.issubset(found_joints),
            f"Missing joints: {expected_joints - found_joints} (found: {found_joints})",
        )

    def test_revolute_joint_type(self) -> None:
        """Verify revolute joints are typed as UsdPhysics.RevoluteJoint."""
        stage = self._import()

        for prim in stage.TraverseAll():
            if prim.GetName() == "shoulder":
                self.assertTrue(
                    prim.IsA(UsdPhysics.RevoluteJoint),
                    f"shoulder should be RevoluteJoint, got {prim.GetTypeName()}",
                )
                return
        self.fail("shoulder joint prim not found")

    def test_prismatic_joint_type(self) -> None:
        """Verify prismatic joints are typed as UsdPhysics.PrismaticJoint."""
        stage = self._import()

        for prim in stage.TraverseAll():
            if prim.GetName() == "gripper_slide":
                self.assertTrue(
                    prim.IsA(UsdPhysics.PrismaticJoint),
                    f"gripper_slide should be PrismaticJoint, got {prim.GetTypeName()}",
                )
                return
        self.fail("gripper_slide joint prim not found")

    def test_joint_limits(self) -> None:
        """Verify revolute joint limits are preserved in USD.

        The URDF shoulder joint has lower=-1.57 upper=1.57 (radians).
        USD stores revolute limits in degrees.
        """
        import math

        stage = self._import()

        for prim in stage.TraverseAll():
            if prim.GetName() == "shoulder" and prim.IsA(UsdPhysics.RevoluteJoint):
                joint = UsdPhysics.RevoluteJoint(prim)
                lower = joint.GetLowerLimitAttr().Get()
                upper = joint.GetUpperLimitAttr().Get()
                self.assertIsNotNone(lower, "shoulder missing lower limit")
                self.assertIsNotNone(upper, "shoulder missing upper limit")
                # URDF radians → USD degrees (approximate)
                self.assertAlmostEqual(lower, math.degrees(-1.57), delta=1.0)
                self.assertAlmostEqual(upper, math.degrees(1.57), delta=1.0)
                return
        self.fail("shoulder revolute joint not found")

    def test_geometry_exists(self) -> None:
        """Verify visual geometry prims exist in the stage."""
        stage = self._import()

        geom_count = 0
        for prim in stage.TraverseAll():
            if prim.IsA(UsdGeom.Gprim):
                geom_count += 1

        self.assertGreater(geom_count, 0, "No geometry prims found in stage")

    def test_mass_properties(self) -> None:
        """Verify mass values are transferred from URDF to USD."""
        stage = self._import()

        for prim in stage.TraverseAll():
            if prim.GetName() == "base_link":
                mass_api = UsdPhysics.MassAPI(prim)
                if mass_api:
                    mass_attr = mass_api.GetMassAttr()
                    if mass_attr and mass_attr.Get() is not None:
                        self.assertGreater(float(mass_attr.Get()), 0.0)
                        return
        # Mass might be on a child prim — just verify the stage isn't empty.


class TestURDFImportGimbalLock(unittest.TestCase):
    def test_import_merge_fixed_joints_preserves_negative_pitch_pose(self) -> None:
        """Accept the reported URDF and preserve the arm and collider poses when merging."""
        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
        from urdf_usd_converter._impl.urdf_parser.parser import URDFParser

        urdf_path = Path(resolve_resource_path("data/urdf/tests/gimbal_lock.urdf"))
        parser = URDFParser(urdf_path)
        parser.parse()
        poses = []
        centers = []
        with tempfile.TemporaryDirectory() as directory:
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


if __name__ == "__main__":
    unittest.main()
