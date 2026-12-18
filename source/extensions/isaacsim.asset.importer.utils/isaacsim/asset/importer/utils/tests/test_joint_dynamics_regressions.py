# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise joint dynamics using real converter output and composed PhysX overlays."""

import math
import tempfile
from pathlib import Path

import mujoco_usd_converter
import omni.kit.test
import urdf_usd_converter
from isaacsim.asset.importer.utils.impl import mjc_to_physx_conversion_utils as mjc_utils
from isaacsim.asset.importer.utils.impl import urdf_to_mjc_physx_conversion_utils as urdf_utils
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


class TestJointDynamicsRegressions(omni.kit.test.AsyncTestCase):
    async def test_d6_locks_only_unused_axes(self):
        """Keep unlimited source motion free and constrain the four unused D6 axes."""
        stage = Usd.Stage.CreateInMemory()
        for name, axis in (("yaw", "Z"), ("pitch", "Y")):
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"/Robot/{name}")
            joint.CreateBody0Rel().SetTargets([Sdf.Path("/Robot/parent")])
            joint.CreateBody1Rel().SetTargets([Sdf.Path("/Robot/child")])
            joint.CreateAxisAttr().Set(axis)
        self.assertEqual(mjc_utils.combine_overconstrained_joints_to_d6(stage), 1)
        host = stage.GetPrimAtPath("/Robot/yaw")
        for token in ("rotY", "rotZ"):
            limit = UsdPhysics.LimitAPI(host, token)
            self.assertEqual(limit.GetLowAttr().Get(), -math.inf)
            self.assertEqual(limit.GetHighAttr().Get(), math.inf)
        for token in ("rotX", "transX", "transY", "transZ"):
            limit = UsdPhysics.LimitAPI(host, token)
            self.assertGreater(limit.GetLowAttr().Get(), limit.GetHighAttr().Get())

    async def test_urdf_converter_passive_dynamics_survive_conversion(self) -> None:
        """Keep canonical passive dynamics without adding them to actuator drive gains."""
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "dynamics.urdf"
            source.write_text(
                """<robot name="dynamics">
                <link name="base"/><link name="arm"/><link name="slider"/>
                <joint name="hinge" type="revolute">
                    <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
                    <limit lower="-1" upper="1" effort="10" velocity="2"/>
                    <dynamics damping="1.5" friction="0.3"/>
                </joint>
                <joint name="slide" type="prismatic">
                    <parent link="arm"/><child link="slider"/><axis xyz="1 0 0"/>
                    <limit lower="-1" upper="1" effort="10" velocity="2"/>
                    <dynamics damping="2.5" friction="0.4"/>
                </joint>
            </robot>""",
                encoding="utf-8",
            )
            asset = urdf_usd_converter.Converter(layer_structure=False, scene=False).convert(
                str(source), str(Path(tmp) / "output")
            )
            stage = Usd.Stage.Open(asset.path)
            try:
                before = {
                    prim.GetPath(): (
                        prim.GetAttribute("newton:damping").Get(),
                        prim.GetAttribute("newton:friction").Get(),
                    )
                    for prim in stage.Traverse()
                    if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)
                }
                self.assertEqual(len(before), 2)
                urdf_utils.convert_joints_attributes(stage)
                urdf_utils.convert_joints_attributes(stage)
                for path, (damping, friction) in before.items():
                    joint = stage.GetPrimAtPath(path)
                    angular = joint.IsA(UsdPhysics.RevoluteJoint)
                    self.assertAlmostEqual(damping, math.radians(1.5) if angular else 2.5)
                    self.assertAlmostEqual(friction, 0.3 if angular else 0.4)
                    self.assertAlmostEqual(joint.GetAttribute("newton:damping").Get(), damping)
                    self.assertAlmostEqual(joint.GetAttribute("newton:friction").Get(), friction)
                    self.assertFalse(joint.GetAttribute("urdf:dynamics:damping").HasAuthoredValue())
                    drive = UsdPhysics.DriveAPI(joint, "angular" if angular else "linear")
                    self.assertFalse(drive.GetDampingAttr().HasAuthoredValue())
                    self.assertFalse(joint.GetAttribute("physxJoint:jointFriction").HasAuthoredValue())
            finally:
                # Release the mapped USDC file before temporary-directory cleanup on Windows.
                stage = None

    async def test_mjcf_converter_preserves_passive_dynamics_including_ball(self) -> None:
        """Retain Newton damping, friction effort and armature on all supported joint types."""
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "dynamics.xml"
            source.write_text(
                """<mujoco model="dynamics"><worldbody>
                <body name="hinge_body"><joint name="hinge" damping="1.5" frictionloss="0.3" armature="0.1"/>
                    <geom type="sphere" size="0.1"/></body>
                <body name="slide_body" pos="1 0 0"><joint name="slide" type="slide" damping="2.5" frictionloss="0.4" armature="0.2"/>
                    <geom type="sphere" size="0.1"/></body>
                <body name="ball_body" pos="2 0 0"><joint name="ball" type="ball" damping="3.5" frictionloss="0.5" armature="0.3"/>
                    <geom type="sphere" size="0.1"/></body>
            </worldbody></mujoco>""",
                encoding="utf-8",
            )
            asset = mujoco_usd_converter.Converter(layer_structure=False, scene=False).convert(
                str(source), str(Path(tmp) / "output")
            )
            stage = Usd.Stage.Open(asset.path)
            try:
                mjc_utils.convert_mjc_to_physx(stage)
                found = set()
                for joint in stage.Traverse():
                    if not (
                        joint.IsA(UsdPhysics.RevoluteJoint)
                        or joint.IsA(UsdPhysics.PrismaticJoint)
                        or joint.IsA(UsdPhysics.SphericalJoint)
                    ):
                        continue
                    found.add(joint.GetName())
                    index = {"hinge": 1, "slide": 2, "ball": 3}[joint.GetName()]
                    expected_damping = index + 0.5
                    if not joint.IsA(UsdPhysics.PrismaticJoint):
                        expected_damping = math.radians(expected_damping)
                    self.assertAlmostEqual(joint.GetAttribute("newton:damping").Get(), expected_damping)
                    self.assertAlmostEqual(joint.GetAttribute("newton:friction").Get(), 0.2 + index * 0.1)
                    self.assertAlmostEqual(joint.GetAttribute("newton:armature").Get(), index * 0.1)
                    self.assertFalse(joint.GetAttribute("physxJoint:jointFriction").HasAuthoredValue())
                self.assertEqual(found, {"hinge", "slide", "ball"})
            finally:
                # Release the mapped USDC file before temporary-directory cleanup on Windows.
                stage = None

    async def test_d6_resolves_rotated_signed_axes_and_locks_unused_axes(self):
        """Carry independent dynamics and signed drive coordinates into a PhysX-only overlay."""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, "/Robot")
        source_paths = []
        for index, angle in enumerate((0, 90, -90)):
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"/Robot/joint{index}")
            source_paths.append(joint.GetPath())
            joint.CreateBody0Rel().SetTargets([Sdf.Path("/Robot/parent")])
            joint.CreateBody1Rel().SetTargets([Sdf.Path("/Robot/child")])
            joint.CreateAxisAttr().Set("X")
            # The third source axis is -Z; all three source joints use the X token.
            rotation_axis = Gf.Vec3d(0, 0, 1) if index == 1 else Gf.Vec3d(0, -1, 0)
            rotation = Gf.Quatf(Gf.Rotation(rotation_axis, angle).GetQuat())
            joint.CreateLocalRot0Attr().Set(rotation)
            joint.CreateLocalRot1Attr().Set(rotation)
            joint.CreateLowerLimitAttr().Set(-10 - index)
            joint.CreateUpperLimitAttr().Set(20 + index)
            prim = joint.GetPrim()
            prim.ApplyAPI("NewtonJointAPI")
            for name, value in (("armature", 0.1), ("damping", 0.2), ("friction", 0.3)):
                prim.CreateAttribute(f"newton:{name}", Sdf.ValueTypeNames.Float).Set(value * (index + 1))
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateStiffnessAttr().Set(100 * (index + 1))
            drive.CreateDampingAttr().Set(5 * (index + 1))
            drive.CreateTargetPositionAttr().Set(2 + index)
            drive.CreateTargetVelocityAttr().Set(3 + index)

        base_layer = stage.GetRootLayer()
        original = base_layer.ExportToString()
        overlay = Sdf.Layer.CreateAnonymous()
        overlay.subLayerPaths.append(base_layer.identifier)
        stage = Usd.Stage.Open(overlay)
        self.assertEqual(mjc_utils.combine_overconstrained_joints_to_d6(stage), 1)
        self.assertEqual(mjc_utils.combine_overconstrained_joints_to_d6(stage), 0)
        self.assertEqual(base_layer.ExportToString(), original)
        host = stage.GetPrimAtPath(source_paths[0])
        for index, token in enumerate(("rotX", "rotY", "rotZ")):
            sign = -1 if index == 2 else 1
            self.assertEqual(host.GetRelationship(f"isaacsim:sourceJoint:{token}").GetTargets(), [source_paths[index]])
            limit = UsdPhysics.LimitAPI(host, token)
            self.assertAlmostEqual(limit.GetLowAttr().Get(), -20 - index if sign < 0 else -10 - index)
            self.assertAlmostEqual(limit.GetHighAttr().Get(), 10 + index if sign < 0 else 20 + index)
            drive = UsdPhysics.DriveAPI(host, token)
            self.assertAlmostEqual(drive.GetStiffnessAttr().Get(), 100 * (index + 1))
            self.assertAlmostEqual(drive.GetDampingAttr().Get(), 5 * (index + 1))
            self.assertAlmostEqual(drive.GetTargetPositionAttr().Get(), sign * (2 + index))
            self.assertAlmostEqual(drive.GetTargetVelocityAttr().Get(), sign * (3 + index))
            for attr, expected in (
                ("armature", 0.1),
                ("viscousFrictionCoefficient", 0.2),
                ("staticFrictionEffort", 0.3),
                ("dynamicFrictionEffort", 0.3),
            ):
                self.assertAlmostEqual(
                    host.GetAttribute(f"physxJointAxis:{token}:{attr}").Get(), expected * (index + 1)
                )
        for token in ("transX", "transY", "transZ"):
            limit = UsdPhysics.LimitAPI(host, token)
            self.assertGreater(limit.GetLowAttr().Get(), limit.GetHighAttr().Get())
