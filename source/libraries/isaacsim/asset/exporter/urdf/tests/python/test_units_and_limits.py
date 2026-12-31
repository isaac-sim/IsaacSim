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

"""Physical unit equivalence and incomplete-limit export regressions."""

import itertools
import json
import math
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
from isaacsim.asset.exporter.urdf.converter.geometry_reader import GeometryData
from isaacsim.asset.exporter.urdf.converter.joint_reader import (
    JointData,
    _collect_source_drive_breadcrumb,
    _expand_multi_dof_joint,
    _read_limits,
)
from isaacsim.asset.exporter.urdf.converter.link_reader import LinkData, VisualData
from isaacsim.asset.exporter.urdf.converter.urdf_writer import write_urdf
from isaacsim.asset.exporter.urdf.converter.usd_to_urdf import _convert_stage_units
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


class TestUnitsAndLimits(unittest.TestCase):
    """Exercise unitsandlimits regressions."""

    def test_equivalent_stage_units(self) -> None:
        """Verify equivalent stage units."""
        for unit in (1.0, 0.01, 0.001):
            with self.subTest(unit=unit), tempfile.TemporaryDirectory() as directory:
                stage = Usd.Stage.CreateNew(str(Path(directory) / "robot.usda"))
                UsdGeom.SetStageMetersPerUnit(stage, unit)
                UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
                robot = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
                stage.SetDefaultPrim(robot)
                UsdPhysics.ArticulationRootAPI.Apply(robot)
                for name in ("base", "child"):
                    link = UsdGeom.Xform.Define(stage, f"/Robot/{name}").GetPrim()
                    UsdPhysics.RigidBodyAPI.Apply(link)
                    mass = UsdPhysics.MassAPI.Apply(link)
                    mass.CreateMassAttr(2)
                    mass.CreateCenterOfMassAttr(Gf.Vec3f(0.1 / unit, 0, 0))
                    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.02 / unit**2))
                    cube = UsdGeom.Cube.Define(stage, f"/Robot/{name}/visual")
                    cube.CreateSizeAttr(0.2 / unit)
                UsdGeom.Xformable(stage.GetPrimAtPath("/Robot/child")).AddTranslateOp().Set(Gf.Vec3d(1 / unit, 0, 0))
                fixed = UsdPhysics.FixedJoint.Define(stage, "/Robot/fixed")
                fixed.CreateBody1Rel().SetTargets(["/Robot/base"])
                joint = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/hinge")
                joint.CreateBody0Rel().SetTargets(["/Robot/base"])
                joint.CreateBody1Rel().SetTargets(["/Robot/child"])
                joint.CreateLocalPos0Attr(Gf.Vec3f(1 / unit, 0, 0))
                joint.CreateLowerLimitAttr(-90)
                joint.CreateUpperLimitAttr(90)
                joint.GetPrim().CreateAttribute("newton:velocityLimit", Sdf.ValueTypeNames.Float).Set(180)
                joint.GetPrim().CreateAttribute("newton:damping", Sdf.ValueTypeNames.Float).Set(0.1 / unit**2)
                joint.GetPrim().CreateAttribute("newton:friction", Sdf.ValueTypeNames.Float).Set(0.5 / unit**2)
                UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular").CreateMaxForceAttr(5 / unit**2)
                stage.GetRootLayer().Save()
                # Exercise stage reopening and the public conversion entry point.
                output = str(Path(directory) / "robot.urdf")
                UsdToUrdfConverter(str(Path(directory) / "robot.usda")).convert(output)
                if shutil.which("check_urdf"):
                    parsed = subprocess.run(["check_urdf", output], capture_output=True, text=True)
                    self.assertEqual(parsed.returncode, 0, parsed.stdout + parsed.stderr)
                xml = ET.parse(output)
                origin = xml.find("./joint[@name='hinge']/origin")
                self.assertAlmostEqual(float(origin.get("xyz").split()[0]), 1.0)
                limit = xml.find("./joint[@name='hinge']/limit")
                self.assertAlmostEqual(float(limit.get("lower")), -math.pi / 2, places=5)
                self.assertAlmostEqual(float(limit.get("effort")), 5)
                self.assertAlmostEqual(float(limit.get("velocity")), math.pi, places=5)
                dynamics = xml.find("./joint[@name='hinge']/dynamics")
                self.assertAlmostEqual(float(dynamics.get("damping")), math.degrees(0.1), places=5)
                self.assertAlmostEqual(float(dynamics.get("friction")), 0.5, places=5)
                inertial = xml.find("./link[@name='child']/inertial")
                self.assertAlmostEqual(float(inertial.find("origin").get("xyz").split()[0]), 0.1)
                self.assertAlmostEqual(float(inertial.find("inertia").get("ixx")), 0.02)
                for box in xml.findall(".//box"):
                    self.assertAlmostEqual(float(box.get("size").split()[0]), 0.2)

    def test_prismatic_native_and_breadcrumb_units(self) -> None:
        """Verify prismatic native and breadcrumb units."""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        joint = UsdPhysics.PrismaticJoint.Define(stage, "/slider")
        joint.CreateLowerLimitAttr(-100)
        joint.CreateUpperLimitAttr(100)
        prim = joint.GetPrim()
        prim.CreateAttribute("urdf:limit:effort", Sdf.ValueTypeNames.Double).Set(7)
        prim.CreateAttribute("urdf:limit:velocity", Sdf.ValueTypeNames.Double).Set(2)
        data = JointData(joint_type="prismatic")
        _read_limits(prim, data)
        self.assertEqual(
            (
                data.limit_lower,
                data.limit_upper,
                data.limit_effort,
                data.limit_velocity,
            ),
            (-1, 1, 7, 2),
        )
        prim.CreateAttribute("newton:velocityLimit", Sdf.ValueTypeNames.Double).Set(300)
        _read_limits(prim, data)
        self.assertEqual(data.limit_velocity, 3)

    def test_authored_urdf_1_2_extended_limits(self) -> None:
        """Preserve explicitly authored acceleration, deceleration, and jerk limits."""
        stage = Usd.Stage.CreateInMemory()
        prim = UsdPhysics.RevoluteJoint.Define(stage, "/hinge").GetPrim()
        expected = {"acceleration": 2.0, "deceleration": 3.0, "jerk": 4.0}
        for name, value in expected.items():
            prim.CreateAttribute(f"urdf:limit:{name}", Sdf.ValueTypeNames.Double).Set(value)
        prim.CreateAttribute("urdf:limit:effort", Sdf.ValueTypeNames.Double).Set(5.0)
        prim.CreateAttribute("urdf:limit:velocity", Sdf.ValueTypeNames.Double).Set(6.0)

        joint = JointData(
            name="hinge",
            joint_type="continuous",
            parent_link="a",
            child_link="b",
        )
        _read_limits(prim, joint)
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            write_urdf("robot", [LinkData(name="a"), LinkData(name="b")], [joint], [], output)
            limit = ET.parse(output).find("./joint/limit")

        self.assertIsNotNone(limit)
        for name, value in expected.items():
            self.assertEqual(getattr(joint, f"limit_{name}"), value)
            self.assertEqual(float(limit.get(name)), value)

    def test_urdf_1_0_defaults_required_limits_and_omits_extended_limits(self) -> None:
        """Adapt optional URDF 1.2 limits for a URDF 1.0 consumer."""
        joint = JointData(
            name="hinge",
            joint_type="revolute",
            parent_link="a",
            child_link="b",
            limit_lower=-1.0,
            limit_upper=1.0,
            limit_acceleration=2.0,
            limit_deceleration=3.0,
            limit_jerk=4.0,
        )
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            with patch("isaacsim.asset.exporter.urdf.converter.urdf_writer._logger", autospec=True) as captured:
                write_urdf(
                    "robot",
                    [LinkData(name="a"), LinkData(name="b")],
                    [joint],
                    [],
                    output,
                    urdf_version="1.0",
                )
                captured.warning.assert_called()
            root = ET.parse(output).getroot()
            limit = root.find("./joint/limit")

        self.assertEqual(root.get("version"), "1.0")
        self.assertEqual(limit.get("effort"), "100000")
        self.assertEqual(limit.get("velocity"), "100000")
        for name in ("acceleration", "deceleration", "jerk"):
            self.assertIsNone(limit.get(name))
        self.assertTrue(any("compatibility defaults" in call.args[0] for call in captured.warning.call_args_list))
        self.assertTrue(any("unsupported by URDF 1.0" in call.args[0] for call in captured.warning.call_args_list))

    def test_urdf_1_0_approximates_capsule_as_bounding_cylinder(self) -> None:
        """Approximate a capsule with a cylinder preserving its radius and total length."""
        capsule = GeometryData(geom_type="capsule", capsule_radius=0.2, capsule_length=1.0)
        link = LinkData(name="base", visuals=[VisualData(name="capsule", geometry=capsule)])
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            with patch("isaacsim.asset.exporter.urdf.converter.urdf_writer._logger", autospec=True) as captured:
                write_urdf("robot", [link], [], [], output, urdf_version="1.0")
                captured.warning.assert_called()
            root = ET.parse(output).getroot()
            geometry = root.find("./link/visual/geometry")

        self.assertIsNone(geometry.find("capsule"))
        cylinder = geometry.find("cylinder")
        self.assertIsNotNone(cylinder)
        self.assertEqual(cylinder.get("radius"), "0.2")
        self.assertEqual(cylinder.get("length"), "1.4")
        self.assertTrue(any("Approximating capsule" in call.args[0] for call in captured.warning.call_args_list))

    def test_capsule_stage_units_are_converted_before_urdf_1_0_approximation(self) -> None:
        """Convert capsule dimensions to meters before creating the compatibility cylinder."""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        capsule = GeometryData(geom_type="capsule", capsule_radius=0.2, capsule_length=1.0)
        link = LinkData(name="base", visuals=[VisualData(name="capsule", geometry=capsule)])

        _convert_stage_units(stage, [link], [], [])

        self.assertAlmostEqual(capsule.capsule_radius, 0.002)
        self.assertAlmostEqual(capsule.capsule_length, 0.01)
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            write_urdf("robot", [link], [], [], output, urdf_version="1.0")
            cylinder = ET.parse(output).find("./link/visual/geometry/cylinder")
        self.assertAlmostEqual(float(cylinder.get("radius")), 0.002)
        self.assertAlmostEqual(float(cylinder.get("length")), 0.014)

    def test_urdf_1_0_replaces_nonfinite_effort_and_velocity(self) -> None:
        """Replace nonfinite legacy limits with finite compatibility defaults."""
        joint = JointData(
            name="hinge",
            joint_type="continuous",
            parent_link="a",
            child_link="b",
            limit_effort=math.nan,
            limit_velocity=math.inf,
        )
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            write_urdf(
                "robot",
                [LinkData(name="a"), LinkData(name="b")],
                [joint],
                [],
                output,
                urdf_version="1.0",
            )
            limit = ET.parse(output).find("./joint/limit")
        self.assertEqual(limit.get("effort"), "100000")
        self.assertEqual(limit.get("velocity"), "100000")

    def test_urdf_1_0_postprocess_cannot_remove_required_limits(self) -> None:
        """Reject postprocessing that removes limits required by a URDF 1.0 consumer."""
        joint = JointData(
            name="hinge",
            joint_type="continuous",
            parent_link="a",
            child_link="b",
        )

        def remove_effort(root: ET.Element) -> None:
            root.find("./joint/limit").attrib.pop("effort")

        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            with self.assertRaisesRegex(ValueError, "hinge: effort"):
                write_urdf(
                    "robot",
                    [LinkData(name="a"), LinkData(name="b")],
                    [joint],
                    [],
                    output,
                    postprocess=remove_effort,
                    urdf_version="1.0",
                )

    def test_unsupported_urdf_version_is_rejected(self) -> None:
        """Reject versions outside the explicitly supported exporter contract."""
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            with self.assertRaisesRegex(ValueError, "Unsupported URDF version '1.1'"):
                write_urdf("robot", [], [], [], output, urdf_version="1.1")

    def test_missing_optional_limits_use_urdf_1_2_defaults(self) -> None:
        """Verify omitted effort and velocity limits use URDF 1.2 infinity defaults."""
        for joint_type in ("revolute", "prismatic", "continuous"):
            for missing in ("effort", "velocity"):
                for unavailable in (None, math.inf):
                    with (
                        self.subTest(joint_type=joint_type, missing=missing, unavailable=unavailable),
                        tempfile.TemporaryDirectory() as directory,
                    ):
                        output = Path(directory) / "robot.urdf"
                        joint = JointData(
                            name="hinge",
                            joint_type=joint_type,
                            parent_link="a",
                            child_link="b",
                            limit_lower=-1,
                            limit_upper=1,
                            limit_effort=3,
                            limit_velocity=4,
                        )
                        setattr(joint, f"limit_{missing}", unavailable)
                        with patch("isaacsim.asset.exporter.urdf.converter.urdf_writer._logger", autospec=True) as logs:
                            write_urdf(
                                "robot",
                                [LinkData(name="a"), LinkData(name="b")],
                                [joint],
                                [],
                                str(output),
                            )
                            logs.warning.assert_called()
                        root = ET.parse(output).getroot()
                        self.assertEqual(root.get("version"), "1.2")
                        self.assertIsNone(root.find("joint/limit").get(missing))
                        self.assertTrue(
                            any(f"hinge: {missing}" in call.args[0] for call in logs.warning.call_args_list)
                        )

    def test_negative_optional_limit_is_rejected(self) -> None:
        """Verify provided URDF 1.2 optional limits are non-negative."""
        for name in ("effort", "velocity", "acceleration", "deceleration", "jerk"):
            with self.subTest(name=name), tempfile.TemporaryDirectory() as directory:
                output = str(Path(directory) / "robot.urdf")
                joint = JointData(
                    name="hinge",
                    joint_type="continuous",
                    parent_link="a",
                    child_link="b",
                )
                setattr(joint, f"limit_{name}", -1)
                with self.assertRaisesRegex(ValueError, f"hinge: {name}"):
                    write_urdf(
                        "robot",
                        [LinkData(name="a"), LinkData(name="b")],
                        [joint],
                        [],
                        output,
                    )

    def test_non_finite_extended_limit_is_rejected(self) -> None:
        """Verify explicitly authored URDF 1.2 extended limits are finite."""
        for name in ("acceleration", "deceleration", "jerk"):
            with self.subTest(name=name), tempfile.TemporaryDirectory() as directory:
                output = str(Path(directory) / "robot.urdf")
                joint = JointData(
                    name="hinge",
                    joint_type="continuous",
                    parent_link="a",
                    child_link="b",
                )
                setattr(joint, f"limit_{name}", math.inf)
                with self.assertRaisesRegex(ValueError, f"hinge: {name}"):
                    write_urdf(
                        "robot",
                        [LinkData(name="a"), LinkData(name="b")],
                        [joint],
                        [],
                        output,
                    )

    def test_non_finite_effort_and_velocity_are_omitted(self) -> None:
        """Warn and omit NaN or negative-infinity effort and velocity."""
        for name in ("effort", "velocity"):
            for value in (math.nan, -math.inf):
                with self.subTest(name=name, value=value), tempfile.TemporaryDirectory() as directory:
                    output = Path(directory) / "robot.urdf"
                    joint = JointData(
                        name="hinge",
                        joint_type="continuous",
                        parent_link="a",
                        child_link="b",
                        limit_effort=3,
                        limit_velocity=4,
                    )
                    setattr(joint, f"limit_{name}", value)
                    with patch("isaacsim.asset.exporter.urdf.converter.urdf_writer._logger", autospec=True) as logs:
                        write_urdf(
                            "robot",
                            [LinkData(name="a"), LinkData(name="b")],
                            [joint],
                            [],
                            str(output),
                        )
                        logs.warning.assert_called()
                    limit = ET.parse(output).find("./joint/limit")
                    self.assertIsNotNone(limit)
                    self.assertIsNone(limit.get(name))
                    self.assertTrue(any(f"hinge: {name}" in call.args[0] for call in logs.warning.call_args_list))

    def test_fixed_joint_requires_no_limits(self) -> None:
        """Verify fixed joint requires no limits."""
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            write_urdf(
                "robot",
                [LinkData(name="a"), LinkData(name="b")],
                [JointData(name="fixed", parent_link="a", child_link="b")],
                [],
                output,
            )
            root = ET.parse(output).getroot()
            self.assertEqual(root.get("version"), "1.2")
            self.assertIsNone(root.find(".//limit"))

    def test_origins_use_rpy_for_compatibility(self) -> None:
        """Verify standard origins use broadly compatible RPY rotations."""
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            joint = JointData(
                name="fixed",
                parent_link="a",
                child_link="b",
                origin_rpy=(0.0, math.pi / 2.0, 0.0),
            )
            write_urdf(
                "robot",
                [LinkData(name="a"), LinkData(name="b")],
                [joint],
                [],
                output,
            )
            origin = ET.parse(output).find("./joint/origin")

        self.assertIsNotNone(origin)
        self.assertIsNone(origin.get("quat_xyzw"))
        rotation = [float(value) for value in origin.get("rpy").split()]
        for actual, expected in zip(rotation, (0.0, math.pi / 2.0, 0.0), strict=True):
            self.assertAlmostEqual(actual, expected, places=6)

    def test_continuous_without_limits(self) -> None:
        """URDF permits an omitted limit element for continuous joints."""
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            write_urdf(
                "robot",
                [LinkData(name="a"), LinkData(name="b")],
                [JointData(name="hinge", joint_type="continuous", parent_link="a", child_link="b")],
                [],
                output,
            )
            self.assertIsNone(ET.parse(output).find(".//limit"))
            if shutil.which("check_urdf"):
                parsed = subprocess.run(["check_urdf", output], capture_output=True, text=True)
                self.assertEqual(parsed.returncode, 0, parsed.stdout + parsed.stderr)

    def test_expanded_axis_effort_units(self) -> None:
        """Expanded angular and linear axes retain their authored effort and dynamics in SI units."""
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        UsdPhysics.SetStageKilogramsPerUnit(stage, 2.0)
        prim = UsdPhysics.Joint.Define(stage, "/joint").GetPrim()
        for token in ("rotX", "transZ"):
            limit = UsdPhysics.LimitAPI.Apply(prim, token)
            limit.CreateLowAttr(-10)
            limit.CreateHighAttr(10)
            UsdPhysics.DriveAPI.Apply(prim, token).CreateMaxForceAttr(100)
        prim.CreateAttribute("newton:velocityLimit", Sdf.ValueTypeNames.Float).Set(180)
        prim.CreateAttribute("newton:damping", Sdf.ValueTypeNames.Float).Set(5)
        prim.CreateAttribute("newton:friction", Sdf.ValueTypeNames.Float).Set(100)
        joints, _ = _expand_multi_dof_joint(
            prim, JointData(name="joint", joint_type="d6", parent_link="a", child_link="b")
        )
        axes = {joint.name: joint for joint in joints}
        self.assertAlmostEqual(axes["joint_rotX"].limit_effort, 0.02)
        self.assertAlmostEqual(axes["joint_transZ"].limit_effort, 2.0)
        self.assertAlmostEqual(axes["joint_rotX"].limit_velocity, math.pi)
        self.assertAlmostEqual(axes["joint_transZ"].limit_velocity, 1.8)
        self.assertAlmostEqual(axes["joint_rotX"].dynamics_damping, math.degrees(0.001))
        self.assertAlmostEqual(axes["joint_transZ"].dynamics_damping, 10)
        self.assertAlmostEqual(axes["joint_rotX"].dynamics_friction, 0.02)
        self.assertAlmostEqual(axes["joint_transZ"].dynamics_friction, 2)

    def test_unauthored_units_use_usd_centimeter_default(self) -> None:
        """Unauthored stage units remain centimeters rather than being guessed as meters."""
        stage = Usd.Stage.CreateInMemory()
        self.assertFalse(UsdGeom.StageHasAuthoredMetersPerUnit(stage))
        prim = UsdPhysics.PrismaticJoint.Define(stage, "/joint").GetPrim()
        joint = UsdPhysics.PrismaticJoint(prim)
        joint.CreateLowerLimitAttr(-100)
        joint.CreateUpperLimitAttr(100)
        data = JointData(joint_type="prismatic")
        _read_limits(prim, data)
        self.assertEqual((data.limit_lower, data.limit_upper), (-1.0, 1.0))

    def test_drive_breadcrumbs_use_si_stage_units(self) -> None:
        """Keep serialized drive metadata consistent with the exported SI limit."""
        for angular, acceleration in itertools.product((False, True), repeat=2):
            with self.subTest(angular=angular, acceleration=acceleration), tempfile.TemporaryDirectory() as directory:
                source = Usd.Stage.CreateInMemory()
                UsdGeom.SetStageMetersPerUnit(source, 0.01)
                UsdPhysics.SetStageKilogramsPerUnit(source, 2.0)
                schema = UsdPhysics.RevoluteJoint if angular else UsdPhysics.PrismaticJoint
                prim = schema.Define(source, "/joint").GetPrim()
                instance = "angular" if angular else "linear"
                drive = UsdPhysics.DriveAPI.Apply(prim, instance)
                drive.CreateTypeAttr("acceleration" if acceleration else "force")
                drive.CreateMaxForceAttr(100)
                drive.CreateStiffnessAttr(50)
                drive.CreateDampingAttr(10)
                drive.CreateTargetPositionAttr(30)
                prim.CreateAttribute("physxJoint:armature", Sdf.ValueTypeNames.Float).Set(20)
                joint = JointData(name="joint", joint_type="revolute" if angular else "prismatic")
                _read_limits(prim, joint)
                joint.limit_lower, joint.limit_upper, joint.limit_velocity = -1, 1, 2
                joint.source_drive = _collect_source_drive_breadcrumb(prim, None)
                output = str(Path(directory) / "robot.urdf")
                write_urdf("robot", [], [joint], [], output)
                metadata = _read_breadcrumb(output, "isaac:source_drive")
                restored = metadata["drive"]
                effort = float(ET.parse(output).find("./joint/limit").get("effort"))
                self.assertAlmostEqual(restored["max_force"], effort)
                inertia_scale = 0.0002 if angular else 2.0
                gain_scale = 1.0 if acceleration else inertia_scale
                self.assertAlmostEqual(restored["stiffness"], 50 * gain_scale)
                self.assertAlmostEqual(restored["damping"], 10 * gain_scale)
                self.assertAlmostEqual(restored["target_position"], 30 if angular else 0.3)
                self.assertAlmostEqual(metadata["armature"], 20 * inertia_scale)

    def test_multi_dof_breadcrumbs_use_si_stage_units(self) -> None:
        """Serialize metric D6 poses, translational bounds, and per-axis drives."""
        source = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(source, 0.01)
        UsdPhysics.SetStageKilogramsPerUnit(source, 2.0)
        source_joint = UsdPhysics.Joint.Define(source, "/joint")
        source_joint.CreateLocalPos0Attr(Gf.Vec3f(100, 0, 0))
        source_joint.CreateLocalPos1Attr(Gf.Vec3f(0, 50, 0))
        prim = source_joint.GetPrim()
        for token in ("rotX", "transZ"):
            limit = UsdPhysics.LimitAPI.Apply(prim, token)
            limit.CreateLowAttr(-100)
            limit.CreateHighAttr(100)
            drive = UsdPhysics.DriveAPI.Apply(prim, token)
            drive.CreateMaxForceAttr(100)
            drive.CreateStiffnessAttr(50)
        prim.CreateAttribute("urdf:limit:velocity", Sdf.ValueTypeNames.Float).Set(2)
        joints, ghosts = _expand_multi_dof_joint(
            prim, JointData(name="joint", joint_type="d6", parent_link="a", child_link="b")
        )
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "robot.urdf")
            write_urdf("robot", ghosts, joints, [], output)
            metadata = _read_breadcrumb(output, "isaac:source_joint")
        self.assertEqual(metadata["local_pos0"], [1, 0, 0])
        self.assertEqual(metadata["local_pos1"], [0, 0.5, 0])
        for token, bound, effort, stiffness in (("rotX", 100, 0.02, 0.01), ("transZ", 1, 2, 100)):
            limit = metadata["per_axis_limits"][token]
            self.assertEqual(limit["low"], -bound)
            self.assertEqual(limit["high"], bound)
            drive = metadata["per_axis_drives"][token]
            self.assertAlmostEqual(drive["max_force"], effort)
            self.assertAlmostEqual(drive["stiffness"], stiffness)


def _read_breadcrumb(output: str, prefix: str) -> dict:
    """Parse a serialized source metadata comment.

    Args:
        output: Exported URDF path.
        prefix: Metadata comment prefix to match.

    Returns:
        Deserialized metadata from the matching comment.
    """
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.parse(output, parser=parser).getroot()
    for element in root.iter():
        if element.tag is ET.Comment and element.text.strip().startswith(prefix):
            return json.loads(element.text.strip()[len(prefix) :])
    raise AssertionError(f"Missing {prefix} metadata in {output}")


if __name__ == "__main__":
    unittest.main()
