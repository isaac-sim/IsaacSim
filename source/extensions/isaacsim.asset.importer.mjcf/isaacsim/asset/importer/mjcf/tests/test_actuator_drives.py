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

"""Exercise actuator conversion through the 6.3 Kit importer and transformer pipelines."""

from __future__ import annotations

import gc
import math
import os
import shutil
import tempfile
from collections.abc import Iterator
from contextlib import contextmanager

import omni.kit.test
from pxr import Usd, UsdPhysics


class TestMJCFImportActuatorDrives(omni.kit.test.AsyncTestCase):
    """Compare imported drive behavior with MuJoCo for the actuator regression cases."""

    async def setUp(self) -> None:
        """Keep generated assets until each test releases its USD stages."""
        self._tmpdir = tempfile.mkdtemp(prefix="mjcf_actuator_test_")

    async def tearDown(self) -> None:
        """Release USD resources before removing generated assets on Windows."""
        gc.collect()
        shutil.rmtree(self._tmpdir)

    @contextmanager
    def _case_directory(self) -> Iterator[str]:
        """Defer per-case cleanup until stage and prim references leave test scope."""
        yield tempfile.mkdtemp(dir=self._tmpdir)

    async def test_import_actuator_drives_match_mujoco(self) -> None:
        """Preserve gains and force limits without asset transformation."""
        self._check_import_actuator_drives_match_mujoco(run_asset_transformer=False)

    async def test_default_import_actuator_drives_match_mujoco(self) -> None:
        """Preserve gains and force limits through the default PhysX variant pipeline."""
        self._check_import_actuator_drives_match_mujoco(run_asset_transformer=True)

    async def test_unlimited_effort_survives_urdf_10_round_trip(self) -> None:
        """Keep MJCF unlimited effort unauthored through URDF compatibility export and import."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig
        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
        from isaacsim.asset.importer.urdf.impl.drive_reconstruction import parse_source_drive_breadcrumbs

        xml = (
            '<mujoco model="unlimited"><worldbody><body name="base">'
            '<geom type="sphere" size="0.05" mass="1"/><body name="link"><joint name="joint"/>'
            '<geom type="sphere" size="0.05" mass="1"/></body></body></worldbody>'
            '<actuator><position joint="joint" kp="100"/></actuator></mujoco>'
        )
        for transform in (False, True):
            with self.subTest(run_asset_transformer=transform), self._case_directory() as directory:
                path = os.path.join(directory, "unlimited.xml")
                with open(path, "w") as stream:
                    stream.write(xml)
                config = MJCFImporterConfig(mjcf_path=path, usd_path=directory, run_asset_transformer=transform)
                stage = Usd.Stage.Open(MJCFImporter(config).import_mjcf())
                if transform:
                    stage.GetDefaultPrim().GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
                joint = next(prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint))
                self.assertFalse(UsdPhysics.DriveAPI(joint, "angular").GetMaxForceAttr().HasAuthoredValueOpinion())
                urdf_path = os.path.join(directory, "unlimited.urdf")
                UsdToUrdfConverter(stage, urdf_version="1.0").convert(urdf_path)
                records = parse_source_drive_breadcrumbs(urdf_path)
                self.assertEqual(len(records), 1)
                record = records[0]
                self.assertTrue(record.unauthored_effort)
                imported = Usd.Stage.Open(
                    URDFImporter(
                        URDFImporterConfig(urdf_path=urdf_path, usd_path=directory, run_asset_transformer=False)
                    ).import_urdf()
                )
                joint = next(prim for prim in imported.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint))
                effort = UsdPhysics.DriveAPI(joint, "angular").GetMaxForceAttr()
                self.assertFalse(effort.HasAuthoredValueOpinion())
                self.assertEqual(effort.Get(), math.inf)

    async def test_unrepresentable_single_and_paired_actuators_leave_gains_unauthored(self) -> None:
        """Apply the same control-limit and dynamics policy to imported single servos and pairs."""
        from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig

        for position in (
            '<position joint="joint" kp="100" ctrlrange="-1 1"/>',
            '<position joint="joint" kp="100" timeconst="0.1"/>',
            '<intvelocity joint="joint" kp="100" actrange="-1 1"/>',
        ):
            for paired in (False, True):
                with self.subTest(position=position, paired=paired), self._case_directory() as directory:
                    xml = (
                        '<mujoco model="unsupported"><worldbody><body name="link"><joint name="joint"/>'
                        '<geom type="sphere" size="0.05" mass="1"/></body></worldbody><actuator>'
                        + position
                        + ('<velocity joint="joint" kv="5"/>' if paired else "")
                        + "</actuator></mujoco>"
                    )
                    path = os.path.join(directory, "unsupported.xml")
                    with open(path, "w") as stream:
                        stream.write(xml)
                    config = MJCFImporterConfig(mjcf_path=path, usd_path=directory, run_asset_transformer=False)
                    stage = Usd.Stage.Open(MJCFImporter(config).import_mjcf())
                    joint = next(prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint))
                    drive = UsdPhysics.DriveAPI(joint, "angular")
                    self.assertFalse(drive.GetStiffnessAttr().HasAuthoredValueOpinion())
                    self.assertFalse(drive.GetDampingAttr().HasAuthoredValueOpinion())

    async def test_shared_joint_servos_match_mujoco_in_both_orders(self) -> None:
        """Preserve independent position and velocity targets and the summed joint force cap."""
        import mujoco
        from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig

        elements = {
            "position": '<position name="position" joint="joint" kp="100"/>',
            "velocity": '<velocity name="velocity" joint="joint" kv="5"/>',
        }
        for order in (("position", "velocity"), ("velocity", "position")):
            for transform in (False, True):
                with self.subTest(order=order, run_asset_transformer=transform):
                    xml = (
                        '<mujoco model="shared_servos"><worldbody><body name="link">'
                        '<joint name="joint" actuatorfrcrange="-50 50"/>'
                        '<geom type="sphere" size="0.05" mass="1"/></body></worldbody><actuator>'
                        + "".join(elements[name] for name in order)
                        + "</actuator></mujoco>"
                    )
                    model = mujoco.MjModel.from_xml_string(xml)
                    data = mujoco.MjData(model)
                    with self._case_directory() as directory:
                        path = os.path.join(directory, "shared.xml")
                        with open(path, "w") as stream:
                            stream.write(xml)
                        config = MJCFImporterConfig(mjcf_path=path, usd_path=directory, run_asset_transformer=transform)
                        stage = Usd.Stage.Open(MJCFImporter(config).import_mjcf())
                        if transform:
                            variants = stage.GetDefaultPrim().GetVariantSets()
                            self.assertTrue(variants.HasVariantSet("Physics"))
                            self.assertTrue(variants.GetVariantSet("Physics").SetVariantSelection("physx"))
                        joint = next(prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint))
                        drive = UsdPhysics.DriveAPI(joint, "angular")
                        stiffness = drive.GetStiffnessAttr().Get()
                        damping = drive.GetDampingAttr().Get()
                        max_force = drive.GetMaxForceAttr().Get()
                        self.assertAlmostEqual(stiffness, math.radians(100.0), places=5)
                        self.assertAlmostEqual(damping, math.radians(5.0), places=5)
                        self.assertEqual(max_force, 50.0)
                        states = (
                            (1e-4, 0.0, 0.0, 0.0),
                            (0.0, 1e-4, 0.0, 0.0),
                            (0.1, -0.2, 0.3, -0.4),
                            (0.0, 0.0, 2.0, 1.0),
                            (0.0, 0.0, -2.0, -1.0),
                        )
                        for qpos, qvel, position, velocity in states:
                            data.qpos[0] = qpos
                            data.qvel[0] = qvel
                            data.ctrl[model.actuator("position").id] = position
                            data.ctrl[model.actuator("velocity").id] = velocity
                            mujoco.mj_forward(model, data)
                            force = stiffness * math.degrees(position - qpos) + damping * math.degrees(velocity - qvel)
                            force = max(-max_force, min(force, max_force))
                            self.assertAlmostEqual(force, data.qfrc_actuator[0], places=4)

    def _check_import_actuator_drives_match_mujoco(self, run_asset_transformer: bool) -> None:
        """Preserve gains and force limits through a complete MJCF import."""
        import mujoco
        from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig

        cases = (
            ("kp_kv", "hinge", "", 'kp="100" kv="5"', ""),
            ("kp_only", "hinge", "", 'kp="100"', ""),
            ("gear", "hinge", "", 'kp="50" kv="2" gear="3" forcerange="-20 20"', ""),
            ("frcrange", "hinge", 'actuatorfrcrange="-7 7"', 'kp="30" kv="1"', ""),
            ("slide", "slide", "", 'kp="50" kv="2" gear="-3" forcerange="-20 20"', ""),
            (
                "disabled",
                "hinge",
                'actuatorfrcrange="-7 7" actuatorfrclimited="false"',
                'kp="30" kv="1" forcerange="-20 20" forcelimited="false"',
                "",
            ),
            ("both_limits", "hinge", 'actuatorfrcrange="-7 7"', 'kp="50" kv="2" gear="3" forcerange="-2 2"', ""),
        )
        bodies = []
        actuators = []
        for name, joint_type, joint_attrs, actuator_attrs, actuator_name in cases:
            bodies.append(
                f'<body name="{name}_link"><joint name="{name}" type="{joint_type}" {joint_attrs}/>'
                '<geom type="sphere" size="0.05" mass="1"/></body>'
            )
            actuators.append(f'<position joint="{name}" {actuator_attrs} {actuator_name}/>')
        xml = (
            '<mujoco model="actuator_regression"><worldbody>'
            + "".join(bodies)
            + "</worldbody><actuator>"
            + "".join(actuators)
            + "</actuator></mujoco>"
        )
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        with self._case_directory() as directory:
            mjcf_path = os.path.join(directory, "actuators.xml")
            with open(mjcf_path, "w") as stream:
                stream.write(xml)
            config = MJCFImporterConfig(mjcf_path=mjcf_path, usd_path=directory)
            self.assertTrue(config.run_asset_transformer)
            if not run_asset_transformer:
                config.run_asset_transformer = False
            asset_path = MJCFImporter(config).import_mjcf()
            stage = Usd.Stage.Open(asset_path)
            if run_asset_transformer:
                variants = stage.GetDefaultPrim().GetVariantSets()
                self.assertTrue(variants.HasVariantSet("Physics"))
                physics = variants.GetVariantSet("Physics")
                self.assertIn("physx", physics.GetVariantNames())
                self.assertTrue(physics.SetVariantSelection("physx"))
            joints = {prim.GetName(): prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Joint)}
            for index, (name, joint_type, *_) in enumerate(cases):
                with self.subTest(joint=name):
                    drive = UsdPhysics.DriveAPI(joints[name], "linear" if joint_type == "slide" else "angular")
                    unit_scale = 1.0 if joint_type == "slide" else 180.0 / math.pi
                    stiffness = drive.GetStiffnessAttr().Get() * unit_scale
                    damping = drive.GetDampingAttr().Get() * unit_scale
                    # Probe actual MuJoCo generalized forces rather than duplicating
                    # the gain/gear conversion formula in the expected values.
                    data.ctrl[:] = 0
                    data.qpos[:] = 0
                    data.qvel[:] = 0
                    data.qpos[index] = 1e-4
                    mujoco.mj_forward(model, data)
                    self.assertAlmostEqual(stiffness, -data.qfrc_actuator[index] / 1e-4, places=3)
                    data.qpos[:] = 0
                    data.qvel[index] = 1e-4
                    mujoco.mj_forward(model, data)
                    self.assertAlmostEqual(damping, -data.qfrc_actuator[index] / 1e-4, places=3)
                    data.qvel[:] = 0
                    data.ctrl[index] = 1e6
                    mujoco.mj_forward(model, data)
                    if model.actuator_forcelimited[index] or model.jnt_actfrclimited[index]:
                        self.assertAlmostEqual(drive.GetMaxForceAttr().Get(), abs(data.qfrc_actuator[index]), places=4)
                    else:
                        self.assertEqual(drive.GetMaxForceAttr().Get(), math.inf)
