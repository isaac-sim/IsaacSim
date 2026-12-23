# SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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


"""Tests for MJCF importer conversion results."""

import gc
import os
import shutil
import tempfile
import unittest

from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig
from isaacsim.asset.importer.utils.impl import stage_utils
from isaacsim_test import resolve_resource_path
from pxr import Sdf, Usd, UsdGeom, UsdPhysics


class TestMJCF(unittest.TestCase):
    """Test MJCF importer conversion workflows.

    Example:

    .. code-block:: python

        >>> import unittest
        >>> class Example(unittest.TestCase):
        ...     pass
        ...
    """

    def setUp(self) -> None:
        """Create isolated importer output and locate bundled test resources."""
        self._resource_root = resolve_resource_path(".")
        self._tmpdir = tempfile.mkdtemp(prefix="importer_test_")
        self._prev_tempdir = tempfile.tempdir
        tempfile.tempdir = self._tmpdir
        self.addCleanup(setattr, tempfile, "tempdir", self._prev_tempdir)
        self.importer = MJCFImporter()
        self._stage = Usd.Stage.CreateInMemory()
        self._success = False

    def tearDown(self) -> None:
        """Release stage references before removing generated files."""
        self._stage = None
        self.importer = None
        gc.collect()
        shutil.rmtree(self._tmpdir, ignore_errors=True)

    def _import_mjcf(
        self,
        mjcf_path: str,
        usd_path: str | None = None,
        collision_from_visuals: bool | None = None,
        collision_type: str | None = None,
        allow_self_collision: bool | None = None,
        debug_mode: bool | None = None,
    ) -> str:
        """Import an MJCF file and return the output USD path.

        Args:
            mjcf_path: Absolute path to the MJCF file.
            usd_path: Output directory. Defaults to ``self._tmpdir``.
            collision_from_visuals: Generate collisions from visuals.
            collision_type: Collision geometry type.
            allow_self_collision: Enable self-collision.
            debug_mode: Keep intermediate outputs.

        Returns:
            Path to the generated USD file.
        """
        kwargs: dict = {"mjcf_path": os.path.normpath(mjcf_path)}
        if collision_from_visuals is not None:
            kwargs["collision_from_visuals"] = collision_from_visuals
        if collision_type is not None:
            kwargs["collision_type"] = collision_type
        if allow_self_collision is not None:
            kwargs["allow_self_collision"] = allow_self_collision
        if debug_mode is not None:
            kwargs["debug_mode"] = debug_mode

        config = MJCFImporterConfig(run_asset_transformer=False, **kwargs)
        config.usd_path = os.path.normpath(usd_path) if usd_path else os.path.normpath(self._tmpdir)
        self.importer.config = config
        return self.importer.import_mjcf()

    def test_mjcf_ant(self) -> None:
        """Import the ant MJCF and validate key outputs.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.mjcf import MJCFImporterConfig
            >>> MJCFImporterConfig()
            <...>
        """
        output_path = self._import_mjcf(os.path.join(self._resource_root, "data", "mjcf", "nv_ant.xml"))
        stage = stage_utils.open_stage(output_path)

        self.assertIsNotNone(stage, "Failed to open stage at path: {output_path}")

        prim = stage.GetPrimAtPath("/ant")
        prim.GetVariantSet("Physics").SetVariantSelection("mujoco")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        front_left_leg_joint = stage.GetPrimAtPath("/ant/Geometry/torso/front_left_leg/hip_1")
        self.assertNotEqual(front_left_leg_joint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(front_left_leg_joint.GetTypeName(), "PhysicsRevoluteJoint")
        self.assertAlmostEqual(front_left_leg_joint.GetAttribute("physics:upperLimit").Get(), 40)
        self.assertAlmostEqual(front_left_leg_joint.GetAttribute("physics:lowerLimit").Get(), -40)

        # note: mass api is not automatically applied to the leg, so we expect None
        front_left_leg = stage.GetPrimAtPath("/ant/Geometry/torso/front_left_leg")
        self.assertAlmostEqual(front_left_leg.GetAttribute("physics:diagonalInertia").Get(), None)
        self.assertAlmostEqual(front_left_leg.GetAttribute("physics:mass").Get(), None)

        front_left_foot_joint = stage.GetPrimAtPath("/ant/Geometry/torso/front_left_leg/front_left_foot/ankle_1")
        self.assertNotEqual(front_left_foot_joint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(front_left_foot_joint.GetTypeName(), "PhysicsRevoluteJoint")
        self.assertAlmostEqual(front_left_foot_joint.GetAttribute("physics:upperLimit").Get(), 100)
        self.assertAlmostEqual(front_left_foot_joint.GetAttribute("physics:lowerLimit").Get(), 30)

        front_left_foot = stage.GetPrimAtPath("/ant/Geometry/torso/front_left_leg/front_left_foot")
        self.assertAlmostEqual(front_left_foot.GetAttribute("physics:diagonalInertia").Get(), None)
        self.assertAlmostEqual(front_left_foot.GetAttribute("physics:mass").Get(), None)
        # note: mass api is not automatically applied to the foot, so we expect None

        actuator_0 = stage.GetPrimAtPath("/ant/Physics/Actuator_0")
        self.assertNotEqual(actuator_0.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(actuator_0.GetTypeName(), "MjcActuator")
        self.assertAlmostEqual(actuator_0.GetAttribute("mjc:gear").Get(), [15, 0, 0, 0, 0, 0])

        actuator_1 = stage.GetPrimAtPath("/ant/Physics/Actuator_1")
        self.assertNotEqual(actuator_1.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(actuator_1.GetTypeName(), "MjcActuator")
        self.assertAlmostEqual(actuator_1.GetAttribute("mjc:gear").Get(), [15, 0, 0, 0, 0, 0])

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(stage), 1.0)

        self._success = True

    def test_mjcf_humanoid(self) -> None:
        """Import the humanoid MJCF and validate key outputs.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.mjcf import MJCFImporterConfig
            >>> MJCFImporterConfig()
            <...>
        """
        output_path = self._import_mjcf(os.path.join(self._resource_root, "data", "mjcf", "nv_humanoid.xml"))
        stage = stage_utils.open_stage(output_path)

        self.assertIsNotNone(stage, "Failed to open stage at path: {output_path}")

        prim = stage.GetPrimAtPath("/humanoid")
        prim.GetVariantSet("Physics").SetVariantSelection("mujoco")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        pelvis_joint = stage.GetPrimAtPath("/humanoid/Geometry/torso/lower_waist/pelvis/abdomen_x")
        self.assertNotEqual(pelvis_joint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(pelvis_joint.GetTypeName(), "PhysicsRevoluteJoint")
        self.assertAlmostEqual(pelvis_joint.GetAttribute("physics:upperLimit").Get(), 35)
        self.assertAlmostEqual(pelvis_joint.GetAttribute("physics:lowerLimit").Get(), -35)

        abdomen_y = stage.GetPrimAtPath("/humanoid/Geometry/torso/lower_waist/abdomen_y")
        self.assertNotEqual(abdomen_y.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(abdomen_y.GetTypeName(), "PhysicsRevoluteJoint")
        self.assertAlmostEqual(abdomen_y.GetAttribute("physics:upperLimit").Get(), 30)
        self.assertAlmostEqual(abdomen_y.GetAttribute("physics:lowerLimit").Get(), -75)

        abdomen_z = stage.GetPrimAtPath("/humanoid/Geometry/torso/lower_waist/abdomen_z")
        self.assertNotEqual(abdomen_z.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(abdomen_z.GetTypeName(), "PhysicsRevoluteJoint")
        self.assertAlmostEqual(abdomen_z.GetAttribute("physics:upperLimit").Get(), 45)
        self.assertAlmostEqual(abdomen_z.GetAttribute("physics:lowerLimit").Get(), -45)

        abdomen_x_actuator = stage.GetPrimAtPath("/humanoid/Physics/abdomen_x")
        self.assertNotEqual(abdomen_x_actuator.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(abdomen_x_actuator.GetTypeName(), "MjcActuator")
        self.assertAlmostEqual(abdomen_x_actuator.GetAttribute("mjc:gear").Get(), [67.5, 0, 0, 0, 0, 0])

        abdomen_y_actuator = stage.GetPrimAtPath("/humanoid/Physics/abdomen_y")
        self.assertNotEqual(abdomen_y_actuator.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(abdomen_y_actuator.GetTypeName(), "MjcActuator")
        self.assertAlmostEqual(abdomen_y_actuator.GetAttribute("mjc:gear").Get(), [67.5, 0, 0, 0, 0, 0])

        abdomen_z_actuator = stage.GetPrimAtPath("/humanoid/Physics/abdomen_z")
        self.assertNotEqual(abdomen_z_actuator.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(abdomen_z_actuator.GetTypeName(), "MjcActuator")
        self.assertAlmostEqual(abdomen_z_actuator.GetAttribute("mjc:gear").Get(), [67.5, 0, 0, 0, 0, 0])

        left_foot = stage.GetPrimAtPath("/humanoid/Geometry/torso/lower_waist/pelvis/left_thigh/left_shin/left_foot")
        self.assertAlmostEqual(left_foot.GetAttribute("physics:diagonalInertia").Get(), None)
        self.assertAlmostEqual(left_foot.GetAttribute("physics:mass").Get(), None)

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(stage), 1.0)

        self._success = True

    def test_mjcf_humanoid_physx(self) -> None:
        """Import the humanoid MJCF and validate no crashes in physx.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.mjcf import MJCFImporterConfig
            >>> MJCFImporterConfig()
            <...>
        """
        output_path = self._import_mjcf(os.path.join(self._resource_root, "data", "mjcf", "nv_humanoid.xml"))
        stage = stage_utils.open_stage(output_path)

        self.assertIsNotNone(stage, f"Failed to open stage at path: {output_path}")

        prim = stage.GetPrimAtPath("/humanoid")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(stage), 1.0)

        self._success = True

    def test_doc_sample(self) -> None:
        """Validate the doc sample pipeline on an MJCF asset.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.mjcf import MJCFImporterConfig
            >>> MJCFImporterConfig()
            <...>
        """
        from pxr import Gf, Sdf, UsdLux, UsdPhysics

        output_path = self._import_mjcf(os.path.join(self._resource_root, "data", "mjcf", "nv_ant.xml"))
        stage = stage_utils.open_stage(output_path)
        self.assertIsNotNone(stage, "Failed to open stage at path: {output_path}")

        scene = UsdPhysics.Scene.Define(stage, Sdf.Path("/physicsScene"))
        scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        scene.CreateGravityMagnitudeAttr().Set(9.81)

        distantLight = UsdLux.DistantLight.Define(stage, Sdf.Path("/DistantLight"))
        distantLight.CreateIntensityAttr(500)

        self._success = True

    def test_mjcf_self_collision(self) -> None:
        """Import with self-collision enabled and validate schema output.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.mjcf import MJCFImporterConfig
            >>> MJCFImporterConfig()
            <...>
        """
        output_path = self._import_mjcf(
            os.path.join(self._resource_root, "data", "mjcf", "nv_ant.xml"),
            allow_self_collision=True,
        )
        stage = stage_utils.open_stage(output_path)

        self.assertIsNotNone(stage, "Failed to open stage at path: {output_path}")

        prim = stage.GetPrimAtPath("/ant")
        prim.GetVariantSet("Physics").SetVariantSelection("physics")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        prim = stage.GetPrimAtPath("/ant/Geometry/torso")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)
        self.assertTrue(prim.HasAPI("NewtonArticulationRootAPI"))
        self.assertEqual(prim.GetAttribute("newton:selfCollisionEnabled").Get(), True)

        self._success = True

    def test_mjcf_visualize_collision_geom(self) -> None:
        """Import with collision-from-visuals enabled and validate results.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.mjcf import MJCFImporterConfig
            >>> MJCFImporterConfig()
            <...>
        """
        from isaacsim.asset.importer.utils.impl import importer_utils

        output_path = self._import_mjcf(
            os.path.join(self._resource_root, "data", "mjcf", "open_ai_assets", "hand", "manipulate_block.xml"),
            collision_from_visuals=True,
            collision_type="Convex Decomposition",
        )
        stage = stage_utils.open_stage(os.path.normpath(output_path))

        self.assertIsNotNone(stage, "Failed to open stage at path: {output_path}")

        prim = stage.GetPrimAtPath("/tn__MuJoCoModel_nB/Geometry/tn__robot0handmount_vFjD")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)
        root_prim = stage.GetPrimAtPath("/")
        for child_prim in Usd.PrimRange(root_prim, Usd.TraverseInstanceProxies()):
            prim_type = child_prim.GetTypeName()
            if prim_type in importer_utils.USD_GEOMETRY_TYPES:
                imageable = UsdGeom.Imageable(child_prim)
                purpose = imageable.GetPurposeAttr().Get() or "default"
                if purpose not in {"default", "render"}:
                    continue

                self.assertTrue(child_prim.HasAPI(UsdPhysics.CollisionAPI))
                collision_api = UsdPhysics.CollisionAPI(child_prim)
                collision_enabled_attr = collision_api.GetCollisionEnabledAttr()
                self.assertTrue(collision_enabled_attr.Get())
                if child_prim.IsA(UsdGeom.Mesh):
                    mesh_collision_api = UsdPhysics.MeshCollisionAPI(child_prim)
                    collider_type_attr = mesh_collision_api.GetApproximationAttr()
                    collider_type = collider_type_attr.Get()
                    self.assertEqual(collider_type, UsdPhysics.Tokens.convexDecomposition)

        self._success = True

    def test_debug_mode(self) -> None:
        """Import with debug mode enabled and validate results.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.mjcf import MJCFImporterConfig
            >>> MJCFImporterConfig()
            <...>
        """
        output_path = self._import_mjcf(
            os.path.join(self._resource_root, "data", "mjcf", "nv_ant.xml"),
            debug_mode=True,
        )

        debug_dir = os.path.normpath(os.path.join(os.path.dirname(output_path), "..", "_debug_nv_ant"))
        usdex_usdc_path = os.path.join(debug_dir, "usdex_nv_ant", "ant.usdc")

        self.assertTrue(os.path.isdir(debug_dir), f"Debug scratch directory not found: {debug_dir}")
        self.assertTrue(os.path.exists(usdex_usdc_path), f"USDEx USDC file not found: {usdex_usdc_path}")
        self.assertTrue(os.path.exists(output_path), f"Output path not found: {output_path}")

        self._success = True
