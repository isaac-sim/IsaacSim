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

"""Verifies URDF importer behavior across basic, textured, saved, scaled, floating-base, and asset-backed robot imports. Covers joint limits, mimic parsing, materials, collision generation, missing assets, debug mode, and generated USD output."""

import gc
import os
import shutil
import tempfile
import unittest

import numpy as np
import pxr
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from isaacsim.asset.importer.utils import stage_utils as importer_stage_utils
from isaacsim.asset.importer.utils.impl.physx_types import PhysxSchema
from isaacsim_test import resolve_resource_path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


class TestUrdf(unittest.TestCase):
    """Test URDF importer conversion workflows.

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
        self.importer = URDFImporter()
        self._stage = Usd.Stage.CreateInMemory()
        self._success = False

    def tearDown(self) -> None:
        """Release stage references before removing generated files."""
        self._stage = None
        self.importer = None
        gc.collect()
        shutil.rmtree(self._tmpdir, ignore_errors=True)

    def standard_checks(self, prim_path: str) -> None:
        """Validate standard properties of imported URDF prims.

        Checks that the stage uses meters as units and that all meshes have
        non-zero vertex counts.

        Args:
            prim_path: USD path to the root prim to validate.
        """
        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(self._stage), 1.0)

        prim = self._stage.GetPrimAtPath(prim_path)
        # check that all meshes have >0 vertices
        prim_range = [c for c in pxr.Usd.PrimRange(prim, pxr.Usd.TraverseInstanceProxies()) if UsdGeom.Mesh(c)]
        for prim in prim_range:
            mesh = UsdGeom.Mesh(prim)
            self.assertGreater(len(mesh.GetFaceVertexCountsAttr().Get()), 0)

    def _check_openpbr_color(self, material: UsdShade.Material, expected_color: Gf.Vec3f) -> None:
        """Validate the OpenPBR surface and its shared color input."""
        openpbr_surface, _, _ = material.ComputeSurfaceSource("mtlx")
        self.assertTrue(openpbr_surface)
        self.assertEqual(openpbr_surface.GetIdAttr().Get(), "ND_open_pbr_surface_surfaceshader")
        self.assertTrue(Gf.IsClose(material.GetInput("color").Get(), expected_color, 1e-5))

    def _import_urdf(
        self,
        urdf_path: str,
        usd_path: str | None = None,
        collision_from_visuals: bool | None = None,
        collision_type: str | None = None,
        allow_self_collision: bool | None = None,
        merge_mesh: bool | None = None,
        merge_fixed_joints: bool | None = None,
        debug_mode: bool | None = None,
        openpbr: bool | None = None,
    ) -> tuple[str, str]:
        """Import a URDF file with the new importer API.

        Args:
            urdf_path: Absolute path to the URDF file.
            usd_path: Output directory for generated USD assets. Defaults to self._tmpdir.
            collision_from_visuals: Whether to generate collisions from visuals.
            collision_type: Collision geometry type.
            allow_self_collision: Whether to enable self-collision.
            merge_mesh: Whether to merge meshes after conversion.
            merge_fixed_joints: Whether to merge links connected by fixed joints.
            debug_mode: Whether to keep intermediate outputs.
            openpbr: Whether to author MaterialX OpenPBR surfaces.

        Returns:
            Tuple of (output_path, prim_path).
        """
        config = URDFImporterConfig()
        config.run_asset_transformer = False
        config.urdf_path = os.path.normpath(urdf_path)
        config.usd_path = os.path.normpath(usd_path) if usd_path else os.path.normpath(self._tmpdir)
        if collision_from_visuals is not None:
            config.collision_from_visuals = collision_from_visuals
        if collision_type is not None:
            config.collision_type = collision_type
        if allow_self_collision is not None:
            config.allow_self_collision = allow_self_collision
        if merge_mesh is not None:
            config.merge_mesh = merge_mesh
        if merge_fixed_joints is not None:
            config.merge_fixed_joints = merge_fixed_joints
        if debug_mode is not None:
            config.debug_mode = debug_mode
        if openpbr is not None:
            config.openpbr = openpbr

        self.importer.config = config
        output_path = os.path.normpath(self.importer.import_urdf())
        self._stage = Usd.Stage.Open(output_path)
        prim_path = f"/{os.path.splitext(os.path.basename(urdf_path))[0]}"
        return output_path, prim_path

    # basic urdf test: joints and links are imported correctly
    def test_urdf_basic(self) -> None:
        """Import basic URDF and validate joints and links are imported correctly."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        )
        path, prim_path = self._import_urdf(urdf_path)

        prim = self._stage.GetPrimAtPath("/test_basic")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        # make sure the joints exist
        root_joint = self._stage.GetPrimAtPath("/test_basic/Physics/root_to_base")
        self.assertNotEqual(root_joint.GetPath(), Sdf.Path.emptyPath)

        wristJoint = self._stage.GetPrimAtPath("/test_basic/Physics/wrist_joint")
        self.assertNotEqual(wristJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(wristJoint.GetTypeName(), "PhysicsRevoluteJoint")

        fingerJoint = self._stage.GetPrimAtPath("/test_basic/Physics/finger_1_joint")
        self.assertNotEqual(fingerJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(fingerJoint.GetTypeName(), "PhysicsPrismaticJoint")
        self.assertAlmostEqual(fingerJoint.GetAttribute("physics:upperLimit").Get(), 0.08)

        fingerLink = self._stage.GetPrimAtPath(
            "/test_basic/Geometry/root_link/base_link/link_1/link_2/palm_link/finger_link_1"
        )
        self.assertAlmostEqual(fingerLink.GetAttribute("physics:diagonalInertia").Get()[0], 1.0)
        self.assertAlmostEqual(fingerLink.GetAttribute("physics:mass").Get(), 3)

        fingerLink3 = self._stage.GetPrimAtPath(
            "/test_basic/Geometry/root_link/base_link/link_1/link_2/palm_link/finger_link_3"
        )
        self.assertAlmostEqual(fingerLink3.GetAttribute("physics:diagonalInertia").Get()[0], 0.000999, delta=1e-2)
        print(
            fingerLink3.GetAttribute("physics:principalAxes").Get().GetReal(),
            fingerLink3.GetAttribute("physics:principalAxes").Get().GetImaginary(),
        )
        self.assertAlmostEqual(fingerLink3.GetAttribute("physics:principalAxes").Get().GetReal(), 0.88, delta=1e-2)

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(self._stage), 1.0)
        self._success = True

    def test_urdf_massless(self) -> None:
        """Import URDF with massless links and validate physics properties."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_massless.urdf"))
        )
        path, prim_path = self._import_urdf(urdf_path)

        prim = self._stage.GetPrimAtPath("/test_massless")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        rootLink = self._stage.GetPrimAtPath("/test_massless/Geometry/root_link")
        self.assertEqual(rootLink.GetAttribute("physics:mass").Get(), None)

        no_mass_no_collision_no_inertia = self._stage.GetPrimAtPath(
            "/test_massless/Geometry/root_link/no_mass_no_collision_no_inertia"
        )
        self.assertEqual(no_mass_no_collision_no_inertia.GetAttribute("physics:diagonalInertia").Get(), None)
        self.assertEqual(no_mass_no_collision_no_inertia.GetAttribute("physics:mass").Get(), None)

        mass_no_collision_no_inertia = self._stage.GetPrimAtPath(
            "/test_massless/Geometry/root_link/no_mass_no_collision_no_inertia/mass_no_collision_no_inertia"
        )
        self.assertAlmostEqual(mass_no_collision_no_inertia.GetAttribute("physics:diagonalInertia").Get()[0], 0.0)
        self.assertAlmostEqual(mass_no_collision_no_inertia.GetAttribute("physics:mass").Get(), 10.0)

        mass_collision_no_inertia = self._stage.GetPrimAtPath(
            "/test_massless/Geometry/root_link/no_mass_no_collision_no_inertia/mass_no_collision_no_inertia/mass_collision_no_inertia"
        )
        self.assertAlmostEqual(mass_collision_no_inertia.GetAttribute("physics:diagonalInertia").Get()[0], 0.0)
        self.assertAlmostEqual(mass_collision_no_inertia.GetAttribute("physics:mass").Get(), 10.0)

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(self._stage), 1.0)
        self._success = True

    def test_urdf_save_to_file(self) -> None:
        """Import URDF and save to a specified file path."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)
        self._stage = pxr.Usd.Stage.Open(output_path)
        prim = self._stage.GetPrimAtPath("/test_basic")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        # make sure the joints exist
        root_joint = self._stage.GetPrimAtPath("/test_basic/Physics/root_to_base")
        self.assertNotEqual(root_joint.GetPath(), Sdf.Path.emptyPath)

        wristJoint = self._stage.GetPrimAtPath("/test_basic/Physics/wrist_joint")
        self.assertNotEqual(wristJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(wristJoint.GetTypeName(), "PhysicsRevoluteJoint")

        fingerJoint = self._stage.GetPrimAtPath("/test_basic/Physics/finger_1_joint")
        self.assertNotEqual(fingerJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(fingerJoint.GetTypeName(), "PhysicsPrismaticJoint")
        self.assertAlmostEqual(fingerJoint.GetAttribute("physics:upperLimit").Get(), 0.08)

        fingerLink = self._stage.GetPrimAtPath(
            "/test_basic/Geometry/root_link/base_link/link_1/link_2/palm_link/finger_link_1"
        )
        self.assertAlmostEqual(fingerLink.GetAttribute("physics:diagonalInertia").Get()[0], 1.0)
        self.assertAlmostEqual(fingerLink.GetAttribute("physics:mass").Get(), 3)

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(self._stage), 1.0)
        self._success = True

    def test_urdf_authors_time_code_range(self) -> None:
        """Import URDF with a non-degenerate authored time-code range."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)

        self._stage = importer_stage_utils.open_stage(output_path)
        start_time_code, end_time_code, _ = importer_stage_utils.get_stage_time_code(self._stage)
        self.assertEqual(start_time_code, 0.0)
        self.assertEqual(end_time_code, 1_000_000.0)
        self._success = True

    def test_urdf_save_twice_to_file(self) -> None:
        """Import URDF twice to the same location and verify no conflicts."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)
        self.assertTrue(os.path.isfile(output_path))
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)
        self.assertTrue(os.path.isfile(output_path))
        self._success = True

    def _assert_texture_payloads(self, expected_count: int) -> None:
        """Texture references must resolve after converter scratch cleanup."""
        textures = {
            value.path: value.resolvedPath
            for prim in self._stage.Traverse()
            for attribute in prim.GetAttributes()
            if attribute.GetTypeName() == Sdf.ValueTypeNames.Asset
            if isinstance(value := attribute.Get(), Sdf.AssetPath) and value.path
        }
        self.assertEqual(len(textures), expected_count)
        for authored, resolved in textures.items():
            self.assertTrue(resolved and os.path.isfile(resolved), f"Missing texture: {authored}")
            self.assertTrue(os.path.commonpath([self._tmpdir, resolved]) == self._tmpdir)

    def test_urdf_textured_obj(self) -> None:
        """Import URDF with OBJ mesh textures and validate texture import."""
        urdf_path = os.path.normpath(
            os.path.join(self._resource_root, "data", "urdf", "tests", "test_textures_urdf", "cube_obj.urdf")
        )
        output_path, _ = self._import_urdf(urdf_path)
        textures_path = os.path.normpath(os.path.join(os.path.dirname(output_path), "source_assets"))
        self.assertTrue(os.path.isdir(textures_path))
        textures = os.listdir(textures_path)
        self.assertEqual(len(textures), 2)  # Metallic texture is unsupported by assimp on OBJ
        self._assert_texture_payloads(2)
        self._success = True

    def test_urdf_textured_in_memory(self) -> None:
        """Import URDF with textures and validate in-memory processing."""
        base_path = os.path.normpath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_textures_urdf"))
        basename = "cube_obj"

        urdf_path = os.path.normpath(os.path.join(base_path, f"{basename}.urdf"))
        output_path, _ = self._import_urdf(urdf_path)
        self._success = True

    def test_urdf_textured_dae(self) -> None:
        """Import URDF with DAE mesh textures and validate texture import."""
        base_path = os.path.normpath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_textures_urdf"))
        basename = "cube_dae"

        urdf_path = os.path.normpath(os.path.join(base_path, f"{basename}.urdf"))
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)

        mats_path = os.path.normpath(os.path.join(os.path.dirname(output_path), "source_assets"))

        self.assertTrue(os.path.isdir(mats_path))
        textures = os.listdir(mats_path)
        self.assertEqual(len(textures), 1)  # only albedo is supported for Collada
        self._assert_texture_payloads(1)
        self._success = True

    def test_urdf_overwrite_file(self) -> None:
        """Import URDF twice to overwrite existing file and validate results."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)

        self._stage = pxr.Usd.Stage.Open(output_path)
        prim = self._stage.GetPrimAtPath("/test_basic")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        # make sure the joints exist
        root_joint = self._stage.GetPrimAtPath("/test_basic/Physics/root_to_base")
        self.assertNotEqual(root_joint.GetPath(), Sdf.Path.emptyPath)

        wristJoint = self._stage.GetPrimAtPath("/test_basic/Physics/wrist_joint")
        self.assertNotEqual(wristJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(wristJoint.GetTypeName(), "PhysicsRevoluteJoint")

        fingerJoint = self._stage.GetPrimAtPath("/test_basic/Physics/finger_1_joint")
        self.assertNotEqual(fingerJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(fingerJoint.GetTypeName(), "PhysicsPrismaticJoint")
        self.assertAlmostEqual(fingerJoint.GetAttribute("physics:upperLimit").Get(), 0.08)

        fingerLink = self._stage.GetPrimAtPath(
            "/test_basic/Geometry/root_link/base_link/link_1/link_2/palm_link/finger_link_1"
        )
        self.assertAlmostEqual(fingerLink.GetAttribute("physics:diagonalInertia").Get()[0], 1.0)
        self.assertAlmostEqual(fingerLink.GetAttribute("physics:mass").Get(), 3)

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(self._stage), 1.0)
        self._success = True

    # advanced urdf test: test for all the categories of inputs that an urdf can hold
    def test_urdf_advanced(self) -> None:
        """Import advanced URDF with various features and validate all categories."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_advanced.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)

        # check if object is there
        prim = self._stage.GetPrimAtPath("/test_advanced")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        # check color are imported
        mesh = self._stage.GetPrimAtPath("/test_advanced/Geometry/root_link/base_link/box")
        self.assertNotEqual(mesh.GetPath(), Sdf.Path.emptyPath)
        mat, rel = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()
        self._check_openpbr_color(mat, Gf.Vec3f(0.0, 0.0, 0.60383))

        elbowPrim = self._stage.GetPrimAtPath("/test_advanced/Physics/elbow_joint")
        self.assertNotEqual(elbowPrim.GetPath(), Sdf.Path.emptyPath)
        self.assertAlmostEqual(elbowPrim.GetAttribute("newton:friction").Get(), 0.1)
        self.assertAlmostEqual(elbowPrim.GetAttribute("newton:damping").Get(), 0.00175, delta=1e-5)

        # check position of a link
        joint_pos = elbowPrim.GetAttribute("physics:localPos0").Get()
        self.assertTrue(Gf.IsClose(joint_pos, Gf.Vec3f(0, 0, 0.4), 1e-2))

        self._success = True

    def test_urdf_mtl(self) -> None:
        """Import URDF with MTL material files and validate material binding."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_mtl.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)

        mesh = self._stage.GetPrimAtPath("/test_mtl/Geometry/cube/test_mtl")
        self.assertTrue(UsdShade.MaterialBindingAPI(mesh) is not None)
        mat, rel = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()
        self._check_openpbr_color(mat, Gf.Vec3f(0.60383, 0.0, 0.0))
        self._success = True

    def test_urdf_material(self) -> None:
        """Import URDF with material and validate material binding."""
        urdf_path = os.path.abspath(self._resource_root + "/data/urdf/tests/test_material.urdf")

        output_path, _ = self._import_urdf(urdf_path)
        stage = self._stage

        mesh = stage.GetPrimAtPath("/test_material/Geometry/base/box")
        self.assertTrue(UsdShade.MaterialBindingAPI(mesh) is not None)
        mat, rel = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()
        self._check_openpbr_color(mat, Gf.Vec3f(1.0, 0.0, 0.0))

        self._import_urdf(urdf_path, openpbr=False)
        mesh = self._stage.GetPrimAtPath("/test_material/Geometry/base/box")
        mat, rel = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()
        preview_surface, _, _ = mat.ComputeSurfaceSource()
        self.assertFalse(mat.GetSurfaceOutput("mtlx"))
        self.assertTrue(preview_surface)
        self.assertEqual(preview_surface.GetIdAttr().Get(), "UsdPreviewSurface")
        self._success = True

    def test_urdf_mtl_stl(self) -> None:
        """Import URDF with STL meshes and MTL materials and validate material binding."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_mtl_stl.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path, usd_path=self._tmpdir)

        mesh = self._stage.GetPrimAtPath("/test_mtl_stl/Geometry/cube/cube")
        self.assertTrue(UsdShade.MaterialBindingAPI(mesh) is not None)
        mat, rel = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()
        self._check_openpbr_color(mat, Gf.Vec3f(0.60383, 0.0, 0.0))
        self._success = True

    def test_urdf_carter(self) -> None:
        """Import Carter robot URDF and validate basic structure."""
        urdf_path = os.path.normpath(
            os.path.abspath(
                os.path.join(self._resource_root, "data", "urdf", "robots", "carter", "urdf", "carter.urdf")
            )
        )
        output_path, prim_path = self._import_urdf(urdf_path)
        self.assertTrue(prim_path, "/carter")
        # TODO add checks here
        self._success = True

    def test_urdf_parse_mimic(self) -> None:
        """Test urdf parse mimic."""
        urdf_path = os.path.abspath(self._resource_root + "/data/urdf/tests/test_mimic.urdf")
        _, prim_path = self._import_urdf(urdf_path)
        self.assertTrue(prim_path, "/test_mimic")

        stage = self._stage
        prim = stage.GetPrimAtPath("/test_mimic")
        prim.GetVariantSet("Physics").SetVariantSelection("physics")
        # Verify source joint exists and has no mimic API
        source_joint = stage.GetPrimAtPath("/test_mimic/Physics/source_joint")
        self.assertNotEqual(source_joint.GetPath(), Sdf.Path.emptyPath)
        self.assertFalse(source_joint.HasAPI("NewtonMimicAPI"))
        self.assertFalse(source_joint.HasAPI(PhysxSchema.MIMIC_JOINT_API))

        # Verify a_mimic_joint (lexicographically BEFORE source_joint) has NewtonMimicAPI configured.
        # The runtime consumes NewtonMimicAPI directly; the importer no longer authors PhysxMimicJointAPI.
        a_mimic_joint = stage.GetPrimAtPath("/test_mimic/Physics/a_mimic_joint")
        self.assertNotEqual(a_mimic_joint.GetPath(), Sdf.Path.emptyPath)
        self.assertTrue(a_mimic_joint.HasAPI("NewtonMimicAPI"))
        self.assertFalse(a_mimic_joint.HasAPI(PhysxSchema.MIMIC_JOINT_API))

        self.assertAlmostEqual(a_mimic_joint.GetAttribute("newton:mimicCoef1").Get(), 1.5)
        self.assertAlmostEqual(a_mimic_joint.GetAttribute("newton:mimicCoef0").Get(), 5.729578018188477)
        ref_joint_targets = a_mimic_joint.GetRelationship("newton:mimicJoint").GetTargets()
        self.assertEqual(len(ref_joint_targets), 1)
        self.assertEqual(ref_joint_targets[0], source_joint.GetPath())

        # Verify z_mimic_joint (lexicographically AFTER source_joint) has NewtonMimicAPI configured.
        z_mimic_joint = stage.GetPrimAtPath("/test_mimic/Physics/z_mimic_joint")
        self.assertNotEqual(z_mimic_joint.GetPath(), Sdf.Path.emptyPath)
        self.assertTrue(z_mimic_joint.HasAPI("NewtonMimicAPI"))
        self.assertFalse(z_mimic_joint.HasAPI(PhysxSchema.MIMIC_JOINT_API))

        self.assertAlmostEqual(z_mimic_joint.GetAttribute("newton:mimicCoef1").Get(), -1.0)
        self.assertAlmostEqual(z_mimic_joint.GetAttribute("newton:mimicCoef0").Get(), 0.0)
        ref_joint_targets = z_mimic_joint.GetRelationship("newton:mimicJoint").GetTargets()
        self.assertEqual(len(ref_joint_targets), 1)
        self.assertEqual(ref_joint_targets[0], source_joint.GetPath())
        self._success = True

    def test_urdf_franka(self) -> None:
        """Import Franka robot URDF and validate mesh geometry."""
        urdf_path = os.path.normpath(
            os.path.abspath(
                os.path.join(
                    self._resource_root,
                    "data",
                    "urdf",
                    "robots",
                    "franka_description",
                    "robots",
                    "panda_arm_hand.urdf",
                )
            )
        )
        output_path, prim_path = self._import_urdf(urdf_path)
        self.standard_checks(prim_path)
        self._success = True

    def test_urdf_ur10(self) -> None:
        """Import UR10 robot URDF and validate mesh geometry."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "robots", "ur10", "urdf", "ur10.urdf"))
        )
        output_path, prim_path = self._import_urdf(urdf_path)
        self.standard_checks(prim_path)
        self._success = True

    def test_urdf_kaya(self) -> None:
        """Import Kaya robot URDF and validate mesh geometry."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "robots", "kaya", "urdf", "kaya.urdf"))
        )
        output_path, prim_path = self._import_urdf(urdf_path)
        self.standard_checks(prim_path)
        self._success = True

    def test_missing(self) -> None:
        """Import URDF with missing mesh files and validate error handling."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_missing.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)
        self._success = True

    def test_doc_sample(self) -> None:
        """Test the documented example workflow for importing and configuring URDF."""
        from pxr import Gf, Sdf, UsdLux, UsdPhysics

        resource_root = resolve_resource_path(".")
        # import URDF
        output_path, _ = self._import_urdf(
            os.path.normpath(os.path.join(resource_root, "data", "urdf", "robots", "carter", "urdf", "carter.urdf"))
        )
        # get stage handle
        prim = self._stage.GetPrimAtPath("/carter")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")

        # enable physics
        scene = UsdPhysics.Scene.Define(self._stage, Sdf.Path("/physicsScene"))
        # set gravity
        scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        scene.CreateGravityMagnitudeAttr().Set(9.81)

        # add ground plane
        ground = UsdGeom.Plane.Define(self._stage, "/World/groundPlane")
        ground.CreateAxisAttr("Z")
        UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

        # add lighting
        distantLight = UsdLux.DistantLight.Define(self._stage, Sdf.Path("/DistantLight"))
        distantLight.CreateIntensityAttr(500)
        ####
        #### Next Docs section
        ####

        # get handle to the Drive API for both wheels
        left_wheel_drive = UsdPhysics.DriveAPI.Get(self._stage.GetPrimAtPath("/carter/Physics/left_wheel"), "angular")
        right_wheel_drive = UsdPhysics.DriveAPI.Get(self._stage.GetPrimAtPath("/carter/Physics/right_wheel"), "angular")

        # Set the velocity drive target in degrees/second
        left_wheel_drive.GetTargetVelocityAttr().Set(150)
        right_wheel_drive.GetTargetVelocityAttr().Set(150)

        # Set the drive damping, which controls the strength of the velocity drive
        left_wheel_drive.GetDampingAttr().Set(15000)
        right_wheel_drive.GetDampingAttr().Set(15000)

        # Set the drive stiffness, which controls the strength of the position drive
        # In this case because we want to do velocity control this should be set to zero
        left_wheel_drive.GetStiffnessAttr().Set(0)
        right_wheel_drive.GetStiffnessAttr().Set(0)
        self._success = True

    # Make sure that a urdf with more than 63 links imports
    def test_64(self) -> None:
        """Import URDF with more than 63 links and validate large model support."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_large.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)
        prim = self._stage.GetPrimAtPath("/test_large")
        self.assertTrue(prim)
        self._success = True

    # basic urdf test: joints and links are imported correctly
    def test_urdf_floating(self) -> None:
        """Import URDF with floating base and validate link transforms."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_floating.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)
        prim = self._stage.GetPrimAtPath("/test_floating")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")

        prim = self._stage.GetPrimAtPath("/test_floating")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        # make sure the joints exist
        root_joint = self._stage.GetPrimAtPath("/test_floating/Physics/root_to_base")
        self.assertNotEqual(root_joint.GetPath(), Sdf.Path.emptyPath)

        link_1 = self._stage.GetPrimAtPath("/test_floating/Geometry/root_link/base_link/link_1")
        self.assertNotEqual(link_1.GetPath(), Sdf.Path.emptyPath)
        link_1_trans = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(link_1).ExtractTranslation())

        self.assertAlmostEqual(np.linalg.norm(link_1_trans - np.array([0, 0, 0.45])), 0, delta=0.03)
        floating_link = self._stage.GetPrimAtPath("/test_floating/Geometry/root_link/base_link/link_1/floating_link")
        self.assertNotEqual(floating_link.GetPath(), Sdf.Path.emptyPath)
        floating_link_trans = np.array(
            UsdGeom.XformCache().GetLocalToWorldTransform(floating_link).ExtractTranslation()
        )

        self.assertAlmostEqual(np.linalg.norm(floating_link_trans - np.array([0, 0, 1.450])), 0, delta=0.03)
        self._success = True

    def test_urdf_scale(self) -> None:
        """Import URDF and validate stage units and scaling."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)
        prim = self._stage.GetPrimAtPath("/test_basic")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")

        self.assertAlmostEqual(UsdGeom.GetStageMetersPerUnit(self._stage), 1.0)
        self._success = True

    def test_urdf_drive_none(self) -> None:
        """Import URDF and validate joint drive API presence for appropriate joints."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)

        prim = self._stage.GetPrimAtPath("/test_basic")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")

        self.assertFalse(self._stage.GetPrimAtPath("/test_basic/Physics/root_to_base").HasAPI(UsdPhysics.DriveAPI))
        self.assertTrue(self._stage.GetPrimAtPath("/test_basic/Physics/elbow_joint").HasAPI(UsdPhysics.DriveAPI))

        self._success = True

    def test_urdf_usd(self) -> None:
        """Import URDF referencing USD geometry and validate USD prim import."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_usd.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)

        self.assertNotEqual(self._stage.GetPrimAtPath("/test_usd/cube/visuals/mesh_0/Cylinder"), Sdf.Path.emptyPath)
        self.assertNotEqual(self._stage.GetPrimAtPath("/test_usd/cube/visuals/mesh_1/Torus"), Sdf.Path.emptyPath)
        self._success = True

    # test negative joint limits
    def test_urdf_limits(self) -> None:
        """Import URDF with negative joint limits and validate limit configuration."""
        urdf_path = os.path.normpath(
            os.path.abspath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_limits.urdf"))
        )
        output_path, _ = self._import_urdf(urdf_path)
        prim = self._stage.GetPrimAtPath("/test_limits")
        prim.GetVariantSet("Physics").SetVariantSelection("physx")

        # ensure the import completed.
        prim = self._stage.GetPrimAtPath("/test_limits")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        # ensure the joint limits are set on the elbow
        elbowJoint = self._stage.GetPrimAtPath("/test_limits/Physics/elbow_joint")
        self.assertNotEqual(elbowJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(elbowJoint.GetTypeName(), "PhysicsRevoluteJoint")
        self.assertTrue(elbowJoint.HasAPI(UsdPhysics.DriveAPI))

        # ensure the joint limits are set on the wrist
        wristJoint = self._stage.GetPrimAtPath("/test_limits/Physics/wrist_joint")
        self.assertNotEqual(wristJoint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(wristJoint.GetTypeName(), "PhysicsRevoluteJoint")
        self.assertTrue(wristJoint.HasAPI(UsdPhysics.DriveAPI))

        # ensure the joint limits are set on the finger1
        finger1Joint = self._stage.GetPrimAtPath("/test_limits/Physics/finger_1_joint")
        self.assertNotEqual(finger1Joint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(finger1Joint.GetTypeName(), "PhysicsPrismaticJoint")
        self.assertTrue(finger1Joint.HasAPI(UsdPhysics.DriveAPI))

        # ensure the joint limits are set on the finger2
        finger2Joint = self._stage.GetPrimAtPath("/test_limits/Physics/finger_2_joint")
        self.assertNotEqual(finger2Joint.GetPath(), Sdf.Path.emptyPath)
        self.assertEqual(finger2Joint.GetTypeName(), "PhysicsPrismaticJoint")
        self.assertTrue(finger2Joint.HasAPI(UsdPhysics.DriveAPI))

        self._success = True

    # test collision from visuals
    def test_collision_from_visuals(self) -> None:
        """Import URDF with collision from visuals enabled and validate collision geometry."""
        # import a urdf file without collision
        urdf_path = os.path.normpath(
            os.path.abspath(
                os.path.join(self._resource_root, "data", "urdf", "tests", "test_collision_from_visuals.urdf")
            )
        )
        USD_GEOMETRY_TYPES = {"Mesh", "Cube", "Sphere", "Capsule", "Cylinder", "Cone"}

        output_path, _ = self._import_urdf(urdf_path, collision_from_visuals=True)

        # ensure the import completed.
        prim = self._stage.GetPrimAtPath("/test_collision_from_visuals")
        self.assertNotEqual(prim.GetPath(), Sdf.Path.emptyPath)

        for child_prim in self._stage.Traverse():
            prim_type = child_prim.GetTypeName()
            if prim_type in USD_GEOMETRY_TYPES:
                imageable = UsdGeom.Imageable(child_prim)
                purpose = imageable.GetPurposeAttr().Get() or "default"
                if purpose not in {"default", "render"}:
                    continue

                self.assertTrue(child_prim.HasAPI(UsdPhysics.CollisionAPI))
                collision_api = UsdPhysics.CollisionAPI(child_prim)
                collision_enabled_attr = collision_api.GetCollisionEnabledAttr()
                self.assertTrue(collision_enabled_attr.Get())

        self._success = True

    def test_debug_mode(self) -> None:
        """Import with debug mode enabled and validate results.

        Example:

        .. code-block:: python

            >>> from isaacsim.asset.importer.urdf import URDFImporterConfig
            >>> URDFImporterConfig()
            <...>
        """
        urdf_path = os.path.normpath(os.path.join(self._resource_root, "data", "urdf", "tests", "test_basic.urdf"))
        output_path, _ = self._import_urdf(urdf_path, debug_mode=True)

        debug_dir = os.path.normpath(os.path.join(os.path.dirname(output_path), "..", "_debug_test_basic"))
        usdex_usd_path = os.path.join(debug_dir, "usdex_test_basic", "test_basic.usdc")

        self.assertTrue(os.path.isdir(debug_dir), f"Debug scratch directory not found: {debug_dir}")
        self.assertTrue(os.path.exists(usdex_usd_path), f"USDEx USD file not found: {usdex_usd_path}")
        self.assertTrue(os.path.exists(output_path), f"Output path not found: {output_path}")
        self._success = True

    def test_merge_fixed_joints_preserves_drive_breadcrumb(self) -> None:
        """Merge preprocessing should retain drive and armature round-trip metadata."""
        urdf_path = os.path.normpath(
            os.path.join(self._resource_root, "data", "urdf", "tests", "test_roundtrip_drive.urdf")
        )

        output_path, _ = self._import_urdf(urdf_path, merge_fixed_joints=True, debug_mode=True)
        robot_prim = self._stage.GetPrimAtPath("/test_roundtrip_drive")
        robot_prim.GetVariantSet("Physics").SetVariantSelection("physx")

        joint_prim = self._stage.GetPrimAtPath("/test_roundtrip_drive/Physics/drive_joint")
        self.assertTrue(joint_prim.IsValid())
        drive = UsdPhysics.DriveAPI.Get(joint_prim, "angular")
        self.assertTrue(drive)
        self.assertAlmostEqual(drive.GetStiffnessAttr().Get(), 1234.5)
        self.assertAlmostEqual(drive.GetDampingAttr().Get(), 6.75)
        self.assertAlmostEqual(drive.GetMaxForceAttr().Get(), 89.0)
        self.assertAlmostEqual(drive.GetTargetPositionAttr().Get(), 0.125)

        armature = joint_prim.GetAttribute("newton:armature")
        self.assertTrue(armature.IsValid())
        self.assertAlmostEqual(armature.Get(), 0.25)
        self.assertNotIn("PhysxJointAPI", joint_prim.GetAppliedSchemas())

        merged_urdf = os.path.join(self._tmpdir, "_debug_test_roundtrip_drive", "test_roundtrip_drive_merged.urdf")
        self.assertTrue(os.path.isfile(merged_urdf))
        with open(merged_urdf) as merged_file:
            self.assertIn("isaac:source_drive", merged_file.read())

        self.assertTrue(os.path.exists(output_path))
        self._success = True
