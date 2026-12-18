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

"""Verify aim-aligned optional controller meshes without requiring an XR session."""

from __future__ import annotations

import asyncio
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import MagicMock, patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
import omni.usd
from isaacsim.replicator.teleop import MarkersManager
from isaacsim.replicator.teleop._controller_mesh import (
    _read_controller_model_transform,
    _resolve_controller_model_path,
)
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

_RESOLVER = "isaacsim.replicator.teleop.markers_manager._resolve_controller_model_path"


class TestControllerMeshes(omni.kit.test.AsyncTestCase):
    """Validate placement, independent visibility, selection, and missing-asset fallback."""

    async def setUp(self) -> None:
        """Create an empty meter-based stage and a controller fixture with a transformed root."""
        await stage_utils.create_new_stage_async()
        self._stage = stage_utils.get_current_stage()
        UsdGeom.SetStageMetersPerUnit(self._stage, 1.0)
        self._manager = MarkersManager()
        self._temp_dir = TemporaryDirectory(prefix="teleop_controller_model_")
        self._model_path = str(Path(self._temp_dir.name) / "controller.usda")
        self._create_model(self._model_path)

    async def tearDown(self) -> None:
        """Release the anonymous layer, selection observer, and controller fixture."""
        self._manager.remove_all_markers()
        self._stage = None
        stage_utils.close_stage()
        await app_utils.update_app_async()
        self._temp_dir.cleanup()
        _read_controller_model_transform.cache_clear()

    def test_target_preserves_the_referenced_model_material(self) -> None:
        """The input target retains the controller asset's original material binding."""
        source = Usd.Stage.Open(self._model_path)
        original = UsdShade.Material.Define(source, "/Root/OriginalMaterial")
        shader = UsdShade.Shader.Define(source, "/Root/OriginalMaterial/Shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.1, 0.1, 0.1))
        shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        original.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(source.GetPrimAtPath("/Root/Geometry")).Bind(original)
        source.GetRootLayer().Save()
        with patch(_RESOLVER, return_value=self._model_path):
            self._manager.ensure_marker("right")
        geometry = self._stage.GetPrimAtPath(f"{self._mesh_path('right')}/Asset/Geometry")
        material, _ = UsdShade.MaterialBindingAPI(geometry).ComputeBoundMaterial()
        self.assertEqual(str(material.GetPath()), f"{self._mesh_path('right')}/Asset/OriginalMaterial")
        self.assertFalse(self._stage.GetPrimAtPath(f"{self._mesh_path('right')}/RoleMaterial"))

    @staticmethod
    def _create_model(path: str, *, aim: bool = True) -> None:
        """Write a centimeter controller with a root rotation and an optional aim attachment."""
        model = Usd.Stage.CreateNew(path)
        UsdGeom.SetStageMetersPerUnit(model, 0.01)
        UsdGeom.SetStageUpAxis(model, UsdGeom.Tokens.y)
        root = UsdGeom.Xform.Define(model, "/Root")
        root.AddRotateXOp().Set(-90.0)
        model.SetDefaultPrim(root.GetPrim())
        UsdGeom.Cube.Define(model, "/Root/Geometry").CreateSizeAttr(10.0)
        if aim:
            attachment = UsdGeom.Xform.Define(model, "/Root/Attachments/aim")
            attachment.AddTranslateOp().Set(Gf.Vec3d(1.0, 2.0, 3.0))
            attachment.AddRotateXOp().Set(90.0)
        model.GetRootLayer().Save()

    def _mesh_path(self, side: str) -> str:
        """Return a hand's optional controller-wrapper path."""
        return f"{MarkersManager.MARKER_PATHS[side]}/{MarkersManager.CONTROLLER_CHILD_NAME}"

    def test_reference_preserves_root_and_aligns_aim_at_physical_size(self) -> None:
        """Referenced root transforms survive, and the source aim matches the target frame."""
        with patch(_RESOLVER, return_value=self._model_path):
            self._manager.set_controller_meshes_visible(True)
            for name in ("left", "right", "head"):
                self.assertTrue(self._manager.ensure_marker(name)[0])

        source = Usd.Stage.Open(self._model_path)
        source_aim = source.GetPrimAtPath("/Root/Attachments/aim")
        expected = UsdGeom.XformCache().GetLocalToWorldTransform(source_aim).GetInverse() * Gf.Matrix4d().SetScale(0.01)
        root_transform = UsdGeom.Xformable(source.GetDefaultPrim()).GetLocalTransformation()
        for side in ("left", "right"):
            mesh = self._stage.GetPrimAtPath(self._mesh_path(side))
            self.assertTrue(Gf.IsClose(UsdGeom.Xformable(mesh).GetLocalTransformation(), expected, 1e-9))
            asset = mesh.GetChild("Asset")
            self.assertTrue(Gf.IsClose(UsdGeom.Xformable(asset).GetLocalTransformation(), root_transform, 1e-9))
            aim = self._stage.GetPrimAtPath(f"{self._mesh_path(side)}/Asset/Attachments/aim")
            cache = UsdGeom.XformCache()
            target = self._stage.GetPrimAtPath(MarkersManager.MARKER_PATHS[side])
            self.assertTrue(
                Gf.IsClose(
                    cache.GetLocalToWorldTransform(aim),
                    Gf.Matrix4d().SetScale(0.01) * cache.GetLocalToWorldTransform(target),
                    1e-9,
                )
            )
        for name in ("head", "origin"):
            self.assertFalse(self._stage.GetPrimAtPath(self._mesh_path(name)))
        self.assertIsNone(self._stage.GetRootLayer().GetPrimAtPath("/Teleop"))
        self.assertIsNotNone(self._manager.layer.GetPrimAtPath(self._mesh_path("left")))

    def test_toggles_and_axis_scale_preserve_model_and_target_transforms(self) -> None:
        """Adding meshes to existing targets cannot alter tracking poses, units, or axes."""
        with patch(_RESOLVER, return_value=self._model_path):
            self._manager.set_controller_meshes_visible(False)
            self.assertTrue(self._manager.ensure_marker("left")[0])
            self.assertFalse(self._stage.GetPrimAtPath(self._mesh_path("left")))
            self._manager.update_marker_transform("left", (2.0, 3.0, 4.0), (0.0, 0.0, 0.70710678, 0.70710678))
            pose = self._manager.get_marker_world_pose("left")
            self._manager.set_controller_meshes_visible(True)
            mesh = self._stage.GetPrimAtPath(self._mesh_path("left"))
            matrix = UsdGeom.Xformable(mesh).GetLocalTransformation()
            self._manager.set_frame_scale(0.25)
            self._manager.set_frames_visible(False)
            self.assertTrue(Gf.IsClose(UsdGeom.Xformable(mesh).GetLocalTransformation(), matrix, 1e-9))
            self.assertEqual(UsdGeom.Imageable(mesh).ComputeVisibility(), UsdGeom.Tokens.inherited)
            self._manager.set_controller_meshes_visible(False)
            self.assertEqual(UsdGeom.Imageable(mesh).ComputeVisibility(), UsdGeom.Tokens.invisible)
            self._manager.set_controller_meshes_visible(True)
            self.assertEqual(self._manager.get_marker_world_pose("left"), pose)
            frame = self._stage.GetPrimAtPath(f"{MarkersManager.MARKER_PATHS['left']}/FramePrim")
            self.assertEqual(UsdGeom.Imageable(frame).ComputeVisibility(), UsdGeom.Tokens.invisible)
            self.assertEqual(
                UsdGeom.Xformable(frame).GetLocalTransformation().ExtractRotationMatrix().GetRow(0).GetLength(), 0.25
            )
            self.assertIsNone(self._stage.GetRootLayer().GetPrimAtPath("/Teleop"))

    def test_controller_size_respects_scene_units(self) -> None:
        """A centimeter scene receives the same physical model size as a meter scene."""
        UsdGeom.SetStageMetersPerUnit(self._stage, 0.01)
        with patch(_RESOLVER, return_value=self._model_path):
            self._manager.set_controller_meshes_visible(True)
            self.assertTrue(self._manager.ensure_marker("right")[0])
        mesh = self._stage.GetPrimAtPath(self._mesh_path("right"))
        scale = Gf.Transform(UsdGeom.Xformable(mesh).GetLocalTransformation()).GetScale()
        self.assertTrue(Gf.IsClose(scale, Gf.Vec3d(1.0), 1e-9))

    def test_missing_or_invalid_models_leave_axes_and_preferences_intact(self) -> None:
        """Unavailable optional meshes never fail marker creation or discard saved intent."""
        with patch(_RESOLVER, return_value=None):
            self._manager.set_controller_meshes_visible(True)
            self.assertFalse(self._manager.get_controller_mesh_availability()[0])
            self.assertTrue(self._manager.ensure_marker("left")[0])
        self.assertTrue(self._manager.controller_meshes_visible)
        self.assertFalse(self._stage.GetPrimAtPath(self._mesh_path("left")))
        bad_path = str(Path(self._temp_dir.name) / "no_aim.usda")
        self._create_model(bad_path, aim=False)
        with patch(_RESOLVER, return_value=bad_path):
            self.assertTrue(self._manager.ensure_marker("left")[0])
            self.assertFalse(self._manager.get_controller_mesh_availability()[0])
        self.assertFalse(self._stage.GetPrimAtPath(self._mesh_path("left")))
        self.assertTrue(self._stage.GetPrimAtPath(f"{MarkersManager.MARKER_PATHS['left']}/FramePrim"))
        self.assertIsNone(self._stage.GetRootLayer().GetPrimAtPath("/Teleop"))

    async def test_geometry_selection_redirects_to_targets_and_cleanup_releases_observer(self) -> None:
        """Mesh clicks select hand targets while retaining unrelated selections."""
        with patch(_RESOLVER, return_value=self._model_path):
            self._manager.set_controller_meshes_visible(True)
            self.assertTrue(self._manager.ensure_marker("left")[0])
        UsdGeom.Xform.Define(self._stage, "/World/Other")
        selection = omni.usd.get_context().get_selection()
        selection.set_selected_prim_paths([f"{self._mesh_path('left')}/Asset/Geometry", "/World/Other"], True)
        await asyncio.wait_for(omni.usd.get_context().selection_changed_async(), timeout=2.0)
        self.assertEqual(selection.get_selected_prim_paths(), [MarkersManager.MARKER_PATHS["left"], "/World/Other"])
        self._manager.remove_all_markers()
        self.assertIsNone(self._manager._controller_selection_sub)
        self.assertFalse(self._stage.GetPrimAtPath(self._mesh_path("left")))

    def test_installed_assets_resolve_without_enabling_xr(self) -> None:
        """Installed generic meshes are usable even when the XR runtime is disabled."""
        relative = Path("xrassets/xrasset.quest.controllers.v3/q2_right/model.usd")
        path = Path(self._temp_dir.name) / relative
        path.parent.mkdir(parents=True)
        self._create_model(str(path))
        manager = MagicMock()
        manager.get_enabled_extension_id.return_value = ""
        manager.get_extensions.return_value = [{"id": "omni.kit.xr.core-test", "name": "omni.kit.xr.core"}]
        manager.get_extension_path.return_value = self._temp_dir.name
        with patch("omni.kit.app.get_app") as app:
            app.return_value.get_extension_manager.return_value = manager
            self.assertEqual(_resolve_controller_model_path("right"), str(path))
        manager.set_extension_enabled_immediate.assert_not_called()
        manager.set_extension_enabled.assert_not_called()

    def test_kit_generic_models_align_both_hands(self) -> None:
        """Verify the installed Quest models against their real aim attachments."""
        available, reason = self._manager.get_controller_mesh_availability()
        if not available:
            self.skipTest(reason)
        self._manager.set_controller_meshes_visible(True)
        for side, offset in (("left", -0.007), ("right", 0.007)):
            self.assertTrue(self._manager.ensure_marker(side)[0])
            mesh = self._stage.GetPrimAtPath(self._mesh_path(side))
            transform = UsdGeom.Xformable(mesh).GetLocalTransformation()
            self.assertTrue(Gf.IsClose(transform.ExtractTranslation(), Gf.Vec3d(offset, 0.0075, -0.015), 1e-6))
            self.assertTrue(Gf.IsClose(Gf.Transform(transform).GetScale(), Gf.Vec3d(0.01), 1e-6))
            aim = self._stage.GetPrimAtPath(f"{self._mesh_path(side)}/Asset/Attachments/aim")
            target = self._stage.GetPrimAtPath(MarkersManager.MARKER_PATHS[side])
            cache = UsdGeom.XformCache()
            self.assertTrue(
                Gf.IsClose(
                    cache.GetLocalToWorldTransform(aim),
                    Gf.Matrix4d().SetScale(0.01) * cache.GetLocalToWorldTransform(target),
                    1e-6,
                )
            )
