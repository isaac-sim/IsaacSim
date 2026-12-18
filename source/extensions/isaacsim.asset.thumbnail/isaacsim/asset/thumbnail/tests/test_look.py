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

"""Verify that an edited look round-trips into a setup layer."""

from __future__ import annotations

import importlib.util
import tempfile
import unittest
from pathlib import Path

import omni.kit.test
from isaacsim.asset.thumbnail import (
    Resolution,
    ThumbnailError,
    ThumbnailRequest,
    build_review_stage,
    default_setup_layer,
    inspect_asset,
    save_look,
    write_capture_stub,
)
from isaacsim.asset.thumbnail.impl.look import _localize_asset_paths
from isaacsim.asset.thumbnail.tests._fixtures import write_asset
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux

_BASE_SETUP = """#usda 1.0
(
    defaultPrim = "ThumbnailSetup"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "ThumbnailSetup" (
    prepend variantSets = ["upAxis"]
    variants = {
        string upAxis = "Z"
    }
)
{
    def DomeLight "Environment"
    {
        asset inputs:texture:file = @./gradient.png@
    }

    variantSet "upAxis" = {
        "Z" {
            def Xform "ThumbnailLighting"
            {
                def RectLight "Key"
                {
                    float inputs:intensity = 100
                    matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (1, 0, 3, 1))
                    uniform token[] xformOpOrder = ["xformOp:transform"]
                }
            }

            def Camera "ThumbnailCamera"
            {
                token projection = "orthographic"
            }
        }
    }
}
"""

_REVIEW = """#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)

def "ThumbnailSetup" (
    prepend references = @{base}@
    variants = {{
        string upAxis = "Z"
    }}
)
{{
    over "ThumbnailLighting"
    {{
        matrix4d xformOp:transform = ((2, 0, 0, 0), (0, 2, 0, 0), (0, 0, 2, 0), (10, 20, 30, 1))
        uniform token[] xformOpOrder = ["xformOp:transform"]
    }}
}}

def Camera "ThumbnailCamera"
{{
    token projection = "orthographic"
    matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (10, -5, 30, 1))
    uniform token[] xformOpOrder = ["xformOp:transform"]
}}
"""


def _local(stage: Usd.Stage, path: str) -> Gf.Matrix4d:
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetLocalTransformation()


class TestSaveLook(omni.kit.test.AsyncTestCase):
    """Edits on a review stage become rig-relative setup-layer opinions."""

    async def setUp(self) -> None:
        """Prepare the test fixture."""
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)
        base_folder = self.folder / "base"
        base_folder.mkdir()
        (base_folder / "gradient.png").write_bytes(b"not-a-real-png")
        self.base = base_folder / "setup.usda"
        self.base.write_text(_BASE_SETUP, encoding="utf-8")
        review_path = self.folder / "review.usda"
        review_path.write_text(_REVIEW.format(base=self.base.as_posix()), encoding="utf-8")
        self.review = Usd.Stage.Open(review_path.as_posix())

    async def tearDown(self) -> None:
        """Remove the test fixture."""
        self.review = None
        self._temp.cleanup()

    def _edit_and_save(self) -> Usd.Stage:
        key = self.review.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/Key")
        # Move the key light to rig-local (2, 0, 3); its world translation is rig scale 2 and offset (10, 20, 30).
        UsdGeom.Xformable(key).MakeMatrixXform().Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(2, 0, 3)))
        key.GetAttribute("inputs:intensity").Set(250.0)
        fill = UsdLux.SphereLight.Define(self.review, "/ThumbnailSetup/ThumbnailLighting/Fill")
        fill.CreateIntensityAttr(40.0)
        UsdGeom.Xformable(fill).AddTranslateOp().Set(Gf.Vec3d(-1, 1, 2))
        output = save_look(self.review, self.folder / "looks" / "my_look.usda", base_setup_layer=self.base)
        return Usd.Stage.Open(output.as_posix())

    async def test_save_look_stores_edited_lights_relative_to_rig(self) -> None:
        """Save look stores edited lights relative to rig."""
        look = self._edit_and_save()
        key_path = "/ThumbnailSetup/ThumbnailLighting/Key"
        self.assertTrue(Gf.IsClose(_local(look, key_path).ExtractTranslation(), Gf.Vec3d(2, 0, 3), 1e-6))
        self.assertAlmostEqual(look.GetPrimAtPath(key_path).GetAttribute("inputs:intensity").Get(), 250.0)

    async def test_save_look_keeps_added_lights(self) -> None:
        """Save look keeps added lights."""
        look = self._edit_and_save()
        fill = look.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/Fill")
        self.assertTrue(fill.IsA(UsdLux.SphereLight))
        self.assertTrue(Gf.IsClose(_local(look, fill.GetPath()).ExtractTranslation(), Gf.Vec3d(-1, 1, 2), 1e-6))

    async def test_save_look_stores_camera_direction_at_reference_distance(self) -> None:
        """Save look stores camera direction at reference distance."""
        look = self._edit_and_save()
        eye = _local(look, "/ThumbnailSetup/ThumbnailCamera").ExtractTranslation()
        # The review camera's backward (+Z) axis is world (0, -1, 0).
        self.assertTrue(Gf.IsClose(eye, Gf.Vec3d(0, -4, 0), 1e-6))

    async def test_save_look_deactivated_lights_stay_off(self) -> None:
        """Save look deactivated lights stay off."""
        self.review.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/Key").SetActive(False)
        output = save_look(self.review, self.folder / "off.usda", base_setup_layer=self.base)
        look = Usd.Stage.Open(output.as_posix())
        self.assertFalse(look.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/Key").IsActive())

    async def test_save_look_copies_referenced_files_beside_the_look(self) -> None:
        """Save look copies referenced files beside the look."""
        self._edit_and_save()
        look_layer = Sdf.Layer.FindOrOpen((self.folder / "looks" / "my_look.usda").as_posix())
        texture = look_layer.GetAttributeAtPath("/ThumbnailSetup/Environment.inputs:texture:file").default
        self.assertEqual(texture.path, "./gradient.png")
        self.assertTrue((self.folder / "looks" / "gradient.png").is_file())

    async def test_save_look_preserves_nested_light_transforms(self) -> None:
        """Keep parent transforms from being applied twice to nested lights."""
        group = UsdGeom.Xform.Define(self.review, "/ThumbnailSetup/ThumbnailLighting/Group")
        group.AddTranslateOp().Set(Gf.Vec3d(3, 0, 0))
        light = UsdLux.RectLight.Define(self.review, "/ThumbnailSetup/ThumbnailLighting/Group/Extra")
        UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(2, 0, 0))
        output = save_look(self.review, self.folder / "nested.usda", base_setup_layer=self.base)
        look = Usd.Stage.Open(str(output))
        saved = look.GetPrimAtPath(str(light.GetPath()))
        self.assertTrue(Gf.IsClose(_local(look, str(light.GetPath())).ExtractTranslation(), Gf.Vec3d(2, 0, 0), 1e-6))
        self.assertTrue(
            Gf.IsClose(
                UsdGeom.XformCache().GetLocalToWorldTransform(saved).ExtractTranslation(), Gf.Vec3d(5, 0, 0), 1e-6
            )
        )

    async def test_save_look_rejects_non_review_stage(self) -> None:
        """Save look rejects non review stage."""
        with self.assertRaises(ThumbnailError):
            save_look(Usd.Stage.CreateInMemory(), self.folder / "x.usda", base_setup_layer=self.base)


# Check the `simready` namespace first: `find_spec` on a submodule raises when its parent package is missing.
_HAS_SIMREADY = importlib.util.find_spec("simready") is not None and (
    importlib.util.find_spec("simready.thumbnail") is not None
)


@unittest.skipUnless(_HAS_SIMREADY, "simready-thumbnail is not installed")
class TestSaveLookWithSimReady(omni.kit.test.AsyncTestCase):
    """A saved look drives the SimReady review stage."""

    async def test_saved_look_round_trips_through_review_stage(self) -> None:
        """Saved look round trips through review stage."""
        with tempfile.TemporaryDirectory() as temp_dir:
            folder = Path(temp_dir)
            asset = write_asset(folder / "robot.usda")
            stub = write_capture_stub(asset, inspect_asset(asset), folder / "stub.usda", deactivate_lights=True)
            request = ThumbnailRequest(stub, resolution=Resolution(128, 128))
            review = build_review_stage(stub, request, folder / "review.usda", keep_asset_lights=False)
            stage = Usd.Stage.Open(review.layer_path.as_posix())

            camera = stage.GetPrimAtPath(review.camera_path)
            matrix = UsdGeom.Xformable(camera).GetLocalTransformation()
            turned = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 30)) * matrix
            UsdGeom.Xformable(camera).MakeMatrixXform().Set(turned)
            look = save_look(stage, folder / "look.usda", base_setup_layer=default_setup_layer())

            rebuilt = build_review_stage(
                stub,
                ThumbnailRequest(stub, resolution=Resolution(128, 128), setup_layer=look),
                folder / "review2.usda",
                keep_asset_lights=False,
            )
            rebuilt_stage = Usd.Stage.Open(rebuilt.layer_path.as_posix())
            new_camera = rebuilt_stage.GetPrimAtPath(rebuilt.camera_path)
            expected = Gf.Vec3d(*turned.GetRow3(2)).GetNormalized()
            actual = Gf.Vec3d(*UsdGeom.Xformable(new_camera).GetLocalTransformation().GetRow3(2)).GetNormalized()
            self.assertTrue(Gf.IsClose(actual, expected, 1e-4), f"{actual} != {expected}")


class TestLookTextureNames(omni.kit.test.AsyncTestCase):
    async def test_distinct_textures_and_existing_files_are_preserved(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            output = root / "saved"
            output.mkdir()
            (output / "texture.png").write_bytes(b"existing look")
            base = Sdf.Layer.CreateNew(str(root / "base.usda"))
            prim = Sdf.CreatePrimInLayer(base, "/Setup")
            for name, contents in (("a", b"first"), ("b", b"second")):
                source = root / name / "texture.png"
                source.parent.mkdir()
                source.write_bytes(contents)
                attr = Sdf.AttributeSpec(prim, name, Sdf.ValueTypeNames.Asset)
                attr.default = Sdf.AssetPath(f"{name}/texture.png")
            layer = Sdf.Layer.CreateAnonymous()
            layer.TransferContent(base)
            _localize_asset_paths(layer, base, output)
            saved = layer.GetPrimAtPath("/Setup")
            self.assertNotEqual(saved.attributes["a"].default.path, saved.attributes["b"].default.path)
            self.assertEqual((output / saved.attributes["a"].default.path).read_bytes(), b"first")
            self.assertEqual((output / saved.attributes["b"].default.path).read_bytes(), b"second")
            self.assertEqual((output / "texture.png").read_bytes(), b"existing look")
