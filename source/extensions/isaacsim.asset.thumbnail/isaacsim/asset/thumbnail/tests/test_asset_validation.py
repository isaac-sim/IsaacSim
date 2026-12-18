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

"""Verify asset preflight, the capture stub and the empty-image check."""

from __future__ import annotations

import tempfile
from pathlib import Path

import numpy as np
import omni.kit.test
from isaacsim.asset.thumbnail import (
    STUB_PRIM_PATH,
    Background,
    ThumbnailError,
    check_image,
    inspect_asset,
    write_capture_stub,
)
from isaacsim.asset.thumbnail.tests._fixtures import gradient_plate, plate_with_asset, write_asset
from pxr import Usd, UsdGeom, UsdLux


class TestInspectAsset(omni.kit.test.AsyncTestCase):
    """Preflight facts."""

    async def setUp(self) -> None:
        """Prepare the test fixture."""
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)

    async def tearDown(self) -> None:
        """Remove the test fixture."""
        self._temp.cleanup()

    async def test_inspect_asset_reports_stray_root_prims_and_lights(self) -> None:
        """Inspect asset reports stray root prims and lights."""
        asset = write_asset(self.folder / "robot.usda", stray_ground=True, dome_light=True)
        report = inspect_asset(asset)
        self.assertEqual(report.default_prim, "/Robot")
        self.assertEqual(report.up_axis, "Z")
        self.assertEqual(report.meters_per_unit, 1.0)
        self.assertEqual(report.stray_root_prims, ("/World",))
        self.assertEqual(report.light_prims, ("/Robot/Lights/Dome",))

    async def test_inspect_asset_rejects_missing_default_prim(self) -> None:
        """Inspect asset rejects missing default prim."""
        asset = write_asset(self.folder / "robot.usda", default_prim=False)
        with self.assertRaisesRegex(ThumbnailError, "no default prim"):
            inspect_asset(asset)

    async def test_inspect_asset_rejects_missing_and_unreadable_files(self) -> None:
        """Inspect asset rejects missing and unreadable files."""
        with self.assertRaisesRegex(ThumbnailError, "not found"):
            inspect_asset(self.folder / "missing.usd")
        broken = self.folder / "broken.usda"
        broken.write_text("this is not usd", encoding="utf-8")
        with self.assertRaises(ThumbnailError):
            inspect_asset(broken)


class TestCaptureStub(omni.kit.test.AsyncTestCase):
    """The stub composes only the default prim and can deactivate lights."""

    async def setUp(self) -> None:
        """Prepare the test fixture."""
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)
        self.asset = write_asset(self.folder / "robot.usda", stray_ground=True, dome_light=True)
        self.report = inspect_asset(self.asset)

    async def tearDown(self) -> None:
        """Remove the test fixture."""
        self._temp.cleanup()

    def _open_stub(self, deactivate_lights: bool) -> Usd.Stage:
        stub = write_capture_stub(
            self.asset, self.report, self.folder / "stub.usda", deactivate_lights=deactivate_lights
        )
        return Usd.Stage.Open(stub.as_posix())

    async def test_stub_drops_stray_root_prims_and_copies_stage_metrics(self) -> None:
        """Stub drops stray root prims and copies stage metrics."""
        stage = self._open_stub(deactivate_lights=False)
        self.assertEqual(str(stage.GetDefaultPrim().GetPath()), STUB_PRIM_PATH)
        self.assertTrue(stage.GetPrimAtPath(f"{STUB_PRIM_PATH}/Body").IsValid())
        self.assertFalse(stage.GetPrimAtPath("/World").IsValid())
        self.assertEqual(UsdGeom.GetStageUpAxis(stage), "Z")
        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1.0)

    async def test_stub_deactivates_asset_lights_only_when_asked(self) -> None:
        """Stub deactivates asset lights only when asked."""
        light = f"{STUB_PRIM_PATH}/Lights/Dome"
        # Both stubs are written to the same path, so this also checks that a rewritten stub is reloaded instead of
        # served stale from USD's layer registry. Keep each stage alive while its prim is inspected.
        lights_off = self._open_stub(deactivate_lights=True)
        self.assertFalse(lights_off.GetPrimAtPath(light).IsActive())
        lights_on = self._open_stub(deactivate_lights=False)
        self.assertTrue(lights_on.GetPrimAtPath(light).IsActive())

    async def test_inspect_stub_sees_no_stray_prims(self) -> None:
        """Inspect stub sees no stray prims."""
        stub = write_capture_stub(self.asset, self.report, self.folder / "stub.usda", deactivate_lights=True)
        report = inspect_asset(stub)
        self.assertEqual(report.stray_root_prims, ())
        self.assertEqual(report.light_prims, ())

    async def test_stub_preserves_geometric_default_prim_types(self) -> None:
        """Keep a geometric default prim renderable in the capture stub."""
        for schema in (UsdGeom.Cube, UsdGeom.Mesh, UsdGeom.Sphere):
            with self.subTest(schema=schema.__name__):
                asset = self.folder / f"{schema.__name__}.usda"
                source = Usd.Stage.CreateNew(str(asset))
                geometry = schema.Define(source, "/Geometry")
                source.SetDefaultPrim(geometry.GetPrim())
                source.GetRootLayer().Save()
                stub = write_capture_stub(
                    asset, inspect_asset(asset), self.folder / f"{schema.__name__}_stub.usda", deactivate_lights=True
                )
                stage = Usd.Stage.Open(str(stub))
                self.assertTrue(stage.GetDefaultPrim().IsA(schema))

    async def test_stub_deactivates_lights_inside_nested_instances_without_editing_source(self) -> None:
        """De-instance only the disposable stub when suppressing nested instance lights."""
        part_path = self.folder / "part.usda"
        part = Usd.Stage.CreateNew(str(part_path))
        part.SetDefaultPrim(UsdGeom.Xform.Define(part, "/Part").GetPrim())
        UsdLux.DomeLight.Define(part, "/Part/Light")
        part.GetRootLayer().Save()
        assembly_path = self.folder / "assembly.usda"
        assembly = Usd.Stage.CreateNew(str(assembly_path))
        assembly.SetDefaultPrim(UsdGeom.Xform.Define(assembly, "/Assembly").GetPrim())
        nested = assembly.DefinePrim("/Assembly/Nested")
        nested.GetReferences().AddReference(str(part_path))
        nested.SetInstanceable(True)
        assembly.GetRootLayer().Save()
        asset = self.folder / "instanced_robot.usda"
        source = Usd.Stage.CreateNew(str(asset))
        source.SetDefaultPrim(UsdGeom.Xform.Define(source, "/Robot").GetPrim())
        instance = source.DefinePrim("/Robot/Lighting")
        instance.GetReferences().AddReference(str(assembly_path))
        instance.SetInstanceable(True)
        source.GetRootLayer().Save()
        report = inspect_asset(asset)
        self.assertEqual(report.light_prims, ("/Robot/Lighting/Nested/Light",))
        for deactivate in (True, False):
            stub = write_capture_stub(
                asset, report, self.folder / f"instance_stub_{deactivate}.usda", deactivate_lights=deactivate
            )
            stage = Usd.Stage.Open(str(stub))
            self.assertEqual(stage.GetPrimAtPath("/Asset/Lighting/Nested/Light").IsActive(), not deactivate)
            self.assertEqual(stage.GetPrimAtPath("/Asset/Lighting").IsInstance(), not deactivate)
        self.assertTrue(source.GetPrimAtPath("/Robot/Lighting").IsInstance())
        self.assertTrue(source.GetPrimAtPath("/Robot/Lighting/Nested/Light").IsActive())
        self.assertFalse(source.GetRootLayer().dirty)


class TestCheckImage(omni.kit.test.AsyncTestCase):
    """Empty-image detection."""

    async def test_check_image_fails_smooth_empty_plates(self) -> None:
        """Check image fails smooth empty plates."""
        for background in (Background.DARK, Background.LIGHT):
            with self.subTest(background=background):
                self.assertFalse(check_image(gradient_plate(), background).passed)

    async def test_check_image_passes_visible_asset_on_plate(self) -> None:
        """Check image passes visible asset on plate."""
        check = check_image(plate_with_asset(), Background.DARK)
        self.assertTrue(check.passed)
        self.assertGreater(check.coverage, 0.01)

    async def test_check_image_uses_alpha_for_transparent_backgrounds(self) -> None:
        """Check image uses alpha for transparent backgrounds."""
        empty = np.zeros((64, 64, 4), dtype=np.uint8)
        filled = empty.copy()
        filled[16:48, 16:48, 3] = 255
        self.assertFalse(check_image(empty, Background.TRANSPARENT).passed)
        self.assertTrue(check_image(filled, Background.TRANSPARENT).passed)

    async def test_check_image_fails_asset_shrunk_to_a_few_pixels(self) -> None:
        """Check image fails asset shrunk to a few pixels."""
        tiny = np.zeros((256, 256, 4), dtype=np.uint8)
        tiny[128:131, 128:131, 3] = 255
        self.assertFalse(check_image(tiny, Background.TRANSPARENT).passed)

    async def test_check_image_accepts_large_solid_assets(self) -> None:
        """Apply the same visible-asset decision at supported output sizes."""
        for size in (256, 512, 1024):
            with self.subTest(size=size):
                image = np.full((size, size, 3), 30, dtype=np.uint8)
                lo, hi = size // 20, size - size // 20
                image[lo:hi, lo:hi] = 180
                self.assertTrue(check_image(image, Background.DARK).passed)
                self.assertFalse(check_image(np.full_like(image, 30), Background.DARK).passed)

    async def test_check_image_respects_requested_small_fill(self) -> None:
        """Accept correctly framed small assets while still rejecting empty images."""
        for fill in (1.0, 10.0, 20.0):
            with self.subTest(fill=fill):
                image = np.zeros((256, 256, 4), dtype=np.uint8)
                side = max(1, round(256 * fill / 100))
                lo = (256 - side) // 2
                image[lo : lo + side, lo : lo + side, 3] = 255
                self.assertTrue(check_image(image, Background.TRANSPARENT, fill_percent=fill).passed)
                self.assertFalse(check_image(np.zeros_like(image), Background.TRANSPARENT, fill_percent=fill).passed)

    async def test_check_image_rejects_invalid_inputs(self) -> None:
        """Check image rejects invalid inputs."""
        with self.assertRaises(ValueError):
            check_image(np.zeros((8, 8), dtype=np.uint8), Background.DARK)
        with self.assertRaises(ValueError):
            check_image(np.zeros((8, 8, 3), dtype=np.float32), Background.DARK)
        with self.assertRaises(ValueError):
            check_image(np.zeros((8, 8, 3), dtype=np.uint8), Background.TRANSPARENT)
