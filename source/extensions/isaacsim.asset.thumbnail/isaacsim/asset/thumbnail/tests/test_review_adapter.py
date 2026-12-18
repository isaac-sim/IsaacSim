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

"""Verify the SimReady review-stage adapter.

These tests need `simready-thumbnail`, which this extension bundles, and are skipped when it is not installed.
"""

from __future__ import annotations

import importlib.util
import tempfile
import unittest
from dataclasses import replace
from importlib import metadata
from pathlib import Path
from unittest import mock

import numpy as np
import omni.kit.test
from isaacsim.asset.thumbnail import (
    SUPPORTED_SIMREADY_THUMBNAIL_VERSION,
    Background,
    Resolution,
    ThumbnailError,
    ThumbnailRequest,
    build_review_stage,
    inspect_asset,
    matte_transparent,
    update_review_stage,
    write_capture_stub,
)
from isaacsim.asset.thumbnail.tests._fixtures import write_asset
from pxr import Gf, Usd, UsdGeom

_HAS_SIMREADY = importlib.util.find_spec("simready") is not None and (
    importlib.util.find_spec("simready.thumbnail") is not None
)


class TestReviewAdapterVersionGuard(omni.kit.test.AsyncTestCase):
    """Version checks run without SimReady installed."""

    async def test_build_review_stage_rejects_unsupported_version(self) -> None:
        """Build review stage rejects unsupported version."""
        with (
            mock.patch.object(metadata, "version", return_value="2099.1.0"),
            self.assertRaisesRegex(ThumbnailError, "not supported"),
        ):
            build_review_stage(
                Path("stub.usda"), ThumbnailRequest(Path("a.usd")), Path("r.usda"), keep_asset_lights=False
            )


@unittest.skipUnless(_HAS_SIMREADY, "simready-thumbnail is not installed")
class TestReviewAdapter(omni.kit.test.AsyncTestCase):
    """Real SimReady review stages."""

    async def setUp(self) -> None:
        """Prepare the test fixture."""
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)
        asset = write_asset(self.folder / "robot.usda", stray_ground=True, dome_light=True)
        self.stub = write_capture_stub(asset, inspect_asset(asset), self.folder / "stub.usda", deactivate_lights=True)

    async def tearDown(self) -> None:
        """Remove the test fixture."""
        self._temp.cleanup()

    def _elongated_review(self, *, proxy: bool = False) -> tuple:
        path = self.folder / "elongated.usda"
        asset = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageUpAxis(asset, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(asset, 1)
        root = UsdGeom.Xform.Define(asset, "/Robot")
        asset.SetDefaultPrim(root.GetPrim())
        mesh = UsdGeom.Mesh.Define(asset, "/Robot/Body")
        mesh.CreatePointsAttr([Gf.Vec3f(x, y, z) for x in (-4, 4) for y in (-0.1, 0.1) for z in (0, 0.2)])
        mesh.CreateFaceVertexCountsAttr([4] * 6)
        mesh.CreateFaceVertexIndicesAttr([0, 1, 3, 2, 4, 6, 7, 5, 0, 4, 5, 1, 2, 3, 7, 6, 0, 2, 6, 4, 1, 5, 7, 3])
        if proxy:
            mesh.CreatePurposeAttr(UsdGeom.Tokens.proxy)
        asset.GetRootLayer().Save()
        stub = write_capture_stub(path, inspect_asset(path), self.folder / "long_stub.usda", deactivate_lights=True)
        request = ThumbnailRequest(path, resolution=Resolution(1024, 256))
        review = build_review_stage(stub, request, self.folder / "long_review.usda", keep_asset_lights=True)
        return Usd.Stage.Open(str(review.layer_path)), review, request

    def _projected_fill(self, stage: Usd.Stage) -> float:
        camera = UsdGeom.Camera(stage.GetPrimAtPath("/ThumbnailCamera"))
        inverse = UsdGeom.Xformable(camera).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
        mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/World/Asset/Body"))
        world = UsdGeom.Xformable(mesh).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        points = [inverse.Transform(world.Transform(Gf.Vec3d(p))) for p in mesh.GetPointsAttr().Get()]
        apertures = (camera.GetHorizontalApertureAttr().Get(), camera.GetVerticalApertureAttr().Get())
        return max((max(p[i] for p in points) - min(p[i] for p in points)) / (a / 10) for i, a in enumerate(apertures))

    async def test_live_aspect_changes_preserve_fill_and_camera_edits(self) -> None:
        stage, review, request = self._elongated_review()
        camera = UsdGeom.Camera(stage.GetPrimAtPath(review.camera_path))
        pose = UsdGeom.Xformable(camera).GetOrderedXformOps()[0]
        edited = pose.Get() * Gf.Matrix4d().SetTranslate(Gf.Vec3d(0.03, 0.01, 0))
        pose.Set(edited)
        # Keep the user's manual zoom as well as the camera pose.
        for attribute in (camera.GetHorizontalApertureAttr(), camera.GetVerticalApertureAttr()):
            attribute.Set(attribute.Get() * 1.5)
        self.assertAlmostEqual(self._projected_fill(stage), 0.6, places=5)
        for size in (Resolution(256, 256), Resolution(256, 1024), Resolution(1024, 256)):
            with self.subTest(size=size):
                updated = replace(request, resolution=size)
                review = update_review_stage(stage, review, request, updated)
                self.assertAlmostEqual(self._projected_fill(stage), 0.6, places=5)
                self.assertEqual(pose.Get(), edited)
                request = updated
        updated = replace(request, resolution=Resolution(256, 256), fill_percent=45)
        update_review_stage(stage, review, request, updated)
        self.assertAlmostEqual(self._projected_fill(stage), 0.3, places=5)

    async def test_live_proxy_geometry_keeps_ground_beneath_asset(self) -> None:
        stage, review, request = self._elongated_review(proxy=True)
        for updated in (replace(request, fill_percent=60), replace(request, background=Background.LIGHT)):
            review = update_review_stage(stage, review, request, updated)
            points = np.asarray(stage.GetPrimAtPath("/SimReadyGroundPlane").GetAttribute("points").Get())
            self.assertTrue(np.isfinite(points).all())
            self.assertLess(np.abs(points).max(), 100)
            np.testing.assert_allclose(points[:, 2], -0.008, atol=1e-6)
            request = updated

    async def test_live_empty_bounds_leave_scene_unchanged(self) -> None:
        stage, review, request = self._elongated_review()
        stage.GetPrimAtPath("/World/Asset/Body").SetActive(False)
        before = stage.GetRootLayer().ExportToString()
        with self.assertRaises(ThumbnailError):
            update_review_stage(stage, review, request, replace(request, fill_percent=60))
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    async def test_installed_version_is_the_supported_one(self) -> None:
        """Installed version is the supported one, as seen by the version guard (also inside Kit)."""
        from isaacsim.asset.thumbnail.impl import review as review_impl

        self.assertEqual(review_impl._installed_version(), SUPPORTED_SIMREADY_THUMBNAIL_VERSION)

    async def test_build_review_stage_writes_composable_stage_with_camera(self) -> None:
        """Build review stage writes composable stage with camera."""
        request = ThumbnailRequest(self.stub, resolution=Resolution(640, 360))
        review = build_review_stage(self.stub, request, self.folder / "review.usda", keep_asset_lights=False)
        stage = Usd.Stage.Open(review.layer_path.as_posix())
        self.assertTrue(stage.GetPrimAtPath(review.camera_path).IsValid())
        self.assertTrue(stage.GetPrimAtPath("/World/Asset/Body").IsValid())
        self.assertFalse(review.transparent)

    async def test_build_review_stage_marks_transparent_and_matte_returns_rgba(self) -> None:
        """Build review stage marks transparent and matte returns rgba."""
        request = ThumbnailRequest(self.stub, background=Background.TRANSPARENT)
        review = build_review_stage(self.stub, request, self.folder / "review.usda", keep_asset_lights=False)
        self.assertTrue(review.transparent)
        plate = int(round(review.plate_srgb * 255))
        image = np.full((32, 32, 3), plate, dtype=np.uint8)
        image[8:24, 8:24] = 40
        rgba = matte_transparent(image, review.plate_srgb)
        self.assertEqual(rgba.shape, (32, 32, 4))
        self.assertEqual(int(rgba[0, 0, 3]), 0)
        self.assertEqual(int(rgba[16, 16, 3]), 255)


class TestNativeAlpha(omni.kit.test.AsyncTestCase):
    async def test_preserves_fully_opaque_white_closeup(self) -> None:
        pixels = np.full((16, 16, 4), 240, dtype=np.uint8)
        pixels[..., 3] = 255
        np.testing.assert_array_equal(matte_transparent(pixels, 240 / 255), pixels)

    async def test_preserves_coverage_without_color_keying_white_geometry(self) -> None:
        pixels = np.full((16, 16, 4), 240, dtype=np.uint8)
        pixels[..., 3] = 0
        pixels[4:12, 4:12, 3] = 255
        pixels[6:8, 6:8, 3] = 0  # Enclosed hole with the same RGB as the white asset.
        pixels[4, 4, 3] = 128
        result = matte_transparent(pixels, 240 / 255)
        np.testing.assert_array_equal(result, pixels)
