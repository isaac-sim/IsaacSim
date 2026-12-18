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

"""Verify the pipeline's capture, retry and failure behavior with a fake renderer."""

from __future__ import annotations

import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np
import omni.kit.test
from isaacsim.asset.thumbnail import (
    Background,
    CaptureError,
    Resolution,
    ReviewStage,
    ThumbnailError,
    ThumbnailRequest,
    ThumbnailResult,
    ThumbnailStatus,
    generate_thumbnail,
)
from isaacsim.asset.thumbnail.impl import pipeline
from isaacsim.asset.thumbnail.tests._fixtures import gradient_plate, plate_with_asset, write_asset
from pxr import Usd


class _FakeRenderer:
    """Records review stages and returns scripted images."""

    def __init__(self, images: list[np.ndarray | Exception]) -> None:
        self.images = list(images)
        self.reviews: list[ReviewStage] = []

    async def __call__(self, review: ReviewStage, width: int, height: int) -> np.ndarray:
        """Record the review stage and return the next scripted image."""
        self.reviews.append(review)
        item = self.images.pop(0)
        if isinstance(item, Exception):
            raise item
        return item


def _fake_builder(stub: Path, request: ThumbnailRequest, review_path: Path, *, keep_asset_lights: bool) -> ReviewStage:
    review_path.write_text(f"#usda 1.0\n# stub={stub} keep_lights={keep_asset_lights}\n", encoding="utf-8")
    return ReviewStage(
        layer_path=review_path,
        camera_path="/ThumbnailCamera",
        transparent=request.background is Background.TRANSPARENT,
        plate_srgb=0.94,
    )


def _fake_matte(pixels: np.ndarray, plate_srgb: float) -> np.ndarray:
    rgb = np.asarray(pixels)[..., :3]
    alpha = (np.abs(rgb.astype(np.int16) - 30).max(axis=2) > 40).astype(np.uint8) * 255
    return np.dstack([rgb, alpha])


_HAS_PILLOW = importlib.util.find_spec("PIL") is not None


class TestGenerateThumbnail(omni.kit.test.AsyncTestCase):
    """End-to-end pipeline behavior; PNG saving is recorded instead of written so Pillow is not needed."""

    async def setUp(self) -> None:
        """Prepare the test fixture."""
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)
        self.saved: dict[Path, np.ndarray] = {}
        patcher = mock.patch.object(pipeline, "_save_png", lambda pixels, path: self.saved.__setitem__(path, pixels))
        patcher.start()
        self.addCleanup(patcher.stop)

    async def tearDown(self) -> None:
        """Remove the test fixture."""
        self._temp.cleanup()

    def _written(self) -> list[Path]:
        return sorted(self.saved)

    async def _run(self, request: ThumbnailRequest, renderer: _FakeRenderer) -> ThumbnailResult:
        return await generate_thumbnail(
            request,
            renderer,
            work_dir=self.folder / "work",
            review_builder=_fake_builder,
            matte=_fake_matte,
        )

    async def test_generate_thumbnail_writes_default_path_on_first_success(self) -> None:
        """Generate thumbnail writes default path on first success."""
        asset = write_asset(self.folder / "robot.usda")
        renderer = _FakeRenderer([plate_with_asset(64, 64)])
        result = await self._run(ThumbnailRequest(asset, resolution=Resolution(64, 64)), renderer)
        self.assertIs(result.status, ThumbnailStatus.CAPTURED)
        self.assertEqual(result.output_path, self.folder / ".thumbs" / "64x64" / "robot.usda.png")
        self.assertEqual(self._written(), [result.output_path])
        self.assertEqual(len(result.attempts), 1)
        self.assertFalse(result.attempts[0].keep_asset_lights)

    async def test_generate_thumbnail_renders_stub_without_stray_prims(self) -> None:
        """Generate thumbnail renders stub without stray prims."""
        asset = write_asset(self.folder / "robot.usda", stray_ground=True)
        await self._run(ThumbnailRequest(asset, resolution=Resolution(64, 64)), _FakeRenderer([plate_with_asset()]))
        stub = Usd.Stage.Open((self.folder / "work" / "stub_lights_off.usda").as_posix())
        self.assertFalse(stub.GetPrimAtPath("/World").IsValid())

    async def test_generate_thumbnail_retries_with_asset_lights_after_empty_image(self) -> None:
        """Generate thumbnail retries with asset lights after empty image."""
        asset = write_asset(self.folder / "robot.usda", dome_light=True)
        renderer = _FakeRenderer([gradient_plate(), plate_with_asset()])
        result = await self._run(ThumbnailRequest(asset, resolution=Resolution(64, 64)), renderer)
        self.assertIs(result.status, ThumbnailStatus.CAPTURED)
        self.assertEqual([attempt.keep_asset_lights for attempt in result.attempts], [False, True])
        self.assertIn("keeping the asset's lights", result.message)
        self.assertEqual(len(self._written()), 1)

    async def test_generate_thumbnail_does_not_retry_without_lights(self) -> None:
        """Generate thumbnail does not retry without lights."""
        asset = write_asset(self.folder / "robot.usda", stray_ground=True)
        renderer = _FakeRenderer([gradient_plate()])
        result = await self._run(ThumbnailRequest(asset, resolution=Resolution(64, 64)), renderer)
        self.assertIs(result.status, ThumbnailStatus.FAILED)
        self.assertEqual(len(result.attempts), 1)
        self.assertIn("no visible asset", result.message)
        self.assertIn("/World", result.message)
        self.assertEqual(self._written(), [])

    async def test_generate_thumbnail_reports_renderer_errors(self) -> None:
        """Generate thumbnail reports renderer errors."""
        asset = write_asset(self.folder / "robot.usda")
        renderer = _FakeRenderer([CaptureError("no LdrColor frames")])
        result = await self._run(ThumbnailRequest(asset, resolution=Resolution(64, 64)), renderer)
        self.assertIs(result.status, ThumbnailStatus.FAILED)
        self.assertIn("no LdrColor frames", result.message)
        self.assertEqual(self._written(), [])

    async def test_generate_thumbnail_rejects_wrong_image_size(self) -> None:
        """Generate thumbnail rejects wrong image size."""
        asset = write_asset(self.folder / "robot.usda")
        renderer = _FakeRenderer([plate_with_asset(32, 32)])
        result = await self._run(ThumbnailRequest(asset, resolution=Resolution(64, 64)), renderer)
        self.assertIs(result.status, ThumbnailStatus.FAILED)
        self.assertIn("expected 64x64", result.message)

    async def test_generate_thumbnail_mattes_transparent_backgrounds(self) -> None:
        """Generate thumbnail mattes transparent backgrounds."""
        asset = write_asset(self.folder / "robot.usda")
        request = ThumbnailRequest(asset, resolution=Resolution(64, 64), background=Background.TRANSPARENT)
        result = await self._run(request, _FakeRenderer([plate_with_asset()]))
        self.assertIs(result.status, ThumbnailStatus.CAPTURED)
        self.assertEqual(result.output_path.name, "robot.usda_transparent.png")
        self.assertEqual(self.saved[result.output_path].shape, (64, 64, 4))

    async def test_generate_thumbnail_honors_explicit_output_path_and_keep_lights(self) -> None:
        """Generate thumbnail honors explicit output path and keep lights."""
        asset = write_asset(self.folder / "robot.usda", dome_light=True)
        target = self.folder / "custom" / "shot.png"
        renderer = _FakeRenderer([plate_with_asset()])
        result = await self._run(
            ThumbnailRequest(asset, resolution=Resolution(64, 64), output_path=target, keep_asset_lights=True),
            renderer,
        )
        self.assertEqual(result.output_path, target)
        self.assertEqual([attempt.keep_asset_lights for attempt in result.attempts], [True])

    async def test_generate_thumbnail_fails_cleanly_for_unreadable_asset(self) -> None:
        """Generate thumbnail fails cleanly for unreadable asset."""
        result = await self._run(ThumbnailRequest(self.folder / "missing.usd"), _FakeRenderer([]))
        self.assertIs(result.status, ThumbnailStatus.FAILED)
        self.assertIsNone(result.report)
        self.assertIn("not found", result.message)

    async def test_generate_thumbnail_saves_unchecked_preview_without_light_retry(self) -> None:
        """Write preview pixels as captured when interactive validation is disabled."""
        asset = write_asset(self.folder / "robot.usda", dome_light=True)
        renderer = _FakeRenderer([gradient_plate()])
        request = ThumbnailRequest(asset, resolution=Resolution(64, 64), validate_image=False)
        result = await self._run(request, renderer)
        self.assertIs(result.status, ThumbnailStatus.CAPTURED)
        self.assertEqual(len(result.attempts), 1)
        self.assertIsNone(result.attempts[0].check)
        self.assertEqual(self._written(), [result.output_path])

    async def test_generate_thumbnail_passes_fill_to_validation(self) -> None:
        """Validate an automated thumbnail at its requested fill."""
        asset = write_asset(self.folder / "robot.usda")
        pixels = np.full((256, 256, 3), 30, dtype=np.uint8)
        pixels[103:153, 103:153] = 180
        request = ThumbnailRequest(asset, background=Background.TRANSPARENT, fill_percent=20)
        result = await self._run(request, _FakeRenderer([pixels]))
        self.assertIs(result.status, ThumbnailStatus.CAPTURED)

    async def test_generate_thumbnail_reports_review_builder_errors(self) -> None:
        """Generate thumbnail reports review builder errors."""
        asset = write_asset(self.folder / "robot.usda")

        def failing_builder(*_args: object, **_kwargs: object) -> ReviewStage:
            raise ThumbnailError("simready-thumbnail==2026.8.0 is required")

        result = await generate_thumbnail(ThumbnailRequest(asset), _FakeRenderer([]), review_builder=failing_builder)
        self.assertIs(result.status, ThumbnailStatus.FAILED)
        self.assertIn("simready-thumbnail", result.message)


@unittest.skipUnless(_HAS_PILLOW, "Pillow is not installed")
class TestSavePng(omni.kit.test.AsyncTestCase):
    """The PNG writer used by the pipeline."""

    async def test_save_png_writes_rgb_and_rgba_and_creates_folders(self) -> None:
        """Save png writes rgb and rgba and creates folders."""
        from PIL import Image

        with tempfile.TemporaryDirectory() as temp:
            for channels, mode in ((3, "RGB"), (4, "RGBA")):
                path = Path(temp) / ".thumbs" / "8x4" / f"image{channels}.png"
                pipeline._save_png(np.zeros((4, 8, channels), dtype=np.uint8), path)
                with Image.open(path) as image:
                    self.assertEqual((image.size, image.mode), ((8, 4), mode))
