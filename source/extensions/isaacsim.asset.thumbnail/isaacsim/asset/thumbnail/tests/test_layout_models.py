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

"""Verify output naming, request validation."""

from __future__ import annotations

from pathlib import Path

import omni.kit.test
from isaacsim.asset.thumbnail import Background, Resolution, ThumbnailRequest, compute_output_path


class TestOutputLayout(omni.kit.test.AsyncTestCase):
    """`.thumbs/<W>x<H>/` naming."""

    async def test_compute_output_path_names_folder_after_real_size(self) -> None:
        """Compute output path names folder after real size."""
        asset = Path("assets/robot.usd").absolute()
        path = compute_output_path(asset, Resolution(640, 360), Background.DARK)
        self.assertEqual(path, asset.parent / ".thumbs" / "640x360" / "robot.usd.png")

    async def test_compute_output_path_suffixes_non_dark_backgrounds(self) -> None:
        """Compute output path suffixes non dark backgrounds."""
        light = compute_output_path(Path("/a/b.usda"), Resolution(256, 256), Background.LIGHT)
        transparent = compute_output_path(Path("/a/b.usda"), Resolution(256, 256), Background.TRANSPARENT)
        self.assertEqual(light.name, "b.usda_light.png")
        self.assertEqual(transparent.name, "b.usda_transparent.png")

    async def test_compute_output_path_is_absolute_for_relative_assets(self) -> None:
        """Compute output path is absolute for relative assets."""
        self.assertTrue(compute_output_path(Path("robot.usd"), Resolution(256, 256), Background.DARK).is_absolute())


class TestRequestValidation(omni.kit.test.AsyncTestCase):
    """Bounds on size and fill."""

    async def test_resolution_rejects_out_of_range_sizes(self) -> None:
        """Resolution rejects out of range sizes."""
        for width, height in ((0, 256), (256, 15), (4097, 256), (256.0, 256)):
            with self.subTest(width=width, height=height), self.assertRaises(ValueError):
                Resolution(width, height)  # type: ignore[arg-type]

    async def test_request_rejects_fill_above_ninety_percent(self) -> None:
        """Request rejects fill above ninety percent."""
        with self.assertRaises(ValueError):
            ThumbnailRequest(Path("robot.usd"), fill_percent=95.0)

    async def test_request_defaults_to_256_dark(self) -> None:
        """Request defaults to 256 dark."""
        request = ThumbnailRequest(Path("robot.usd"))
        self.assertEqual(request.resolution, Resolution(256, 256))
        self.assertIs(request.background, Background.DARK)
