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

"""Empty-image detection for rendered thumbnails."""

from __future__ import annotations

import numpy as np
from isaacsim.asset.thumbnail.impl.models import DEFAULT_FILL_PERCENT, MAX_FILL_PERCENT, Background, ImageCheck

__all__ = ["ALPHA_THRESHOLD", "EDGE_THRESHOLD", "MIN_COVERAGE", "MIN_EXTENT", "check_image"]

#: Minimum coverage at the default fill and 256-pixel resolution; scaled for the requested fill and image size.
MIN_COVERAGE = 0.01
_REFERENCE_RESOLUTION = 256
#: Minimum longest side of the bounding box of those pixels, as a share of the frame.
MIN_EXTENT = 0.25
#: Luma step between neighboring pixels, in 8-bit units, that counts as an edge.
EDGE_THRESHOLD = 12
#: Alpha value, in 8-bit units, above which a pixel counts as asset.
ALPHA_THRESHOLD = 8


def check_image(
    pixels: np.ndarray, background: Background, *, fill_percent: float = DEFAULT_FILL_PERCENT
) -> ImageCheck:
    """Decide whether a rendered thumbnail shows a visible asset.

    Transparent images are judged by alpha coverage. Dark and light plates carry a smooth gradient and vignette, so
    color distance from the border is unreliable; they are judged by edge density instead, because a smooth backdrop
    has almost no edges and a rendered asset has many. Thresholds account for requested fill and the number of
    pixels along an opaque asset's edges at the output resolution.

    Args:
        pixels: Image as an `(height, width, 3)` RGB or `(height, width, 4)` RGBA `uint8` array.
        background: Background the image was rendered with.
        fill_percent: Requested share of the frame filled by the asset, from 1 to 90.

    Returns:
        Coverage, extent and the pass decision.

    Raises:
        ValueError: If `pixels` is not an 8-bit RGB or RGBA image, a transparent check receives no alpha channel,
            or `fill_percent` is outside 1-90.

    Example:

        .. code-block:: python

            import numpy as np
            from isaacsim.asset.thumbnail import Background, check_image

            image = np.zeros((256, 256, 4), dtype=np.uint8)
            check = check_image(image, Background.TRANSPARENT)
            assert not check.passed
    """
    image = np.asarray(pixels)
    if image.ndim != 3 or image.shape[2] not in (3, 4) or image.dtype != np.uint8:
        raise ValueError(f"Expected an (H, W, 3|4) uint8 image, got shape {image.shape} and dtype {image.dtype}")

    if not 1.0 <= float(fill_percent) <= MAX_FILL_PERCENT:
        raise ValueError(f"Thumbnail fill_percent must be in [1, {MAX_FILL_PERCENT:g}], got {fill_percent!r}")
    fill_scale = float(fill_percent) / DEFAULT_FILL_PERCENT
    if background is Background.TRANSPARENT:
        if image.shape[2] != 4:
            raise ValueError("A transparent thumbnail check needs an RGBA image")
        mask = image[..., 3] > ALPHA_THRESHOLD
        minimum_coverage = MIN_COVERAGE * fill_scale**2
    else:
        minimum_coverage = MIN_COVERAGE * fill_scale * _REFERENCE_RESOLUTION / max(image.shape[:2])
        luma = image[..., :3].astype(np.int16).mean(axis=2)
        mask = np.zeros(luma.shape, dtype=bool)
        mask[:, 1:] |= np.abs(np.diff(luma, axis=1)) > EDGE_THRESHOLD
        mask[1:, :] |= np.abs(np.diff(luma, axis=0)) > EDGE_THRESHOLD

    coverage = float(mask.mean())
    if mask.any():
        rows, cols = np.nonzero(mask)
        extent = max(int(rows.max() - rows.min()) + 1, int(cols.max() - cols.min()) + 1) / max(mask.shape)
    else:
        extent = 0.0
    passed = coverage >= minimum_coverage and extent >= MIN_EXTENT * fill_scale
    return ImageCheck(passed=passed, coverage=round(coverage, 4), extent=round(float(extent), 3))
