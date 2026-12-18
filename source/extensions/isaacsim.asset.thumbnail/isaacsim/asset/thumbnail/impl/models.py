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

"""Data model shared by the thumbnail pipeline and its hosts."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path

__all__ = [
    "AssetReport",
    "Background",
    "CaptureAttempt",
    "CaptureError",
    "ImageCheck",
    "Resolution",
    "ReviewStage",
    "ThumbnailError",
    "ThumbnailRequest",
    "ThumbnailResult",
    "ThumbnailStatus",
]

MIN_RESOLUTION = 16
MAX_RESOLUTION = 4096
# Match simready-thumbnail's DEFAULT_THUMBNAIL_FILL_PERCENT and MAX_THUMBNAIL_FILL_PERCENT. They are not imported:
# simready-thumbnail is a dependency of the extension, loaded only to build review stages.
DEFAULT_FILL_PERCENT = 90.0
MAX_FILL_PERCENT = 90.0


class ThumbnailError(Exception):
    """Raised when a thumbnail request cannot be prepared."""


class CaptureError(ThumbnailError):
    """Raised by a capture function when the host renderer fails to produce an image."""


class Background(Enum):
    """Thumbnail background preset; values match simready-thumbnail's `ThumbnailBackgroundPreset`."""

    DARK = "dark"
    LIGHT = "light"
    TRANSPARENT = "transparent"


class ThumbnailStatus(Enum):
    """Final outcome of a thumbnail request."""

    CAPTURED = "captured"
    FAILED = "failed"


@dataclass(frozen=True)
class Resolution:
    """Output image size in pixels.

    Args:
        width: Image width in pixels.
        height: Image height in pixels.

    Raises:
        ValueError: If either dimension is outside the supported range.
    """

    width: int
    height: int

    def __post_init__(self) -> None:
        """Validate both dimensions."""
        for name, value in (("width", self.width), ("height", self.height)):
            if not isinstance(value, int) or not MIN_RESOLUTION <= value <= MAX_RESOLUTION:
                raise ValueError(
                    f"Thumbnail {name} must be an integer in [{MIN_RESOLUTION}, {MAX_RESOLUTION}], got {value!r}"
                )

    @property
    def folder_name(self) -> str:
        """Name of the `.thumbs` sub-folder for this size, for example `256x256`.

        Example:

            .. code-block:: python

                from isaacsim.asset.thumbnail import Resolution

                assert Resolution(256, 256).folder_name == "256x256"
        """
        return f"{self.width}x{self.height}"


@dataclass(frozen=True)
class ThumbnailRequest:
    """One thumbnail to generate.

    Args:
        asset_path: Local USD file to render.
        resolution: Output image size.
        background: Background preset.
        fill_percent: Target share of the frame the asset fills on its limiting axis, 1-90.
        setup_layer: Optional SimReady setup layer (`ThumbnailSetup`) that overrides lighting and camera direction.
        keep_asset_lights: Keep the asset's own lights instead of lighting only from the setup layer.
        output_path: Optional explicit PNG path. Defaults to `.thumbs/<W>x<H>/` beside the asset.
        validate_image: Check for a visible asset and retry with asset lights. Disable when users inspect a preview.

    Raises:
        ValueError: If `fill_percent` is outside 1-90.
    """

    asset_path: Path
    resolution: Resolution = field(default_factory=lambda: Resolution(256, 256))
    background: Background = Background.DARK
    fill_percent: float = DEFAULT_FILL_PERCENT
    setup_layer: Path | None = None
    keep_asset_lights: bool = False
    output_path: Path | None = None
    validate_image: bool = True

    def __post_init__(self) -> None:
        """Validate the fill percentage."""
        if not 1.0 <= float(self.fill_percent) <= MAX_FILL_PERCENT:
            raise ValueError(f"Thumbnail fill_percent must be in [1, {MAX_FILL_PERCENT:g}], got {self.fill_percent!r}")


@dataclass(frozen=True)
class AssetReport:
    """Facts about an asset that affect framing and lighting."""

    #: Path of the asset's default prim.
    default_prim: str
    #: Stage up axis token, `Y` or `Z`.
    up_axis: str
    #: Stage meters per unit.
    meters_per_unit: float
    #: Active root prims outside the default prim. They are excluded from the render.
    stray_root_prims: tuple[str, ...]
    #: Light prims inside the default prim.
    light_prims: tuple[str, ...]


@dataclass(frozen=True)
class ReviewStage:
    """A review stage written to disk, ready for a host renderer."""

    #: USD layer that composes the asset, camera, lighting and ground plate.
    layer_path: Path
    #: Camera prim to render through.
    camera_path: str
    #: True when the image must be matted to RGBA after capture.
    transparent: bool
    #: Display sRGB value (0-1) of the solid plate behind the asset.
    plate_srgb: float


@dataclass(frozen=True)
class ImageCheck:
    """Result of the empty-image check."""

    #: True when the image shows a visible asset.
    passed: bool
    #: Share of pixels classified as asset (alpha) or edges (opaque backgrounds).
    coverage: float
    #: Longest side of the bounding box of those pixels, as a share of the frame.
    extent: float


@dataclass(frozen=True)
class CaptureAttempt:
    """One render attempt within a request."""

    #: True when the asset's lights were kept for this attempt.
    keep_asset_lights: bool
    #: Image check, or None when validation was disabled or capture failed.
    check: ImageCheck | None
    #: Error text when the capture failed.
    error: str = ""


@dataclass(frozen=True)
class ThumbnailResult:
    """Outcome of a thumbnail request."""

    #: Final status.
    status: ThumbnailStatus
    #: PNG path. Written only when `status` is `CAPTURED`.
    output_path: Path
    #: Asset facts gathered before rendering, or None if the asset could not be read.
    report: AssetReport | None
    #: Every render attempt, in order.
    attempts: tuple[CaptureAttempt, ...] = ()
    #: Human-readable summary, including the diagnosis on failure.
    message: str = ""
