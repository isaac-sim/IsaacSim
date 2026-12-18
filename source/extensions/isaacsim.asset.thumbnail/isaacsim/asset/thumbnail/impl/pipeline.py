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

"""Renderer-independent thumbnail pipeline: preflight, stub, review stage, capture, check and retry."""

from __future__ import annotations

import tempfile
from collections.abc import Awaitable, Callable
from pathlib import Path
from typing import Protocol

import numpy as np
from isaacsim.asset.thumbnail.impl.asset import inspect_asset, write_capture_stub
from isaacsim.asset.thumbnail.impl.layout import compute_output_path
from isaacsim.asset.thumbnail.impl.models import (
    AssetReport,
    CaptureAttempt,
    CaptureError,
    ReviewStage,
    ThumbnailError,
    ThumbnailRequest,
    ThumbnailResult,
    ThumbnailStatus,
)
from isaacsim.asset.thumbnail.impl.review import build_review_stage, matte_transparent
from isaacsim.asset.thumbnail.impl.validation import check_image

__all__ = ["CaptureFunction", "ReviewBuilder", "generate_thumbnail"]


_phase_recorder: Callable[[str], None] | None = None


def _set_phase_recorder(recorder: Callable[[str], None] | None) -> None:
    global _phase_recorder
    _phase_recorder = recorder


def _record_phase(phase: str) -> None:
    if _phase_recorder is not None:
        try:
            _phase_recorder(phase)
        except Exception:
            pass


class CaptureFunction(Protocol):
    """Host renderer: render a review stage and return its pixels.

    Implementations open `review.layer_path`, render through `review.camera_path` at `width` x `height`, and return an
    `(height, width, 3|4)` `uint8` array. They raise `CaptureError` when no image could be produced.
    """

    def __call__(self, review: ReviewStage, width: int, height: int) -> Awaitable[np.ndarray]:
        """Render `review` at `width` x `height` and return the image."""
        ...


#: Signature of `build_review_stage`; injectable for tests and alternative builders.
ReviewBuilder = Callable[..., ReviewStage]
#: Signature of `matte_transparent`; injectable for tests.
_Matte = Callable[[np.ndarray, float], np.ndarray]


def _save_png(pixels: np.ndarray, path: Path) -> None:
    _record_phase("output_save_begin")
    # Pillow is supplied by the Kit Python environment.
    try:
        from PIL import Image
    except ImportError as exc:
        raise ThumbnailError("Saving thumbnails needs Pillow; install it with `pip install pillow`") from exc
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.ascontiguousarray(pixels)).save(path, format="PNG")
    _record_phase("output_save_done")


async def _attempt(
    request: ThumbnailRequest,
    report: AssetReport,
    capture: CaptureFunction,
    work_dir: Path,
    *,
    keep_asset_lights: bool,
    review_builder: ReviewBuilder,
    matte: _Matte,
) -> tuple[CaptureAttempt, np.ndarray | None]:
    tag = "keep_lights" if keep_asset_lights else "lights_off"
    _record_phase("review_build_begin")
    stub = write_capture_stub(
        request.asset_path, report, work_dir / f"stub_{tag}.usda", deactivate_lights=not keep_asset_lights
    )
    review = review_builder(stub, request, work_dir / f"review_{tag}.usda", keep_asset_lights=keep_asset_lights)
    _record_phase("review_build_done")
    try:
        pixels = await capture(review, request.resolution.width, request.resolution.height)
    except CaptureError as exc:
        return CaptureAttempt(keep_asset_lights=keep_asset_lights, check=None, error=str(exc)), None
    pixels = np.asarray(pixels)
    expected = (request.resolution.height, request.resolution.width)
    if pixels.shape[:2] != expected:
        error = f"Renderer returned {pixels.shape[1]}x{pixels.shape[0]}, expected {expected[1]}x{expected[0]}"
        return CaptureAttempt(keep_asset_lights=keep_asset_lights, check=None, error=error), None
    if review.transparent:
        pixels = matte(pixels, review.plate_srgb)
    check = (
        check_image(pixels, request.background, fill_percent=request.fill_percent) if request.validate_image else None
    )
    return CaptureAttempt(keep_asset_lights=keep_asset_lights, check=check), pixels


def _diagnose(report: AssetReport, attempts: list[CaptureAttempt]) -> str:
    errors = [attempt.error for attempt in attempts if attempt.error]
    if errors:
        return f"Renderer failed: {errors[-1]}"
    hints = []
    if report.light_prims:
        hints.append(f"asset has {len(report.light_prims)} light(s)")
    if report.stray_root_prims:
        hints.append(f"asset has root prims outside the default prim: {', '.join(report.stray_root_prims)}")
    detail = f" ({'; '.join(hints)})" if hints else ""
    return f"Rendered image shows no visible asset{detail}"


async def generate_thumbnail(
    request: ThumbnailRequest,
    capture: CaptureFunction,
    *,
    work_dir: Path | None = None,
    review_builder: ReviewBuilder | None = None,
    matte: _Matte | None = None,
) -> ThumbnailResult:
    """Generate one thumbnail with empty-image detection and remediation.

    The asset is rendered through a local stub that references only its default prim, with the asset's lights
    deactivated unless `request.keep_asset_lights` is set. The image is checked for a visible asset. If the check
    fails and the asset has lights, the request is retried once with the asset's lights kept. A PNG is written only
    for an image that passes. With `request.validate_image=False`, captured pixels are written without the visibility
    check or lighting retry, for interactive preview workflows.

    Args:
        request: What to render and where.
        capture: Host renderer.
        work_dir: Folder for the stub and review layers. A temporary folder is used and removed when omitted.
        review_builder: Review-stage builder; defaults to the SimReady adapter.
        matte: Transparent-background matte; defaults to the SimReady plate matte.

    Returns:
        The outcome, including every attempt and a diagnosis on failure.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from pathlib import Path
        >>> from isaacsim.asset.thumbnail import ThumbnailRequest, generate_thumbnail
        >>> result = asyncio.run(
        ...     generate_thumbnail(ThumbnailRequest(Path("robot.usd")), capture=my_renderer)
        ... )  # doctest: +SKIP
    """
    builder = review_builder or build_review_stage
    matte_fn = matte or matte_transparent
    output_path = Path(
        request.output_path or compute_output_path(request.asset_path, request.resolution, request.background)
    )
    try:
        _record_phase("asset_inspect_begin")
        report = inspect_asset(request.asset_path)
        _record_phase("asset_inspect_done")
    except ThumbnailError as exc:
        return ThumbnailResult(ThumbnailStatus.FAILED, output_path, None, message=str(exc))

    with tempfile.TemporaryDirectory(prefix="isaacsim_thumbnail_") as temp_dir:
        folder = Path(work_dir) if work_dir is not None else Path(temp_dir)
        folder.mkdir(parents=True, exist_ok=True)
        modes = [request.keep_asset_lights]
        if request.validate_image and not request.keep_asset_lights and report.light_prims:
            modes.append(True)

        attempts: list[CaptureAttempt] = []
        for keep_asset_lights in modes:
            try:
                attempt, pixels = await _attempt(
                    request,
                    report,
                    capture,
                    folder,
                    keep_asset_lights=keep_asset_lights,
                    review_builder=builder,
                    matte=matte_fn,
                )
            except ThumbnailError as exc:
                return ThumbnailResult(ThumbnailStatus.FAILED, output_path, report, tuple(attempts), str(exc))
            attempts.append(attempt)
            if pixels is not None and (attempt.check is None or attempt.check.passed):
                try:
                    _save_png(pixels, output_path)
                except (OSError, ThumbnailError) as exc:
                    return ThumbnailResult(
                        ThumbnailStatus.FAILED, output_path, report, tuple(attempts), f"Could not write PNG: {exc}"
                    )
                retried = " after keeping the asset's lights" if len(attempts) > 1 else ""
                return ThumbnailResult(
                    ThumbnailStatus.CAPTURED, output_path, report, tuple(attempts), f"Captured {output_path}{retried}"
                )

    return ThumbnailResult(ThumbnailStatus.FAILED, output_path, report, tuple(attempts), _diagnose(report, attempts))
