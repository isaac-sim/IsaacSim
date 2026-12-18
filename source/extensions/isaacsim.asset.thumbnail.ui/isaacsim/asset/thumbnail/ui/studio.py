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

"""Thumbnail Studio: edit a thumbnail's look on the main stage, then capture exactly what the viewport shows."""

from __future__ import annotations

import asyncio
import os
import tempfile
from dataclasses import replace
from pathlib import Path

import carb
import carb.settings
import numpy as np
import omni.kit.app
import omni.usd
from isaacsim.asset.thumbnail import (
    CaptureAttempt,
    ReviewStage,
    ThumbnailError,
    ThumbnailRequest,
    ThumbnailResult,
    ThumbnailStatus,
    build_review_stage,
    capture_main_context,
    compute_output_path,
    default_setup_layer,
    inspect_asset,
    matte_transparent,
    save_look,
    update_review_stage,
    write_capture_stub,
)
from omni.kit.viewport.utility import get_active_viewport_window
from PIL import Image
from pxr import Usd

__all__ = ["DEFAULT_VIEWPORT_CAMERA", "STUDIO_HIDDEN_GUIDES", "ThumbnailStudio"]

#: Viewport camera used on exit when the camera in use before the studio no longer exists.
DEFAULT_VIEWPORT_CAMERA = "/OmniverseKit_Persp"
#: Per-viewport guides hidden while the studio is open, because captures never show them.
STUDIO_HIDDEN_GUIDES = ("guide/grid/visible", "guide/axis/visible")
# Kit pushes this legacy key into every viewport's grid setting, and captures set and restore it, so it is hidden
# for the session too; otherwise restoring it after a capture would bring the grid back.
_LEGACY_GRID_KEY = "/app/viewport/grid/enabled"
_LOAD_TIMEOUT_FRAMES = 3600
_SETTLE_FRAMES = 30


class _ViewportState:
    """Viewport camera, resolution and guides saved on entering the studio and restored on exit."""

    def __init__(self, window: object) -> None:
        self._window = window
        api = window.viewport_api
        widget = window.viewport_widget
        self.camera_path = str(api.camera_path)
        self.full_resolution = widget.full_resolution
        self.expand_viewport = widget.expand_viewport
        settings = carb.settings.get_settings()
        # The legacy key comes first: restoring it pushes into the per-viewport grid, which is restored after it.
        self._guide_keys = [_LEGACY_GRID_KEY] + [
            f"/persistent/app/viewport/{api.id}/{guide}" for guide in STUDIO_HIDDEN_GUIDES
        ]
        self.guides = {key: settings.get(key) for key in self._guide_keys}

    def apply(self, camera_path: str, width: int, height: int) -> None:
        """Show `camera_path` at the capture's resolution and aspect ratio, without guides."""
        self._window.viewport_api.camera_path = camera_path
        widget = self._window.viewport_widget
        # A fixed resolution with no expansion letterboxes the image, so the viewport frames exactly what is captured.
        widget.expand_viewport = False
        widget.set_resolution((width, height))
        settings = carb.settings.get_settings()
        for key in self._guide_keys:
            settings.set(key, False)

    def restore(self, stage: Usd.Stage | None, *, restore_camera: bool = True) -> None:
        """Restore everything `apply` changed; fall back to the default camera if the saved one is gone."""
        widget = self._window.viewport_widget
        widget.set_resolution(self.full_resolution)
        widget.expand_viewport = self.expand_viewport
        if restore_camera:
            camera = self.camera_path
            if stage is None or not stage.GetPrimAtPath(camera).IsValid():
                camera = DEFAULT_VIEWPORT_CAMERA
            self._window.viewport_api.camera_path = camera
        settings = carb.settings.get_settings()
        for key, value in self.guides.items():
            if value is None:
                settings.destroy_item(key)
            else:
                settings.set(key, value)


async def _wait_until_loaded(context: omni.usd.UsdContext, window: object | None) -> None:
    """Wait for the stage's assets to load and, when a viewport is open, for it to draw settled frames."""
    app = omni.kit.app.get_app()
    for _ in range(_LOAD_TIMEOUT_FRAMES):
        _, loaded, total = context.get_stage_loading_status()
        if loaded >= total:
            break
        await app.next_update_async()
    if window is not None:
        try:
            await asyncio.wait_for(window.viewport_api.wait_for_rendered_frames(_SETTLE_FRAMES), timeout=60)
        except asyncio.TimeoutError:
            carb.log_warn("Thumbnail Studio: the viewport did not draw new frames within 60 s")


def _reload_stage_layer(stage: Usd.Stage, layer_path: Path) -> None:
    """Reload the stage's copy of a layer file that was rewritten on disk.

    Leave layers unchanged if they are not backed by the specified local file.

    Args:
        stage: Stage that composes the layer.
        layer_path: File that was just written.
    """
    # Match file identity because the stage may use another spelling, such as a Windows short temp path.
    for layer in stage.GetUsedLayers():
        try:
            same = bool(layer.realPath) and os.path.samefile(layer.realPath, layer_path)
        except OSError:
            same = False
        if same:
            layer.Reload(force=True)


class ThumbnailStudio:
    """Open an asset's thumbnail review stage on the main stage for interactive editing and capture.

    Entering the studio replaces the main stage with the review stage and points the active viewport at the thumbnail
    camera at the capture's resolution, without grid or axis guides, so the viewport shows exactly what is captured.
    Edits to lights and the camera are captured as-is and can be saved as a reusable look. Leaving the studio
    reopens the stage that was open before and restores the viewport's camera, resolution and guides. Prompting the
    user about unsaved changes before entering is the caller's job.
    """

    def __init__(self) -> None:
        self._request: ThumbnailRequest | None = None
        self._review: ReviewStage | None = None
        self._work_dir: tempfile.TemporaryDirectory | None = None
        self._previous_stage_url: str | None = None
        self._viewport_state: _ViewportState | None = None
        self._stage: Usd.Stage | None = None
        self._lock = asyncio.Lock()

    @property
    def is_active(self) -> bool:
        """True while a review stage is open in the studio.

        Example:

            .. code-block:: python

                from isaacsim.asset.thumbnail.ui import ThumbnailStudio

                studio = ThumbnailStudio()
                assert not studio.is_active
        """
        return (
            self._review is not None and self._stage is not None and omni.usd.get_context().get_stage() == self._stage
        )

    @property
    def request(self) -> ThumbnailRequest | None:
        """Options currently applied to the open review stage.

        Example:

            .. code-block:: python

                # studio is an existing ThumbnailStudio instance.
                if studio.request is not None:
                    print(studio.request.resolution)
        """
        return self._request

    async def enter(self, request: ThumbnailRequest) -> None:
        """Build the review stage for `request` and open it on the main stage.

        Calling this while the studio is open rebuilds the review stage with the new request (for example a new size
        or background) and discards unsaved look edits. Returns once the asset has loaded and the viewport shows it.

        Args:
            request: Asset and thumbnail options.

        Raises:
            ThumbnailError: If the asset cannot be read, the review stage cannot be built, or it cannot be opened.

        Example:

            .. code-block:: python

                from pathlib import Path
                from isaacsim.asset.thumbnail import ThumbnailRequest
                from isaacsim.asset.thumbnail.ui import ThumbnailStudio

                # Save or discard user edits before replacing the main stage.
                studio = ThumbnailStudio()
                await studio.enter(ThumbnailRequest(Path("/data/robot.usd")))
        """
        async with self._lock:
            if self._review is not None and omni.usd.get_context().get_stage() != self._stage:
                await self._leave()
            await self._enter(request)

    async def _enter(self, request: ThumbnailRequest) -> None:
        context = omni.usd.get_context()
        window = get_active_viewport_window()
        entering = not self.is_active
        work_dir = tempfile.TemporaryDirectory(prefix="isaacsim_thumbnail_studio_") if entering else self._work_dir
        try:
            folder = Path(work_dir.name)
            # Build before touching the user's stage, so a bad asset leaves their session as it was.
            report = inspect_asset(request.asset_path)
            stub = write_capture_stub(
                request.asset_path, report, folder / "stub.usda", deactivate_lights=not request.keep_asset_lights
            )
            review = build_review_stage(stub, request, folder / "review.usda", keep_asset_lights=True)
        except Exception:
            if entering:
                work_dir.cleanup()
            raise
        if entering:
            self._previous_stage_url = None if context.is_new_stage() else context.get_stage_url()
            self._viewport_state = _ViewportState(window) if window is not None else None
            self._work_dir = work_dir
        opened, error = await context.open_stage_async(review.layer_path.as_posix())
        if not opened:
            if entering:
                await self._leave()
            raise ThumbnailError(f"Could not open the thumbnail review stage: {error}")
        self._asset_report = report
        self._stub_path = stub
        self._request = request
        self._review = review
        self._stage = context.get_stage()
        if self._viewport_state is not None:
            self._viewport_state.apply(review.camera_path, request.resolution.width, request.resolution.height)
        await _wait_until_loaded(context, window)

    async def update_options(self, request: ThumbnailRequest) -> None:
        """Update live image options, preserving the current camera pose and lighting edits.

        Args:
            request: New options for the same asset and look. Fill zooms the current camera.

        Raises:
            ThumbnailError: If Studio is not active, or the asset or look changed.

        Example:

            .. code-block:: python

                from dataclasses import replace
                from isaacsim.asset.thumbnail import Resolution

                await studio.update_options(replace(studio.request, resolution=Resolution(1920, 1080)))
        """
        async with self._lock:
            stage = self._require_review_stage()
            review = update_review_stage(stage, self._review, self._request, request)
            if request.keep_asset_lights != self._request.keep_asset_lights:
                write_capture_stub(
                    request.asset_path,
                    self._asset_report,
                    self._stub_path,
                    deactivate_lights=not request.keep_asset_lights,
                )
                _reload_stage_layer(stage, self._stub_path)
            self._review = review
            self._request = request
            if self._viewport_state is not None:
                self._viewport_state.apply(review.camera_path, request.resolution.width, request.resolution.height)

    async def capture(self) -> ThumbnailResult:
        """Capture the review stage as it is now and write the preview as a PNG.

        Returns:
            The outcome. No retry is made: the studio captures what the user sees.

        Raises:
            ThumbnailError: If the studio is not open.

        Example:

            .. code-block:: python

                # After awaiting studio.enter(request), adjust the camera or lights.
                result = await studio.capture()
                print(result.status, result.output_path)
        """
        async with self._lock:
            return await self._capture()

    async def _capture(self) -> ThumbnailResult:
        self._require_review_stage()
        request, review = self._request, self._review
        output = Path(
            request.output_path or compute_output_path(request.asset_path, request.resolution, request.background)
        )
        try:
            pixels = await capture_main_context(
                review.camera_path, request.resolution.width, request.resolution.height, transparent=review.transparent
            )
        except ThumbnailError as exc:
            attempt = CaptureAttempt(keep_asset_lights=request.keep_asset_lights, check=None, error=str(exc))
            return ThumbnailResult(ThumbnailStatus.FAILED, output, None, (attempt,), f"Renderer failed: {exc}")
        self._require_review_stage()
        if review.transparent:
            pixels = matte_transparent(pixels, review.plate_srgb)
        attempt = CaptureAttempt(keep_asset_lights=request.keep_asset_lights, check=None)
        try:
            output.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(np.ascontiguousarray(pixels)).save(output, format="PNG")
        except OSError as exc:
            return ThumbnailResult(ThumbnailStatus.FAILED, output, None, (attempt,), f"Could not write PNG: {exc}")
        return ThumbnailResult(ThumbnailStatus.CAPTURED, output, None, (attempt,), f"Captured {output}")

    def save_look(self, path: Path) -> Path:
        """Save the current lights and camera angle as a setup layer.

        Args:
            path: Setup layer to write.

        Returns:
            `path`.

        Raises:
            ThumbnailError: If the studio is not open or the look cannot be written.

        Example:

            .. code-block:: python

                from pathlib import Path

                # studio is open with the lighting and camera direction you want to reuse.
                look = studio.save_look(Path("/data/catalog-look.usda"))
        """
        if self._lock.locked():
            raise ThumbnailError("Wait for the current Thumbnail Studio operation before saving its look")
        stage = self._require_review_stage()
        base = self._request.setup_layer or default_setup_layer()
        saved = save_look(stage, Path(path), base_setup_layer=base)
        self._request = replace(self._request, setup_layer=saved)
        return saved

    async def exit(self) -> None:
        """Close the review stage and reopen the stage that was open before the studio.

        Unsaved look edits are discarded; use `save_look` first to keep them. Wait for any entry or capture in progress.
        If another stage is open, preserve that stage and its camera.

        Example:

            .. code-block:: python

                # Save any desired look edits before leaving the existing Studio session.
                await studio.exit()
        """
        async with self._lock:
            if self._work_dir is not None:
                await self._leave()

    def _require_review_stage(self) -> Usd.Stage:
        if self._review is None or self._request is None:
            raise ThumbnailError("Thumbnail Studio is not open")
        stage = omni.usd.get_context().get_stage()
        if stage != self._stage:
            raise ThumbnailError("The thumbnail review stage is no longer open; open Thumbnail Studio again")
        return stage

    async def _leave(self) -> None:
        context = omni.usd.get_context()
        owns_stage = self._stage is not None and context.get_stage() == self._stage
        if owns_stage:
            if self._previous_stage_url:
                opened, error = await context.open_stage_async(self._previous_stage_url)
                if not opened:
                    carb.log_warn(f"Could not reopen {self._previous_stage_url} after Thumbnail Studio: {error}")
                    await context.new_stage_async()
            else:
                await context.new_stage_async()
        if self._viewport_state is not None:
            self._viewport_state.restore(context.get_stage(), restore_camera=owns_stage)
            self._viewport_state = None
        self._review = None
        self._stage = None
        self._request = None
        self._previous_stage_url = None
        if self._work_dir is not None:
            self._work_dir.cleanup()
            self._work_dir = None
