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

"""Render a thumbnail camera of the main USD context with Isaac Sim's RTX renderer."""

from __future__ import annotations

import asyncio
import tempfile
import uuid
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import carb
import carb.settings
import numpy as np
import omni.hydratexture
import omni.kit.app
import omni.kit.hydra_texture
import omni.kit.renderer_capture
import omni.usd
from carb.eventdispatcher import get_eventdispatcher
from isaacsim.asset.thumbnail.impl.models import CaptureError, ReviewStage
from isaacsim.asset.thumbnail.impl.pipeline import _record_phase
from PIL import Image

__all__ = ["CAPTURE_SETTINGS", "ReviewStageCapture", "SETTLE_FRAMES", "capture_main_context"]

#: Global settings applied only while a capture renders, then restored.
#: RaytracedLighting keeps normal-map relief that path tracing loses for this lighting rig, sync material loads avoid
#: capturing untextured materials, and the viewport grid is drawn by the renderer into offscreen textures too.
CAPTURE_SETTINGS: dict[str, object] = {
    "/rtx/rendermode": "RaytracedLighting",
    "/rtx/materialDb/syncLoads": True,
    "/app/viewport/grid/enabled": False,
}
#: Rendered frames to wait for before reading the image, so materials and lighting settle.
SETTLE_FRAMES = 64
_MAX_WAIT_FRAMES = 3000
_MAX_WRITE_FRAMES = 300
_CAPTURE_LOCK = asyncio.Lock()


async def _next_frames(count: int) -> None:
    app = omni.kit.app.get_app()
    for _ in range(count):
        await app.next_update_async()


@contextmanager
def _capture_settings(transparent: bool = False) -> Iterator[None]:
    settings = carb.settings.get_settings()
    capture_settings = {
        **CAPTURE_SETTINGS,
        "/app/captureFrame/setAlphaTo1": not transparent,
        "/rtx/post/backgroundZeroAlpha/enabled": transparent,
        "/rtx/post/backgroundZeroAlpha/backgroundComposite": not transparent,
        "/rtx/post/backgroundZeroAlpha/premultiplyColorByAlpha": False,
        "/rtx/post/backgroundZeroAlpha/outputAlphaInComposite": transparent,
    }
    saved = {key: settings.get(key) for key in capture_settings}
    try:
        for key, value in capture_settings.items():
            settings.set(key, value)
        yield
    finally:
        for key, value in saved.items():
            if value is None:
                settings.destroy_item(key)
            else:
                settings.set(key, value)


async def capture_main_context(camera_path: str, width: int, height: int, *, transparent: bool = False) -> np.ndarray:
    """Render the main USD context's stage through `camera_path` into an image.

    The render uses its own offscreen texture at `width` x `height`, so the user's viewport camera and size are
    untouched. Capture-only settings (`CAPTURE_SETTINGS`) are applied for the duration and then restored.

    Args:
        camera_path: Camera prim on the main stage, for example `/ThumbnailCamera`.
        width: Image width in pixels.
        height: Image height in pixels.
        transparent: Preserve native renderer coverage in the PNG alpha channel.

    Returns:
        `(height, width, 4)` `uint8` RGBA image.

    Raises:
        CaptureError: If there is no stage or camera, or the renderer produced no image.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import capture_main_context

            # Run in Kit with a review stage and this camera open in the main context.
            pixels = await capture_main_context("/ThumbnailCamera", 512, 512, transparent=True)
    """
    _record_phase("capture_lock_wait")
    async with _CAPTURE_LOCK:
        _record_phase("capture_lock_acquired")
        context = omni.usd.get_context()
        stage = context.get_stage()
        if stage is None or not stage.GetPrimAtPath(camera_path).IsValid():
            raise CaptureError(f"Camera {camera_path} is not on the main stage")
        if "rtx" not in context.get_attached_hydra_engine_names():
            omni.usd.create_hydra_engine("rtx", context)

        state: dict[str, object] = {"frames": 0, "resource": None}
        with (
            _capture_settings(transparent),
            tempfile.TemporaryDirectory(prefix="isaacsim_thumbnail_capture_") as temp_dir,
        ):
            _record_phase("texture_create_begin")
            texture = omni.kit.hydra_texture.create_hydra_texture(
                f"isaacsim_thumbnail_{uuid.uuid4().hex}",
                width,
                height,
                usd_context_name="",
                usd_camera_path=camera_path,
                hydra_engine_name="rtx",
                is_async=False,
            )

            _record_phase("texture_create_done")

            def on_drawable_changed(event: carb.eventdispatcher.Event) -> None:
                info = texture.get_aov_info(event["result_handle"], "LdrColor", include_texture=True)
                if info and info[0].get("texture"):
                    state["frames"] = int(state["frames"]) + 1
                    state["resource"] = info[0]["texture"]["rp_resource"]

            subscription = get_eventdispatcher().observe_event(
                observer_name=f"isaacsim.asset.thumbnail.capture.{camera_path}",
                event_name=omni.hydratexture.GLOBAL_EVENT_DRAWABLE_CHANGED,
                on_event=on_drawable_changed,
                filter=texture.get_event_key(),
            )
            try:
                _record_phase("frames_wait_begin")
                for _ in range(_MAX_WAIT_FRAMES):
                    if int(state["frames"]) >= SETTLE_FRAMES and state["resource"] is not None:
                        break
                    await _next_frames(1)
                _record_phase("frames_wait_done")
                if state["resource"] is None:
                    raise CaptureError(f"Renderer produced no frames for {camera_path}")

                png = Path(temp_dir) / "capture.png"
                _record_phase("render_write_begin")
                omni.kit.renderer_capture.acquire_renderer_capture_interface().capture_next_frame_rp_resource_to_file(
                    png.as_posix(), state["resource"]
                )
                for _ in range(_MAX_WRITE_FRAMES):
                    await _next_frames(1)
                    if png.is_file() and png.stat().st_size > 0:
                        break
                await _next_frames(2)
                if not png.is_file():
                    raise CaptureError(f"Renderer capture of {camera_path} was not written")
                _record_phase("render_write_done")
                with Image.open(png) as image:
                    pixels = np.array(image.convert("RGBA"))
                    _record_phase("pixels_read_done")
                    return pixels
            finally:
                _record_phase("capture_cleanup_begin")
                subscription = None  # noqa: F841 - releases the event observer
                texture.set_updates_enabled(False)
                texture = None
                await _next_frames(2)
                _record_phase("capture_cleanup_done")


class ReviewStageCapture:
    """Capture function that opens a review stage as the main stage, then renders it.

    This replaces the main stage, so use it only where no user scene is open: the thumbnail worker, standalone
    scripts and tests. It refuses to replace a saved stage that has unsaved changes. A new, untitled stage and any
    review stage this instance opened are replaced freely: Kit reports setup and render-product edits on those as
    pending, but they hold no user work.
    """

    def __init__(self) -> None:
        self._opened_layers: set[str] = set()

    async def __call__(self, review: ReviewStage, width: int, height: int) -> np.ndarray:
        """Open `review` on the main context and capture it.

        Args:
            review: Review stage written by the thumbnail pipeline.
            width: Image width in pixels.
            height: Image height in pixels.

        Returns:
            `(height, width, 4)` `uint8` RGBA image.

        Raises:
            CaptureError: If the current stage is a saved stage with unsaved changes, the review stage cannot be
                opened, or the capture fails.
        """
        context = omni.usd.get_context()
        stage = context.get_stage()
        if (
            stage is not None
            and not context.is_new_stage()
            and stage.GetRootLayer().identifier not in self._opened_layers
            and context.has_pending_edit()
        ):
            raise CaptureError("The main stage has unsaved changes; refusing to replace it with a review stage")
        _record_phase("stage_open_begin")
        opened, error = await context.open_stage_async(review.layer_path.as_posix())
        _record_phase("stage_open_done")
        if not opened:
            raise CaptureError(f"Could not open review stage {review.layer_path}: {error}")
        self._opened_layers.add(context.get_stage().GetRootLayer().identifier)
        await _next_frames(2)
        _record_phase("stage_updates_done")
        return await capture_main_context(review.camera_path, width, height, transparent=review.transparent)
