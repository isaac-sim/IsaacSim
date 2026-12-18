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

"""Thumbnail Generator window."""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable
from pathlib import Path

import carb
import omni.kit.app
import omni.ui as ui
import omni.usd
from isaacsim.asset.thumbnail import (
    Background,
    Resolution,
    ThumbnailError,
    ThumbnailRequest,
    ThumbnailResult,
    ThumbnailStatus,
    run_in_worker,
)
from isaacsim.asset.thumbnail.ui.studio import ThumbnailStudio
from omni.kit.window.file import prompt_if_unsaved_stage
from omni.kit.window.filepicker import FilePickerDialog
from PIL import Image

__all__ = ["WINDOW_TITLE", "ThumbnailWindow"]

#: Title of the Thumbnail Generator window.
WINDOW_TITLE = "Thumbnail Generator"
_BACKGROUNDS = [Background.DARK, Background.LIGHT, Background.TRANSPARENT]
_LABEL_WIDTH = 120
_PREVIEW_SIZE = 256
_VIEWPORT_WINDOW = "Viewport"
_DOCK_RATIO = 0.28


class ThumbnailWindow(ui.Window):
    """Window to generate asset thumbnails and to adjust their look in Thumbnail Studio."""

    def __init__(self) -> None:
        super().__init__(WINDOW_TITLE, width=380, height=820, dockPreference=ui.DockPreference.LEFT)
        self._studio = ThumbnailStudio()
        self._picker: FilePickerDialog | None = None
        self._built = False
        self._busy = False
        self._destroyed = False
        self._job_task: asyncio.Task | None = None
        self._cleanup_task: asyncio.Task | None = None
        self._image_update_task: asyncio.Task | None = None
        self._image_options_dirty = False
        self.frame.set_build_fn(self._build)
        self._dock_task = asyncio.ensure_future(self._dock_beside_viewport())

    async def _dock_beside_viewport(self) -> None:
        # Dock left of the viewport, so it covers neither the scene being adjusted nor the Stage and Property panels
        # used to edit lights.
        await omni.kit.app.get_app().next_update_async()
        viewport = ui.Workspace.get_window(_VIEWPORT_WINDOW)
        if viewport is not None and self.visible and not self.docked:
            self.dock_in(viewport, ui.DockPosition.LEFT, _DOCK_RATIO)

    def destroy(self) -> None:
        """Close Thumbnail Studio if it is open and release the window.

        Example:

            .. code-block:: python

                from isaacsim.asset.thumbnail.ui import ThumbnailWindow

                window = ThumbnailWindow()
                # Close and release this window when its host shuts down.
                window.destroy()
        """
        if self._destroyed:
            return
        self._destroyed = True
        if self._image_update_task is not None:
            self._image_update_task.cancel()
        self._cleanup_task = asyncio.ensure_future(self._finish_and_exit())
        if self._picker is not None:
            self._picker.destroy()
            self._picker = None
        self._stage_subscription = None
        self._dock_task.cancel()
        super().destroy()

    async def _finish_and_exit(self) -> None:
        try:
            if self._job_task is not None:
                await self._job_task
        finally:
            await self._studio.exit()

    @property
    def studio(self) -> ThumbnailStudio:
        """Studio session driven by this window.

        Example:

            .. code-block:: python

                # window is an existing ThumbnailWindow.
                print(window.studio.is_active)
        """
        return self._studio

    def build_request(self) -> ThumbnailRequest:
        """Read the window fields into a request.

        Returns:
            The request.

        Raises:
            ValueError: If a field is invalid.

        Example:

            .. code-block:: python

                # After choosing an asset in an existing ThumbnailWindow:
                request = window.build_request()
                print(request.asset_path, request.resolution)
        """
        asset = self._asset_model.get_value_as_string().strip()
        if not asset:
            raise ValueError("Choose a local USD asset")
        look = self._look_model.get_value_as_string().strip()
        return ThumbnailRequest(
            asset_path=Path(asset),
            resolution=Resolution(self._width_model.get_value_as_int(), self._height_model.get_value_as_int()),
            background=_BACKGROUNDS[self._background_combo.model.get_item_value_model().get_value_as_int()],
            fill_percent=self._fill_model.get_value_as_float(),
            setup_layer=Path(look) if look else None,
            keep_asset_lights=self._keep_lights_model.get_value_as_bool(),
            validate_image=False,
        )

    def _build(self) -> None:
        self._scroll = ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF)
        with self._scroll:
            with ui.VStack(spacing=6, height=0):
                ui.Label("Asset", style={"font_size": 16})
                with ui.HStack(height=22, spacing=4):
                    self._asset_model = ui.SimpleStringModel("")
                    ui.StringField(self._asset_model, tooltip="Local USD file to thumbnail")
                    ui.Button("...", width=26, clicked_fn=self._show_asset_picker, tooltip="Browse")
                ui.Button("Use Current Stage", height=22, clicked_fn=self._use_current_stage)

                ui.Spacer(height=4)
                ui.Label("Image", style={"font_size": 16})
                with ui.HStack(height=22):
                    ui.Label("Resolution", width=_LABEL_WIDTH)
                    self._width_model = ui.SimpleIntModel(256)
                    ui.IntField(self._width_model, tooltip="Width in pixels")
                    ui.Label(" x ", width=0)
                    self._height_model = ui.SimpleIntModel(256)
                    ui.IntField(self._height_model, tooltip="Height in pixels")
                with ui.HStack(height=22):
                    ui.Label("Background", width=_LABEL_WIDTH)
                    self._background_combo = ui.ComboBox(0, *(background.value.title() for background in _BACKGROUNDS))
                with ui.HStack(height=22):
                    ui.Label("Fill (%)", width=_LABEL_WIDTH)
                    self._fill_model = ui.SimpleFloatModel(90.0)
                    ui.FloatSlider(self._fill_model, min=1.0, max=90.0, tooltip="Share of the frame the asset fills")
                with ui.HStack(height=22):
                    ui.Label("Keep asset lights", width=_LABEL_WIDTH)
                    self._keep_lights_model = ui.SimpleBoolModel(False)
                    ui.CheckBox(self._keep_lights_model, tooltip="Light with the asset's own lights as well")
                with ui.HStack(height=22):
                    ui.Label("Look", width=_LABEL_WIDTH)
                    self._look_model = ui.SimpleStringModel("")
                    ui.StringField(self._look_model, tooltip="Saved look (setup layer); empty uses the SimReady look")
                    ui.Button("...", width=26, clicked_fn=self._show_look_file_picker, tooltip="Browse saved looks")

                ui.Spacer(height=4)
                self._generate_button = ui.Button(
                    "Generate",
                    height=30,
                    clicked_fn=lambda: self._run(self._generate),
                    tooltip="Render in a background Isaac Sim process; the open stage is not changed",
                )

                ui.Spacer(height=4)
                ui.Label("Thumbnail Studio", style={"font_size": 16})
                ui.Label(
                    "Opens the thumbnail scene in the viewport. Move lights and the camera, then Capture. "
                    "Image settings update the open Studio live. Save Look keeps your edits; Close reopens your previous stage.",
                    word_wrap=True,
                )
                with ui.HStack(height=26, spacing=4):
                    self._open_button = ui.Button(
                        "Open",
                        clicked_fn=self._open_studio,
                        tooltip="Load the asset and look; reopening discards unsaved Studio edits",
                    )
                    self._capture_button = ui.Button("Capture", clicked_fn=lambda: self._run(self._capture_studio))
                    self._save_look_button = ui.Button("Save Look", clicked_fn=self._show_look_picker)
                    self._close_button = ui.Button("Close", clicked_fn=lambda: self._run(self._close_studio))

                ui.Spacer(height=4)
                self._status = ui.Label("Choose a local USD asset to begin.", word_wrap=True)
                self._output_row = ui.HStack(height=22, spacing=4, visible=False)
                with self._output_row:
                    ui.Label("Saved to", width=60)
                    self._output_model = ui.SimpleStringModel("")
                    self._output_field = ui.StringField(self._output_model, read_only=True)
                self._preview_provider = ui.ByteImageProvider()
                self._preview = ui.ImageWithProvider(
                    self._preview_provider,
                    height=_PREVIEW_SIZE,
                    fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT,
                    alignment=ui.Alignment.CENTER_TOP,
                    visible=False,
                )
                ui.Spacer(height=8)

        self._built = True
        self._asset_model.add_value_changed_fn(lambda _: self._refresh_actions())
        for model in (
            self._width_model,
            self._height_model,
            self._fill_model,
            self._keep_lights_model,
            self._background_combo.model.get_item_value_model(),
        ):
            model.add_value_changed_fn(lambda _: self._queue_image_update())
        self._stage_subscription = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(lambda _: self._refresh_actions(), name="Thumbnail window actions")
        )
        self._refresh_actions()

    def _queue_image_update(self) -> None:
        if self._destroyed:
            return
        # Remember edits during initial stage loading, before Studio owns its new stage.
        self._image_options_dirty = True
        if not self._studio.is_active or self._busy:
            return
        if self._image_update_task is not None and not self._image_update_task.done():
            return
        self._image_update_task = asyncio.ensure_future(self._update_image_options())

    async def _update_image_options(self) -> None:
        # Coalesce edits within one frame, including both dimensions of a resolution change.
        await omni.kit.app.get_app().next_update_async()
        if self._destroyed or self._busy or not self._studio.is_active:
            return
        self._image_options_dirty = False
        try:
            await self._studio.update_options(self.build_request())
        except (ThumbnailError, ValueError, OSError) as exc:
            self._set_status(str(exc))
            return
        self._preview.visible = False
        self._output_row.visible = False
        self._set_status("Studio updated. Capture saves the current view.")

    def _refresh_actions(self) -> None:
        if self._destroyed or not self._built:
            return
        ready = not self._busy
        has_asset = bool(self._asset_model.get_value_as_string().strip())
        self._generate_button.enabled = ready and has_asset
        self._open_button.enabled = ready and has_asset
        self._capture_button.enabled = ready and self._studio.is_active
        self._save_look_button.enabled = ready and self._studio.is_active
        # Allow cleanup even after the user switches to another stage.
        self._close_button.enabled = ready and self._studio.request is not None

    def _set_status(self, message: str) -> None:
        if not self._destroyed:
            self._status.text = message

    def _show_result(self, result: ThumbnailResult) -> None:
        if self._destroyed:
            return
        captured = result.status is not ThumbnailStatus.FAILED and result.output_path.is_file()
        self._set_status(f"Saved {result.output_path.name}" if captured else result.message)
        self._output_row.visible = captured
        self._preview.visible = captured
        if captured:
            self._output_model.set_value(str(result.output_path))
            self._output_field.tooltip = str(result.output_path)
            # Read the newly written pixels instead of reusing a URL-cached texture.
            with Image.open(result.output_path) as image:
                image = image.convert("RGBA")
                image.thumbnail((512, 512))
                self._preview_provider.set_bytes_data(bytearray(image.tobytes()), list(image.size))
            self._preview.tooltip = str(result.output_path)
            self._preview.visible = True
            asyncio.ensure_future(self._scroll_to_bottom())
        log = carb.log_info if captured else carb.log_warn
        log(f"Thumbnail {result.status.value}: {result.message}")

    async def _scroll_to_bottom(self) -> None:
        # Wait for the preview to take its size, then bring it into view in a short (docked) window.
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()
        if not self._destroyed:
            self._scroll.scroll_y = self._scroll.scroll_y_max

    def _run(self, job: Callable[[], Awaitable[None]]) -> None:
        if self._destroyed:
            return
        if self._busy:
            self._set_status("Busy; wait for the current job to finish")
            return
        self._busy = True
        self._refresh_actions()
        if self._built:
            self._preview.visible = False
            self._output_row.visible = False

        async def guarded() -> None:
            try:
                if not self._destroyed:
                    await job()
            except (ThumbnailError, ValueError, OSError) as exc:
                self._set_status(str(exc))
            finally:
                self._busy = False
                self._refresh_actions()
                if self._image_options_dirty:
                    self._queue_image_update()

        self._job_task = asyncio.ensure_future(guarded())

    async def _generate(self) -> None:
        request = self.build_request()
        self._set_status("Rendering in a background Isaac Sim process...")
        self._show_result((await run_in_worker([request]))[0])

    def _open_studio(self) -> None:
        def enter(*save_result: object) -> None:
            # Kit calls this with no arguments after "Don't Save", and with (saved, url) after "Save".
            if save_result and not save_result[0]:
                self._set_status("Your stage was not saved, so Thumbnail Studio was not opened")
                return

            async def job() -> None:
                request = self.build_request()
                self._preview.visible = False
                self._set_status(f"Loading {request.asset_path.name} in Thumbnail Studio...")
                await self._studio.enter(request)
                width, height = request.resolution.width, request.resolution.height
                self._set_status(
                    f"Thumbnail Studio is open. The viewport shows the thumbnail camera at {width}x{height}, "
                    "framed exactly as it will be captured."
                )

            self._run(job)

        if self._studio.is_active:
            enter()
        else:
            prompt_if_unsaved_stage(enter)

    async def _close_studio(self) -> None:
        if self._image_update_task is not None:
            self._image_update_task.cancel()
        self._image_options_dirty = False
        if self._studio.request is None:
            return
        self._set_status("Closing Thumbnail Studio and reopening your stage...")
        await self._studio.exit()
        self._set_status("Thumbnail Studio closed")

    async def _capture_studio(self) -> None:
        # Flush even a same-frame edit before capturing; invalid fields must not silently capture stale options.
        await self._studio.update_options(self.build_request())
        self._image_options_dirty = False
        result = await self._studio.capture()
        self._show_result(result)

    def _use_current_stage(self) -> None:
        context = omni.usd.get_context()
        if context.is_new_stage():
            self._set_status("Save the current stage first; thumbnails are made from USD files")
            return
        self._asset_model.set_value(context.get_stage_url())

    def _show_asset_picker(self) -> None:
        def apply(filename: str, dirname: str) -> None:
            self._asset_model.set_value(str(Path(dirname) / filename) if dirname else filename)
            self._picker.hide()

        self._show_picker("Select USD Asset", "Select", apply)

    def _show_look_file_picker(self) -> None:
        def apply(filename: str, dirname: str) -> None:
            self._look_model.set_value(str(Path(dirname) / filename) if dirname else filename)
            self._picker.hide()

        self._show_picker("Select Thumbnail Look", "Select", apply)

    def _show_look_picker(self) -> None:
        if not self._studio.is_active:
            self._set_status("Open Thumbnail Studio first")
            return

        def apply(filename: str, dirname: str) -> None:
            self._picker.hide()
            name = filename if filename.endswith((".usd", ".usda")) else f"{filename}.usda"
            try:
                path = self._studio.save_look(Path(dirname) / name)
            except ThumbnailError as exc:
                self._set_status(str(exc))
                return
            self._look_model.set_value(str(path))
            self._set_status(f"Saved look to {path}")

        self._show_picker("Save Thumbnail Look", "Save", apply)

    def _show_picker(self, title: str, label: str, apply: Callable[[str, str], None]) -> None:
        if self._picker is not None:
            self._picker.destroy()
        self._picker = FilePickerDialog(
            title,
            apply_button_label=label,
            click_apply_handler=apply,
            file_extension_options=[("*.usd*", "USD files")],
        )
        self._picker.show()
