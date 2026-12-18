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

"""Thumbnail Studio sessions and the Thumbnail Generator window."""

from __future__ import annotations

import asyncio
import tempfile
from dataclasses import replace
from pathlib import Path
from unittest import mock

import carb.settings
import numpy as np
import omni.kit.app
import omni.kit.test
import omni.usd
from isaacsim.asset.thumbnail import (
    Background,
    Resolution,
    ThumbnailError,
    ThumbnailRequest,
    ThumbnailStatus,
)
from isaacsim.asset.thumbnail.ui import ThumbnailStudio, ThumbnailWindow
from isaacsim.asset.thumbnail.ui import studio as studio_module
from isaacsim.asset.thumbnail.ui import window as window_module
from isaacsim.asset.thumbnail.ui.studio import STUDIO_HIDDEN_GUIDES
from omni.kit.viewport.utility import get_active_viewport, get_active_viewport_window
from PIL import Image
from pxr import Gf, Usd, UsdGeom, UsdLux


def _write_asset(path: Path) -> Path:
    stage = Usd.Stage.CreateNew(path.as_posix())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    robot = UsdGeom.Xform.Define(stage, "/Robot")
    body = UsdGeom.Cube.Define(stage, "/Robot/Body")
    body.GetSizeAttr().Set(0.2)
    body.GetDisplayColorAttr().Set([Gf.Vec3f(0.8, 0.3, 0.1)])
    stage.SetDefaultPrim(robot.GetPrim())
    stage.GetRootLayer().Save()
    return path


class TestThumbnailStudio(omni.kit.test.AsyncTestCase):
    """Studio enter, edit, capture, save look and exit."""

    async def setUp(self) -> None:
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)
        self.asset = _write_asset(self.folder / "robot.usda")
        self.user_scene = self.folder / "user_scene.usda"
        scene = Usd.Stage.CreateNew(self.user_scene.as_posix())
        scene.DefinePrim("/UserWork", "Xform")
        scene.GetRootLayer().Save()
        scene = None
        opened, _ = await omni.usd.get_context().open_stage_async(self.user_scene.as_posix())
        self.assertTrue(opened)
        self.studio = ThumbnailStudio()

    async def tearDown(self) -> None:
        await self.studio.exit()
        await omni.usd.get_context().new_stage_async()
        self._temp.cleanup()

    async def test_studio_session_captures_saves_look_and_restores_user_stage(self) -> None:
        request = ThumbnailRequest(self.asset, resolution=Resolution(200, 120), background=Background.LIGHT)
        await self.studio.enter(request)
        self.assertTrue(self.studio.is_active)
        stage = omni.usd.get_context().get_stage()
        self.assertTrue(stage.GetPrimAtPath("/ThumbnailCamera").IsValid())
        viewport = get_active_viewport()
        if viewport is not None:
            self.assertEqual(str(viewport.camera_path), "/ThumbnailCamera")

        key = stage.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/SimReadyKey")
        self.assertTrue(key.IsValid())
        key.GetAttribute("inputs:intensity").Set(20000.0)

        result = await self.studio.capture()
        self.assertIs(result.status, ThumbnailStatus.CAPTURED, result.message)
        self.assertEqual(result.output_path, self.folder / ".thumbs" / "200x120" / "robot.usda_light.png")
        with Image.open(result.output_path) as image:
            self.assertEqual(image.size, (200, 120))

        look = self.studio.save_look(self.folder / "looks" / "bright.usda")
        saved = Usd.Stage.Open(look.as_posix())
        saved_key = saved.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/SimReadyKey")
        self.assertAlmostEqual(saved_key.GetAttribute("inputs:intensity").Get(), 20000.0)

        await self.studio.exit()
        self.assertFalse(self.studio.is_active)
        self.assertEqual(Path(omni.usd.get_context().get_stage_url()), self.user_scene)
        self.assertTrue(omni.usd.get_context().get_stage().GetPrimAtPath("/UserWork").IsValid())

    async def test_live_options_preserve_edits_and_capture_latest_size(self) -> None:
        request = ThumbnailRequest(self.asset, resolution=Resolution(96, 96))
        await self.studio.enter(request)
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera(stage.GetPrimAtPath("/ThumbnailCamera"))
        pose = UsdGeom.Xformable(camera).GetOrderedXformOps()[0]
        edited_pose = pose.Get() * Gf.Matrix4d().SetTranslate(Gf.Vec3d(0.01, 0, 0))
        pose.Set(edited_pose)
        aperture = camera.GetHorizontalApertureAttr().Get()
        key = stage.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/SimReadyKey")
        key.GetAttribute("inputs:intensity").Set(1234.0)
        updated = replace(request, resolution=Resolution(160, 96), fill_percent=45, background=Background.TRANSPARENT)
        await self.studio.update_options(updated)
        self.assertEqual(omni.usd.get_context().get_stage(), stage)
        self.assertEqual(pose.Get(), edited_pose)
        self.assertGreater(camera.GetHorizontalApertureAttr().Get(), aperture)
        self.assertAlmostEqual(
            camera.GetHorizontalApertureAttr().Get() / camera.GetVerticalApertureAttr().Get(), 160 / 96, places=6
        )
        self.assertEqual(key.GetAttribute("inputs:intensity").Get(), 1234)
        self.assertEqual(tuple(get_active_viewport().resolution), (160, 96))
        self.assertEqual(self.studio.request, updated)
        result = await self.studio.capture()
        self.assertIs(result.status, ThumbnailStatus.CAPTURED, result.message)
        with Image.open(result.output_path) as image:
            self.assertEqual(image.size, (160, 96))
            self.assertEqual(image.mode, "RGBA")
        await self.studio.update_options(request)
        self.assertAlmostEqual(camera.GetHorizontalApertureAttr().Get(), aperture, places=4)
        self.assertEqual(pose.Get(), edited_pose)
        self.assertEqual(key.GetAttribute("inputs:intensity").Get(), 1234)
        self.assertTrue(stage.GetPrimAtPath("/SimReadyGroundPlane").IsActive())

    async def test_live_asset_lights_round_trip_and_reject_new_asset(self) -> None:
        asset_stage = Usd.Stage.Open(str(self.asset))
        UsdLux.SphereLight.Define(asset_stage, "/Robot/Lamp").CreateIntensityAttr(42)
        asset_stage.GetRootLayer().Save()
        request = ThumbnailRequest(self.asset, resolution=Resolution(64, 64))
        await self.studio.enter(request)
        stage = omni.usd.get_context().get_stage()
        lamp = stage.GetPrimAtPath("/World/Asset/Lamp")
        self.assertFalse(lamp.IsActive())
        await self.studio.update_options(replace(request, keep_asset_lights=True))
        self.assertTrue(stage.GetPrimAtPath("/World/Asset/Lamp").IsActive())
        await self.studio.update_options(request)
        self.assertFalse(stage.GetPrimAtPath("/World/Asset/Lamp").IsActive())
        with self.assertRaises(ThumbnailError):
            await self.studio.update_options(replace(request, asset_path=self.folder / "other.usda"))
        await omni.usd.get_context().new_stage_async()
        replacement = omni.usd.get_context().get_stage()
        with self.assertRaises(ThumbnailError):
            await self.studio.update_options(request)
        self.assertEqual(omni.usd.get_context().get_stage(), replacement)

    async def test_saved_look_is_used_by_next_session(self) -> None:
        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(96, 96)))
        stage = omni.usd.get_context().get_stage()
        stage.GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/SimReadyRim").SetActive(False)
        look = self.studio.save_look(self.folder / "no_rim.usda")
        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(96, 96), setup_layer=look))
        rim = omni.usd.get_context().get_stage().GetPrimAtPath("/ThumbnailSetup/ThumbnailLighting/SimReadyRim")
        self.assertFalse(rim.IsActive())

    async def test_capture_requires_open_studio(self) -> None:
        with self.assertRaises(ThumbnailError):
            await self.studio.capture()

    async def test_viewport_matches_capture_and_is_restored_with_user_camera(self) -> None:
        window = get_active_viewport_window()
        self.assertIsNotNone(window, "the test app has a viewport window")
        api, widget = window.viewport_api, window.viewport_widget
        settings = carb.settings.get_settings()
        guide_keys = [f"/persistent/app/viewport/{api.id}/{guide}" for guide in STUDIO_HIDDEN_GUIDES]
        legacy_grid = "/app/viewport/grid/enabled"
        for key in [*guide_keys, legacy_grid]:
            settings.set(key, True)
        # The user is looking through their own camera.
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Camera.Define(stage, "/UserWork/UserCam")
        omni.usd.get_context().save_stage()
        api.camera_path = "/UserWork/UserCam"
        before = (widget.full_resolution, widget.expand_viewport)

        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(320, 180)))
        self.assertEqual(str(api.camera_path), "/ThumbnailCamera")
        self.assertEqual(tuple(api.resolution), (320, 180))
        self.assertFalse(widget.expand_viewport)
        for key in [*guide_keys, legacy_grid]:
            self.assertFalse(settings.get(key), key)

        result = await self.studio.capture()
        self.assertIs(result.status, ThumbnailStatus.CAPTURED, result.message)
        # A capture sets and restores the legacy grid key, which Kit pushes into the viewport grid.
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        for key in [*guide_keys, legacy_grid]:
            self.assertFalse(settings.get(key), f"{key} came back after a capture")

        await self.studio.exit()
        self.assertEqual(Path(omni.usd.get_context().get_stage_url()), self.user_scene)
        self.assertEqual(str(api.camera_path), "/UserWork/UserCam")
        self.assertEqual((widget.full_resolution, widget.expand_viewport), before)
        for key in [*guide_keys, legacy_grid]:
            self.assertTrue(settings.get(key), key)

    async def test_failed_open_leaves_user_stage_untouched(self) -> None:
        with self.assertRaises(ThumbnailError):
            await self.studio.enter(ThumbnailRequest(self.folder / "missing.usd"))
        self.assertFalse(self.studio.is_active)
        self.assertEqual(Path(omni.usd.get_context().get_stage_url()), self.user_scene)

    async def test_rebuild_keeps_original_stage_to_return_to(self) -> None:
        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(96, 96)))
        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(128, 64)))
        window = get_active_viewport_window()
        if window is not None:
            self.assertEqual(tuple(window.viewport_api.resolution), (128, 64))
        await self.studio.exit()
        self.assertEqual(Path(omni.usd.get_context().get_stage_url()), self.user_scene)
        self.assertTrue(omni.usd.get_context().get_stage().GetPrimAtPath("/UserWork").IsValid())

    async def test_exit_preserves_another_stage_and_its_unsaved_edits(self) -> None:
        """Leave a replacement scene and its selected camera untouched."""
        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(64, 64)))
        context = omni.usd.get_context()
        await context.new_stage_async()
        stage = context.get_stage()
        self.assertFalse(self.studio.is_active)
        stage.DefinePrim("/UnsavedWork", "Xform")
        UsdGeom.Camera.Define(stage, "/OtherCamera")
        context.set_pending_edit(True)
        viewport = get_active_viewport()
        viewport.camera_path = "/OtherCamera"
        await self.studio.exit()
        self.assertEqual(context.get_stage(), stage)
        self.assertTrue(stage.GetPrimAtPath("/UnsavedWork").IsValid())
        self.assertTrue(context.has_pending_edit())
        self.assertEqual(str(viewport.camera_path), "/OtherCamera")
        self.assertFalse(self.studio.is_active)

    async def test_capture_and_save_look_refuse_a_replacement_stage(self) -> None:
        """Use only the review stage owned by this Studio session."""
        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(64, 64)))
        await omni.usd.get_context().new_stage_async()
        UsdGeom.Camera.Define(omni.usd.get_context().get_stage(), "/ThumbnailCamera")
        with self.assertRaises(ThumbnailError):
            await self.studio.capture()
        with self.assertRaises(ThumbnailError):
            self.studio.save_look(self.folder / "other.usda")

    async def test_capture_saves_preview_without_empty_image_rejection(self) -> None:
        """Save the visible preview even when the captured image is empty."""
        await self.studio.enter(ThumbnailRequest(self.asset, resolution=Resolution(64, 64)))
        with mock.patch.object(
            studio_module, "capture_main_context", return_value=np.zeros((64, 64, 4), dtype=np.uint8)
        ):
            result = await self.studio.capture()
        self.assertIs(result.status, ThumbnailStatus.CAPTURED)
        self.assertTrue(result.output_path.is_file())
        self.assertIsNone(result.attempts[0].check)


class TestThumbnailWindow(omni.kit.test.AsyncTestCase):
    """Window fields become requests."""

    async def test_image_fields_update_studio_and_capture_flushes_changes(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            asset = _write_asset(Path(temp) / "robot.usda")
            window = ThumbnailWindow()
            try:
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                window._asset_model.set_value(str(asset))
                window._width_model.set_value(64)
                window._height_model.set_value(64)
                await window.studio.enter(window.build_request())
                stage = omni.usd.get_context().get_stage()
                window._width_model.set_value(160)
                window._height_model.set_value(96)
                window._fill_model.set_value(45)
                for _ in range(5):
                    await omni.kit.app.get_app().next_update_async()
                self.assertEqual(window.studio.request.resolution, Resolution(160, 96))
                self.assertEqual(window.studio.request.fill_percent, 45)
                self.assertEqual(omni.usd.get_context().get_stage(), stage)
                window._width_model.set_value(0)
                for _ in range(5):
                    await omni.kit.app.get_app().next_update_async()
                self.assertEqual(window.studio.request.resolution, Resolution(160, 96))
                with self.assertRaises(ValueError):
                    await window._capture_studio()
                window._width_model.set_value(128)
                # Capture in the same frame must flush the latest valid settings.
                await window._capture_studio()
                with Image.open(window._output_model.get_value_as_string()) as image:
                    self.assertEqual(image.size, (128, 96))
                window._asset_model.set_value(str(Path(temp) / "other.usda"))
                window._fill_model.set_value(60)
                for _ in range(5):
                    await omni.kit.app.get_app().next_update_async()
                self.assertEqual(window.studio.request.asset_path, asset)
                self.assertEqual(omni.usd.get_context().get_stage(), stage)
            finally:
                window.destroy()
                await window._cleanup_task
                await omni.usd.get_context().new_stage_async()

    async def test_image_edits_during_initial_open_are_applied(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            asset = _write_asset(Path(temp) / "robot.usda")
            context = omni.usd.get_context()
            await context.new_stage_async()
            started, release = asyncio.Event(), asyncio.Event()
            actual_open = context.open_stage_async

            class ContextProxy:
                def __getattr__(self, name: str) -> object:
                    return getattr(context, name)

                async def open_stage_async(self, *args: object, **kwargs: object) -> tuple:
                    started.set()
                    await release.wait()
                    return await actual_open(*args, **kwargs)

            window = ThumbnailWindow()
            try:
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                window._asset_model.set_value(str(asset))
                window._width_model.set_value(64)
                window._height_model.set_value(64)
                with mock.patch.object(omni.usd, "get_context", return_value=ContextProxy()):
                    window._run(lambda: window.studio.enter(window.build_request()))
                    await started.wait()
                    window._width_model.set_value(128)
                    release.set()
                    await window._job_task
                    for _ in range(5):
                        await omni.kit.app.get_app().next_update_async()
                self.assertEqual(window.studio.request.resolution, Resolution(128, 64))
                self.assertEqual(tuple(get_active_viewport().resolution), (128, 64))
            finally:
                release.set()
                window.destroy()
                await window._cleanup_task
                await context.new_stage_async()

    async def test_actions_follow_session_and_busy_state(self) -> None:
        """Prevent unavailable actions and restore controls when a render finishes."""
        window = ThumbnailWindow()
        release = asyncio.Event()
        started = asyncio.Event()
        try:
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            self.assertFalse(window._generate_button.enabled)
            self.assertFalse(window._capture_button.enabled)
            self.assertFalse(window._save_look_button.enabled)
            self.assertFalse(window._close_button.enabled)
            window._asset_model.set_value("/data/robot.usd")
            self.assertTrue(window._generate_button.enabled)

            async def job() -> None:
                started.set()
                await release.wait()

            window._run(job)
            await started.wait()
            self.assertFalse(window._generate_button.enabled)
            self.assertFalse(window._open_button.enabled)
            release.set()
            await window._job_task
            self.assertTrue(window._generate_button.enabled)
            self.assertFalse(window._capture_button.enabled)
        finally:
            release.set()
            window.destroy()

    async def test_failed_result_hides_previous_preview(self) -> None:
        """A failed request must not present the previous image as its result."""
        from isaacsim.asset.thumbnail import ThumbnailResult

        window = ThumbnailWindow()
        try:
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            window._preview.visible = True
            window._show_result(ThumbnailResult(ThumbnailStatus.FAILED, Path("missing.png"), None, message="Failed"))
            self.assertFalse(window._preview.visible)
        finally:
            window.destroy()

    async def test_preview_refreshes_when_output_file_is_overwritten(self) -> None:
        """Upload new pixels when successive captures write to the same PNG path."""
        from isaacsim.asset.thumbnail import ThumbnailResult
        from PIL import Image

        window = ThumbnailWindow()
        try:
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            with tempfile.TemporaryDirectory() as temp:
                output = Path(temp) / "robot.png"
                result = ThumbnailResult(ThumbnailStatus.CAPTURED, output, None)
                provider = mock.Mock(wraps=window._preview_provider)
                window._preview_provider = provider
                for color in ((255, 0, 0, 255), (0, 0, 0, 255)):
                    Image.new("RGBA", (16, 16), color).save(output)
                    window._show_result(result)
                    pixels, size = provider.set_bytes_data.call_args.args
                    self.assertEqual(size, [16, 16])
                    self.assertEqual(tuple(pixels[:4]), color)
                    self.assertTrue(window._preview.visible)
        finally:
            window.destroy()

    async def test_window_builds_request_from_fields(self) -> None:
        window = ThumbnailWindow()
        try:
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            window._asset_model.set_value("/data/robot.usd")
            window._width_model.set_value(320)
            window._height_model.set_value(180)
            window._background_combo.model.get_item_value_model().set_value(2)
            window._keep_lights_model.set_value(True)
            request = window.build_request()
            self.assertEqual(request.asset_path, Path("/data/robot.usd"))
            self.assertEqual(request.resolution, Resolution(320, 180))
            self.assertIs(request.background, Background.TRANSPARENT)
            self.assertTrue(request.keep_asset_lights)
            self.assertIsNone(request.setup_layer)
            self.assertFalse(request.validate_image)
        finally:
            window.destroy()

    async def test_open_after_unsaved_prompt_handles_save_and_dont_save(self) -> None:
        # Kit's unsaved-stage prompt calls back with (saved, url) after "Save" and with nothing after "Don't Save".
        temp = tempfile.TemporaryDirectory()
        asset = _write_asset(Path(temp.name) / "robot.usda")
        window = ThumbnailWindow()
        try:
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            window._asset_model.set_value(str(asset))
            window._width_model.set_value(64)
            window._height_model.set_value(64)
            for answer, opens in (((False, ""), False), ((True, "user.usd"), True), ((), True)):
                with self.subTest(answer=answer):
                    with mock.patch.object(window_module, "prompt_if_unsaved_stage", lambda job: job(*answer)):
                        window._open_studio()
                    for _ in range(600):
                        await omni.kit.app.get_app().next_update_async()
                        if window.studio.is_active == opens and not window._busy:
                            break
                    self.assertEqual(window.studio.is_active, opens, window._status.text)
                    await window.studio.exit()
        finally:
            window.destroy()
            await omni.usd.get_context().new_stage_async()
            temp.cleanup()

    async def test_close_restores_viewport_after_stage_switch(self) -> None:
        """Close a stale Studio session without replacing the user's new scene."""
        with tempfile.TemporaryDirectory() as temp:
            asset = _write_asset(Path(temp) / "robot.usda")
            window = ThumbnailWindow()
            context = omni.usd.get_context()
            try:
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                widget = get_active_viewport_window().viewport_widget
                before = (widget.full_resolution, widget.expand_viewport)
                await window.studio.enter(ThumbnailRequest(asset, resolution=Resolution(64, 64)))
                await context.new_stage_async()
                replacement = context.get_stage()
                replacement.DefinePrim("/UnsavedWork", "Xform")
                context.set_pending_edit(True)
                await window._close_studio()
                self.assertEqual(context.get_stage(), replacement)
                self.assertTrue(context.has_pending_edit())
                self.assertIsNone(window.studio.request)
                self.assertEqual((widget.full_resolution, widget.expand_viewport), before)
            finally:
                await window.studio.exit()
                window.destroy()
                await context.new_stage_async()

    async def test_destroy_waits_for_pending_stage_open(self) -> None:
        """Restore the original scene after an in-flight Studio entry finishes."""
        with tempfile.TemporaryDirectory() as temp:
            asset = _write_asset(Path(temp) / "robot.usda")
            context = omni.usd.get_context()
            await context.new_stage_async()
            opened = asyncio.Event()
            release = asyncio.Event()
            finished = asyncio.Event()
            actual_open = context.open_stage_async

            class ContextProxy:
                def __getattr__(self, name: str) -> object:
                    return getattr(context, name)

                async def open_stage_async(self, *args: object, **kwargs: object) -> tuple:
                    opened.set()
                    await release.wait()
                    return await actual_open(*args, **kwargs)

            window = ThumbnailWindow()
            try:

                async def enter() -> None:
                    try:
                        await window.studio.enter(ThumbnailRequest(asset, resolution=Resolution(64, 64)))
                    finally:
                        finished.set()

                with mock.patch.object(omni.usd, "get_context", return_value=ContextProxy()):
                    window._run(enter)
                    await opened.wait()
                    window.destroy()
                    release.set()
                    await finished.wait()
                    for _ in range(60):
                        await omni.kit.app.get_app().next_update_async()
                    self.assertFalse(window.studio.is_active)
                    self.assertTrue(context.is_new_stage())
            finally:
                release.set()
                window.destroy()
                await window.studio.exit()
                await context.new_stage_async()

    async def test_destroy_waits_for_pending_capture(self) -> None:
        """Keep the review stage alive until an in-flight capture has completed."""
        with tempfile.TemporaryDirectory() as temp:
            asset = _write_asset(Path(temp) / "robot.usda")
            window = ThumbnailWindow()
            started = asyncio.Event()
            release = asyncio.Event()
            finished = asyncio.Event()
            context = omni.usd.get_context()
            try:
                await window.studio.enter(ThumbnailRequest(asset, resolution=Resolution(64, 64)))
                review_stage = context.get_stage()

                async def capture(*args: object, **kwargs: object) -> np.ndarray:
                    started.set()
                    await release.wait()
                    self.assertEqual(context.get_stage(), review_stage)
                    return np.zeros((64, 64, 4), dtype=np.uint8)

                async def job() -> None:
                    try:
                        await window.studio.capture()
                    finally:
                        finished.set()

                with mock.patch.object(studio_module, "capture_main_context", side_effect=capture):
                    window._run(job)
                    await started.wait()
                    window.destroy()
                    for _ in range(3):
                        await omni.kit.app.get_app().next_update_async()
                    self.assertEqual(context.get_stage(), review_stage)
                    release.set()
                    await finished.wait()
                    for _ in range(30):
                        await omni.kit.app.get_app().next_update_async()
                    self.assertFalse(window.studio.is_active)
            finally:
                release.set()
                window.destroy()
                await window.studio.exit()
                await context.new_stage_async()

    async def test_window_rejects_missing_asset(self) -> None:
        window = ThumbnailWindow()
        try:
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            with self.assertRaises(ValueError):
                window.build_request()
        finally:
            window.destroy()
