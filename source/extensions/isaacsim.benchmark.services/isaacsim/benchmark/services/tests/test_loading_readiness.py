# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Regression tests for paused readiness, the physics hold, and the finish_loading boundary."""

from __future__ import annotations

import asyncio
import enum
import json
import sys
import tempfile
from collections.abc import Iterator
from contextlib import closing
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import omni.kit.test
from isaacsim.benchmark.services import base_benchmark, loading
from isaacsim.benchmark.services.base_benchmark import (
    BaseIsaacBenchmark,
    BaseIsaacBenchmarkAsync,
    _BaseIsaacBenchmarkCore,
)
from isaacsim.benchmark.services.datarecorders.interface import MeasurementData
from isaacsim.benchmark.services.datarecorders.runtime import RuntimeRecorder

# setUp replaces it with a constant; its own test calls the real function.
_IS_RTX_RENDERER_EXPECTED = loading.is_rtx_renderer_expected
_QUERY_MATERIAL_LIBRARY_READY = loading.query_material_library_ready


class TestLoadingReadiness(omni.kit.test.AsyncTestCase):
    """Exercise the readiness contract without a renderer or remote assets."""

    def setUp(self) -> None:
        """Prepare independently controlled loading and frame-progress signals."""
        self.context = Mock()
        self.context.get_stage_id.return_value = 42
        self.context.get_stage_loading_status.return_value = ("", 0, 0)
        self.context.get_stage_streaming_status.return_value = False
        self.context.get_attached_hydra_engine_names.return_value = ["rtx"]
        self.dispatcher = Mock()
        self.factory = Mock()
        self.app = Mock()
        self.app.get_time_since_start_ms.return_value = 1000.0
        self.app.get_update_number.return_value = 10
        self.timeline = Mock()
        self.timeline.is_playing.return_value = False
        self.patches = [
            patch("isaacsim.core.experimental.utils.app.is_playing", new=lambda: self.timeline.is_playing()),
            patch.object(
                loading,
                "physics_state",
                return_value={"timeline_time_s": 0.0, "physics_time_s": 0.0, "physics_steps": 0},
            ),
            patch.object(loading.omni.usd, "get_context", return_value=self.context),
            patch.object(loading.carb.eventdispatcher, "get_eventdispatcher", return_value=self.dispatcher),
            patch.object(
                loading.omni.hydratexture, "acquire_hydra_texture_factory_interface", return_value=self.factory
            ),
            patch.object(loading.omni.kit.app, "get_app", return_value=self.app),
            patch.object(loading, "query_material_library_ready", side_effect=lambda: self.material_library_ready),
            patch.object(loading, "is_rtx_renderer_expected", side_effect=lambda: self.rtx_expected),
        ]
        self.material_library_ready = True
        self.rtx_expected = True
        for item in self.patches:
            item.start()
            self.addCleanup(item.stop)
        # Readiness turns viewport overlays off process-wide; restore them for the other tests.
        settings = loading.carb.settings.get_settings()
        saved = {path: settings.get(path) for path in loading.VIEWPORT_OVERLAY_SETTINGS}
        self.addCleanup(self._restore_settings, saved)
        self.readiness = loading.LoadingReadiness(["/Render/left", "/Render/right"])
        self.baseline = {
            "/Render/left": loading._RenderFrame(123, 1, 100),
            "/Render/right": loading._RenderFrame(124, 2, 200),
        }
        self.addCleanup(self.readiness.close)

    @staticmethod
    def _restore_settings(saved: dict) -> None:
        """Restore settings that a test changed, removing those that did not exist."""
        settings = loading.carb.settings.get_settings()
        for path, value in saved.items():
            if value is None:
                settings.destroy_item(path)
            else:
                settings.set(path, value)

    def test_viewport_overlays_are_hidden_and_recorded(self) -> None:
        """Readiness hides the viewport grid and gizmos that RTX draws into render products, and records them."""
        settings = loading.carb.settings.get_settings()
        overlays = self.readiness.audit["viewport_overlays"]
        self.assertEqual(overlays["after"], loading.VIEWPORT_OVERLAY_SETTINGS)
        self.assertEqual(set(overlays["before"]), set(loading.VIEWPORT_OVERLAY_SETTINGS))
        for path, value in loading.VIEWPORT_OVERLAY_SETTINGS.items():
            self.assertEqual(settings.get(path), value, path)
        # A grid switched on before readiness is off afterwards and recorded as it was.
        settings.set("/app/viewport/grid/enabled", True)
        again = loading.hide_viewport_overlays()
        self.assertTrue(again["before"]["/app/viewport/grid/enabled"])
        self.assertFalse(settings.get("/app/viewport/grid/enabled"))

    def _frame(
        self, path: str, frame: int | None, aovs: tuple[str, ...] = ("LdrColor",), viewport: int | None = None
    ) -> None:
        texture = Mock()
        texture.get_render_product_path.return_value = path
        # Deliberately no SWH metadata: readiness uses observed frame_number progress.
        texture.get_frame_info.return_value = {"frame_number": frame, "resolution": (32, 32)}
        texture.get_aov_info.return_value = [{"name": name} for name in aovs]
        self.factory.get_hydra_texture_from_handle.return_value = texture
        baseline = self.baseline.get(path, loading._RenderFrame(999, 999, 0))
        self.readiness._on_frame(
            SimpleNamespace(
                payload={
                    "handle": baseline.texture_handle,
                    "viewport_handle": baseline.viewport_handle if viewport is None else viewport,
                    "result_handle": 456,
                }
            )
        )

    def _start_frames(self) -> object:
        self._frame("/Render/left", 100)
        self._frame("/Render/right", 200)
        steps = self.readiness._wait_for_frames()
        self.assertEqual(next(steps), "update")
        return steps

    def test_every_product_advances_its_own_counter(self) -> None:
        """Every product advances its own counter."""
        steps = self._start_frames()
        self._frame("/Render/unrelated", 999)
        self._frame("/Render/left", 101)
        self._frame("/Render/right", 200)
        self.assertEqual(next(steps), "update")
        self._frame("/Render/right", 201)
        with self.assertRaises(StopIteration):
            next(steps)

    def test_repeated_or_older_frames_cannot_pass(self) -> None:
        """Repeated or older frames cannot pass."""
        steps = self._start_frames()
        for number in (98, 99, 100, 100):
            self._frame("/Render/left", number)
        self._frame("/Render/right", 201)
        self.assertEqual(next(steps), "update")
        self.assertNotIn("/Render/left", self.readiness._frames)
        self._frame("/Render/left", 101)
        with self.assertRaises(StopIteration):
            next(steps)

    def test_missing_frame_metadata_cannot_pass(self) -> None:
        """Missing frame metadata cannot pass."""
        self._start_frames()
        self._frame("/Render/left", None)
        self._frame("/Render/right", None)
        self.assertFalse(self.readiness._frames)

    def test_required_aov_must_exist(self) -> None:
        """Required AOV must exist."""
        self.readiness.required_aovs = {"/Render/left": {"Depth"}}
        steps = self._start_frames()
        self._frame("/Render/left", 101)
        self._frame("/Render/right", 201, ())
        self.assertFalse(self.readiness._frames)
        self._frame("/Render/left", 102, ("Depth",))
        self._frame("/Render/right", 202)
        with self.assertRaises(StopIteration):
            next(steps)

    def test_replaced_product_cannot_reuse_counter(self) -> None:
        """Replaced product cannot reuse counter."""
        self._start_frames()
        self._frame("/Render/left", 101, viewport=3)
        with self.assertRaisesRegex(RuntimeError, "instance changed"):
            self.readiness._check()

    def test_timeout_identifies_missing_product(self) -> None:
        """Timeout identifies missing product."""
        self.readiness._deadline = 0
        with self.assertRaisesRegex(TimeoutError, "missing_render_products=.*Render/left.*Render/right"):
            self.readiness._check()

    def test_stage_replacement_fails(self) -> None:
        """Stage replacement fails."""
        self.context.get_stage_id.return_value = 43
        with self.assertRaisesRegex(RuntimeError, "Stage changed"):
            self.readiness._check()

    def test_new_asset_loading_requires_new_progress(self) -> None:
        """New asset loading requires new progress."""
        steps = self._start_frames()
        self._frame("/Render/left", 101)
        self.context.get_stage_loading_status.return_value = ("", 0, 1)
        self.assertEqual(next(steps), "update")
        self.assertFalse(self.readiness._frames)
        self.context.get_stage_loading_status.return_value = ("", 0, 0)
        self.assertEqual(next(steps), "update")

    def test_renderer_streaming_blocks_stage_wait(self) -> None:
        """Renderer streaming blocks stage wait."""
        steps = self.readiness._wait_for_stage()
        self.context.get_stage_streaming_status.return_value = True
        self.assertEqual(next(steps), "update")
        self.assertEqual(next(steps), "update")
        self.context.get_stage_streaming_status.return_value = False
        with self.assertRaises(StopIteration):
            next(steps)

    def test_transient_streaming_invalidates_frames(self) -> None:
        """Transient streaming invalidates frames."""
        steps = self._start_frames()
        self._frame("/Render/left", 101)
        self._frame("/Render/right", 201)
        # Busy and idle can both occur between app-update polls.
        self.readiness._on_streaming(SimpleNamespace(payload={"isBusy": True}))
        self.readiness._on_streaming(SimpleNamespace(payload={"isBusy": False}))
        self.assertEqual(next(steps), "update")
        self.assertFalse(self.readiness._frames)
        self.assertEqual(next(steps), "update")

    def test_invalid_manifest_rejected(self) -> None:
        """Invalid manifest rejected."""
        for manifest in ([None], [""], ["/Render/left", "/Render/left"]):
            with self.assertRaises(ValueError):
                loading.LoadingReadiness(manifest)
        with self.assertRaises(ValueError):
            loading.LoadingReadiness([], timeout_seconds=float("nan"))

    def test_unseen_product_requires_counter_progress(self) -> None:
        """Unseen product requires counter progress."""
        steps = self.readiness._wait_for_frames()
        self.assertEqual(next(steps), "update")
        self._frame("/Render/left", 100)
        self._frame("/Render/right", 200)
        self.assertFalse(self.readiness._frames)
        self.assertEqual(next(steps), "update")
        self._frame("/Render/left", 101)
        self._frame("/Render/right", 201)
        with self.assertRaises(StopIteration):
            next(steps)

    def test_already_queued_render_completion_is_accepted(self) -> None:
        """Already queued render completion is accepted."""
        steps = self._start_frames()
        # Request submission time is deliberately irrelevant to readiness.
        self._frame("/Render/left", 101)
        self._frame("/Render/right", 201)
        with self.assertRaises(StopIteration):
            next(steps)

    def _reach_quiet_window(self) -> Iterator[str]:
        self._frame("/Render/left", 100)
        self._frame("/Render/right", 200)
        steps = self.readiness.steps(0)
        self.assertEqual(next(steps), "update")
        self.assertEqual(next(steps), "update")
        self.assertEqual(next(steps), "update")
        self._frame("/Render/left", 101)
        self._frame("/Render/right", 201)
        self.assertEqual(next(steps), "update")
        self.assertEqual(self.readiness._phase, "quiet_loading")
        return steps

    def test_quiet_loading_requires_three_updates_without_reset(self) -> None:
        """Quiet loading requires three updates without reset."""
        steps = self._reach_quiet_window()
        self.assertEqual(next(steps), "update")
        self.assertEqual(next(steps), "update")
        with self.assertRaises(StopIteration):
            next(steps)
        self.assertFalse(self.readiness.audit["physics_reset_required"])
        self.assertEqual(len(self.readiness.audit["quiet_samples"]), 3)
        self.assertNotIn("reset_completed", self.readiness.audit)

    def test_paused_readiness_restores_eco_mode_on_exit(self) -> None:
        """Completion, timeout, and closing the generator restore the exact prior setting."""
        key = "/rtx/ecoMode/enabled"
        settings = loading.carb.settings.get_settings()
        self.addCleanup(self._restore_settings, {key: settings.get(key)})

        for previous in (True, False, None):
            for exit_path in ("completion", "timeout", "close"):
                with self.subTest(previous=previous, exit_path=exit_path):
                    self._restore_settings({key: previous})
                    self.readiness.close()
                    self.readiness = loading.LoadingReadiness(["/Render/left", "/Render/right"])
                    self.addCleanup(self.readiness.close)

                    with closing(self._reach_quiet_window()) as steps:
                        self.assertIs(settings.get(key), False)
                        if exit_path == "completion":
                            self.assertEqual(list(steps), ["update"] * 2)
                        elif exit_path == "timeout":
                            with (
                                patch.object(loading.time, "monotonic", return_value=self.readiness._deadline),
                                self.assertRaisesRegex(TimeoutError, "Loading readiness timed out"),
                            ):
                                next(steps)
                    self.assertIs(settings.get(key), previous)

    def test_late_transient_loading_restarts_entire_quiet_window(self) -> None:
        """Late transient loading restarts entire quiet window."""
        steps = self._reach_quiet_window()
        self.readiness._on_streaming(SimpleNamespace(payload={"isBusy": True}))
        self.readiness._on_streaming(SimpleNamespace(payload={"isBusy": False}))
        self.assertEqual(next(steps), "update")
        self.assertFalse(self.readiness._frames)
        self.assertEqual(len(self.readiness.audit["invalidated_attempts"]), 1)
        self.assertEqual(next(steps), "update")
        self._frame("/Render/left", 102)
        self._frame("/Render/right", 202)
        for _ in range(3):
            self.assertEqual(next(steps), "update")
        with self.assertRaises(StopIteration):
            next(steps)
        self.assertEqual(self.readiness.audit["products"]["/Render/left"]["frame_number"], 102)

    def test_retry_keeps_original_deadline(self) -> None:
        """Retry keeps original deadline."""
        steps = self._reach_quiet_window()
        deadline = self.readiness._deadline
        self.context.get_stage_streaming_status.return_value = True
        self.assertEqual(next(steps), "update")
        self.assertEqual(self.readiness._deadline, deadline)
        with patch.object(loading.time, "monotonic", return_value=deadline):
            with self.assertRaises(TimeoutError):
                next(steps)
        self.assertNotIn("readiness_completed", self.readiness.audit)

    def test_explicit_nonrendering_workload(self) -> None:
        """Explicit nonrendering workload."""
        self.context.get_stage_streaming_status.return_value = True
        readiness = loading.LoadingReadiness([])
        try:
            self.assertEqual(list(readiness.steps(0)), ["update"] * 5)
            self.assertEqual(readiness.audit["products"], {})
        finally:
            readiness.close()

    def test_readiness_waits_for_the_async_renderer_attach_and_its_loads(self) -> None:
        """An empty manifest still waits for RTX to attach and for the materials it then loads."""
        self.context.get_attached_hydra_engine_names.return_value = []
        self.material_library_ready = False
        readiness = loading.LoadingReadiness([])
        self.addCleanup(readiness.close)
        steps = readiness.steps(0)
        for _ in range(50):
            self.assertEqual(next(steps), "update")
        self.assertIsNone(readiness.audit["renderer_attach"]["attached"])
        # The renderer attaches and loads its built-in and scene materials through the stage loading status.
        self.context.get_attached_hydra_engine_names.return_value = ["rtx"]
        self.context.get_stage_loading_status.return_value = ("WhiteShadowCatcher.mdl", 0, 12)
        for _ in range(5):
            self.assertEqual(next(steps), "update")
        self.assertIsNotNone(readiness.audit["renderer_attach"]["attached"])
        # The material library finishes its cache rebuild only after the renderer is up.
        self.context.get_stage_loading_status.return_value = ("", 0, 0)
        for _ in range(5):
            self.assertEqual(next(steps), "update")
        self.assertEqual(readiness.audit["material_library"], {"required": True, "ready": None})
        self.material_library_ready = True
        self.assertEqual(list(steps), ["update"] * 4)
        self.assertIsNotNone(readiness.audit["material_library"]["ready"])
        self.assertIsNone(readiness.audit["renderer_wait_timed_out"])

    def test_renderer_startup_wait_is_bounded(self) -> None:
        """A renderer that never attaches costs at most the renderer budget, is recorded, and is not fatal."""
        self.context.get_attached_hydra_engine_names.return_value = []
        self.material_library_ready = False
        now = [0.0]
        with (
            patch.object(loading.time, "monotonic", side_effect=lambda: now[0]),
            patch.object(loading.carb, "log_warn") as warn,
        ):
            readiness = loading.LoadingReadiness([])
            self.addCleanup(readiness.close)
            steps = readiness.steps(0)
            for _ in range(20):
                self.assertEqual(next(steps), "update")
            self.assertIsNone(readiness.audit["renderer_wait_timed_out"])
            # Past the renderer budget but well inside the 300 s readiness deadline.
            now[0] = loading.RENDERER_WAIT_S + 1.0
            self.assertEqual(list(steps), ["update"] * 4)
        self.assertEqual(warn.call_count, 1)
        self.assertIsNotNone(readiness.audit["renderer_wait_timed_out"])
        self.assertIsNone(readiness.audit["renderer_attach"]["attached"])
        self.assertIsNone(readiness.audit["material_library"]["ready"])

    def test_renderer_startup_wait_fits_a_short_readiness_timeout(self) -> None:
        """With a readiness timeout under the renderer budget, the renderer wait still ends first and is not fatal."""
        self.context.get_attached_hydra_engine_names.return_value = []
        now = [0.0]
        with patch.object(loading.time, "monotonic", side_effect=lambda: now[0]):
            readiness = loading.LoadingReadiness([], timeout_seconds=60.0)
            self.addCleanup(readiness.close)
            steps = readiness.steps(0)
            for _ in range(5):
                self.assertEqual(next(steps), "update")
            # Half the readiness timeout has passed: the renderer wait gives up, readiness itself has not.
            now[0] = 31.0
            self.assertEqual(list(steps), ["update"] * 4)
        self.assertIsNotNone(readiness.audit["renderer_wait_timed_out"])
        self.assertIsNone(readiness.audit["renderer_attach"]["attached"])

    def test_no_renderer_wait_without_rtx(self) -> None:
        """Without RTX nothing waits for an attach or for the material library, which needs RTX to finish."""
        self.rtx_expected = False
        self.context.get_attached_hydra_engine_names.return_value = []
        self.material_library_ready = False
        readiness = loading.LoadingReadiness([])
        self.addCleanup(readiness.close)
        self.assertEqual(list(readiness.steps(0)), ["update"] * 5)
        self.assertEqual(readiness.audit["renderer_attach"], {"required": False, "attached": None})
        self.assertEqual(readiness.audit["material_library"], {"required": None, "ready": None})
        self.assertIsNone(readiness.audit["renderer_wait_timed_out"])

    def test_material_library_without_a_cache_is_not_awaited(self) -> None:
        """A library that cannot report readiness is recorded as not required instead of as ready."""
        self.material_library_ready = None
        readiness = loading.LoadingReadiness([])
        self.addCleanup(readiness.close)
        self.assertEqual(list(readiness.steps(0)), ["update"] * 5)
        self.assertEqual(readiness.audit["material_library"], {"required": False, "ready": None})
        self.assertIsNotNone(readiness.audit["renderer_attach"]["attached"])

    def test_material_library_ready_state_is_read_from_the_library(self) -> None:
        """The library's ready flags map to ready or pending, and to nothing to wait for when unavailable."""

        class ReadyState(enum.IntEnum):
            NOT_READY = 0
            JSON_READY = 1
            APP_READY = 2
            ALL_READY = JSON_READY | APP_READY

        library = SimpleNamespace(ReadyState=ReadyState, material_ready_state=ReadyState.NOT_READY)
        modules = {
            "omni.kit.material.library": SimpleNamespace(material_library=library),
            "omni.kit.material.library.material_library": library,
        }
        manager = self.app.get_extension_manager.return_value
        manager.is_extension_enabled.return_value = True
        settings = Mock()
        settings.get_as_bool.return_value = True
        with (
            patch.dict(sys.modules, modules),
            patch.object(loading.carb.settings, "get_settings", return_value=settings),
        ):
            self.assertIs(_QUERY_MATERIAL_LIBRARY_READY(), False)
            library.material_ready_state = ReadyState.APP_READY
            self.assertIs(_QUERY_MATERIAL_LIBRARY_READY(), False)
            # The library sets the flags with ``|=``, which leaves a plain int.
            library.material_ready_state = int(ReadyState.APP_READY) | int(ReadyState.JSON_READY)
            self.assertIs(_QUERY_MATERIAL_LIBRARY_READY(), True)
            settings.get_as_bool.return_value = False
            self.assertIsNone(_QUERY_MATERIAL_LIBRARY_READY())
            settings.get_as_bool.return_value = True
            manager.is_extension_enabled.return_value = False
            self.assertIsNone(_QUERY_MATERIAL_LIBRARY_READY())
            manager.is_extension_enabled.return_value = True
            del library.material_ready_state
            self.assertIsNone(_QUERY_MATERIAL_LIBRARY_READY())

    def test_rtx_renderer_expected_honors_enabled_renderers(self) -> None:
        """RTX is awaited only when its extension is enabled and ``/renderer/enabled`` does not exclude it."""
        manager = self.app.get_extension_manager.return_value
        settings = Mock()
        with patch.object(loading.carb.settings, "get_settings", return_value=settings):
            for extension_enabled, renderers, expected in (
                (True, None, True),
                (True, "rtx", True),
                (True, "pxr, rtx", True),
                (True, "pxr", False),
                (False, "rtx", False),
            ):
                manager.is_extension_enabled.return_value = extension_enabled
                settings.get.return_value = renderers
                self.assertEqual(_IS_RTX_RENDERER_EXPECTED(), expected, (extension_enabled, renderers))

    def test_paused_readiness_rejects_physics_steps(self) -> None:
        """Any physics step during paused readiness fails instead of moving the start state."""
        readiness = loading.LoadingReadiness([])
        self.addCleanup(readiness.close)
        steps = readiness.steps(0)
        self.assertEqual(next(steps), "update")
        self.assertTrue(readiness.audit["physics_hold"])
        stepped = {"timeline_time_s": 0.0, "physics_time_s": 1 / 60, "physics_steps": 1}
        with patch.object(loading, "physics_state", return_value=stepped):
            with self.assertRaisesRegex(RuntimeError, "Physics advanced during paused loading readiness"):
                next(steps)

    def test_paused_readiness_rejects_a_playing_timeline(self) -> None:
        """Readiness cannot start while the timeline plays."""
        self.timeline.is_playing.return_value = True
        with self.assertRaisesRegex(RuntimeError, "started playing"):
            loading.LoadingReadiness([])

    def test_streaming_can_be_required_without_paused_products(self) -> None:
        """A time-driven-only manifest still drains renderer streaming before playback."""
        self.context.get_stage_streaming_status.return_value = True
        readiness = loading.LoadingReadiness([], streaming_required=True)
        try:
            self.assertTrue(readiness.audit["streaming_required"])
            self.assertTrue(readiness._assets_busy())
        finally:
            readiness.close()

    def test_stage_open_waits_for_usd_assets_regardless_of_fast_updates(self) -> None:
        """Stage open waits for USD assets regardless of fast updates."""
        self.context.get_stage_loading_status.return_value = ("", 0, 1)
        steps = loading.stage_loading_steps()
        for _ in range(20):
            self.assertEqual(next(steps), "update")
        self.context.get_stage_loading_status.return_value = ("", 0, 0)
        with self.assertRaises(StopIteration):
            next(steps)


class TestFinishLoading(omni.kit.test.AsyncTestCase):
    """Check the loading-to-measurement boundary without a renderer or remote assets."""

    def _loading_benchmark(self, benchmark: _BaseIsaacBenchmarkCore) -> _BaseIsaacBenchmarkCore:
        benchmark.benchmark_name = "benchmark_boundary_test"
        benchmark._loading_failed = False
        benchmark._loading_errors = []
        benchmark._loading_log_handle = None
        benchmark.context = SimpleNamespace(phase="loading")
        benchmark._metadata = []
        benchmark._test_phases = []
        benchmark.settings = Mock()
        benchmark.settings.get.return_value = False
        benchmark.settings.get_as_bool.return_value = False
        return benchmark

    async def test_loading_error_observer_filters_severity(self) -> None:
        """Only errors logged during loading are retained."""
        import carb.logging

        benchmark = _BaseIsaacBenchmarkCore()
        benchmark._loading_errors = []
        for level in (carb.logging.LEVEL_INFO, carb.logging.LEVEL_WARN, carb.logging.LEVEL_ERROR):
            benchmark._observe_loading_error(
                SimpleNamespace(payload={"source": "test", "message": "loading message", "level": level})
            )
        self.assertEqual(benchmark._loading_errors, ["test: loading message"])

    async def test_sync_and_async_share_one_step_sequence(self) -> None:
        """Both variants perform exactly the shared generator's updates, then start measurement."""
        app = Mock()
        operations = []
        app.update.side_effect = lambda: operations.append("sync")

        async def next_update() -> None:
            operations.append("async")

        app.next_update_async.side_effect = next_update
        for cls, is_async in ((BaseIsaacBenchmark, False), (BaseIsaacBenchmarkAsync, True)):
            benchmark = Mock()
            benchmark._finish_loading_steps.return_value = (step for step in ["update"] * 3)

            async def set_phase(phase: str) -> None:
                operations.append(phase)

            if is_async:
                benchmark.set_phase.side_effect = set_phase
            else:
                benchmark.set_phase.side_effect = lambda phase: operations.append(phase)
            with patch.object(base_benchmark.omni.kit.app, "get_app", return_value=app):
                if is_async:
                    await cls.finish_loading(benchmark, [], benchmark_phase="benchmark")
                else:
                    cls.finish_loading(benchmark, [], benchmark_phase="benchmark")
        self.assertEqual(operations, ["sync"] * 3 + ["benchmark"] + ["async"] * 3 + ["benchmark"])

    async def test_async_cancellation_aborts_loading(self) -> None:
        """Cancellation closes the shared steps, which releases observers and blocks publication."""
        benchmark = self._loading_benchmark(_BaseIsaacBenchmarkCore())
        recorder = Mock()
        benchmark._active_recorders = {recorder}
        plan = {"products": [], "paused": [], "paused_aovs": {}, "defer_streaming": False}
        warmup = Mock()
        readiness = Mock()
        readiness.steps.return_value = iter(["update"])
        app = Mock()

        async def cancel() -> None:
            raise asyncio.CancelledError()

        app.next_update_async.side_effect = cancel
        with (
            patch.object(base_benchmark.omni.kit.app, "get_app", return_value=app),
            patch.object(benchmark, "_begin_fixed_step_start", return_value=(plan, warmup), create=True),
            patch.object(base_benchmark, "LoadingReadiness", return_value=readiness),
            patch.object(base_benchmark, "logger") as logger,
        ):
            with self.assertRaises(asyncio.CancelledError):
                await BaseIsaacBenchmarkAsync.finish_loading(benchmark, [])
        logger.error.assert_called_once()
        readiness.close.assert_called()
        warmup.close.assert_called_once()
        recorder.stop_collecting.assert_called_once()
        self.assertTrue(benchmark._loading_failed)
        with self.assertRaisesRegex(RuntimeError, "loading readiness failed"):
            benchmark._finalize_impl()

    async def test_loading_audit_is_written_after_loading_recorders_stop(self) -> None:
        """Audit I/O happens after the loading runtime stops and before the benchmark phase starts."""
        clock = [0.0]
        app = Mock()
        app.get_time_since_start_ms.side_effect = lambda: clock[0]
        app.get_update_number.return_value = 18
        benchmark = self._loading_benchmark(_BaseIsaacBenchmarkCore())
        runtime = RuntimeRecorder(benchmark.context)
        other_recorder = Mock()
        other_recorder.get_data.return_value = MeasurementData()
        benchmark.recorders = [other_recorder, runtime]
        benchmark._active_recorders = {other_recorder, runtime}
        plan = {"products": [], "paused": [], "paused_aovs": {}, "defer_streaming": False}
        warmup = Mock()
        warmup.steps.return_value = iter(())
        readiness = Mock()

        def readiness_steps(warmup_frames: int) -> Iterator[str]:
            clock[0] = 7.0
            readiness.audit = {"contract": "initial_views_v2"}
            return iter(())

        readiness.steps.side_effect = readiness_steps
        original_write = Path.write_text

        def write_audit(path: Path, text: str) -> int:
            self.assertFalse(benchmark._active_recorders)
            self.assertEqual(benchmark.context.phase, "loading")
            clock[0] += 100
            return original_write(path, text)

        with tempfile.TemporaryDirectory() as directory:
            benchmark._metrics_output_folder = directory
            with (
                patch.object(base_benchmark.omni.kit.app, "get_app", return_value=app),
                patch.object(benchmark, "_begin_fixed_step_start", return_value=(plan, warmup), create=True),
                patch.object(benchmark, "_record_fixed_step_start", create=True),
                patch.object(base_benchmark, "LoadingReadiness", return_value=readiness),
                patch.object(base_benchmark, "app_snapshot", side_effect=lambda: {"app_ms": clock[0]}),
                patch.object(Path, "write_text", autospec=True, side_effect=write_audit),
                patch("builtins.print"),
            ):
                runtime.start_collecting()
                BaseIsaacBenchmark.finish_loading(benchmark, [])
            self.assertEqual(benchmark.loading_audit["loading_runtime_ms"], 7.0)
            self.assertGreaterEqual(benchmark.loading_audit["loading_stopped"]["app_ms"], 7.0)
            self.assertEqual(runtime._start_ms, 107.0)
            self.assertEqual(benchmark.context.phase, "benchmark")
            file = next(Path(directory).glob("loading_*.json"))
            self.assertEqual(json.loads(file.read_text()), benchmark.loading_audit)
            app.update.assert_not_called()

    async def test_loading_errors_fail_the_boundary(self) -> None:
        """An error logged during loading fails finish_loading and blocks publication."""
        benchmark = self._loading_benchmark(_BaseIsaacBenchmarkCore())
        benchmark._active_recorders = set()
        benchmark._loading_errors = ["usd: missing asset"]
        with self.assertRaisesRegex(RuntimeError, "Errors during benchmark loading: usd: missing asset"):
            benchmark._complete_loading({})
        self.assertTrue(benchmark._loading_failed)
