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

"""Render real thumbnails with Isaac Sim's RTX renderer."""

from __future__ import annotations

import asyncio
import importlib.util
import json
import os
import signal
import subprocess
import tempfile
import threading
from dataclasses import dataclass
from pathlib import Path
from unittest.mock import MagicMock, patch

import carb.settings
import numpy as np
import omni.kit.test
import omni.usd
from isaacsim.asset.thumbnail import (
    CAPTURE_SETTINGS,
    Background,
    CaptureError,
    Resolution,
    ReviewStageCapture,
    ThumbnailRequest,
    ThumbnailStatus,
    capture_main_context,
    generate_thumbnail,
    run_in_worker,
)
from isaacsim.asset.thumbnail.impl import kit_capture, kit_worker
from isaacsim.asset.thumbnail.impl.kit_worker import (
    request_from_dict,
    request_to_dict,
    result_from_dict,
    result_to_dict,
)
from PIL import Image
from pxr import Gf, Usd, UsdGeom, UsdLux


def _write_asset(path: Path, *, stray_ground: bool = False, dome_light: bool = False) -> Path:
    """Write a Z-up robot-like asset: two colored boxes under `/Robot`."""
    stage = Usd.Stage.CreateNew(path.as_posix())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    robot = UsdGeom.Xform.Define(stage, "/Robot")
    base = UsdGeom.Cube.Define(stage, "/Robot/Base")
    base.GetSizeAttr().Set(0.2)
    base.GetDisplayColorAttr().Set([Gf.Vec3f(0.8, 0.3, 0.1)])
    arm = UsdGeom.Cube.Define(stage, "/Robot/Arm")
    arm.GetSizeAttr().Set(0.1)
    arm.GetDisplayColorAttr().Set([Gf.Vec3f(0.2, 0.5, 0.9)])
    UsdGeom.XformCommonAPI(arm).SetTranslate(Gf.Vec3d(0.0, 0.0, 0.15))
    if dome_light:
        UsdLux.DomeLight.Define(stage, "/Robot/Lights/Dome").CreateIntensityAttr(500.0)
    if stray_ground:
        ground = UsdGeom.Mesh.Define(stage, "/World/GroundPlane")
        ground.CreatePointsAttr([(-25, -25, 0), (25, -25, 0), (25, 25, 0), (-25, 25, 0)])
        ground.CreateFaceVertexCountsAttr([4])
        ground.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    stage.SetDefaultPrim(robot.GetPrim())
    stage.GetRootLayer().Save()
    return path


# Bodies appended to the fake worker script after it starts its heartbeat child and writes the ready marker.
_SLEEPING_WORKER = "time.sleep(120)\n"
_GRACEFUL_WORKER = (
    "def stop(signum, frame):\n    marker.write_text('SIGTERM')\n    sys.exit(3)\n"
    "signal.signal(signal.SIGTERM, stop)\n"
    "time.sleep(120)\n"
)
_IGNORING_WORKER = "signal.signal(signal.SIGTERM, signal.SIG_IGN)\ntime.sleep(120)\n"
# Exits at once; the race tests hold `_drain` so the stop begins after the worker fully exited.
_EXITING_WORKER = "sys.exit(0)\n"


@dataclass
class _StoppedRun:
    """What a stopped fake worker left behind."""

    processes: list[subprocess.Popen]
    signals: list[tuple[signal.Signals, bool]]
    heartbeat_before: str
    heartbeat_after: str
    jobs_dir_exists: bool


class TestThumbnailCapture(omni.kit.test.AsyncTestCase):
    """RTX captures through the thumbnail pipeline."""

    async def setUp(self) -> None:
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)
        await omni.usd.get_context().new_stage_async()

    async def tearDown(self) -> None:
        await omni.usd.get_context().new_stage_async()
        self._temp.cleanup()

    async def test_generate_thumbnail_captures_asset_with_stray_ground(self) -> None:
        asset = _write_asset(self.folder / "robot.usda", stray_ground=True)
        request = ThumbnailRequest(asset, resolution=Resolution(160, 96))
        result = await generate_thumbnail(request, ReviewStageCapture())
        self.assertIs(result.status, ThumbnailStatus.CAPTURED, result.message)
        self.assertEqual(result.output_path, self.folder / ".thumbs" / "160x96" / "robot.usda.png")
        with Image.open(result.output_path) as image:
            self.assertEqual(image.size, (160, 96))
        self.assertTrue(result.attempts[-1].check.passed)

    async def test_generate_thumbnail_captures_large_geometric_default_prim(self) -> None:
        """Render a geometric asset root at 1024 pixels without rejecting its valid image."""
        asset = self.folder / "cube.usda"
        stage = Usd.Stage.CreateNew(str(asset))
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        cube = UsdGeom.Cube.Define(stage, "/Cube")
        cube.GetDisplayColorAttr().Set([Gf.Vec3f(0.8, 0.3, 0.1)])
        stage.SetDefaultPrim(cube.GetPrim())
        stage.GetRootLayer().Save()
        result = await generate_thumbnail(
            ThumbnailRequest(asset, resolution=Resolution(1024, 1024)), ReviewStageCapture()
        )
        self.assertIs(result.status, ThumbnailStatus.CAPTURED, result.message)
        self.assertTrue(result.attempts[-1].check.passed)
        with Image.open(result.output_path) as image:
            self.assertEqual(image.size, (1024, 1024))

    async def test_generate_thumbnail_transparent_writes_rgba(self) -> None:
        asset = _write_asset(self.folder / "robot.usda", dome_light=True)
        request = ThumbnailRequest(asset, resolution=Resolution(128, 128), background=Background.TRANSPARENT)
        result = await generate_thumbnail(request, ReviewStageCapture())
        self.assertIs(result.status, ThumbnailStatus.CAPTURED, result.message)
        with Image.open(result.output_path) as image:
            self.assertEqual(image.mode, "RGBA")
            alpha = np.asarray(image)[..., 3]
        self.assertEqual(int(alpha[0, 0]), 0)
        self.assertGreater(int((alpha > 0).sum()), 100)
        raw = await capture_main_context("/ThumbnailCamera", 128, 128, transparent=True)
        self.assertEqual(int(raw[0, 0, 3]), 0)
        self.assertGreater(int((raw[..., 3] == 255).sum()), 100)

    async def test_capture_restores_render_settings(self) -> None:
        settings = carb.settings.get_settings()
        asset = _write_asset(self.folder / "robot.usda")
        request = ThumbnailRequest(asset, resolution=Resolution(64, 64))
        # Opens a review stage and starts the RTX engine. Both reset render settings themselves (Kit applies render
        # settings on stage open, and the engine writes its defaults on start), so measure only the capture.
        self.assertIs((await generate_thumbnail(request, ReviewStageCapture())).status, ThumbnailStatus.CAPTURED)
        settings.set("/rtx/rendermode", "PathTracing")
        settings.set("/app/viewport/grid/enabled", True)
        keys = list(CAPTURE_SETTINGS) + [
            "/app/captureFrame/setAlphaTo1",
            "/rtx/post/backgroundZeroAlpha/enabled",
            "/rtx/post/backgroundZeroAlpha/backgroundComposite",
            "/rtx/post/backgroundZeroAlpha/premultiplyColorByAlpha",
            "/rtx/post/backgroundZeroAlpha/outputAlphaInComposite",
        ]
        before = {key: settings.get(key) for key in keys}
        pixels = await capture_main_context("/ThumbnailCamera", 64, 64, transparent=True)
        self.assertEqual(pixels.shape, (64, 64, 4))
        self.assertEqual({key: settings.get(key) for key in keys}, before)

    async def test_concurrent_captures_restore_settings_and_keep_alpha(self) -> None:
        settings = carb.settings.get_settings()
        keys = ["/app/captureFrame/setAlphaTo1", "/rtx/post/backgroundZeroAlpha/enabled"]
        before = {key: settings.get(key) for key in keys}
        context = MagicMock()
        context.get_attached_hydra_engine_names.return_value = ["rtx"]
        texture = MagicMock()
        texture.get_aov_info.return_value = [{"texture": {"rp_resource": 1}}]

        def observe(**kwargs) -> MagicMock:
            for _ in range(kit_capture.SETTLE_FRAMES):
                kwargs["on_event"]({"result_handle": 1})
            return MagicMock()

        def write_image(path, resource) -> None:
            alpha = 255 if settings.get("/app/captureFrame/setAlphaTo1") else 0
            Image.new("RGBA", (64, 64), (100, 120, 140, alpha)).save(path)

        async def next_frames(count) -> None:
            await asyncio.sleep(0)

        dispatcher = MagicMock()
        dispatcher.observe_event.side_effect = observe
        renderer = MagicMock()
        renderer.capture_next_frame_rp_resource_to_file.side_effect = write_image
        with (
            patch.object(kit_capture.omni.usd, "get_context", return_value=context),
            patch.object(kit_capture.omni.kit.hydra_texture, "create_hydra_texture", return_value=texture),
            patch.object(kit_capture, "get_eventdispatcher", return_value=dispatcher),
            patch.object(
                kit_capture.omni.kit.renderer_capture, "acquire_renderer_capture_interface", return_value=renderer
            ),
            patch.object(kit_capture, "_next_frames", side_effect=next_frames),
        ):
            transparent, opaque = await asyncio.gather(
                capture_main_context("/ThumbnailCamera", 64, 64, transparent=True),
                capture_main_context("/ThumbnailCamera", 64, 64, transparent=False),
            )
        self.assertEqual(int(transparent[0, 0, 3]), 0)
        self.assertTrue(np.all(opaque[..., 3] == 255))
        self.assertEqual({key: settings.get(key) for key in keys}, before)

    async def test_capture_main_context_rejects_missing_camera(self) -> None:
        with self.assertRaises(CaptureError):
            await capture_main_context("/NoSuchCamera", 64, 64)

    async def test_review_stage_capture_refuses_unsaved_changes(self) -> None:
        context = omni.usd.get_context()
        user_scene = self.folder / "user_scene.usda"
        scene = Usd.Stage.CreateNew(user_scene.as_posix())
        scene.GetRootLayer().Save()
        scene = None
        opened, _ = await context.open_stage_async(user_scene.as_posix())
        self.assertTrue(opened)
        context.get_stage().DefinePrim("/UserWork", "Xform")
        context.set_pending_edit(True)
        asset = _write_asset(self.folder / "robot.usda")
        result = await generate_thumbnail(ThumbnailRequest(asset, resolution=Resolution(64, 64)), ReviewStageCapture())
        self.assertIs(result.status, ThumbnailStatus.FAILED)
        self.assertIn("unsaved changes", result.message)
        self.assertTrue(context.get_stage().GetPrimAtPath("/UserWork").IsValid())


class TestThumbnailWorker(omni.kit.test.AsyncTestCase):
    """Serialization and the headless worker."""

    async def setUp(self) -> None:
        self._temp = tempfile.TemporaryDirectory()
        self.folder = Path(self._temp.name)

    async def tearDown(self) -> None:
        self._temp.cleanup()

    async def test_worker_progress_is_opt_in(self) -> None:
        settings = MagicMock(spec=["get_as_bool", "get_as_string"])
        enabled_key = "/exts/isaacsim.asset.thumbnail/record_worker_progress"
        output_key = "/exts/omni.kit.test/testOutputPath"
        values = {enabled_key: False, output_key: str(self.folder)}
        settings.get_as_bool.side_effect = lambda key: values[key]
        settings.get_as_string.side_effect = lambda key: values[key]
        with patch.object(kit_worker.carb.settings, "get_settings", return_value=settings):
            self.assertEqual(kit_worker._worker_progress_args("worker"), [])
            settings.get_as_string.assert_not_called()
            values[enabled_key] = True
            self.assertEqual(
                kit_worker._worker_progress_args("worker"),
                ["--progress-log", str(self.folder / "worker.progress.log")],
            )
            settings.get_as_string.assert_called_with(output_key)
            values[output_key] = ""
            self.assertEqual(kit_worker._worker_progress_args("worker"), [])
        with patch.object(kit_worker.carb.settings, "get_settings", side_effect=RuntimeError("diagnostic unavailable")):
            self.assertEqual(kit_worker._worker_progress_args("worker"), [])

    async def test_worker_progress_records_only_fixed_phases(self) -> None:
        spec = importlib.util.spec_from_file_location("thumbnail_worker_progress_test", kit_worker._worker_script())
        worker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(worker)
        with patch.object(Path, "open") as opening:
            worker._PhaseRecorder()("app_init_begin")
            opening.assert_not_called()
        path = self.folder / "progress.log"
        record = worker._PhaseRecorder(path)
        record("untrusted arbitrary payload")
        self.assertFalse(path.exists())
        record("app_init_begin")
        first = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(set(first), {"phase", "pid", "elapsed_seconds"})
        self.assertEqual(first["phase"], "app_init_begin")
        self.assertIsInstance(first["pid"], int)
        self.assertIsInstance(first["elapsed_seconds"], float)
        self.assertEqual(first["elapsed_seconds"], 0.0)
        record("app_init_done")
        self.assertEqual(len(path.read_text(encoding="utf-8").splitlines()), 2)

    async def test_worker_progress_failure_preserves_original_exception(self) -> None:
        spec = importlib.util.spec_from_file_location("thumbnail_worker_progress_test", kit_worker._worker_script())
        worker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(worker)
        original = RuntimeError("controlled generation failure")
        with patch.object(Path, "open", side_effect=PermissionError("diagnostic write denied")):
            with self.assertRaises(RuntimeError) as caught:
                try:
                    raise original
                finally:
                    worker._PhaseRecorder(self.folder / "progress.log")("app_close_begin")
        self.assertIs(caught.exception, original)

    async def test_request_and_result_round_trip(self) -> None:
        request = ThumbnailRequest(
            self.folder / "robot.usd",
            resolution=Resolution(320, 200),
            background=Background.LIGHT,
            fill_percent=70.0,
            keep_asset_lights=True,
            output_path=self.folder / "out.png",
            validate_image=False,
        )
        self.assertEqual(request_from_dict(request_to_dict(request)), request)

    async def test_run_in_worker_leaves_open_stage_untouched(self) -> None:
        context = omni.usd.get_context()
        await context.new_stage_async()
        context.get_stage().DefinePrim("/UserWork", "Xform")
        root_layer = context.get_stage().GetRootLayer().identifier

        asset = _write_asset(self.folder / "robot.usda", stray_ground=True)
        requests = [
            ThumbnailRequest(asset, resolution=Resolution(96, 96)),
            ThumbnailRequest(asset, resolution=Resolution(96, 96), background=Background.LIGHT),
            ThumbnailRequest(
                asset, resolution=Resolution(96, 96), output_path=self.folder / "preview.png", validate_image=False
            ),
        ]
        results = await run_in_worker(requests)

        self.assertEqual(len(results), 3)
        for result in results:
            self.assertIs(result.status, ThumbnailStatus.CAPTURED, result.message)
            self.assertTrue(result.output_path.is_file())
            self.assertEqual(result_from_dict(result_to_dict(result)), result)
        self.assertEqual(results[1].output_path.name, "robot.usda_light.png")
        self.assertIsNotNone(results[0].attempts[-1].check)
        self.assertIsNone(results[2].attempts[-1].check)
        self.assertEqual(context.get_stage().GetRootLayer().identifier, root_layer)
        self.assertTrue(context.get_stage().GetPrimAtPath("/UserWork").IsValid())

    async def test_worker_launch_error_returns_failed_results(self) -> None:
        request = ThumbnailRequest(self.folder / "robot.usda")
        with patch.object(kit_worker.subprocess, "Popen", side_effect=PermissionError("launcher denied")):
            results = await run_in_worker([request])
        self.assertIs(results[0].status, ThumbnailStatus.FAILED)
        self.assertIn("launcher denied", results[0].message)

    async def test_cancelled_worker_stops_before_removing_jobs(self) -> None:
        run = await self._run_stopped_worker(_SLEEPING_WORKER, cancel=True)
        self._check_stopped(run)

    async def test_timed_out_worker_stops_before_removing_jobs(self) -> None:
        run = await self._run_stopped_worker(_SLEEPING_WORKER, cancel=False)
        self._check_stopped(run)

    async def test_stop_requests_graceful_shutdown_first(self) -> None:
        self._require_posix()
        run = await self._run_stopped_worker(_GRACEFUL_WORKER, cancel=True)
        self._check_stopped(run)
        self.assertEqual((self.folder / "terminated").read_text(), "SIGTERM")
        self.assertEqual([sig for sig, _ in run.signals], [signal.SIGTERM, signal.SIGKILL])

    async def test_stop_kills_worker_that_ignores_sigterm(self) -> None:
        self._require_posix()
        run = await self._run_stopped_worker(_IGNORING_WORKER, cancel=False)
        self._check_stopped(run)
        self.assertEqual([sig for sig, _ in run.signals], [signal.SIGTERM, signal.SIGKILL])

    async def test_cancel_racing_worker_exit_signals_unreaped_group(self) -> None:
        self._require_posix()
        run = await self._run_stopped_worker(_EXITING_WORKER, cancel=True, hold_drain=True)
        self._check_stopped(run)
        self._check_raced_exit(run)

    async def test_timeout_racing_worker_exit_signals_unreaped_group(self) -> None:
        self._require_posix()
        run = await self._run_stopped_worker(_EXITING_WORKER, cancel=False, hold_drain=True)
        self._check_stopped(run)
        self._check_raced_exit(run)

    def _require_posix(self) -> None:
        if os.name == "nt":
            self.skipTest("Process-group signals are POSIX-only; Windows uses taskkill")

    def _check_stopped(self, run: _StoppedRun) -> None:
        leader = run.processes[0]
        self.assertIsNotNone(leader.returncode, "Worker was not reaped after cleanup")
        self.assertEqual(run.heartbeat_after, run.heartbeat_before, "Worker descendant is still running")
        self.assertFalse(run.jobs_dir_exists, "Temporary job files were removed before the worker stopped")

    def _check_raced_exit(self, run: _StoppedRun) -> None:
        # The worker exited and was drained before the stop began; every group signal must still find the leader
        # unreaped, or its PID could name another process group.
        self.assertEqual(run.processes[0].returncode, 0)
        self.assertEqual([sig for sig, _ in run.signals], [signal.SIGTERM, signal.SIGKILL])
        self.assertTrue(all(unreaped for _, unreaped in run.signals), run.signals)

    async def _run_stopped_worker(self, worker_body: str, *, cancel: bool, hold_drain: bool = False) -> _StoppedRun:
        """Run a fake worker that leaves a heartbeat-writing descendant, then cancel it or let it time out.

        With `hold_drain`, the drain thread finishes reading and waiting but is held before the event loop sees it
        finish, until the final SIGKILL. This opens the window where `communicate` would already have reaped the
        leader while a stop is still about to signal its group.
        """
        ready = self.folder / "ready"
        heartbeat = self.folder / "heartbeat"
        child = self.folder / "child.py"
        child.write_text(
            "import pathlib, signal, time\n"
            "signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
            f"path = pathlib.Path({str(heartbeat)!r})\n"
            "while True:\n    path.write_text(str(time.monotonic_ns()))\n    time.sleep(.05)\n",
            encoding="utf-8",
        )
        script = self.folder / "worker.py"
        script.write_text(
            "import pathlib, signal, subprocess, sys, time\n"
            f"marker = pathlib.Path({str(self.folder / 'terminated')!r})\n"
            # The child does not share stdout, so only the leader's exit decides when the drain reaches EOF.
            f"subprocess.Popen([sys.executable, {str(child)!r}], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)\n"
            f"pathlib.Path({str(ready)!r}).write_text('ready')\n" + worker_body,
            encoding="utf-8",
        )
        processes: list[subprocess.Popen] = []
        signals: list[tuple[signal.Signals, bool]] = []
        popen = subprocess.Popen
        signal_group = kit_worker._signal_group
        drain = kit_worker._drain
        drained = threading.Event()
        release_drain = threading.Event()

        def launch(*args, **kwargs) -> subprocess.Popen:
            process = popen(*args, **kwargs)
            processes.append(process)
            return process

        def record_signal(pid: int, sig: signal.Signals) -> None:
            try:
                os.waitid(os.P_PID, pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
                unreaped = True
            except ChildProcessError:
                unreaped = False
            signals.append((sig, unreaped))
            signal_group(pid, sig)
            if sig == signal.SIGKILL:
                release_drain.set()

        def held_drain(process: subprocess.Popen) -> str:
            output = drain(process)
            drained.set()
            release_drain.wait(30)
            return output

        task = None
        try:
            with (
                patch.object(kit_worker, "_worker_script", return_value=script),
                patch.object(kit_worker.subprocess, "Popen", side_effect=launch),
                patch.object(kit_worker, "_signal_group", side_effect=record_signal),
                patch.object(kit_worker, "_STOP_GRACE_SECONDS", 1.0),
                patch.object(kit_worker, "_drain", side_effect=held_drain if hold_drain else drain),
            ):
                task = asyncio.create_task(
                    run_in_worker([ThumbnailRequest(self.folder / "robot.usda")], timeout=30 if cancel else 10)
                )

                async def wait_ready() -> None:
                    while not (ready.exists() and heartbeat.exists()):
                        await asyncio.sleep(0.05)
                    while hold_drain and not drained.is_set():
                        await asyncio.sleep(0.05)

                await asyncio.wait_for(wait_ready(), 30)
                if cancel:
                    task.cancel()
                    asyncio.get_running_loop().call_soon(task.cancel)
                    with self.assertRaises(asyncio.CancelledError):
                        await task
                else:
                    results = await task
                    self.assertIs(results[0].status, ThumbnailStatus.FAILED)
                    self.assertIn("timed out", results[0].message)
                heartbeat_before = heartbeat.read_text()
                await asyncio.sleep(0.2)
                jobs = Path(processes[0].args[processes[0].args.index("--jobs") + 1])
                return _StoppedRun(processes, signals, heartbeat_before, heartbeat.read_text(), jobs.parent.exists())
        finally:
            release_drain.set()
            for process in processes:
                if process.poll() is None:
                    if os.name == "nt":
                        process.kill()
                    else:
                        signal_group(process.pid, signal.SIGKILL)
                await asyncio.get_running_loop().run_in_executor(None, process.wait)
            if task is not None and not task.done():
                task.cancel()
