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

"""Saved-validation lifecycle, isolation boundaries, and report persistence regressions."""

from __future__ import annotations

import asyncio
import json
import os
import subprocess
import tempfile
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import AsyncMock, Mock, patch

import carb.tokens
import omni.kit.test
from isaacsim.asset.validation.ui.integration import SavedValidationService
from isaacsim.asset.validation.ui.saved_validation import (
    SavedValidationOutcome,
    _failure_report,
    _local_report_path,
    _spawn_worker,
    _stop_worker,
    default_report_uri,
    normalize_report_uri,
    run_saved_validation,
    write_report_uri,
)
from pxr import Usd, UsdGeom, UsdPhysics


class TestSavedValidation(omni.kit.test.AsyncTestCase):
    """Keep saved-file validation independent from live results and report destinations safe."""

    def _report_outcome(self) -> SavedValidationOutcome:
        report = _failure_report("fixture.usda", "Props", "1.0.0", "")
        report["run"]["status"] = "complete"
        return SavedValidationOutcome(report)

    async def test_background_job_never_touches_busy_results_window(self) -> None:
        """A transition's report-only job must not create, focus, reserve, or replace existing results."""
        factory = Mock(side_effect=RuntimeError("Existing results are busy"))
        service = SavedValidationService(factory)
        try:
            with patch(
                "isaacsim.asset.validation.ui.integration.run_saved_validation",
                new=AsyncMock(return_value=self._report_outcome()),
            ) as run:
                outcome = await service.start(
                    "fixture.usda", "Props", "1.0.0", show_results=False, report_uri="report.json"
                )
            factory.assert_not_called()
            run.assert_awaited_once_with("fixture.usda", "Props", "1.0.0", "report.json")
            self.assertEqual("complete", outcome.report["run"]["status"])
        finally:
            service.destroy()

    async def test_visual_job_reserves_before_first_await_and_publishes_original_report(self) -> None:
        """Reserve synchronously and retain the worker report rather than synthesizing fresh metadata."""
        window = Mock()
        service = SavedValidationService(lambda: window)
        outcome = self._report_outcome()
        try:
            with patch(
                "isaacsim.asset.validation.ui.integration.run_saved_validation", new=AsyncMock(return_value=outcome)
            ) as run:
                task = service.start("fixture.usda", "Props", "1.0.0")
                window.reserve_saved_validation.assert_called_once_with("fixture.usda", "Props", "1.0.0")
                window.attach_saved_validation_task.assert_called_once_with(task)
                run.assert_not_awaited()
                self.assertIs(outcome, await task)
            window.complete_saved_validation.assert_called_once_with(outcome.report, "")
        finally:
            service.destroy()

    async def test_busy_visual_job_refuses_without_starting_worker(self) -> None:
        """A busy results window cannot be reconfigured by a second ordinary Save."""
        window = Mock()
        window.reserve_saved_validation.side_effect = RuntimeError("Validation already running")
        service = SavedValidationService(lambda: window)
        try:
            with patch("isaacsim.asset.validation.ui.integration.run_saved_validation", new=AsyncMock()) as run:
                with self.assertRaisesRegex(RuntimeError, "already running"):
                    service.start("fixture.usda", "Props", "1.0.0")
                run.assert_not_awaited()
            window.attach_saved_validation_task.assert_not_called()
        finally:
            service.destroy()

    async def test_cancel_before_worker_starts_releases_visual_reservation(self) -> None:
        """Immediate cancellation cannot leave the results window stuck busy."""
        window = Mock()
        service = SavedValidationService(lambda: window)
        try:
            with patch("isaacsim.asset.validation.ui.integration.run_saved_validation", new=AsyncMock()) as run:
                task = service.start("fixture.usda", "Props", "1.0.0")
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
                await asyncio.sleep(0)
                run.assert_not_awaited()
            window.complete_saved_validation.assert_called_once()
        finally:
            service.destroy()

    async def test_shutdown_cancels_worker_and_never_publishes_to_destroyed_window(self) -> None:
        """Service shutdown releases the worker without updating a UI being destroyed."""
        pending = asyncio.get_running_loop().create_future()
        window = Mock()
        service = SavedValidationService(lambda: window)

        async def blocked(*args: object) -> SavedValidationOutcome:
            await pending
            return self._report_outcome()

        with patch("isaacsim.asset.validation.ui.integration.run_saved_validation", side_effect=blocked):
            task = service.start("fixture.usda", "Props", "1.0.0")
            await asyncio.sleep(0)
            service.destroy()
            with self.assertRaises(asyncio.CancelledError):
                await task
        self.assertTrue(pending.cancelled())
        window.complete_saved_validation.assert_not_called()

    async def test_worker_uses_persisted_composition_without_dirty_root_or_session(self) -> None:
        """Read disk in a fresh Sdf registry without reloading or serializing the live dirty stage."""
        with tempfile.TemporaryDirectory() as directory:
            asset = Path(directory) / "fixture.usda"
            stage = Usd.Stage.CreateNew(str(asset))
            prim = UsdGeom.Xform.Define(stage, "/World").GetPrim()
            stage.SetDefaultPrim(prim)
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            stage.GetRootLayer().Save()
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                UsdGeom.SetStageMetersPerUnit(stage, 0.01)
            disk_before = asset.read_bytes()
            root_before = stage.GetRootLayer().ExportToString()
            session_before = stage.GetSessionLayer().ExportToString()
            report_uri = str(asset) + ".simready-validation.json"
            outcome = await run_saved_validation(str(asset), "Robotics-Prop", "5.0.0", report_uri)
            self.assertFalse(outcome.error, outcome.error)
            self.assertFalse(outcome.report_error, outcome.report_error)
            statuses = {entry["code"]: entry["status"] for entry in outcome.report["requirements"]}
            self.assertEqual("Pass", statuses["UN.006"])
            self.assertEqual("Pass", statuses["UN.007"])
            self.assertEqual(disk_before, asset.read_bytes())
            self.assertEqual(root_before, stage.GetRootLayer().ExportToString())
            self.assertEqual(session_before, stage.GetSessionLayer().ExportToString())
            self.assertEqual("complete", json.loads(Path(report_uri).read_text(encoding="utf-8"))["run"]["status"])
            stage = None

    async def test_robot_worker_runs_native_physics_rules_without_writing_usd(self) -> None:
        """A real articulated asset exercises native main-thread physics checks in the isolated worker."""
        with tempfile.TemporaryDirectory() as directory:
            asset = Path(directory) / "robot.usda"
            stage = Usd.Stage.CreateNew(str(asset))
            root = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
            stage.SetDefaultPrim(root)
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 1.0)
            UsdPhysics.ArticulationRootAPI.Apply(root)
            UsdPhysics.Scene.Define(stage, "/PhysicsScene")
            for index in range(2):
                cube = UsdGeom.Cube.Define(stage, f"/Robot/link{index}")
                cube.AddTranslateOp().Set((index * 3.0, 0.0, 0.0))
                UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
                UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
                UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)
            joint = UsdPhysics.FixedJoint.Define(stage, "/Robot/joint")
            joint.CreateBody0Rel().SetTargets(["/Robot/link0"])
            joint.CreateBody1Rel().SetTargets(["/Robot/link1"])
            stage.GetRootLayer().Save()
            disk_before = asset.read_bytes()
            outcome = await run_saved_validation(str(asset), "Robot-Body", "3.1.0")
            self.assertFalse(outcome.error, outcome.error)
            self.assertEqual("complete", outcome.report["run"]["status"])
            self.assertIn("RB.COL.001", {item["code"] for item in outcome.report["requirements"]})
            self.assertEqual(disk_before, asset.read_bytes())
            stage = None

    async def test_worker_preserves_relative_asset_identity_and_ignores_output_override(self) -> None:
        """Private worker files cannot redirect writes or change a relative asset's report identity."""
        with tempfile.TemporaryDirectory() as directory:
            asset = Path(directory) / "fixture.usda"
            stage = Usd.Stage.CreateNew(str(asset))
            prim = UsdGeom.Xform.Define(stage, "/World").GetPrim()
            stage.SetDefaultPrim(prim)
            stage.GetRootLayer().Save()
            relative_asset = os.path.relpath(asset)
            redirected = Path(directory) / "redirected.json"
            redirected.write_text("untouched", encoding="utf-8")
            destination = Path(directory) / "chosen-report.json"
            original_spawn = _spawn_worker

            async def inject_output(command: list[str], **options: Any) -> Any:
                request_path = Path(options["cwd"]) / "request.json"
                request = json.loads(request_path.read_text(encoding="utf-8"))
                self.assertNotIn("output", request)
                self.assertEqual(relative_asset, request["asset"])
                self.assertTrue(Path(request["asset_to_open"]).is_absolute())
                self.assertEqual(asset.resolve(), Path(request["asset_to_open"]).resolve())
                request["output"] = str(redirected)
                request_path.write_text(json.dumps(request), encoding="utf-8")
                return await original_spawn(command, **options)

            with patch("isaacsim.asset.validation.ui.saved_validation._spawn_worker", side_effect=inject_output):
                outcome = await run_saved_validation(relative_asset, "Robotics-Prop", "5.0.0", str(destination))
            self.assertFalse(outcome.error, outcome.error)
            self.assertFalse(outcome.report_error, outcome.report_error)
            self.assertEqual(relative_asset, outcome.report["asset"])
            self.assertEqual("untouched", redirected.read_text(encoding="utf-8"))
            self.assertEqual(outcome.report, json.loads(destination.read_text(encoding="utf-8")))
            stage = None

    async def test_posix_shutdown_rejects_unretained_processes(self) -> None:
        """A numeric PID and session checks cannot substitute for retained ownership."""
        process = Mock(pid=4242, returncode=None, wait=AsyncMock(return_value=0))
        with patch("isaacsim.asset.validation.ui.saved_validation.os", SimpleNamespace(name="posix")):
            with self.assertRaisesRegex(RuntimeError, "retained process ownership"):
                await _stop_worker(process)
        process.wait.assert_not_called()

    async def test_owned_process_tree_shutdown_after_cancellation_and_timeout(self) -> None:
        """Both worker and grandchild must close inherited stdout after cancellation or a timeout."""
        kit = Path(carb.tokens.get_tokens_interface().resolve("${kit}"))
        python = next(
            path
            for path in (kit / "python/python.exe", kit / "python/bin/python3", kit / "python/python3")
            if path.is_file()
        )
        code = (
            "import subprocess,sys,time\n"
            "subprocess.Popen([sys.executable,'-c','import time; time.sleep(60)'],"
            "creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))\n"
            "print('ready',flush=True)\n"
            "time.sleep(60)\n"
        )
        for mode in ("cancel", "timeout"):
            transport = None
            if os.name == "nt":
                process = await asyncio.create_subprocess_exec(
                    str(python),
                    "-u",
                    "-c",
                    code,
                    stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.DEVNULL,
                    creationflags=subprocess.CREATE_NO_WINDOW,
                )
                output = process.stdout
            else:
                reader_fd, writer_fd = os.pipe()
                reader_file = os.fdopen(reader_fd, "rb", buffering=0)
                output = asyncio.StreamReader()
                transport, _ = await asyncio.get_running_loop().connect_read_pipe(
                    lambda: asyncio.StreamReaderProtocol(output), reader_file
                )
                with os.fdopen(writer_fd, "wb", buffering=0) as writer:
                    process = await _spawn_worker(
                        [
                            str(python),
                            "-u",
                            "-c",
                            code,
                        ],
                        cwd=Path.cwd(),
                        stdout=writer,
                    )

            try:
                self.assertEqual(b"ready", (await asyncio.wait_for(output.readline(), timeout=10)).rstrip(b"\r\n"))
                if mode == "cancel":

                    async def wait_until_cancelled() -> None:
                        try:
                            await process.wait()
                        except asyncio.CancelledError:
                            await _stop_worker(process)
                            raise

                    task = asyncio.ensure_future(wait_until_cancelled())
                    await asyncio.sleep(0)
                    task.cancel()
                    with self.assertRaises(asyncio.CancelledError):
                        await task
                else:
                    with self.assertRaises(TimeoutError):
                        await asyncio.wait_for(process.wait(), timeout=0.01)
                    await _stop_worker(process)
                self.assertIsNotNone(process.returncode)
                self.assertEqual(b"", await asyncio.wait_for(output.read(), timeout=10), mode)
            finally:
                await _stop_worker(process)
                if transport is not None:
                    transport.close()

    async def test_local_report_atomic_replacement_preserves_run_metadata(self) -> None:
        """Replace the sidecar with valid JSON retaining timestamp, outcome, profile, and asset."""
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "fixture.usda.simready-validation.json"
            target.write_text("previous report", encoding="utf-8")
            report = _failure_report("fixture.usda", "Props", "1.0.0", "worker timed out")
            await write_report_uri(str(target), report)
            self.assertEqual(report, json.loads(target.read_text(encoding="utf-8")))
            self.assertEqual([target], list(Path(directory).iterdir()))

    async def test_ovstorage_report_uses_omniclient(self) -> None:
        """Write an adjacent Storage report through OmniClient."""
        import omni.client

        asset_uri = "ovstorage://fixture/Assets/fixture.usda"
        report_uri = default_report_uri(asset_uri)
        report = _failure_report(asset_uri, "Props", "1.0.0", "worker timed out")
        writer = AsyncMock(return_value=omni.client.Result.OK)
        with patch("omni.client.write_file_async", new=writer):
            await write_report_uri(report_uri, report)

        writer.assert_awaited_once_with(report_uri, json.dumps(report, indent=2).encode("utf-8"))

    def test_report_paths_cannot_overwrite_asset_and_distinguish_extensions(self) -> None:
        """Refuse aliases of the asset before adding a JSON suffix and avoid stem collisions."""
        self.assertNotEqual(default_report_uri("robot.usd"), default_report_uri("robot.usda"))
        self.assertEqual("report.json", normalize_report_uri("report"))
        with self.assertRaisesRegex(OSError, "overwrite"):
            normalize_report_uri("fixture.usda", "fixture.usda")
        with self.assertRaisesRegex(OSError, "overwrite"):
            normalize_report_uri(str(Path(".") / "fixture.usda"), str(Path("fixture.usda").resolve()))
        with self.assertRaisesRegex(OSError, "overwrite"):
            normalize_report_uri("omniverse://server/assets/../robot.usda", "omniverse://server/robot.usda")
        with self.assertRaisesRegex(OSError, "overwrite"):
            normalize_report_uri("ovstorage://FIXTURE/assets/../robot.usda", "ovstorage://fixture/robot.usda")

    def test_file_uri_preserves_unc_authority(self) -> None:
        """Never turn a remote file authority into a relative local report path."""
        import os

        if os.name == "nt":
            self.assertTrue(str(_local_report_path("file://server/share/report.json")).startswith("\\\\server\\share"))
        else:
            with self.assertRaises(OSError):
                _local_report_path("file://server/share/report.json")
