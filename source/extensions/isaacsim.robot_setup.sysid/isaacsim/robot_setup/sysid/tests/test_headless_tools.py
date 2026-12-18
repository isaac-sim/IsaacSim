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

"""Headless tool contracts for failure status and source-stage protection."""

from __future__ import annotations

import asyncio
import contextlib
import functools
import importlib.util
import inspect
import io
import json
import sys
import tempfile
import threading
from collections.abc import Awaitable, Callable
from dataclasses import fields
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any
from unittest.mock import AsyncMock, Mock, patch

import numpy as np
import omni.kit.test
import torch

_TOOLS_DIR = Path(__file__).resolve().parents[4] / "tools"

# Each tool with the minimum argv its parser requires.
_TOOL_ARGV = {
    "headless_sysid_solve": ["--run-spec", "spec.json"],
    "headless_sysid_analyze": ["--run-spec", "spec.json"],
    "headless_sysid_apply_theta_to_stage": [
        "--run-spec",
        "spec.json",
        "--result-json",
        "result.json",
        "--output-stage",
        "out.usda",
    ],
    "headless_sysid_simsim": ["--run-spec", "spec.json", "--output-dir", "out"],
}


def _load_tool(name: str) -> ModuleType:
    path = _TOOLS_DIR / f"{name}.py"
    spec = importlib.util.spec_from_file_location(f"_{name}_exit_code_test", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load tool module: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(_TOOLS_DIR))
    try:
        spec.loader.exec_module(module)
    finally:
        sys.path.pop(0)
    return module


class _FailedTask:
    def done(self) -> bool:
        return True

    def result(self) -> None:
        raise RuntimeError("Simulated headless SysID failure.")


class _ImmediateLoop:
    """Event loop stand-in whose tasks have already failed.

    The Kit test runner owns the running loop, so the tool's update pump cannot
    drive a real task to completion from inside a test.
    """

    def create_task(self, coro: object) -> _FailedTask:
        if inspect.iscoroutine(coro):
            coro.close()
        return _FailedTask()

    def is_running(self) -> bool:
        return False

    def run_until_complete(self, coro: object) -> None:
        if inspect.iscoroutine(coro):
            coro.close()


class _FakeSimulationApp:
    instances: list[_FakeSimulationApp] = []

    def __init__(self, *_args: object, **_kwargs: object) -> None:
        self.close_calls: list[dict[str, object]] = []
        _FakeSimulationApp.instances.append(self)

    def update(self) -> None:
        pass

    def close(self, **kwargs: object) -> None:
        self.close_calls.append(kwargs)


class TestHeadlessTools(omni.kit.test.AsyncTestCase):
    """Headless tools report failure and protect their input artifacts."""

    def test_failed_run_passes_nonzero_exit_code_to_close(self) -> None:
        """Every tool forwards its failure status to ``SimulationApp.close``.

        Under the default fast shutdown, ``close()`` terminates the process with
        its ``exit_code`` argument, so a ``return 1`` after ``close()`` never
        reaches the shell.
        """
        fake_isaacsim = SimpleNamespace(SimulationApp=_FakeSimulationApp)
        fake_asyncio = SimpleNamespace(get_event_loop=_ImmediateLoop)
        for name, argv in _TOOL_ARGV.items():
            with self.subTest(tool=name):
                tool = _load_tool(name)
                _FakeSimulationApp.instances.clear()
                # Kit fails the test run on stderr output, and the tools report failures there.
                stderr = io.StringIO()
                with (
                    patch.dict(sys.modules, {"isaacsim": fake_isaacsim}),
                    patch.object(sys, "argv", [name, *argv]),
                    patch.object(tool, "asyncio", fake_asyncio),
                    contextlib.redirect_stderr(stderr),
                ):
                    code = tool.main()
                self.assertIn("Simulated headless SysID failure.", stderr.getvalue())
                self.assertEqual(code, 1)
                self.assertEqual(len(_FakeSimulationApp.instances), 1)
                self.assertEqual(_FakeSimulationApp.instances[0].close_calls, [{"exit_code": 1}])

    def test_solve_reports_failure_when_the_requested_stage_save_fails(self) -> None:
        """A finished solve whose stage could not be saved leaves the parameters in memory only."""
        tool = _load_tool("headless_sysid_solve")

        def exit_code(stage_saved: bool) -> int:
            summary = {"extra": {"stage_saved": stage_saved}}
            task = SimpleNamespace(done=lambda: True, result=lambda: summary)

            def create_task(coro: object) -> object:
                if inspect.iscoroutine(coro):
                    coro.close()
                return task

            fake_asyncio = SimpleNamespace(get_event_loop=lambda: SimpleNamespace(create_task=create_task))
            with (
                patch.dict(sys.modules, {"isaacsim": SimpleNamespace(SimulationApp=_FakeSimulationApp)}),
                patch.object(sys, "argv", ["headless_sysid_solve", "--run-spec", "spec.json", "--save-stage"]),
                patch.object(tool, "asyncio", fake_asyncio),
                contextlib.redirect_stderr(io.StringIO()),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                return tool.main()

        self.assertEqual(exit_code(False), 1)
        self.assertEqual(exit_code(True), 0)

    def test_tools_use_the_package_helpers_instead_of_their_own_copies(self) -> None:
        """Stage, timeline, and status helpers have one implementation, in the package."""
        for name in _TOOL_ARGV:
            tool = _load_tool(name)
            for helper in ("_status_to_dict", "_save_stage", "_start_timeline", "_open_stage"):
                with self.subTest(tool=name, helper=helper):
                    self.assertFalse(hasattr(tool, helper))

    def test_apply_tool_rejects_the_source_as_its_own_output(self) -> None:
        """Reject copying a stage onto itself even when overwrite is requested."""
        tool = _load_tool("headless_sysid_apply_theta_to_stage")
        source = Path("robot.usda")
        with self.assertRaisesRegex(ValueError, "must be different"):
            tool._copy_stage(source, source, overwrite=True)


class _ThreadedLoop:
    """Event loop stand-in that runs the tool's coroutine to completion on another thread.

    The Kit test runner owns the running loop, so the tool's update pump cannot drive a task
    from inside a test. The solve coroutine only awaits stand-ins here, so a private loop can run it.
    """

    def create_task(self, coro: Any) -> SimpleNamespace:
        outcome: dict[str, Any] = {}

        def run() -> None:
            # A plain selector loop, so the application's event loop policy is not involved.
            loop = asyncio.SelectorEventLoop()
            try:
                outcome["value"] = loop.run_until_complete(coro)
            except BaseException as exc:  # noqa: BLE001
                outcome["error"] = exc
            finally:
                loop.close()

        thread = threading.Thread(target=run)
        thread.start()
        thread.join()

        def result() -> Any:
            if "error" in outcome:
                raise outcome["error"]
            return outcome["value"]

        return SimpleNamespace(done=lambda: True, result=result)


def _with_solve_tool_workspace(test: Callable[[Any], Awaitable[None]]) -> Callable[[Any], Awaitable[None]]:
    """Give a test the loaded solve tool as ``self.tool`` and a temporary directory as ``self.root``.

    Args:
        test: Test coroutine function to wrap.

    Returns:
        Wrapped test.
    """

    @functools.wraps(test)
    async def wrapper(self: Any) -> None:
        with tempfile.TemporaryDirectory(prefix="sysid_solve_tool_") as folder:
            self.root = Path(folder).resolve()
            self.tool = _load_tool("headless_sysid_solve")
            await test(self)

    return wrapper


class TestHeadlessSolveToolSuccessPath(omni.kit.test.AsyncTestCase):
    """The solve tool loads a run spec, runs the job, and writes its result and checkpoint."""

    def _write_run_spec(self, provenance_path: str = "") -> Path:
        """Write a run spec that names its stage, telemetry, and mapping relative to its own directory.

        Args:
            provenance_path: Provenance sidecar path the run spec names; empty leaves it unset.

        Returns:
            Path of the written run spec.
        """
        from ..run_spec import ParameterRunSpec, SysIdRunSpec

        spec = SysIdRunSpec()
        spec.stage.input_path = "assets/robot.usd"
        spec.telemetry.source_path = "data/run.csv"
        spec.telemetry.mapping_path = "data/columns.json"
        spec.simulation.robot_prim_path = "/World/Robot"
        spec.parameters.selected = [
            ParameterRunSpec(param_type="joint_damping", dof_index=0, initial=1.0, min=0.5, max=2.0)
        ]
        if provenance_path:
            spec.outputs.provenance_path = provenance_path
        path = self.root / "specs" / "run_spec.json"
        path.parent.mkdir(parents=True)
        path.write_text(spec.to_json(), encoding="utf-8")
        return path

    def _fake_job(self, captured: dict[str, Any]) -> AsyncMock:
        """Build a stand-in for the headless job that reports one accepted iteration.

        Args:
            captured: Receives the job request under ``request``.

        Returns:
            Replacement for ``run_headless_sysid_job``.
        """
        from .. import headless_job
        from ..calibration.optimizers.optimizer_base import OptimizationIterationStatus, OptimizerConfig
        from ..calibration.telemetry_quality import build_telemetry_quality_report
        from ..contracts.trajectory import TrajectoryDataset
        from ..host.preflight import SysIdRunPreflight
        from ..host.session import SysIdRunResult
        from ..ingest.trajectory_segments import TelemetryChunkRunSpec, build_trajectory_chunks

        times = np.linspace(0.0, 1.0, 21)
        positions = np.sin(times)[:, None].astype(np.float32)
        trajectory = TrajectoryDataset(
            times=times,
            positions=positions,
            velocities=np.cos(times)[:, None].astype(np.float32),
            commands=positions.copy(),
        )
        chunk_spec = TelemetryChunkRunSpec(name="Train 1", role="train", excitation="sine", start=0.0, end=1.0)
        train_chunks = build_trajectory_chunks(trajectory, [chunk_spec])
        quality = build_telemetry_quality_report(trajectory, [chunk_spec])
        status = OptimizationIterationStatus(iteration=1, cost=0.125, damping=0.01, accepted=True, theta=[1.25])
        result = SysIdRunResult(final_status=status, selected_status=status, selected_status_source="final")

        async def job(request: Any, *, on_iteration: Any, on_progress: Any, on_prepared: Any) -> Any:
            captured["request"] = request
            preflight = SysIdRunPreflight()
            prepared = SimpleNamespace(
                raw_trajectory=trajectory,
                trajectory=trajectory,
                train_chunks=train_chunks,
                validation_chunks=[],
                param_entries=[item.to_entry() for item in request.spec.parameters.selected],
                config=OptimizerConfig(
                    trajectory=trajectory,
                    param_entries=[item.to_entry() for item in request.spec.parameters.selected],
                    theta_initial=torch.tensor([1.0]),
                    theta_min=torch.tensor([0.5]),
                    theta_max=torch.tensor([2.0]),
                    epsilon=1e-4,
                    damping_initial=1e-2,
                    max_iterations=2,
                ),
                backend_label="Levenberg-Marquardt",
                simulation_engine=request.spec.simulation.engine,
                newton_config=None,
                preflight=preflight,
                check_report=None,
                resampling_diagnostics=[],
            )
            on_progress("Preparing run and pre-solve check", 0.0)
            on_prepared(prepared, preflight, quality, [])
            on_iteration(status)
            on_progress("Solving", 0.5)
            return headless_job.HeadlessSysIdJobOutcome(
                request=request,
                stage=None,
                trajectory=trajectory,
                prepared=prepared,
                preflight=preflight,
                telemetry_quality=quality,
                schema_issues=[],
                result=result,
                stage_saved=bool(request.save_stage),
            )

        return AsyncMock(side_effect=job)

    def _main(self, argv: list[str], captured: dict[str, Any]) -> tuple[int, _FakeSimulationApp]:
        """Run the tool's ``main`` with a stand-in application and job.

        Args:
            argv: Command-line arguments after the program name.
            captured: Receives the job request under ``request``.

        Returns:
            Exit code and the application stand-in that was closed.
        """
        import isaacsim

        from .. import headless_job

        _FakeSimulationApp.instances.clear()
        with (
            patch.object(isaacsim, "SimulationApp", _FakeSimulationApp, create=True),
            patch.object(sys, "argv", ["headless_sysid_solve", "--no-enable-extension", *argv]),
            patch.object(self.tool, "asyncio", SimpleNamespace(get_event_loop=_ThreadedLoop)),
            patch.object(self.tool, "_ensure_extension_package_visible", Mock()),
            patch.object(headless_job, "run_headless_sysid_job", self._fake_job(captured)),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            code = self.tool.main()
        return code, _FakeSimulationApp.instances[0]

    @_with_solve_tool_workspace
    async def test_run_spec_paths_resolve_against_the_run_spec_directory(self) -> None:
        """Relative paths in a run spec are relative to the file, not to the working directory."""
        run_spec_path = self._write_run_spec()

        spec, payload = self.tool._load_spec_and_payload(run_spec_path)

        self.assertEqual(spec.stage.input_path, str(self.root / "specs" / "assets" / "robot.usd"))
        self.assertEqual(spec.telemetry.source_path, str(self.root / "specs" / "data" / "run.csv"))
        self.assertEqual(spec.telemetry.mapping_path, str(self.root / "specs" / "data" / "columns.json"))
        self.assertEqual(spec.simulation.robot_prim_path, "/World/Robot")
        # The payload keeps what the file says, so schema warnings refer to the authored values.
        self.assertEqual(payload, json.loads(run_spec_path.read_text(encoding="utf-8")))
        self.assertEqual(payload["stage"]["input_path"], "assets/robot.usd")
        self.assertEqual(self.tool._load_spec(run_spec_path).to_dict(), spec.to_dict())

    @_with_solve_tool_workspace
    async def test_successful_solve_exits_zero_and_writes_result_and_checkpoint(self) -> None:
        from ..host.run_report import SYSID_RUN_REPORT_SCHEMA_VERSION, SysIdRunReport
        from ..schema_validation import schema_error_issues, validate_sysid_run_report_payload

        run_spec_path = self._write_run_spec()
        result_path = self.root / "out" / "sysid_result.json"
        captured: dict[str, Any] = {}

        code, app = self._main(["--run-spec", str(run_spec_path), "--result-json", str(result_path)], captured)

        self.assertEqual(code, 0)
        self.assertEqual(app.close_calls, [{"exit_code": 0}])
        request = captured["request"]
        self.assertIsNone(request.stage)
        self.assertEqual(request.stage_path, "")
        self.assertFalse(request.enable_extension)
        self.assertFalse(request.save_stage)
        self.assertEqual(request.raw_spec_payload, json.loads(run_spec_path.read_text(encoding="utf-8")))

        result = json.loads(result_path.read_text(encoding="utf-8"))
        self.assertEqual(set(result), {item.name for item in fields(SysIdRunReport)})
        self.assertEqual(schema_error_issues(validate_sysid_run_report_payload(result)), [])
        self.assertEqual(result["report_schema_version"], SYSID_RUN_REPORT_SCHEMA_VERSION)
        self.assertEqual(result["backend"], "Levenberg-Marquardt")
        self.assertEqual(result["robot_prim_path"], "/World/Robot")
        self.assertEqual(result["selected_status"]["theta"], [1.25])
        self.assertEqual(result["selected_status"]["source"], "final")
        self.assertEqual([row["param_type"] for row in result["parameters"]], ["joint_damping"])
        self.assertEqual([chunk["name"] for chunk in result["train_chunks"]], ["Train 1"])
        self.assertEqual(result["extra"]["tool"], "headless_sysid_solve")
        self.assertFalse(result["extra"]["stage_saved"])
        self.assertEqual(result["run_spec"]["stage"]["input_path"], str(self.root / "specs" / "assets" / "robot.usd"))
        # The run spec asked for a sidecar without naming one, so it goes next to the result.
        self.assertEqual(
            result["run_spec"]["outputs"]["provenance_path"], str(self.root / "out" / "sysid_result_provenance.json")
        )

        checkpoint = json.loads((self.root / "out" / "sysid_result_checkpoint.json").read_text(encoding="utf-8"))
        self.assertTrue(checkpoint["ok"])
        self.assertIsNone(checkpoint["error"])
        self.assertEqual(checkpoint["checkpoint_schema_version"], 1)
        self.assertEqual(checkpoint["last_status"], "completed")
        self.assertEqual(checkpoint["progress_fraction"], 1.0)
        self.assertEqual(checkpoint["backend"], "Levenberg-Marquardt")
        self.assertEqual(checkpoint["best_known_theta"], [1.25])
        self.assertEqual(checkpoint["best_known_status"]["cost"], 0.125)
        self.assertEqual(checkpoint["last_iteration_status"]["iteration"], 1)
        self.assertEqual(checkpoint["preflight"], {"ok": True, "issues": []})
        self.assertEqual([row["param_type"] for row in checkpoint["parameter_rows"]], ["joint_damping"])
        self.assertEqual([chunk["sample_count"] for chunk in checkpoint["train_chunks"]], [21])
        self.assertEqual(checkpoint["validation_chunks"], [])
        self.assertEqual(
            self.tool._checkpoint_output_path(str(result_path), ""), result_path.parent / "sysid_result_checkpoint.json"
        )

    @_with_solve_tool_workspace
    async def test_stage_override_is_recorded_in_the_run_report(self) -> None:
        """``--stage`` replaces the run spec's stage in the report as well as in the run."""
        explicit_sidecar = self.root / "kept" / "provenance.json"
        run_spec_path = self._write_run_spec(provenance_path=str(explicit_sidecar))
        result_path = self.root / "out" / "sysid_result.json"
        override = self.root / "other" / "robot_variant.usd"
        captured: dict[str, Any] = {}

        code, _app = self._main(
            [
                "--run-spec",
                str(run_spec_path),
                "--result-json",
                str(result_path),
                "--stage",
                str(override),
                "--save-stage",
            ],
            captured,
        )

        self.assertEqual(code, 0)
        self.assertTrue(captured["request"].save_stage)
        self.assertEqual(captured["request"].spec.stage.input_path, str(override))
        result = json.loads(result_path.read_text(encoding="utf-8"))
        self.assertEqual(result["run_spec"]["stage"]["input_path"], str(override))
        self.assertTrue(result["extra"]["stage_saved"])
        # A sidecar path named by the run spec is kept.
        self.assertEqual(result["run_spec"]["outputs"]["provenance_path"], str(explicit_sidecar))

    @_with_solve_tool_workspace
    async def test_quick_start_synthesizes_and_saves_a_run_spec(self) -> None:
        """``--robot`` and ``--telemetry`` produce a complete run spec whose parameters fit the robot."""
        from pxr import Usd, UsdPhysics

        from .. import headless_job
        from ..contracts.trajectory import TrajectoryDataset
        from ..host.controller import SysIdRunController
        from ..host.preflight import SysIdRunPreflight, _check_parameters
        from ..run_spec import SysIdRunSpec

        stage = Usd.Stage.CreateInMemory()
        UsdPhysics.ArticulationRootAPI.Apply(stage.DefinePrim("/World/Robot", "Xform"))
        for name in ("base", "link1", "link2"):
            UsdPhysics.RigidBodyAPI.Apply(stage.DefinePrim(f"/World/Robot/{name}", "Xform"))
        for name in ("joint1", "joint2"):
            UsdPhysics.RevoluteJoint.Define(stage, f"/World/Robot/{name}")
        times = np.linspace(0.0, 1.0, 11)
        trajectory = TrajectoryDataset(
            times=times,
            positions=np.zeros((11, 2), dtype=np.float32),
            velocities=np.zeros((11, 2), dtype=np.float32),
            commands=np.zeros((11, 2), dtype=np.float32),
        )
        telemetry = self.root / "data" / "run.csv"
        stage_path = self.root / "assets" / "robot.usd"
        artifact_dir = self.root / "artifacts"
        argv = ["tool", "--robot", "/World/Robot", "--telemetry", str(telemetry), "--stage", str(stage_path)]
        with patch.object(sys, "argv", argv):
            args = self.tool._parse_args()

        with (
            patch.object(headless_job, "resolve_stage", AsyncMock(return_value=stage)) as resolve,
            patch.object(SysIdRunController, "load_trajectory", return_value=trajectory),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            spec, opened, loaded = await self.tool._synthesize_quickstart_spec(args, artifact_dir)

        resolve.assert_awaited_once_with(str(stage_path))
        self.assertIs(opened, stage)
        self.assertIs(loaded, trajectory)
        saved_path = artifact_dir / "sysid_run_spec_synthesized.json"
        saved = SysIdRunSpec.from_dict(json.loads(saved_path.read_text(encoding="utf-8")))
        self.assertEqual(saved.to_dict(), spec.to_dict())
        self.assertEqual(spec.simulation.robot_prim_path, "/World/Robot")
        self.assertEqual(spec.telemetry.source_path, str(telemetry))
        self.assertEqual(spec.telemetry.source_type, "csv")
        self.assertEqual(spec.stage.input_path, str(stage_path))
        self.assertFalse(spec.simulation.parallel_clones)
        self.assertTrue(spec.parameters.selected)
        # Every synthesized row addresses a joint or link the robot has.
        result = SysIdRunPreflight()
        _check_parameters(spec, result, stage=stage, trajectory=trajectory)
        self.assertEqual([issue.message for issue in result.errors if "index" in issue.code], [])

    @_with_solve_tool_workspace
    async def test_quick_start_requires_robot_telemetry_and_stage(self) -> None:
        for argv in (
            ["--robot", "/World/Robot", "--stage", "robot.usd"],
            ["--telemetry", "run.csv", "--stage", "robot.usd"],
            ["--robot", "/World/Robot", "--telemetry", "run.csv"],
        ):
            with self.subTest(argv=argv):
                with patch.object(sys, "argv", ["tool", *argv]):
                    args = self.tool._parse_args()
                with self.assertRaisesRegex(ValueError, "Quick start requires"):
                    await self.tool._synthesize_quickstart_spec(args, self.root)

    @_with_solve_tool_workspace
    async def test_missing_run_spec_and_quick_start_arguments_exit_with_usage_error(self) -> None:
        stderr = io.StringIO()
        with patch.object(sys, "argv", ["headless_sysid_solve"]), contextlib.redirect_stderr(stderr):
            self.assertEqual(self.tool.main(), 2)
        self.assertIn("--run-spec", stderr.getvalue())
