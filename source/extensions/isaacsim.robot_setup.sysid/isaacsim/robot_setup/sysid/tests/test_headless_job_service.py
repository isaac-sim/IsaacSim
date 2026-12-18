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

# ruff: noqa: ANN001, ANN003, ANN202, D102

"""Tests for the reusable headless job API and persistent service queue."""

from __future__ import annotations

import asyncio
import importlib.util
import json
import os
import shutil
import sys
import tempfile
import types
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import AsyncMock, Mock, patch

import isaacsim.robot_setup.sysid.headless_job as headless_job
import isaacsim.robot_setup.sysid.job_service as job_service
import omni.kit.test


class TestHeadlessSysIdJob(omni.kit.test.AsyncTestCase):
    """Verify that the public job API owns one reusable solve lifecycle."""

    async def test_run_uses_existing_kit_without_simulation_app(self) -> None:
        spec = SimpleNamespace(
            stage=SimpleNamespace(input_path="robot.usd"),
            telemetry=SimpleNamespace(chunks=[]),
            simulation=SimpleNamespace(engine="isaac_sim"),
            outputs=SimpleNamespace(export_provenance_sidecar=False, provenance_path=""),
            to_dict=Mock(return_value={}),
        )
        stage = object()
        trajectory = object()
        solve_result = object()
        preflight = SimpleNamespace(raise_for_errors=Mock())
        # Preparation assesses telemetry quality while building the check report,
        # and hands the assessment back on the prepared run for everyone after it.
        quality = object()
        prepared = SimpleNamespace(telemetry_quality=quality)
        schema_issues = [object()]
        raw_spec_payload = {"solver": {"max_iterations": 3}}
        controller = SimpleNamespace(
            load_trajectory=Mock(return_value=trajectory),
            preflight=Mock(return_value=preflight),
            prepare=Mock(return_value=prepared),
        )
        on_prepared = Mock()
        progress: list[tuple[str, float]] = []

        async def _solve(*_args: Any, on_progress: Any = None, **_kwargs: Any) -> object:
            # The optimizer reports its own progress starting from zero.
            on_progress("Solving", 0.0)
            return solve_result

        execution_module = types.ModuleType("isaacsim.robot_setup.sysid.execution")
        execution_module.run_sysid = AsyncMock(side_effect=_solve)
        controller_module = types.ModuleType("isaacsim.robot_setup.sysid.host.controller")
        controller_module.SysIdRunController = Mock(return_value=controller)
        schema_module = types.ModuleType("isaacsim.robot_setup.sysid.schema_validation")
        schema_module.validate_sysid_run_spec_payload = Mock(return_value=schema_issues)
        schema_module.raise_for_schema_errors = Mock()

        with (
            patch.dict(
                sys.modules,
                {
                    execution_module.__name__: execution_module,
                    controller_module.__name__: controller_module,
                    schema_module.__name__: schema_module,
                },
            ),
            patch.object(headless_job, "_enable_backend_extension", AsyncMock()) as enable,
            patch(
                "isaacsim.robot_setup.sysid.runtimes.kit_services.ensure_required_runtime_extensions_async",
                new_callable=AsyncMock,
                return_value=[],
            ) as ensure_runtime,
            patch.object(headless_job, "resolve_stage", AsyncMock(return_value=stage)) as resolve,
            patch.object(headless_job, "start_timeline", AsyncMock()) as start,
            patch.object(headless_job, "save_stage", AsyncMock(return_value=True)) as save,
        ):
            outcome = await headless_job.run_headless_sysid_job(
                headless_job.HeadlessSysIdJobRequest(
                    spec=spec,
                    raw_spec_payload=raw_spec_payload,
                    timeline_warmup_updates=3,
                    save_stage=True,
                ),
                on_prepared=on_prepared,
                on_progress=lambda message, fraction: progress.append((message, fraction)),
            )

        enable.assert_awaited_once_with()
        ensure_runtime.assert_awaited_once_with(spec.simulation)
        resolve.assert_awaited_once_with("robot.usd")
        self.assertEqual(
            [message for message, _ in progress],
            ["Opening stage", "Loading telemetry", "Running preflight", "Preparing run and pre-solve check", "Solving"],
        )
        fractions = [fraction for _, fraction in progress]
        self.assertEqual(fractions, sorted(fractions), "Reported progress must never move backward.")
        start.assert_awaited_once_with(3)
        save.assert_awaited_once_with(stage)
        preflight.raise_for_errors.assert_called_once_with()
        schema_module.validate_sysid_run_spec_payload.assert_called_once_with(raw_spec_payload)
        on_prepared.assert_called_once_with(prepared, preflight, quality, schema_issues)
        execution_module.run_sysid.assert_awaited_once()
        self.assertIs(outcome.result, solve_result)
        self.assertIs(outcome.telemetry_quality, quality)
        self.assertTrue(outcome.stage_saved)

    async def _run_job_with_fake_solve(self, request: headless_job.HeadlessSysIdJobRequest, stage: Any) -> Mock:
        """Run a job whose stage, telemetry, preparation, and solve are stand-ins.

        Args:
            request: Job request under test.
            stage: Stage returned when the job opens one.

        Returns:
            The stage-opening mock.
        """
        controller = SimpleNamespace(
            load_trajectory=Mock(return_value=object()),
            preflight=Mock(return_value=SimpleNamespace(raise_for_errors=Mock())),
            prepare=Mock(return_value=SimpleNamespace(telemetry_quality=object())),
        )
        execution_module = types.ModuleType("isaacsim.robot_setup.sysid.execution")
        execution_module.run_sysid = AsyncMock(return_value=object())
        controller_module = types.ModuleType("isaacsim.robot_setup.sysid.host.controller")
        controller_module.SysIdRunController = Mock(return_value=controller)
        with (
            patch.dict(
                sys.modules,
                {execution_module.__name__: execution_module, controller_module.__name__: controller_module},
            ),
            patch(
                "isaacsim.robot_setup.sysid.runtimes.kit_services.ensure_required_runtime_extensions_async",
                new_callable=AsyncMock,
                return_value=[],
            ),
            patch.object(headless_job, "resolve_stage", AsyncMock(return_value=stage)) as resolve,
        ):
            await headless_job.run_headless_sysid_job(request)
        return resolve

    async def test_malformed_spec_fails_before_the_stage_and_telemetry_are_touched(self) -> None:
        """A spec that violates its contract is rejected before any Kit work starts."""
        from ..errors import SysIdSchemaError
        from ..run_spec import SysIdRunSpec

        payload = {"solver": {"max_iterations": 0}}
        controller_module = types.ModuleType("isaacsim.robot_setup.sysid.host.controller")
        controller_module.SysIdRunController = Mock()
        with (
            patch.dict(sys.modules, {controller_module.__name__: controller_module}),
            patch.object(headless_job, "_enable_backend_extension", AsyncMock()) as enable,
            patch(
                "isaacsim.robot_setup.sysid.runtimes.kit_services.ensure_required_runtime_extensions_async",
                new_callable=AsyncMock,
                return_value=[],
            ) as ensure_runtime,
            patch.object(headless_job, "resolve_stage", AsyncMock(return_value=object())) as resolve,
            self.assertRaisesRegex(SysIdSchemaError, "max_iterations"),
        ):
            await headless_job.run_headless_sysid_job(
                headless_job.HeadlessSysIdJobRequest(spec=SysIdRunSpec.from_dict(payload), raw_spec_payload=payload)
            )

        enable.assert_not_awaited()
        ensure_runtime.assert_not_awaited()
        resolve.assert_not_awaited()
        controller_module.SysIdRunController.assert_not_called()

    async def test_requested_sidecar_without_a_path_is_written_next_to_the_telemetry(self) -> None:
        """A headless run names the sidecar it was asked for, as the UI does."""
        from ..run_spec import SysIdRunSpec

        with tempfile.TemporaryDirectory() as folder:
            telemetry = Path(folder) / "run.csv"
            spec = SysIdRunSpec()
            spec.telemetry.source_path = str(telemetry)
            self.assertTrue(spec.outputs.export_provenance_sidecar)
            self.assertEqual(spec.outputs.provenance_path, "")

            await self._run_job_with_fake_solve(
                headless_job.HeadlessSysIdJobRequest(spec=spec, enable_extension=False, start_timeline=False),
                stage=object(),
            )
            self.assertEqual(
                Path(spec.outputs.provenance_path).resolve(), (Path(folder) / "run_sysid_provenance.json").resolve()
            )

            # A relative telemetry path is relative to the working directory.
            (Path(folder) / "data").mkdir()
            relative = SysIdRunSpec()
            relative.telemetry.source_path = str(Path("data") / "run.csv")
            working_directory = os.getcwd()
            os.chdir(folder)
            try:
                await self._run_job_with_fake_solve(
                    headless_job.HeadlessSysIdJobRequest(spec=relative, enable_extension=False, start_timeline=False),
                    stage=object(),
                )
            finally:
                os.chdir(working_directory)
            self.assertEqual(
                Path(relative.outputs.provenance_path).resolve(),
                (Path(folder) / "data" / "run_sysid_provenance.json").resolve(),
            )

            # A run with neither a telemetry path nor a saved stage leaves nothing in the working directory.
            unplaced = SysIdRunSpec()
            await self._run_job_with_fake_solve(
                headless_job.HeadlessSysIdJobRequest(spec=unplaced, enable_extension=False, start_timeline=False),
                stage=object(),
            )
            self.assertEqual(unplaced.outputs.provenance_path, "")

            # A folder that cannot be written, such as a read-only dataset, gets no sidecar
            # and does not fail the run.
            unwritable = SysIdRunSpec()
            unwritable.telemetry.source_path = str(Path(folder) / "missing" / "run.csv")
            await self._run_job_with_fake_solve(
                headless_job.HeadlessSysIdJobRequest(spec=unwritable, enable_extension=False, start_timeline=False),
                stage=object(),
            )
            self.assertEqual(unwritable.outputs.provenance_path, "")

            explicit = SysIdRunSpec()
            explicit.telemetry.source_path = str(telemetry)
            explicit.outputs.provenance_path = str(Path(folder) / "chosen.json")
            disabled = SysIdRunSpec()
            disabled.telemetry.source_path = str(telemetry)
            disabled.outputs.export_provenance_sidecar = False
            for unchanged in (explicit, disabled):
                expected = unchanged.outputs.provenance_path
                await self._run_job_with_fake_solve(
                    headless_job.HeadlessSysIdJobRequest(spec=unchanged, enable_extension=False, start_timeline=False),
                    stage=object(),
                )
                self.assertEqual(unchanged.outputs.provenance_path, expected)

    async def test_spec_records_the_stage_that_was_used(self) -> None:
        """A stage override, or an already opened stage, replaces the spec's stage path in reports."""
        from ..run_spec import SysIdRunSpec

        spec = SysIdRunSpec()
        spec.stage.input_path = "from_spec.usd"
        spec.outputs.export_provenance_sidecar = False
        resolve = await self._run_job_with_fake_solve(
            headless_job.HeadlessSysIdJobRequest(
                spec=spec, stage_path="override.usd", enable_extension=False, start_timeline=False
            ),
            stage=object(),
        )
        resolve.assert_awaited_once_with("override.usd")
        self.assertEqual(spec.stage.input_path, "override.usd")

        opened = SimpleNamespace(GetRootLayer=lambda: SimpleNamespace(realPath="/data/opened.usd", identifier="x"))
        spec = SysIdRunSpec()
        spec.stage.input_path = "from_spec.usd"
        spec.outputs.export_provenance_sidecar = False
        resolve = await self._run_job_with_fake_solve(
            headless_job.HeadlessSysIdJobRequest(spec=spec, stage=opened, enable_extension=False, start_timeline=False),
            stage=object(),
        )
        resolve.assert_not_awaited()
        self.assertEqual(spec.stage.input_path, "/data/opened.usd")

    async def test_summary_statuses_use_the_report_serialization(self) -> None:
        """The job summary and the run report serialize an optimizer status identically."""
        from ..calibration.optimizers.optimizer_base import OptimizationIterationStatus
        from ..host.run_report import status_to_dict
        from ..host.session import SysIdRunResult
        from ..run_spec import SysIdRunSpec

        status = OptimizationIterationStatus(iteration=3, cost=0.25, damping=0.01, accepted=True, theta=[1.5])
        result = SysIdRunResult(final_status=status, selected_status=status, selected_status_source="final")
        outcome = headless_job.HeadlessSysIdJobOutcome(
            request=headless_job.HeadlessSysIdJobRequest(spec=SysIdRunSpec()),
            stage=None,
            trajectory=None,
            prepared=SimpleNamespace(backend_label="test"),
            preflight=None,
            telemetry_quality=None,
            schema_issues=[],
            result=result,
        )

        summary = headless_job.summarize_headless_sysid_job(outcome)

        self.assertEqual(summary["final_status"], status_to_dict(status))
        self.assertEqual(summary["selected_status"], status_to_dict(status, source="final"))
        self.assertIsNone(summary["last_accepted_status"])
        self.assertIsNone(status_to_dict(None))
        self.assertFalse(hasattr(headless_job, "_status_to_dict"))
        self.assertTrue(summary["ok"])
        self.assertFalse(summary["cancelled"])

        # A run stopped after its last rollout wrote nothing, so it is not a completed job.
        result.cancelled = True
        cancelled = headless_job.summarize_headless_sysid_job(outcome)
        self.assertTrue(cancelled["cancelled"])
        self.assertFalse(cancelled["ok"])

    async def test_start_timeline_plays_and_waits_only_for_the_requested_updates(self) -> None:
        """One timeline helper serves the job and the tools; it warms up only when asked to."""
        from isaacsim.core.experimental.utils import app as app_utils

        with (
            patch.object(app_utils, "is_playing", Mock(return_value=False), create=True),
            patch.object(app_utils, "play", Mock(), create=True) as play,
            patch.object(app_utils, "update_app_async", AsyncMock(), create=True) as update,
        ):
            await headless_job.start_timeline()
            play.assert_called_once_with()
            update.assert_not_awaited()
            await headless_job.start_timeline(3)
            update.assert_awaited_once_with(steps=3)

        with (
            patch.object(app_utils, "is_playing", Mock(return_value=True), create=True),
            patch.object(app_utils, "play", Mock(), create=True) as play,
            patch.object(app_utils, "update_app_async", AsyncMock(), create=True),
        ):
            await headless_job.start_timeline(1)
            play.assert_not_called()

    async def test_required_runtime_extension_enables_isaac_newton(self) -> None:
        """Enable Isaac-hosted Newton before a headless preflight uses it."""
        from ..runtimes import kit_services as runtime

        # Keyed by extension name rather than call order so an extra probe does
        # not exhaust a positional `side_effect` list.
        manager = Mock()
        enabled_extensions: set[str] = set()

        def _is_enabled(name: str) -> bool:
            return name in enabled_extensions

        def _enable(name: str, value: bool) -> bool:
            enabled_extensions.add(name) if value else enabled_extensions.discard(name)
            return True

        manager.is_extension_enabled.side_effect = _is_enabled
        manager.set_extension_enabled_immediate.side_effect = _enable
        app = SimpleNamespace(get_extension_manager=Mock(return_value=manager))
        simulation = SimpleNamespace(
            engine="isaac_sim",
            physics_backend="newton",
            actuator_runtime="newton_explicit",
            newton=SimpleNamespace(solver="mujoco"),
        )

        with patch("omni.kit.app.get_app", return_value=app):
            enabled = runtime.ensure_required_runtime_extensions(simulation)

        self.assertEqual(enabled, ["isaacsim.physics.newton", "isaacsim.physics.newton.tensors"])
        self.assertEqual(manager.set_extension_enabled_immediate.call_count, 2)
        manager.set_extension_enabled_immediate.assert_any_call("isaacsim.physics.newton", True)
        manager.set_extension_enabled_immediate.assert_any_call("isaacsim.physics.newton.tensors", True)

    async def test_save_stage_targets_explicit_non_current_stage(self) -> None:
        """Persist the supplied stage even when another stage is current."""
        from isaacsim.core.experimental.utils import stage as stage_utils
        from pxr import Sdf, Usd

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "robot.usda"
            stage = Usd.Stage.CreateNew(str(path))
            stage.DefinePrim("/Robot", "Xform")
            with patch.object(stage_utils, "get_current_stage", return_value=object()):
                self.assertTrue(await headless_job.save_stage(stage))
            self.assertIsNotNone(Sdf.Layer.OpenAsAnonymous(str(path)).GetPrimAtPath("/Robot"))

    async def test_followup_save_current_stage_persists_without_save_as_path(self) -> None:
        """Saving an already named current stage does not call save-as without a path."""
        from isaacsim.core.experimental.utils import stage as stage_utils
        from pxr import Sdf, Usd

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "robot.usda"
            stage = Usd.Stage.CreateNew(str(path))
            stage.DefinePrim("/CalibratedRobot", "Xform")
            with patch.object(stage_utils, "get_current_stage", return_value=stage):
                self.assertTrue(await headless_job.save_stage(stage))
            self.assertIsNotNone(Sdf.Layer.OpenAsAnonymous(str(path)).GetPrimAtPath("/CalibratedRobot"))

    async def test_followup_save_persists_physics_and_solver_layers_on_reopen(self) -> None:
        """Dirty neutral and solver layers survive an uncached disk reopen; session edits do not."""
        from isaacsim.core.experimental.utils import stage as stage_utils
        from pxr import Sdf, Usd, UsdPhysics

        from ..usd.write_layer import resolve_multiphysics_write_targets

        with tempfile.TemporaryDirectory() as folder:
            original = Path(folder) / "original"
            original.mkdir()
            physics = Usd.Stage.CreateNew(str(original / "physics.usda"))
            robot = physics.DefinePrim("/Robot", "Xform")
            joint = UsdPhysics.RevoluteJoint.Define(physics, "/Robot/joint")
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            drive.CreateStiffnessAttr(4.0)
            physics.Save()
            solver = Sdf.Layer.CreateNew(str(original / "physx.usda"))
            solver.subLayerPaths = ["physics.usda"]
            solver.Save()
            root = Sdf.Layer.CreateNew(str(original / "robot.usda"))
            root.subLayerPaths = ["physx.usda"]
            root.Save()
            stage = Usd.Stage.Open(root)
            targets = resolve_multiphysics_write_targets(stage, "/Robot", solver_layer_name="physx")
            self.assertIsNotNone(targets)
            with Usd.EditContext(stage, targets.neutral):
                UsdPhysics.DriveAPI(stage.GetPrimAtPath("/Robot/joint"), "angular").GetStiffnessAttr().Set(20.0)
            with Usd.EditContext(stage, targets.solver):
                stage.GetPrimAtPath("/Robot/joint").CreateAttribute(
                    "physxJoint:jointFriction", Sdf.ValueTypeNames.Float
                ).Set(0.75)
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                stage.GetPrimAtPath("/Robot").CreateAttribute("temporary", Sdf.ValueTypeNames.Bool).Set(True)
            with patch.object(stage_utils, "get_current_stage", return_value=object()):
                self.assertTrue(await headless_job.save_stage(stage))
            # Different identifiers ensure the reopen cannot see dirty cached layers.
            reopened = Path(folder) / "reopened"
            shutil.copytree(original, reopened)
            restored = Usd.Stage.Open(str(reopened / "robot.usda"))
            joint = restored.GetPrimAtPath("/Robot/joint")
            self.assertAlmostEqual(UsdPhysics.DriveAPI(joint, "angular").GetStiffnessAttr().Get(), 20.0)
            self.assertAlmostEqual(joint.GetAttribute("physxJoint:jointFriction").Get(), 0.75)
            self.assertFalse(restored.GetPrimAtPath("/Robot").GetAttribute("temporary").IsValid())
            self.assertTrue(stage.GetSessionLayer().dirty)

    async def test_followup_save_rejects_dirty_anonymous_sublayer_before_writing(self) -> None:
        """An unsaveable parameter layer cannot be reported as a successful save."""
        from isaacsim.core.experimental.utils import stage as stage_utils
        from pxr import Sdf, Usd

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "robot.usda"
            stage = Usd.Stage.CreateNew(str(path))
            before = path.read_bytes()
            layer = Sdf.Layer.CreateAnonymous()
            stage.GetRootLayer().subLayerPaths.append(layer.identifier)
            with Usd.EditContext(stage, layer):
                stage.DefinePrim("/UnsavedParameters", "Xform")
            with (
                patch.object(stage_utils, "get_current_stage", return_value=object()),
                self.assertRaisesRegex(RuntimeError, "anonymous"),
            ):
                await headless_job.save_stage(stage)
            self.assertEqual(path.read_bytes(), before)

    async def test_followup_save_returns_false_when_a_dirty_layer_is_not_saved(self) -> None:
        """A save API returning without persisting edits must not claim durability."""
        from isaacsim.core.experimental.utils import stage as stage_utils

        layer = SimpleNamespace(
            anonymous=False, realPath="robot.usda", identifier="robot.usda", dirty=True, Save=lambda: True
        )
        stage = SimpleNamespace(
            GetRootLayer=lambda: layer,
            GetLayerStack=lambda **kwargs: [],
            GetUsedLayers=lambda: [layer],
            Save=lambda: None,
        )
        with patch.object(stage_utils, "get_current_stage", return_value=object()):
            self.assertFalse(await headless_job.save_stage(stage))


class TestSysIdJobService(omni.kit.test.AsyncTestCase):
    """Verify serialized execution, snapshots, and cancellation."""

    async def tearDown(self) -> None:
        service = getattr(self, "service", None)
        if service is not None:
            await service.shutdown_async()

    async def test_followup_failed_save_marks_service_failed_and_persists_result(self) -> None:
        """The service terminal state agrees with a real unsuccessful job summary."""
        from ..calibration.optimizers.optimizer_base import OptimizationIterationStatus
        from ..host.session import SysIdRunResult
        from ..run_spec import SysIdRunSpec

        spec = SysIdRunSpec()
        status = OptimizationIterationStatus(iteration=1, cost=0.1, damping=0.01, accepted=True, theta=[1.0])
        result = SysIdRunResult(final_status=status, selected_status=status, selected_status_source="final")

        async def runner(request, **callbacks):
            return headless_job.HeadlessSysIdJobOutcome(
                request=request,
                stage=None,
                trajectory=None,
                prepared=SimpleNamespace(backend_label="test"),
                preflight=None,
                telemetry_quality=None,
                schema_issues=[],
                result=result,
                stage_saved=False,
            )

        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder) / "result.json"
            self.service = job_service.SysIdJobService(
                runner=runner, runtime_resetter=AsyncMock(), spec_loader=lambda request: spec, allowed_roots=[folder]
            )
            failed = self.service.submit({"run_spec": {}, "save_stage": True, "result_json": str(output)})
            subsequent = self.service.submit({"run_spec": {}, "save_stage": False})
            await self._wait_for_state(subsequent, "succeeded")
            snapshot = self.service.status(failed)
            self.assertEqual(snapshot["state"], "failed")
            self.assertFalse(snapshot["result"]["ok"])
            self.assertFalse(snapshot["result"]["stage_saved"])
            self.assertIsNotNone(snapshot["error"])
            persisted = json.loads(output.read_text())
            self.assertEqual(persisted["job_state"], "failed")
            self.assertFalse(persisted["ok"])
            self.assertEqual(self.service.status(subsequent)["state"], "succeeded")

    async def test_jobs_run_serially_and_publish_json_safe_status(self) -> None:
        active = 0
        max_active = 0

        async def runner(_request, **callbacks):
            nonlocal active, max_active
            active += 1
            max_active = max(max_active, active)
            callbacks["on_prepared"](
                SimpleNamespace(backend_label="test", optimizer=object()),
                None,
                None,
                [],
            )
            callbacks["on_progress"]("Halfway", 0.5)
            callbacks["on_iteration"](SimpleNamespace(iteration=2, cost=1.25))
            await asyncio.sleep(0.01)
            active -= 1
            return object()

        resetter = AsyncMock()
        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=resetter,
            spec_loader=lambda _request: SimpleNamespace(),
        )
        payload = {"run_spec": {}}
        with patch.object(job_service, "summarize_headless_sysid_job", return_value={"ok": True}):
            first = self.service.submit(payload)
            second = self.service.submit(payload)
            await self._wait_for_state(first, "succeeded")
            await self._wait_for_state(second, "succeeded")

        self.assertEqual(max_active, 1)
        self.assertEqual(resetter.await_count, 2)
        snapshot = self.service.status(second)
        self.assertEqual(snapshot["backend"], "test")
        self.assertEqual(snapshot["iteration"], 2)
        self.assertEqual(snapshot["cost"], 1.25)
        self.assertEqual(snapshot["result"], {"ok": True})

    async def test_submit_rejects_work_when_pending_queue_is_full(self) -> None:
        runner_started = asyncio.Event()
        release = asyncio.Event()

        async def runner(_request, **_callbacks):
            runner_started.set()
            await release.wait()
            return object()

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
            max_pending_jobs=1,
        )
        with patch.object(job_service, "summarize_headless_sysid_job", return_value={"ok": True}):
            first = self.service.submit({"run_spec": {}})
            await runner_started.wait()
            second = self.service.submit({"run_spec": {}})
            with self.assertRaisesRegex(RuntimeError, "queue is full"):
                self.service.submit({"run_spec": {}})
            release.set()
            await self._wait_for_state(first, "succeeded")
            await self._wait_for_state(second, "succeeded")

    async def test_cancelled_queued_job_immediately_frees_queue_capacity(self) -> None:
        runner_started = asyncio.Event()
        release = asyncio.Event()

        async def runner(_request, **_callbacks):
            runner_started.set()
            await release.wait()
            return object()

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
            max_pending_jobs=1,
        )
        with patch.object(job_service, "summarize_headless_sysid_job", return_value={"ok": True}):
            first = self.service.submit({"run_spec": {}})
            await runner_started.wait()
            cancelled = self.service.submit({"run_spec": {}})
            self.assertTrue(self.service.cancel(cancelled))
            replacement = self.service.submit({"run_spec": {}})
            release.set()
            await self._wait_for_state(first, "succeeded")
            await self._wait_for_state(replacement, "succeeded")

        self.assertEqual(self.service.status(cancelled)["state"], "cancelled")

    async def test_running_job_forwards_cancellation_to_optimizer(self) -> None:
        cancel_event = asyncio.Event()

        class Optimizer:
            def request_cancel(self) -> None:
                cancel_event.set()

        async def runner(_request, **callbacks):
            callbacks["on_prepared"](
                SimpleNamespace(backend_label="test", optimizer=Optimizer()),
                None,
                None,
                [],
            )
            await cancel_event.wait()
            raise asyncio.CancelledError()

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
        )
        job_id = self.service.submit({"run_spec": {}})
        await self._wait_for_state(job_id, "running")
        self.assertTrue(self.service.cancel(job_id))
        await self._wait_for_state(job_id, "cancelled")
        self.assertTrue(cancel_event.is_set())

    async def test_cancellation_before_prepare_aborts_before_optimizer_starts(self) -> None:
        runner_started = asyncio.Event()
        allow_prepare = asyncio.Event()

        async def runner(_request, **callbacks):
            runner_started.set()
            await allow_prepare.wait()
            callbacks["on_prepared"](
                SimpleNamespace(backend_label="test", optimizer=object()),
                None,
                None,
                [],
            )
            raise AssertionError("Optimization must not start after cancellation.")

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
        )
        job_id = self.service.submit({"run_spec": {}})
        await runner_started.wait()

        self.assertTrue(self.service.cancel(job_id))
        allow_prepare.set()
        await self._wait_for_state(job_id, "cancelled")

    async def test_shutdown_marks_every_queued_job_cancelled(self) -> None:
        runner_started = asyncio.Event()

        async def runner(_request, **_callbacks):
            runner_started.set()
            await asyncio.Event().wait()
            return object()

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
        )
        active = self.service.submit({"run_spec": {}})
        await runner_started.wait()
        queued = [self.service.submit({"run_spec": {}}) for _ in range(2)]

        await self.service.shutdown_async()

        self.assertEqual(self.service.status(active)["state"], "cancelled")
        self.assertIsNone(self.service._worker_task)
        for job_id in queued:
            snapshot = self.service.status(job_id)
            self.assertEqual(snapshot["state"], "cancelled")
            self.assertIn("shutting down", snapshot["message"])
            self.assertTrue(snapshot["finished_at"])

    async def test_successful_runner_wins_over_late_cancel_request(self) -> None:
        optimizer = SimpleNamespace(request_cancel=Mock())

        async def runner(_request, **callbacks):
            callbacks["on_prepared"](
                SimpleNamespace(backend_label="test", optimizer=optimizer),
                None,
                None,
                [],
            )
            self.assertTrue(self.service.cancel(self.service._active_job_id))
            return object()

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
        )
        with patch.object(job_service, "summarize_headless_sysid_job", return_value={"ok": True}):
            job_id = self.service.submit({"run_spec": {}})
            await self._wait_for_state(job_id, "succeeded")

        snapshot = self.service.status(job_id)
        self.assertTrue(snapshot["cancel_requested"])
        self.assertEqual(snapshot["result"], {"ok": True})
        optimizer.request_cancel.assert_called_once_with()

    async def test_service_rejects_paths_outside_explicit_allowed_roots(self) -> None:
        with tempfile.TemporaryDirectory(prefix="sysid_job_jail_") as tmp_dir:
            root = Path(tmp_dir)
            jail = root / "allowed"
            outside_dir = root / "outside"
            jail.mkdir()
            outside_dir.mkdir()
            outside = outside_dir / "robot.usd"
            self.service = job_service.SysIdJobService(
                runtime_resetter=AsyncMock(),
                spec_loader=lambda _request: SimpleNamespace(),
                allowed_roots=[jail],
            )

            with self.assertRaisesRegex(ValueError, "outside"):
                self.service.submit(
                    {
                        "run_spec": {"stage": {"input_path": str(outside)}},
                    }
                )
            with self.assertRaisesRegex(ValueError, "outside"):
                self.service.submit(
                    {
                        "run_spec": {},
                        "result_json": str(outside.with_suffix(".json")),
                    }
                )

    async def test_file_backed_service_loaders_resolve_paths_from_run_spec_directory(self) -> None:
        """Resolve file-backed service paths from the RunSpec directory and preserve the raw payload."""
        with tempfile.TemporaryDirectory(prefix="sysid_service_spec_paths_") as tmp_dir:
            root = Path(tmp_dir)
            spec_path = root / "run_spec.json"
            payload = {
                "stage": {"input_path": "assets/robot.usd"},
                "telemetry": {
                    "source_path": "data/bag_0.mcap",
                    "mapping_path": "data/topic_map.yaml",
                    "chunk_manifest_path": "data/collection_manifest.json",
                },
                "outputs": {
                    "provenance_path": "results/provenance.json",
                },
            }
            spec_path.write_text(json.dumps(payload), encoding="utf-8")
            request = job_service.SysIdServiceJobRequest(run_spec_path=str(spec_path))

            public_spec = request.load_spec(allowed_roots=[root])
            worker_spec, raw_payload = job_service._load_service_spec(request, allowed_roots=(root.resolve(),))

            expected_paths = {
                ("stage", "input_path"): root / "assets" / "robot.usd",
                ("telemetry", "source_path"): root / "data" / "bag_0.mcap",
                ("telemetry", "mapping_path"): root / "data" / "topic_map.yaml",
                ("telemetry", "chunk_manifest_path"): root / "data" / "collection_manifest.json",
                ("outputs", "provenance_path"): root / "results" / "provenance.json",
            }
            for (owner_name, field_name), expected in expected_paths.items():
                self.assertEqual(Path(getattr(getattr(public_spec, owner_name), field_name)), expected.resolve())
                self.assertEqual(Path(getattr(getattr(worker_spec, owner_name), field_name)), expected.resolve())
            self.assertEqual(raw_payload, payload)

    async def test_service_loader_preserves_non_local_paths_without_allowed_roots(self) -> None:
        """Allow URL-backed RunSpecs without granting local filesystem access."""
        payload = {
            "stage": {"input_path": "anon:sysid-stage"},
            "telemetry": {
                "source_path": "omniverse://server/Samples/SystemIdentification/bag_0.mcap",
                "mapping_path": "omniverse://server/Samples/SystemIdentification/topic_map.yaml",
                "chunk_manifest_path": "omniverse://server/Samples/SystemIdentification/manifest.json",
            },
            "outputs": {
                "provenance_path": "omniverse://server/Results/provenance.json",
            },
        }
        request = job_service.SysIdServiceJobRequest(run_spec=payload)

        loaded = request.load_spec()

        self.assertEqual(loaded.stage.input_path, payload["stage"]["input_path"])
        for field_name, expected in payload["telemetry"].items():
            self.assertEqual(getattr(loaded.telemetry, field_name), expected)
        for field_name, expected in payload["outputs"].items():
            self.assertEqual(getattr(loaded.outputs, field_name), expected)

    async def test_service_loader_jails_local_file_urls(self) -> None:
        """Reject file URLs that resolve outside the configured filesystem roots."""
        with tempfile.TemporaryDirectory(prefix="sysid_job_file_url_jail_") as tmp_dir:
            root = Path(tmp_dir)
            jail = root / "allowed"
            inside = jail / "robot.usd"
            outside = root / "outside" / "robot.usd"
            jail.mkdir()
            outside.parent.mkdir()
            outside_request = job_service.SysIdServiceJobRequest(
                run_spec={"stage": {"input_path": outside.as_uri()}},
            )

            with self.assertRaisesRegex(ValueError, "outside"):
                outside_request.load_spec(allowed_roots=[jail])
            with self.assertRaisesRegex(ValueError, "outside"):
                job_service._validate_service_request_paths(outside_request, (jail.resolve(),))

            inside_request = job_service.SysIdServiceJobRequest(
                run_spec={"stage": {"input_path": inside.as_uri()}},
            )
            job_service._validate_service_request_paths(inside_request, (jail.resolve(),))
            loaded = inside_request.load_spec(allowed_roots=[jail])
            self.assertEqual(Path(loaded.stage.input_path), inside.resolve())

    async def test_service_rejects_symlink_escape_from_allowed_root(self) -> None:
        with tempfile.TemporaryDirectory(prefix="sysid_job_symlink_jail_") as tmp_dir:
            root = Path(tmp_dir)
            jail = root / "allowed"
            outside = root / "outside"
            jail.mkdir()
            outside.mkdir()
            link = jail / "escape"
            try:
                link.symlink_to(outside, target_is_directory=True)
            except OSError as exc:
                self.skipTest(f"Directory symlinks are unavailable: {exc}")
            self.service = job_service.SysIdJobService(
                runtime_resetter=AsyncMock(),
                spec_loader=lambda _request: SimpleNamespace(),
                allowed_roots=[jail],
            )

            with self.assertRaisesRegex(ValueError, "outside"):
                self.service.submit(
                    {
                        "run_spec": {
                            "stage": {
                                "input_path": str(link / "robot.usd"),
                            }
                        },
                    }
                )

    async def test_default_provenance_sidecar_is_confined_to_allowed_roots(self) -> None:
        """A sidecar path the run derives is jailed like one the specification names."""
        with tempfile.TemporaryDirectory(prefix="sysid_job_sidecar_jail_") as tmp_dir:
            # The allowed root is the dataset folder itself, so the sidecar named after it lands beside it.
            jail = Path(tmp_dir).resolve() / "dataset"
            jail.mkdir()
            roots = (jail,)
            escaping = {"telemetry": {"source_path": str(jail)}}
            request = job_service.SysIdServiceJobRequest(run_spec=escaping)
            # Every path the request names is inside the root.
            job_service._validate_service_request_paths(request, roots)
            with self.assertRaisesRegex(ValueError, "default outputs.provenance_path resolves outside"):
                job_service._load_service_spec(request, allowed_roots=roots)
            with self.assertRaisesRegex(ValueError, "outside"):
                request.load_spec(allowed_roots=[jail])
            # The stage the request names decides the default when the telemetry is not a local file.
            remote = {"telemetry": {"source_path": "omniverse://server/run.mcap"}}
            with self.assertRaisesRegex(ValueError, "outside"):
                job_service._load_service_spec(
                    job_service.SysIdServiceJobRequest(run_spec=remote, stage_path=str(jail)), allowed_roots=roots
                )

            accepted = [
                {"telemetry": {"source_path": str(jail / "run.csv")}},
                {**escaping, "outputs": {"provenance_path": str(jail / "chosen.json")}},
                {**escaping, "outputs": {"export_provenance_sidecar": False}},
                # Neither a local telemetry file nor a stage path: the run decides, and is checked then.
                remote,
            ]
            for payload in accepted:
                spec, _raw = job_service._load_service_spec(
                    job_service.SysIdServiceJobRequest(run_spec=payload), allowed_roots=roots
                )
                self.assertEqual(spec.outputs.provenance_path, payload.get("outputs", {}).get("provenance_path", ""))

            # A queued job fails before the runner opens a stage or writes anything.
            runner = AsyncMock()
            self.service = job_service.SysIdJobService(
                runner=runner, runtime_resetter=AsyncMock(), allowed_roots=[jail]
            )
            job_id = self.service.submit({"run_spec": escaping})
            await self._wait_for_state(job_id, "failed")
            runner.assert_not_awaited()
            snapshot = self.service.status(job_id)
            self.assertEqual(snapshot["error"]["type"], "ValueError")
            self.assertIn("outside", snapshot["error"]["message"])
            self.assertFalse(list(jail.parent.glob("*sysid_provenance.json")))

    async def test_sidecar_path_derived_from_the_opened_stage_is_confined(self) -> None:
        """A default the run takes from the stage it opened is refused before the solve starts."""
        with tempfile.TemporaryDirectory(prefix="sysid_job_sidecar_stage_") as tmp_dir:
            root = Path(tmp_dir).resolve()
            jail = root / "allowed"
            jail.mkdir()
            solved: list[str] = []

            def runner_writing_beside(stage_folder: Path):
                async def runner(request, **callbacks):
                    # What the headless job does for an open stage saved in ``stage_folder``.
                    request.spec.outputs.provenance_path = str(stage_folder / "robot_sysid_provenance.json")
                    callbacks["on_prepared"](SimpleNamespace(backend_label="test", optimizer=object()), None, None, [])
                    solved.append(request.spec.outputs.provenance_path)
                    return object()

                return runner

            payload = {"run_spec": {"telemetry": {"source_path": "omniverse://server/run.mcap"}}}
            self.service = job_service.SysIdJobService(
                runner=runner_writing_beside(root / "outside"), runtime_resetter=AsyncMock(), allowed_roots=[jail]
            )
            job_id = self.service.submit(payload)
            await self._wait_for_state(job_id, "failed")
            self.assertEqual(solved, [])
            self.assertIn("outside", self.service.status(job_id)["error"]["message"])
            await self.service.shutdown_async()

            self.service = job_service.SysIdJobService(
                runner=runner_writing_beside(jail), runtime_resetter=AsyncMock(), allowed_roots=[jail]
            )
            with patch.object(job_service, "summarize_headless_sysid_job", return_value={"ok": True}):
                job_id = self.service.submit(payload)
                await self._wait_for_state(job_id, "succeeded")
            self.assertEqual([Path(path).resolve() for path in solved], [jail / "robot_sysid_provenance.json"])

    async def test_path_backed_request_is_disabled_without_allowed_roots(self) -> None:
        self.service = job_service.SysIdJobService(
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
        )

        with self.assertRaisesRegex(ValueError, "no allowed_roots"):
            self.service.submit({"run_spec": {}, "result_json": "result.json"})

    async def test_runtime_reset_stops_timeline_before_replacing_stage(self) -> None:
        from isaacsim.core.experimental.utils import app as app_utils
        from isaacsim.core.experimental.utils import stage as stage_utils

        events: list[str] = []

        async def update(*, steps):
            events.append(f"update:{steps}")

        async def create(*, template):
            events.append(f"create:{template}")

        with (
            patch.object(app_utils, "is_playing", return_value=True),
            patch.object(app_utils, "stop", side_effect=lambda: events.append("stop")),
            patch.object(app_utils, "update_app_async", side_effect=update),
            patch.object(stage_utils, "create_new_stage_async", side_effect=create),
        ):
            await job_service._reset_runtime_stage()

        self.assertEqual(events, ["stop", "update:2", "create:empty", "update:5"])

    async def test_runner_failure_is_published_to_requested_result_json(self) -> None:
        """Write a terminal result artifact even when no solve outcome exists."""

        async def runner(_request, **_callbacks):
            raise RuntimeError("runner boom")

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
            allowed_roots=[Path.cwd()],
        )
        with patch.object(job_service, "_write_json") as write_json:
            job_id = self.service.submit({"run_spec": {}, "result_json": "result.json"})
            await self._wait_for_state(job_id, "failed")

        result = self.service.status(job_id)["result"]
        self.assertEqual(result["job_state"], "failed")
        self.assertEqual(result["message"], "runner boom")
        self.assertEqual(result["error"]["message"], "runner boom")
        self.assertEqual(write_json.call_args.args[1], result)

    async def test_queued_cancellation_is_published_to_requested_result_json(self) -> None:
        """Write the requested result artifact when cancellation precedes execution."""
        release = asyncio.Event()

        async def runner(_request, **_callbacks):
            await release.wait()
            return object()

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
            allowed_roots=[Path.cwd()],
        )
        with (
            patch.object(job_service, "_write_json") as write_json,
            patch.object(job_service, "summarize_headless_sysid_job", return_value={"ok": True}),
        ):
            first = self.service.submit({"run_spec": {}})
            second = self.service.submit({"run_spec": {}, "result_json": "cancelled.json"})
            await self._wait_for_state(first, "running")
            self.assertTrue(self.service.cancel(second))
            release.set()
            await self._wait_for_state(first, "succeeded")

        result = self.service.status(second)["result"]
        self.assertEqual(result["job_state"], "cancelled")
        self.assertEqual(result["message"], "Cancelled before execution")
        self.assertEqual(write_json.call_args.args[1], result)

    async def test_sync_singleton_shutdown_blocks_reentry_until_worker_drains(
        self,
    ) -> None:
        runner_started = asyncio.Event()

        async def runner(_request, **_callbacks):
            runner_started.set()
            await asyncio.Event().wait()
            return object()

        self.service = job_service.SysIdJobService(
            runner=runner,
            runtime_resetter=AsyncMock(),
            spec_loader=lambda _request: SimpleNamespace(),
        )
        self.service.submit({"run_spec": {}})
        await runner_started.wait()
        queued = self.service.submit({"run_spec": {}})

        with (
            patch.object(job_service, "_SERVICE", self.service),
            patch.object(job_service, "_RETIRED_SERVICE", None),
            patch.object(job_service, "_SERVICE_SHUTDOWN_TASK", None),
        ):
            job_service.shutdown_sysid_job_service()
            self.assertEqual(job_service.get_sysid_job_status(queued)["state"], "cancelled")
            with self.assertRaisesRegex(RuntimeError, "still shutting down"):
                job_service.get_sysid_job_service()
            await job_service.shutdown_sysid_job_service_async()
            replacement = job_service.get_sysid_job_service()
            self.assertIsNot(replacement, self.service)
            await replacement.shutdown_async()

        self.service = None

    async def _wait_for_state(self, job_id: str, expected: str) -> None:
        """Yield until a job reaches the expected state.

        Args:
            job_id: Value supplied for ``job_id``.
            expected: Value supplied for ``expected``.
        """
        # Bound the wait by wall-clock time: a loaded machine can take far longer than a fixed number of polls.
        loop = asyncio.get_running_loop()
        deadline = loop.time() + 60.0
        while loop.time() < deadline:
            if self.service.status(job_id)["state"] == expected:
                return
            await asyncio.sleep(0.005)
        self.fail(f"Job {job_id} did not reach state {expected}: {self.service.status(job_id)}")


class TestHeadlessToolHelpers(omni.kit.test.AsyncTestCase):
    """Verify reliability helpers used by the standalone headless tool."""

    async def test_json_write_preserves_previous_file_when_serialization_fails(self) -> None:
        """Keep the last complete checkpoint if a replacement write fails."""
        tool_path = Path(__file__).resolve().parents[4] / "tools" / "headless_sysid_solve.py"
        spec = importlib.util.spec_from_file_location("_sysid_headless_solve_test", tool_path)
        self.assertIsNotNone(spec)
        self.assertIsNotNone(spec.loader)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)

        with tempfile.TemporaryDirectory(prefix="sysid_atomic_json_") as tmp_dir:
            destination = Path(tmp_dir) / "checkpoint.json"
            destination.write_text('{"state": "complete"}\n', encoding="utf-8")

            def fail_during_dump(_payload, stream, **_kwargs) -> None:
                stream.write('{"state": "partial"')
                raise RuntimeError("simulated serialization failure")

            with (
                patch.object(module.json, "dump", side_effect=fail_during_dump),
                self.assertRaisesRegex(RuntimeError, "serialization failure"),
            ):
                module._write_json(destination, {"state": "replacement"})

            self.assertEqual(destination.read_text(encoding="utf-8"), '{"state": "complete"}\n')
            self.assertEqual(list(destination.parent.glob(f".{destination.name}.*.tmp")), [])
