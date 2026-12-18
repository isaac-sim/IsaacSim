# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Workflow shell state: what stays validated, and when motion data is loaded again."""

from __future__ import annotations

import asyncio
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import carb.settings
import numpy as np
import omni.kit.app
import omni.kit.test
import omni.usd
from isaacsim.robot_setup.sysid.contracts.trajectory import TrajectoryDataset
from isaacsim.robot_setup.sysid.ingest.trajectory_segments import TelemetryChunkRunSpec
from isaacsim.robot_setup.sysid.run_spec import ParameterRunSpec, SysIdRunSpec
from isaacsim.robot_setup.sysid.ui import ui_builder
from isaacsim.robot_setup.sysid.ui.backend_adapter import ENGINE_OPTIONS
from isaacsim.robot_setup.sysid.ui.results_page import ResultsOutcome
from isaacsim.robot_setup.sysid.ui.settings import SETTINGS_BACKEND_KEY, SETTINGS_CONFIG_KEY
from isaacsim.robot_setup.sysid.ui.solve_page import SolveStatus
from isaacsim.robot_setup.sysid.ui.solve_readiness import (
    FindingKind,
    ReadinessFinding,
    ReadinessReport,
    WorkflowStep,
)

_OPTIMIZER_SETTING_KEYS = (SETTINGS_BACKEND_KEY, SETTINGS_CONFIG_KEY)
_ROBOT_SIGNATURE = ("/World/Robot", ("/World/Robot/link",), ("/World/Robot/joint",))


def _stage_event(name: str) -> SimpleNamespace:
    return SimpleNamespace(type=int(getattr(omni.usd.StageEventType, name)))


def _passed(step: int) -> tuple[ui_builder.ValidationResult, ...]:
    return (ui_builder.ValidationResult("check", True, "Check", f"Step {step} passed."),)


def _trajectory() -> TrajectoryDataset:
    times = np.arange(0.0, 4.0 + 1e-9, 0.02)
    columns = np.zeros((times.shape[0], 1))
    return TrajectoryDataset(times=times, positions=columns, velocities=columns, commands=columns)


class UIBuilderStateTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        # A new builder starts from the optimizer the user last chose; the tests start from the defaults.
        self._settings = carb.settings.get_settings()
        self._saved_settings = {key: self._settings.get(key) for key in _OPTIMIZER_SETTING_KEYS}
        for key in _OPTIMIZER_SETTING_KEYS:
            self._settings.destroy_item(key)
        self.builder = ui_builder.UIBuilder()
        telemetry = self.builder.adapter.spec.telemetry
        telemetry.source_path = "/data/run.csv"
        telemetry.chunk_manifest_path = ""
        # The Motion Data page keeps its own copy of the source, which it writes to the run specification.
        self.builder._motion_data_state.source_path = telemetry.source_path
        self.builder._motion_data_state.mapping_path = telemetry.mapping_path
        self.builder._motion_data_state.manifest_path = ""

    async def tearDown(self) -> None:
        self.builder.cleanup()
        for key, value in self._saved_settings.items():
            if value is None:
                self._settings.destroy_item(key)
            else:
                self._settings.set(key, value)

    def _validate_all(self, active_step: WorkflowStep) -> None:
        self.builder._validated_steps.update({0, 1, 2})
        self.builder._active_step = int(active_step)

    def _finish_a_solve(self) -> None:
        """Leave the builder on Solve with a validated setup, a passed check, and results."""
        self._validate_all(WorkflowStep.SOLVE)
        for step in range(3):
            self.builder._validation_reports[step] = _passed(step)
        self.builder._readiness.state.set_report(ReadinessReport())
        self.builder._results_available = True
        self.builder._results_page.state.outcome = ResultsOutcome.COMPLETE
        self.builder._solve_controller.complete()

    async def test_a_new_builder_starts_from_the_default_optimizer(self) -> None:
        """The tests do not read the optimizer settings a user saved."""
        self.assertEqual(self.builder.adapter.spec.solver.optimizer, SysIdRunSpec().solver.optimizer)

    async def test_save_as_keeps_the_validated_setup_and_the_results(self) -> None:
        self._finish_a_solve()
        with patch.object(self.builder, "_robot_signature", return_value=_ROBOT_SIGNATURE):
            # Kit saves under the new name, then closes the stage and opens the file it wrote.
            for name in ("SAVING", "CLOSING", "OPENED", "SAVED"):
                self.builder._on_stage_event(_stage_event(name))

        self.assertEqual(self.builder._validated_steps, {0, 1, 2})
        self.assertEqual(set(self.builder._validation_reports), {0, 1, 2})
        self.assertTrue(self.builder._readiness.state.is_ready)
        self.assertTrue(self.builder._results_available)
        self.assertEqual(self.builder._results_page.state.outcome, ResultsOutcome.COMPLETE)
        self.assertEqual(self.builder._active_step, WorkflowStep.SOLVE)

        # The save has ended, so the next stage that opens is another stage.
        self.builder._on_stage_event(_stage_event("CLOSING"))
        self.assertEqual(self.builder._validated_steps, set())
        self.assertFalse(self.builder._results_available)
        self.assertEqual(self.builder._active_step, WorkflowStep.ROBOT)

    async def test_a_plain_save_does_not_hide_a_later_stage_change(self) -> None:
        self._finish_a_solve()
        for name in ("SAVING", "SAVED"):
            self.builder._on_stage_event(_stage_event(name))
        self.assertTrue(self.builder._results_available)

        self.builder._on_stage_event(_stage_event("OPENED"))
        self.assertEqual(self.builder._validated_steps, set())
        self.assertFalse(self.builder._results_available)

    async def test_a_save_that_opens_another_robot_is_a_stage_change(self) -> None:
        self._finish_a_solve()
        other = ("/World/Robot", ("/World/Robot/link",), ())
        with patch.object(self.builder, "_robot_signature", side_effect=[_ROBOT_SIGNATURE, other]):
            for name in ("SAVING", "CLOSING", "OPENED", "SAVED"):
                self.builder._on_stage_event(_stage_event(name))
        self.assertEqual(self.builder._validated_steps, set())
        self.assertFalse(self.builder._results_available)

    async def test_a_save_as_that_fails_to_reopen_is_a_stage_change(self) -> None:
        self._finish_a_solve()
        with patch.object(self.builder, "_robot_signature", return_value=_ROBOT_SIGNATURE):
            for name in ("SAVING", "CLOSING"):
                self.builder._on_stage_event(_stage_event(name))
            # While the saved file is opening there is no stage, and the setup is left alone.
            self.builder._enforce_workflow_prerequisites()
            self.assertEqual(self.builder._validated_steps, {0, 1, 2})
            self.builder._on_stage_event(_stage_event("SAVE_FAILED"))
        self.assertEqual(self.builder._validated_steps, set())
        self.assertFalse(self.builder._results_available)

    async def test_a_restored_step_is_validated_again_before_it_is_shown_as_validated(self) -> None:
        self.builder.restore_progress(WorkflowStep.SOLVE, self.builder.parameter_edits())
        self.builder._active_step = int(WorkflowStep.ROBOT)
        # The restored steps keep Solve open, and none is shown as validated without its report.
        self.assertTrue(self.builder._step_is_unlocked(WorkflowStep.SOLVE))
        self.assertFalse(any(self.builder._step_shows_validated(step) for step in range(3)))

        with (
            patch.object(self.builder, "_can_run_validation", return_value=True),
            patch.object(self.builder, "_validation_results_for_step", side_effect=_passed),
        ):
            self.builder._validate_step_without_report()
            self.assertEqual(self.builder._validating_step, WorkflowStep.ROBOT)
            self.assertEqual(self.builder._validation_pending_message(), ui_builder._VALIDATING_MESSAGE)
            await self.builder._validation_task

        self.assertTrue(self.builder._step_shows_validated(WorkflowStep.ROBOT))
        self.assertEqual(self.builder._validation_reports[0], _passed(0))
        # A step that has its report is not validated a second time.
        self.builder._validate_step_without_report()
        self.assertIsNone(self.builder._validation_task)

    async def test_a_restored_step_that_no_longer_passes_is_not_validated(self) -> None:
        self.builder.restore_progress(WorkflowStep.SOLVE, self.builder.parameter_edits())
        self.builder._active_step = int(WorkflowStep.PARAMETERS)
        failed = (ui_builder.ValidationResult("bounds", False, "Parameter bounds", "Correct invalid bounds."),)
        with (
            patch.object(self.builder, "_can_run_validation", return_value=True),
            patch.object(self.builder, "_validation_results_for_step", return_value=failed),
        ):
            self.builder._validate_step_without_report()
            await self.builder._validation_task

        self.assertNotIn(WorkflowStep.PARAMETERS, self.builder._validated_steps)
        self.assertEqual(self.builder._validation_reports[1], failed)
        self.assertFalse(self.builder._step_is_unlocked(WorkflowStep.SOLVE))

        # A restored step that cannot be validated at all is not left validated either.
        self.builder._active_step = int(WorkflowStep.ROBOT)
        with patch.object(self.builder, "_can_run_validation", return_value=False):
            self.builder._validate_step_without_report()
            await self.builder._validation_task
        self.assertEqual(self.builder._validated_steps, set())

    def _backend_rows_only(self):  # noqa: ANN202
        """Stand in for a step's validation rows with the backend's alone, which are the staged part."""

        async def rows(step: int) -> tuple[ui_builder.ValidationResult, ...]:
            return await self.builder._backend_validation_results(WorkflowStep(step))

        return patch.object(self.builder, "_validation_results_for_step", new=rows)

    async def test_validate_names_each_stage_and_cannot_be_started_twice(self) -> None:
        self.builder._active_step = int(WorkflowStep.MOTION_DATA)
        started: list[WorkflowStep] = []
        messages: list[str] = []

        def stages(*_args: object, through_step: WorkflowStep, **_kwargs: object):  # noqa: ANN202
            started.append(through_step)
            for name in ("preflight", "data and identifiability"):
                yield name
                # The stage runs only after the window had frames to draw its name.
                messages.append(self.builder._validation_pending_message())
                # A second press while the validation runs does nothing.
                self.assertFalse(self.builder._can_start_validation(WorkflowStep.MOTION_DATA))
                self.builder._on_validate_clicked()
            motion = {"kind": FindingKind.BLOCKING_ERROR, "title": "Motion data", "step": WorkflowStep.MOTION_DATA}
            return ReadinessReport(
                (
                    ReadinessFinding("a", detail="The recording is short.", **motion),
                    ReadinessFinding("b", detail="The commands are constant.", **motion),
                    # Another step's finding is that step's to report.
                    ReadinessFinding("c", FindingKind.BLOCKING_ERROR, "Robot setup", "x", step=WorkflowStep.ROBOT),
                )
            )

        with (
            patch.object(self.builder, "_can_run_validation", return_value=True),
            patch.object(ui_builder, "readiness_stages", stages),
            self._backend_rows_only(),
        ):
            self.builder._on_validate_clicked()
            task = self.builder._validation_task
            self.assertEqual(self.builder._validating_step, WorkflowStep.MOTION_DATA)
            self.assertEqual(self.builder._validation_pending_message(), ui_builder._VALIDATING_MESSAGE)
            self.builder._on_validate_clicked()
            self.assertIs(self.builder._validation_task, task)
            await task

        self.assertEqual(started, [WorkflowStep.MOTION_DATA])
        self.assertEqual(messages, ["Validating: preflight...", "Validating: data and identifiability..."])
        # Findings about the same subject still read as one row.
        self.assertEqual(
            [(row.passed, row.label, row.message) for row in self.builder._validation_reports[2]],
            [(False, "Motion data", "The recording is short. The commands are constant.")],
        )
        self.assertNotIn(WorkflowStep.MOTION_DATA, self.builder._validated_steps)
        self.assertIsNone(self.builder._validating_step)
        self.assertIsNone(self.builder._validation_task)
        self.assertNotIn("Validating", self.builder._validation_pending_message())

    async def test_a_validation_is_abandoned_when_the_setup_or_the_stage_changes_or_a_solve_starts(self) -> None:
        """Rows of a setup that changed while the window was drawing must not be shown as its validation."""
        controller = self.builder._solve_controller
        controller._on_start = lambda: None

        def start_a_solve() -> None:
            controller.set_readiness(True)
            controller.start()

        changes = {
            "setup": lambda: self.builder._invalidate_readiness("The setup changed."),
            "stage": lambda: self.builder._on_stage_event(SimpleNamespace(type=int(omni.usd.StageEventType.CLOSING))),
            "solve": start_a_solve,
        }
        for name, change in changes.items():
            with self.subTest(change=name):
                self.builder._active_step = int(WorkflowStep.PARAMETERS)
                self.builder._validated_steps = {0}
                self.builder._validation_reports = {0: _passed(0)}
                ran: list[str] = []

                def stages(*_args: object, change=change, ran=ran, **_kwargs: object):  # noqa: ANN001, ANN202
                    yield "preflight"
                    ran.append("preflight")
                    change()
                    yield "data and identifiability"
                    ran.append("check")
                    return ReadinessReport()

                with (
                    patch.object(self.builder, "_can_run_validation", return_value=True),
                    patch.object(ui_builder, "readiness_stages", stages),
                    self._backend_rows_only(),
                ):
                    self.builder._on_validate_clicked()
                    await self.builder._validation_task

                self.assertEqual(ran, ["preflight"])
                self.assertNotIn(WorkflowStep.PARAMETERS, self.builder._validation_reports)
                self.assertNotIn(WorkflowStep.PARAMETERS, self.builder._validated_steps)
                self.assertIsNone(self.builder._validating_step)
                if not self.builder._solve_is_idle():
                    controller.mark_cancelled()

    async def test_a_failed_validation_is_reported_and_not_left_validated(self) -> None:
        self.builder._active_step = int(WorkflowStep.PARAMETERS)

        def failing_stages(*_args: object, **_kwargs: object):  # noqa: ANN202
            yield "preflight"
            raise RuntimeError("no physics scene")

        # A backend check that raises is a failed row of the report.
        with (
            patch.object(self.builder, "_can_run_validation", return_value=True),
            patch.object(ui_builder, "readiness_stages", failing_stages),
            patch.object(ui_builder.carb, "log_warn"),
            self._backend_rows_only(),
        ):
            self.builder._on_validate_clicked()
            await self.builder._validation_task
        self.assertEqual(
            [(row.passed, row.message) for row in self.builder._validation_reports[1]],
            [(False, "Check failed: no physics scene")],
        )

        # A validation that raises outside the backend check leaves a restored step without its validation.
        self.builder._validation_reports = {}
        self.builder._validated_steps = {0, 1}
        with (
            patch.object(self.builder, "_can_run_validation", return_value=True),
            patch.object(self.builder, "_validation_results_for_step", side_effect=RuntimeError("broken")),
            patch.object(ui_builder.carb, "log_warn") as warn,
        ):
            self.builder._validate_step_without_report()
            await self.builder._validation_task
        warn.assert_called_once()
        self.assertEqual(self.builder._validated_steps, {0})
        self.assertIsNone(self.builder._validating_step)

    async def test_only_edits_that_change_the_picture_capture_the_preview_again(self) -> None:
        self.builder._active_step = int(WorkflowStep.ROBOT)
        with patch.object(self.builder, "_schedule_viewport_refresh") as refresh:
            self.builder.adapter.set_source_env_path("/World/envs/source")
            self.builder.adapter.set_env_paths_root("/World/envs/clone")
            self.builder.adapter.set_parallel_rollouts(False)
            refresh.assert_not_called()

            self.builder.adapter.set_robot_prim_path("/World/Robot")
            self.assertEqual(refresh.call_count, 1)
            # Writing the same path again is not a change.
            self.builder.adapter.set_robot_prim_path("/World/Robot")
            self.assertEqual(refresh.call_count, 1)

            self.builder.adapter.set_clone_layout(co_located=False, spacing=3.0)
            self.builder.adapter.set_engine_label(ENGINE_OPTIONS[1])
            self.assertEqual(refresh.call_count, 3)

    async def test_a_new_capture_replaces_the_picture_without_rebuilding_the_window(self) -> None:
        self.builder._active_step = int(WorkflowStep.ROBOT)
        capture = SimpleNamespace(wait_for_result=AsyncMock(return_value=True))
        with (
            patch.object(ui_builder.omni.usd, "get_context"),
            patch.object(ui_builder, "get_active_viewport"),
            patch.object(ui_builder, "capture_viewport_to_file", return_value=capture),
            patch.object(self.builder, "_request_rebuild") as rebuild,
        ):
            # The first capture replaces the "Loading robot viewport..." placeholder.
            await self.builder._capture_robot_viewport()
            rebuild.assert_called_once()

            self.builder._robot_preview_image = SimpleNamespace(source_url="")
            await self.builder._capture_robot_viewport()
            rebuild.assert_called_once()
        self.assertEqual(self.builder._robot_preview_image.source_url, str(self.builder._robot_preview_path))
        self.builder._robot_preview_image = None

    async def test_controls_reset_to_the_defaults_and_not_to_the_restored_values(self) -> None:
        restored = SysIdRunSpec()
        restored.simulation.env_paths_root = "/World/custom/env"
        restored.solver.max_iterations = 77
        builder = ui_builder.UIBuilder(restored)
        try:
            self.assertEqual(builder.adapter.spec.solver.max_iterations, 77)
            self.assertEqual(builder._defaults.spec.solver.max_iterations, SysIdRunSpec().solver.max_iterations)
            self.assertEqual(builder._defaults.spec.simulation.env_paths_root, SysIdRunSpec().simulation.env_paths_root)
            # The window opens on Render Preview, so that is what Viewport Mode resets to.
            self.assertFalse(builder._defaults.spec.simulation.offline_stepping)
            self.assertEqual(builder._defaults.engine_label(), ENGINE_OPTIONS[0])
        finally:
            builder.cleanup()

    async def test_an_export_reports_where_it_wrote_and_when_it_replaced_a_file(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "run_spec.json"
            with patch.object(ui_builder, "default_run_spec_path", return_value=target):
                self.builder._export_current_run_spec()
                self.assertEqual(self.builder._footer_status, (f"Run specification written to {target}", False))
                self.assertTrue(target.is_file())

                self.builder._export_run_spec()
                self.assertEqual(
                    self.builder._footer_status,
                    (f"Run specification written to {target} (replaced the existing file)", False),
                )

    async def test_a_failed_export_is_reported_in_the_window(self) -> None:
        with (
            patch.object(ui_builder, "export_run_spec", side_effect=OSError("read-only folder")),
            patch.object(ui_builder.carb, "log_error"),
        ):
            self.builder._export_current_run_spec()
        self.assertEqual(self.builder._footer_status, ("Run specification export failed: read-only folder", True))

        # No solve has completed, so there is no report to write.
        with patch.object(ui_builder.carb, "log_error"):
            self.builder._export_report()
        message, is_error = self.builder._footer_status
        self.assertTrue(is_error)
        self.assertTrue(message.startswith("Run report export failed: "))

        # Leaving the step clears the outcome of the export.
        self._validate_all(WorkflowStep.ROBOT)
        self.builder._activate_step(WorkflowStep.PARAMETERS)
        self.assertEqual(self.builder._footer_status, ("", False))

    def _make_ready_to_check(self) -> None:
        self._validate_all(WorkflowStep.SOLVE)
        self.builder._trajectory = _trajectory()
        self.builder.adapter.spec.parameters.selected = [ParameterRunSpec(param_type="armature")]

    async def test_featherstone_blocks_the_solve_and_points_to_the_run_spec_export(self) -> None:
        self.builder.adapter.set_engine_label(ENGINE_OPTIONS[2])
        self._make_ready_to_check()
        with (
            patch.object(self.builder, "_robot_is_valid", return_value=True),
            patch.object(self.builder, "_schedule_readiness_check"),
            patch.object(
                self.builder,
                "_staged_backend_readiness",
                new=AsyncMock(return_value=ReadinessReport(summary="1 segment.")),
            ),
        ):
            await self.builder._check_readiness()

            state = self.builder._readiness.state
            self.assertFalse(state.is_ready)
            self.assertEqual([finding.kind for finding in state.findings], [FindingKind.BLOCKING_ERROR])
            self.assertIn("Export Run Spec from the Options menu", state.findings[0].detail)
            self.assertFalse(self.builder._solve_controller.can_start())
            # A start that reaches the builder anyway does not run.
            with self.assertRaises(ValueError):
                self.builder._start_solve()
            self.assertIsNone(self.builder._solve_task)

            # The engine the window can solve passes the same check.
            self.builder.adapter.set_engine_label(ENGINE_OPTIONS[1])
            await self.builder._check_readiness()
            self.assertTrue(state.is_ready)
            self.assertTrue(self.builder._solve_controller.can_start())

    async def test_the_readiness_check_names_each_stage_before_it_runs(self) -> None:
        self._make_ready_to_check()
        headlines: list[str] = []

        def stages(*_args: object, **_kwargs: object):  # noqa: ANN202
            for name in ("preflight", "data and identifiability"):
                yield name
                # The stage runs only after the window had frames to draw its name.
                headlines.append(self.builder._readiness.state.headline)
            return ReadinessReport(summary="1 segment.")

        with (
            patch.object(self.builder, "_robot_is_valid", return_value=True),
            patch.object(ui_builder, "readiness_stages", stages),
        ):
            self.builder._schedule_readiness_check()
            await self.builder._readiness_task

        self.assertEqual(
            headlines, ["Checking the setup: preflight...", "Checking the setup: data and identifiability..."]
        )
        self.assertIsNone(self.builder._readiness_task)
        self.assertTrue(self.builder._readiness.state.is_ready)
        self.assertTrue(self.builder._solve_controller.can_start())

    async def test_a_setup_changed_between_stages_is_checked_from_the_start(self) -> None:
        """Findings of a setup that changed while the window was drawing must not be shown as its check."""
        self._make_ready_to_check()
        runs: list[list[str]] = []

        def stages(*_args: object, **_kwargs: object):  # noqa: ANN202
            ran: list[str] = []
            runs.append(ran)
            yield "preflight"
            ran.append("preflight")
            if len(runs) == 1:
                # An edit arrives while the name of the next stage is drawn.
                self.builder._invalidate_readiness("The setup changed.")
            yield "data and identifiability"
            ran.append("check")
            return ReadinessReport(summary=f"check {len(runs)}.")

        with (
            patch.object(self.builder, "_robot_is_valid", return_value=True),
            patch.object(ui_builder, "readiness_stages", stages),
        ):
            self.builder._schedule_readiness_check()
            await self.builder._readiness_task

        self.assertEqual(runs, [["preflight"], ["preflight", "check"]])
        self.assertTrue(self.builder._readiness.state.is_ready)
        self.assertIn("check 2.", self.builder._readiness.state.headline)

    async def test_a_check_abandoned_away_from_solve_leaves_the_setup_unchecked(self) -> None:
        self._make_ready_to_check()

        def stages(*_args: object, **_kwargs: object):  # noqa: ANN202
            yield "preflight"
            # The user went back and edited the setup while the check was drawing.
            self.builder._active_step = int(WorkflowStep.PARAMETERS)
            self.builder._invalidate_readiness("The setup changed.")
            yield "data and identifiability"
            return ReadinessReport()

        with (
            patch.object(self.builder, "_robot_is_valid", return_value=True),
            patch.object(ui_builder, "readiness_stages", stages),
        ):
            self.builder._schedule_readiness_check()
            await self.builder._readiness_task

        state = self.builder._readiness.state
        self.assertFalse(state.checked)
        self.assertEqual(state.headline, "The setup changed.")
        self.assertFalse(self.builder._solve_controller.can_start())

    async def test_a_solve_started_between_stages_ends_the_readiness_check(self) -> None:
        self._make_ready_to_check()
        controller = self.builder._solve_controller
        controller._on_start = lambda: None
        controller.set_readiness(True)
        ran: list[str] = []

        def stages(*_args: object, **_kwargs: object):  # noqa: ANN202
            yield "preflight"
            controller.start()
            yield "data and identifiability"
            ran.append("check")
            return ReadinessReport()

        with (
            patch.object(self.builder, "_robot_is_valid", return_value=True),
            patch.object(ui_builder, "readiness_stages", stages),
        ):
            self.builder._schedule_readiness_check()
            await self.builder._readiness_task

        self.assertEqual(ran, [])
        self.assertEqual(controller.snapshot.status, SolveStatus.RUNNING)
        self.assertFalse(self.builder._readiness.state.checked)
        controller.mark_cancelled()

    async def test_a_featherstone_setup_is_still_exported(self) -> None:
        self.builder.adapter.set_engine_label(ENGINE_OPTIONS[2])
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "run_spec.json"
            with patch.object(ui_builder, "default_run_spec_path", return_value=target):
                self.builder._export_current_run_spec()
            exported = SysIdRunSpec.from_json(target.read_text(encoding="utf-8"))
        self.assertEqual(exported.simulation.newton.solver, self.builder.adapter.spec.simulation.newton.solver)
        self.assertEqual(exported.simulation.engine, self.builder.adapter.spec.simulation.engine)

    async def test_the_solve_state_draws_before_the_runner_starts(self) -> None:
        self._validate_all(WorkflowStep.SOLVE)
        controller = self.builder._solve_controller
        controller._on_start = lambda: None
        controller.set_readiness(True)
        controller.start()
        frames_at_start: list[int] = []
        frame = {"count": 0}

        async def count_frames() -> None:
            app = omni.kit.app.get_app()
            while True:
                await app.next_update_async()
                frame["count"] += 1

        async def run(*_args: object, **_kwargs: object) -> None:
            frames_at_start.append(frame["count"])
            raise RuntimeError("stop here")

        counter = asyncio.ensure_future(count_frames())
        try:
            with (
                patch.object(self.builder._solve_runner, "run", new=run),
                patch.object(ui_builder.carb, "log_error"),
            ):
                await self.builder._run_solve()
        finally:
            counter.cancel()
        self.assertGreaterEqual(frames_at_start[0], ui_builder._SOLVE_START_FRAMES - 1)

    async def test_a_cancel_before_the_runner_starts_ends_the_solve(self) -> None:
        self._validate_all(WorkflowStep.SOLVE)
        controller = self.builder._solve_controller
        controller._on_start = lambda: None
        controller.set_readiness(True)
        controller.start()
        controller.request_cancel()

        with patch.object(self.builder._solve_runner, "run", new=AsyncMock()) as run:
            await self.builder._run_solve()

        run.assert_not_called()
        self.assertEqual(controller.snapshot.status, SolveStatus.CANCELLED)
        self.assertEqual(self.builder._results_page.state.outcome, ResultsOutcome.CANCELLED)

    async def test_solving_again_locks_the_results_until_the_new_solve_ends(self) -> None:
        self._finish_a_solve()
        self.builder._trajectory = _trajectory()
        self.builder._next_button = SimpleNamespace(enabled=True)
        with (
            patch.object(self.builder, "_run_solve", new=AsyncMock()),
            patch.object(self.builder, "_request_rebuild") as rebuild,
            patch.object(ui_builder.omni.timeline, "get_timeline_interface"),
        ):
            self.builder._start_solve()
            await self.builder._solve_task
            # The tabs are rebuilt so the Results tab is drawn locked.
            rebuild.assert_called_once()
        self.assertFalse(self.builder._next_button.enabled)
        self.builder._next_button = None

    async def test_a_workflow_preset_requires_validating_every_setup_step_again(self) -> None:
        self._finish_a_solve()
        with (
            patch.object(ui_builder, "load_builtin_parameter_preset", return_value=object()),
            patch.object(ui_builder, "recipe_parameter_type_values", return_value=set()),
            patch.object(self.builder.adapter, "apply_preset", return_value=[]) as apply,
            patch.object(self.builder._parameters_page, "select_parameter_types") as select,
        ):
            self.builder._apply_workflow_preset("Recipe")

        apply.assert_called_once()
        select.assert_called_once_with(set())
        self.assertEqual(self.builder._workflow_preset, "Recipe")
        self.assertEqual(self.builder._validated_steps, set())
        self.assertEqual(self.builder._validation_reports, {})
        for step in (WorkflowStep.PARAMETERS, WorkflowStep.MOTION_DATA, WorkflowStep.SOLVE):
            self.assertFalse(self.builder._step_is_unlocked(step))
        self.assertEqual(self.builder._active_step, WorkflowStep.ROBOT)

    async def test_a_preset_that_does_not_load_leaves_the_setup_validated(self) -> None:
        self._finish_a_solve()
        with (
            patch.object(ui_builder, "load_builtin_parameter_preset", side_effect=ValueError("unreadable")),
            patch.object(ui_builder.carb, "log_warn") as warn,
        ):
            self.builder._apply_workflow_preset("Recipe")

        warn.assert_called_once()
        self.assertIsNone(self.builder._workflow_preset)
        self.assertEqual(self.builder._validated_steps, {0, 1, 2})
        self.assertEqual(self.builder._active_step, WorkflowStep.SOLVE)

        # Choosing "None" keeps the current settings.
        self.builder._apply_workflow_preset(None)
        self.assertEqual(self.builder._validated_steps, {0, 1, 2})

    async def test_restore_without_parameter_edits_stops_at_parameters(self) -> None:
        self.builder.restore_progress(WorkflowStep.SOLVE)
        self.assertEqual(self.builder._active_step, WorkflowStep.PARAMETERS)
        self.assertEqual(self.builder._validated_steps, {0})

        self.builder.restore_progress(WorkflowStep.SOLVE, self.builder.parameter_edits())
        self.assertEqual(self.builder._active_step, WorkflowStep.SOLVE)
        self.assertEqual(self.builder._validated_steps, {0, 1, 2})

    async def test_a_stage_change_requires_validating_again(self) -> None:
        self._validate_all(WorkflowStep.MOTION_DATA)
        self.builder._on_stage_event(SimpleNamespace(type=int(omni.usd.StageEventType.OPENED)))
        self.assertEqual(self.builder._validated_steps, set())
        self.assertEqual(self.builder._active_step, WorkflowStep.ROBOT)

    async def test_a_stage_change_during_a_solve_stops_it_and_resets_afterwards(self) -> None:
        self._validate_all(WorkflowStep.SOLVE)
        controller = self.builder._solve_controller
        controller._on_start = lambda: None
        controller._on_cancel = Mock()
        controller.set_readiness(True)
        controller.start()

        self.builder._on_stage_event(SimpleNamespace(type=int(omni.usd.StageEventType.CLOSING)))

        controller._on_cancel.assert_called_once()
        self.assertEqual(controller.snapshot.status, SolveStatus.CANCELLING)
        # The running solve still owns the workflow; it is reset when the solve has ended.
        self.assertEqual(self.builder._validated_steps, {0, 1, 2})

        # Kit fails the test run on an error log, and the failed solve reports itself there.
        with (
            patch.object(self.builder._solve_runner, "run", new=AsyncMock(side_effect=RuntimeError("stage closed"))),
            patch.object(ui_builder.carb, "log_error"),
        ):
            await self.builder._run_solve()

        self.assertEqual(self.builder._validated_steps, set())
        self.assertEqual(self.builder._active_step, WorkflowStep.ROBOT)
        self.assertFalse(self.builder._step_is_unlocked(WorkflowStep.RESULTS))

    async def test_changing_a_solve_setting_keeps_the_last_results_open(self) -> None:
        self._validate_all(WorkflowStep.SOLVE)
        self.builder._results_available = True
        self.builder._solve_controller.complete()
        self.builder._readiness.state.set_report(ReadinessReport())

        with patch.object(self.builder, "_schedule_readiness_check"):
            self.builder._updating_solve_settings = True
            self.builder.adapter.set_offline_stepping(True)
            self.builder._updating_solve_settings = False

        # The changed setup has to pass the check again, and the finished solve's results stay.
        self.assertEqual(self.builder._solve_controller.snapshot.status, SolveStatus.NOT_READY)
        self.assertTrue(self.builder._step_is_unlocked(WorkflowStep.RESULTS))

        self.builder._solve_controller._on_start = self.builder._start_solve
        self.builder._trajectory = _trajectory()
        with (
            patch.object(self.builder, "_run_solve", new=AsyncMock()),
            patch.object(ui_builder.omni.timeline, "get_timeline_interface"),
        ):
            self.builder._start_solve()
            await self.builder._solve_task
        self.assertFalse(self.builder._step_is_unlocked(WorkflowStep.RESULTS))

    async def test_the_viewport_pauses_for_a_solve_that_does_not_render_a_preview(self) -> None:
        simulation = self.builder.adapter.spec.simulation
        viewport = SimpleNamespace(updates_enabled=True)
        with patch.object(ui_builder, "get_active_viewport", return_value=viewport):
            simulation.engine = "newton"
            self.builder._pause_viewport_rendering()
            self.assertFalse(viewport.updates_enabled)
            self.builder._restore_viewport_rendering()
            self.assertTrue(viewport.updates_enabled)

            # Render Preview on the in-app engine shows the rollouts in the viewport.
            simulation.engine = "isaac_sim"
            simulation.offline_stepping = False
            self.builder._pause_viewport_rendering()
            self.assertTrue(viewport.updates_enabled)

    async def test_a_setup_changed_during_a_solve_is_checked_again_when_the_solve_ends(self) -> None:
        self._validate_all(WorkflowStep.SOLVE)
        controller = self.builder._solve_controller
        controller._on_start = lambda: None
        controller.set_readiness(True)
        self.builder._readiness.state.set_report(ReadinessReport())
        controller.start()

        # Validation reads the stage the solve is stepping.
        self.assertFalse(self.builder._can_start_validation(WorkflowStep.ROBOT))

        self.builder._updating_solve_settings = True
        self.builder.adapter.set_offline_stepping(True)
        self.builder._updating_solve_settings = False
        # The running solve keeps the readiness it started with.
        self.assertTrue(self.builder._readiness.state.checked)

        with (
            patch.object(self.builder._solve_runner, "run", new=AsyncMock(side_effect=RuntimeError("failed"))),
            patch.object(ui_builder.carb, "log_error"),
        ):
            await self.builder._run_solve()

        self.assertFalse(self.builder._readiness.state.checked)
        self.assertEqual(self.builder._readiness.state.headline, "The setup changed.")
        # The outcome of the solve that just ended stays on screen.
        self.assertEqual(self.builder._solve_controller.snapshot.status, SolveStatus.FAILED)

    async def test_a_load_requested_during_a_solve_happens_when_the_solve_ends(self) -> None:
        self._validate_all(WorkflowStep.MOTION_DATA)
        controller = self.builder._solve_controller
        controller._on_start = lambda: None
        controller.set_readiness(True)
        controller.start()

        # The solve is rolling out the loaded recording, so the load waits for it.
        self.builder._on_load_motion_data()
        self.assertIsNone(self.builder._motion_load_task)

        with (
            patch.object(self.builder._solve_runner, "run", new=AsyncMock(side_effect=RuntimeError("failed"))),
            patch.object(self.builder, "_load_motion_data", new=AsyncMock()) as load,
            patch.object(ui_builder.carb, "log_error"),
        ):
            await self.builder._run_solve()
            await self.builder._motion_load_task
        load.assert_called_once()

    async def test_an_incomplete_robot_path_is_judged_when_the_edit_ends(self) -> None:
        self.builder._robot_path = SimpleNamespace(editing=True)
        with (
            patch.object(self.builder, "_is_valid_robot_prim_path", return_value=False),
            patch.object(self.builder, "_request_rebuild") as rebuild,
            patch.object(ui_builder.carb, "log_warn") as warn,
        ):
            self.builder._set_robot_prim_path("/World/envs/env_0/pa")
            rebuild.assert_not_called()
            warn.assert_not_called()

            # The field reports its text again when the edit ends, and an invalid path is put back.
            self.builder._robot_path.editing = False
            self.builder._set_robot_prim_path("/World/envs/env_0/pa")
            rebuild.assert_called_once()
            warn.assert_called_once()
        self.builder._robot_path = None

    async def test_a_reload_keeps_edited_segments_and_another_source_starts_from_its_phases(self) -> None:
        telemetry = self.builder.adapter.spec.telemetry
        phases = [TelemetryChunkRunSpec(name="Phase", role="train", start=0.0, end=4.0)]
        edited = [
            TelemetryChunkRunSpec(name="Edited train", role="train", start=0.0, end=2.0),
            TelemetryChunkRunSpec(name="Edited holdout", role="validation", start=2.5, end=4.0),
        ]

        async def load() -> list[str]:
            with (
                patch.object(ui_builder, "load_trajectory", return_value=_trajectory()),
                patch.object(ui_builder, "phase_chunks_from_metadata", return_value=list(phases)),
            ):
                await self.builder._load_motion_data()
            return [segment.name for segment in self.builder._motion_data_state.segments]

        self.assertEqual(await load(), ["Phase"])

        # The Motion Data page writes segment edits to the run specification.
        telemetry.chunks = list(edited)
        self.assertEqual(await load(), ["Edited train", "Edited holdout"])

        telemetry.source_path = "/data/other.csv"
        self.builder._motion_data_state.source_path = telemetry.source_path
        self.assertEqual(await load(), ["Phase"])

    async def test_hiding_the_window_ends_the_recording_preview(self) -> None:
        self.builder._motion_preview_active = True
        with patch.object(ui_builder, "clear_gt_preview") as clear:
            self.builder.on_window_hidden()
        clear.assert_called_once()
        self.assertFalse(self.builder._motion_preview_active)

    async def test_a_failed_load_is_not_left_validated(self) -> None:
        self._validate_all(WorkflowStep.SOLVE)
        with patch.object(ui_builder, "load_trajectory", side_effect=ValueError("unreadable")):
            await self.builder._load_motion_data()
        self.assertNotIn(WorkflowStep.MOTION_DATA, self.builder._validated_steps)
        self.assertEqual(self.builder._motion_data_state.validation_error, "unreadable")
        self.assertFalse(self.builder._motion_data_state.loaded)

    async def test_loading_from_motion_data_requires_validating_it_again(self) -> None:
        self._validate_all(WorkflowStep.MOTION_DATA)
        with patch.object(self.builder, "_load_motion_data", new=AsyncMock()):
            self.builder._on_load_motion_data()
            await self.builder._motion_load_task
        self.assertEqual(self.builder._validated_steps, {0, 1})

    async def test_a_load_pressed_after_the_source_changed_is_not_dropped(self) -> None:
        telemetry = self.builder.adapter.spec.telemetry

        def load(_config: object) -> TrajectoryDataset:
            # While this load runs, the user picks another file and presses Load.
            telemetry.source_path = "/data/other.csv"
            self.builder._motion_reload_requested = True
            return _trajectory()

        with (
            patch.object(ui_builder, "load_trajectory", side_effect=load),
            patch.object(self.builder, "_on_load_motion_data") as reload,
        ):
            await self.builder._load_motion_data()
        reload.assert_called_once()
        # The finished load belongs to the previous file and is not shown.
        self.assertIsNone(self.builder._trajectory)

    async def test_an_offset_moved_during_a_load_loads_again(self) -> None:
        telemetry = self.builder.adapter.spec.telemetry

        def load(_config: object) -> TrajectoryDataset:
            # The page writes an offset edit to its state and to the run specification.
            self.builder._motion_data_state.command_alignment_seconds = 0.04
            telemetry.command_alignment_seconds = 0.04
            return _trajectory()

        with (
            patch.object(ui_builder, "load_trajectory", side_effect=load),
            patch.object(self.builder, "_on_load_motion_data") as reload,
        ):
            await self.builder._load_motion_data()
        reload.assert_called_once()

        with (
            patch.object(ui_builder, "load_trajectory", return_value=_trajectory()),
            patch.object(self.builder, "_on_load_motion_data") as reload,
        ):
            await self.builder._load_motion_data()
        reload.assert_not_called()
        self.assertTrue(self.builder._motion_data_state.loaded)

    async def test_motion_data_validates_without_playing_the_timeline(self) -> None:
        """Playing the Segment Timeline is suggested, not required."""
        state = self.builder._motion_data_state
        state.loaded = True
        state.loaded_start_time, state.loaded_end_time = 0.0, 4.0
        self.builder._active_step = int(WorkflowStep.MOTION_DATA)

        self.assertFalse(state.segment_timeline_played)
        self.assertTrue(self.builder._can_start_validation(WorkflowStep.MOTION_DATA))
        self.assertIn("preview the motion", self.builder._validation_pending_message())

        state.segment_timeline_played = True
        self.assertEqual(
            self.builder._validation_pending_message(), "Ready to validate. Select Validate to run the checks."
        )

    async def test_motion_data_resets_to_the_source_a_new_session_starts_from(self) -> None:
        fresh = ui_builder.UIBuilder._fresh_run_spec().telemetry
        defaults = self.builder._motion_data_page._defaults

        self.assertEqual(
            (
                ui_builder._TELEMETRY_SOURCE_KEYS[defaults.source_type],
                defaults.source_path,
                defaults.mapping_path,
                defaults.manifest_path,
            ),
            (fresh.source_type, fresh.source_path, fresh.mapping_path, fresh.chunk_manifest_path),
        )
        # A new session opens on those values, so none of its Source controls is shown as changed.
        new_session = ui_builder.UIBuilder()
        self.addCleanup(new_session.cleanup)
        state = new_session._motion_data_state
        self.assertEqual(
            (state.source_type, state.source_path, state.mapping_path, state.manifest_path),
            (defaults.source_type, defaults.source_path, defaults.mapping_path, defaults.manifest_path),
        )
