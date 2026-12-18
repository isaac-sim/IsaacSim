# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for connecting the workflow's Solve and Results steps to the backend."""

from __future__ import annotations

import asyncio
import json
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import numpy as np
import omni.kit.app
import omni.kit.test
import torch
from isaacsim.robot_setup.sysid.contracts.actuator_compatibility import (
    SIMULATION_ENGINE_ISAAC_SIM,
    SIMULATION_ENGINE_NEWTON,
)
from isaacsim.robot_setup.sysid.contracts.trajectory import TrajectoryDataset
from isaacsim.robot_setup.sysid.host import controller as run_controller
from isaacsim.robot_setup.sysid.host.check_report import SysIdCheckDecision
from isaacsim.robot_setup.sysid.host.preflight import SysIdRunPreflight
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec
from isaacsim.robot_setup.sysid.ui import solve_runner
from isaacsim.robot_setup.sysid.ui.results_page import ResultsOutcome
from isaacsim.robot_setup.sysid.ui.solve_readiness import FindingKind, WorkflowStep


def _entry(name: str) -> SimpleNamespace:
    return SimpleNamespace(display_name=lambda _num_joints: name, param_type="stiffness")


def _prepared(initial: list[float], names: list[str]) -> SimpleNamespace:
    config = SimpleNamespace(
        param_entries=[_entry(name) for name in names],
        theta_initial=torch.tensor(initial),
        theta_authored_initial=None,
        trajectory=SimpleNamespace(num_joints=len(names)),
    )
    return SimpleNamespace(config=config, optimizer=Mock(), telemetry_quality=None)


def _chunk_controller(train_chunks: list, validation_chunks: list) -> Mock:
    """Stand in for the controller class, returning the given rollout chunks."""
    controller = Mock()
    controller.return_value.build_rollout_chunks.return_value = (train_chunks, validation_chunks, [])
    return controller


def _preparing_controller(prepared: object, preflight: SysIdRunPreflight | None = None) -> Mock:
    """Stand in for the controller class of a solve whose gates pass unless ``preflight`` has an error."""
    controller = _chunk_controller(["train"], ["validation"])
    controller.return_value.preflight.return_value = preflight or SysIdRunPreflight()
    controller.return_value.prepare.return_value = prepared
    return controller


def _check_report() -> Mock:
    report = Mock()
    report.summary_lines.return_value = []
    return report


async def _run(runner: object, on_progress: object = lambda *_: None, on_iteration: object = lambda *_: None) -> object:
    """Run a solve of the default run specification on stand-in inputs."""
    return await runner.run(
        SysIdRunSpec(),
        stage="stage",
        trajectory="trajectory",
        timeline_playing=False,
        on_progress=on_progress,
        on_iteration=on_iteration,
    )


def _readiness(spec: SysIdRunSpec, **inputs: object) -> object:
    """Run every stage of the readiness check and return its report."""
    stages = solve_runner.readiness_stages(spec, **inputs)
    while True:
        try:
            next(stages)
        except StopIteration as finished:
            return finished.value


def _recording(duration: float = 12.0, dt: float = 0.05) -> TrajectoryDataset:
    times = np.arange(0.0, duration + 1e-9, dt)
    columns = np.sin(times)[:, np.newaxis]
    return TrajectoryDataset(times=times, positions=columns, velocities=columns.copy(), commands=columns.copy())


def _result(theta: list[float], **overrides: object) -> SimpleNamespace:
    values = {
        "selected_status": SimpleNamespace(theta=theta, cost=0.25, iteration=3),
        "tuned_validation_metrics": [],
        "validation_artifact_source": "configured_chunks",
        "parameter_confidence": {},
        "parameters_written": True,
    }
    values.update(overrides)
    return SimpleNamespace(**values)


class SolveRunnerTests(omni.kit.test.AsyncTestCase):
    async def test_preflight_errors_block_and_skip_the_check(self) -> None:
        preflight = SysIdRunPreflight()
        preflight.add_error("robot", "Robot prim is missing.")
        preflight.add_warning("timeline", "Timeline is paused.")
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=preflight),
            patch.object(solve_runner, "build_sysid_check_report") as check,
        ):
            report = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        check.assert_not_called()
        self.assertEqual(report.summary, "")
        self.assertEqual(
            [(finding.kind, finding.detail) for finding in report.findings],
            [
                (FindingKind.BLOCKING_ERROR, "Robot prim is missing."),
                (FindingKind.ACTIONABLE_WARNING, "Timeline is paused."),
            ],
        )

    async def test_findings_name_the_step_that_owns_them(self) -> None:
        preflight = SysIdRunPreflight()
        for section in ("robot", "simulation", "parameters", "telemetry", "residuals", "solver", "timeline"):
            preflight.section = section
            preflight.add_error(section, f"{section} problem")
        with patch.object(solve_runner, "preflight_sysid_run_spec", return_value=preflight):
            report = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        self.assertEqual(
            [(finding.detail.split()[0], finding.step) for finding in report.findings],
            [
                ("robot", WorkflowStep.ROBOT),
                ("simulation", WorkflowStep.ROBOT),
                ("parameters", WorkflowStep.PARAMETERS),
                ("telemetry", WorkflowStep.MOTION_DATA),
                ("residuals", WorkflowStep.MOTION_DATA),
                ("solver", WorkflowStep.SOLVE),
                ("timeline", WorkflowStep.SOLVE),
            ],
        )

    async def test_a_setup_step_is_not_blocked_by_later_steps(self) -> None:
        """Validating Parameters must not fail because no motion data or solver setting is in place yet."""
        preflight = SysIdRunPreflight()
        for section in ("telemetry", "solver", "parameters"):
            preflight.section = section
            preflight.add_warning(section, f"{section} note")
        preflight.section = "telemetry"
        preflight.add_error("telemetry", "No recording.")
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=preflight),
            patch.object(solve_runner, "build_sysid_check_report") as check,
        ):
            report = _readiness(
                SysIdRunSpec(),
                stage=object(),
                trajectory=None,
                timeline_playing=True,
                through_step=WorkflowStep.PARAMETERS,
            )
        check.assert_not_called()
        self.assertEqual([finding.detail for finding in report.findings], ["parameters note"])

    async def test_motion_data_runs_the_check_despite_solve_owned_blockers(self) -> None:
        """A paused timeline is Solve's concern; it must not hide what the data can identify."""
        preflight = SysIdRunPreflight()
        preflight.section = "timeline"
        preflight.add_error("timeline_not_playing", "Press Play.")
        report = Mock(presolve=None, telemetry_quality={})
        report.decision.return_value = SysIdCheckDecision(False, ("Not identifiable from this data: damping",))
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=preflight),
            patch.object(solve_runner, "SysIdRunController", _chunk_controller([object()], [object()])),
            patch.object(solve_runner, "build_sysid_check_report", return_value=report),
        ):
            motion = _readiness(
                SysIdRunSpec(),
                stage=object(),
                trajectory=object(),
                timeline_playing=True,
                through_step=WorkflowStep.MOTION_DATA,
            )
            solve = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        self.assertEqual(
            [(finding.step, finding.detail) for finding in motion.findings],
            [(WorkflowStep.MOTION_DATA, "Not identifiable from this data: damping")],
        )
        self.assertEqual([finding.detail for finding in solve.findings], ["Press Play."])

    async def test_identical_findings_are_reported_once(self) -> None:
        preflight = SysIdRunPreflight()
        preflight.section = "parameters"
        for _ in range(3):
            preflight.add_error("joint_integral_gain_controller", "joint_integral_gain requires a PID controller.")
        with patch.object(solve_runner, "preflight_sysid_run_spec", return_value=preflight):
            report = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        self.assertEqual(len(report.findings), 1)

    async def test_check_blockers_block_the_solve(self) -> None:
        report = Mock(presolve=None, telemetry_quality={})
        report.decision.return_value = SysIdCheckDecision(False, ("Joint 1 stiffness is not identifiable.",), ("x",))
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=SysIdRunPreflight()),
            patch.object(solve_runner, "SysIdRunController", _chunk_controller([object()], [])),
            patch.object(solve_runner, "build_sysid_check_report", return_value=report),
        ):
            report = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        kinds = [finding.kind for finding in report.findings]
        self.assertEqual(kinds, [FindingKind.BLOCKING_ERROR, FindingKind.ACTIONABLE_WARNING])
        self.assertEqual(report.summary, "")

    async def test_executable_check_reports_what_will_be_solved(self) -> None:
        report = Mock(presolve=None, telemetry_quality={})
        report.decision.return_value = SysIdCheckDecision(True)
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=SysIdRunPreflight()),
            patch.object(solve_runner, "SysIdRunController", _chunk_controller([object(), object()], [object()])),
            patch.object(solve_runner, "build_sysid_check_report", return_value=report),
        ):
            report = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        self.assertEqual(report.findings, ())
        self.assertEqual(report.summary, "2 training and 1 validation segment(s).")

    async def test_readiness_checks_the_chunks_the_solve_prepares(self) -> None:
        """Readiness and the solve must read the same segmented, resampled data."""
        spec = SysIdRunSpec()
        spec.telemetry.auto_split = True
        spec.telemetry.time_window.start = 1.0
        spec.telemetry.time_window.end = 11.0
        trajectory = _recording()
        report = Mock(presolve=None, telemetry_quality={})
        report.decision.return_value = SysIdCheckDecision(True)
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=SysIdRunPreflight()),
            patch.object(run_controller, "_physics_dt", return_value=0.01),
            patch.object(solve_runner, "build_sysid_check_report", return_value=report) as check,
        ):
            readiness = _readiness(spec, stage=None, trajectory=trajectory, timeline_playing=True)
            prepared_train, prepared_validation, _ = run_controller.SysIdRunController(spec).build_rollout_chunks(
                None, trajectory
            )
        checked_train = check.call_args.kwargs["train_chunks"]
        checked_validation = check.call_args.kwargs["validation_chunks"]
        # The automatic split of the time window yields a holdout; the raw recording has none.
        self.assertEqual((len(checked_train), len(checked_validation)), (1, 1))
        self.assertEqual(readiness.summary, "1 training and 1 validation segment(s).")
        for checked, prepared in zip(
            (*checked_train, *checked_validation), (*prepared_train, *prepared_validation), strict=True
        ):
            self.assertEqual(checked.spec, prepared.spec)
            np.testing.assert_array_equal(checked.trajectory.times, prepared.trajectory.times)
            np.testing.assert_array_equal(checked.trajectory.positions, prepared.trajectory.positions)
            # Resampled from the 20 Hz recording to the physics step, and inside the time window.
            self.assertAlmostEqual(float(np.median(np.diff(checked.trajectory.times))), 0.01)
            self.assertGreaterEqual(float(checked.spec.start), 1.0 - 1e-9)
            self.assertLessEqual(float(checked.spec.end), 11.0 + 1e-9)

    async def test_unusable_chunks_block_readiness_without_running_the_check(self) -> None:
        controller = Mock()
        controller.return_value.build_rollout_chunks.side_effect = ValueError("Timestamps are not uniform.")
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=SysIdRunPreflight()),
            patch.object(solve_runner, "SysIdRunController", controller),
            patch.object(solve_runner, "build_sysid_check_report") as check,
        ):
            report = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        check.assert_not_called()
        self.assertEqual(
            [(finding.kind, finding.step, finding.detail) for finding in report.findings],
            [(FindingKind.BLOCKING_ERROR, WorkflowStep.MOTION_DATA, "Timestamps are not uniform.")],
        )
        self.assertEqual(report.summary, "")

    async def test_only_timeline_rollouts_need_a_playing_timeline(self) -> None:
        spec = SysIdRunSpec()
        spec.simulation.engine = SIMULATION_ENGINE_ISAAC_SIM
        spec.simulation.offline_stepping = False
        self.assertTrue(solve_runner.requires_playing_timeline(spec))
        spec.simulation.offline_stepping = True
        self.assertFalse(solve_runner.requires_playing_timeline(spec))
        spec.simulation.engine = SIMULATION_ENGINE_NEWTON
        self.assertFalse(solve_runner.requires_playing_timeline(spec))

    async def test_run_prepares_then_solves_with_writeback_and_keeps_the_run(self) -> None:
        prepared = _prepared([1.0], ["joint stiffness"])
        result = _result([2.0])
        controller = _preparing_controller(prepared)
        check_report = _check_report()
        progress: list[tuple[float, str]] = []
        iterations: list[tuple[int, float]] = []
        with (
            patch.object(solve_runner, "ensure_required_runtime_extensions_async", AsyncMock(return_value=[])),
            patch.object(solve_runner, "SysIdRunController", controller),
            patch.object(solve_runner, "build_sysid_check_report", return_value=check_report) as check,
            patch.object(solve_runner, "run_sysid", AsyncMock(return_value=result)) as run,
        ):
            runner = solve_runner.SolveRunner()
            returned = await _run(
                runner,
                lambda fraction, message: progress.append((fraction, message)),
                lambda iteration, cost: iterations.append((iteration, cost)),
            )
            run.call_args.kwargs["on_iteration"](SimpleNamespace(iteration=3, cost=0.5, theta=[2.0]))
        self.assertIs(returned, result)
        # The Check reads the chunks the controller builds, and the controller is handed the gates
        # that already ran. It segments and resamples for the solve; the runner supplies no chunks.
        self.assertEqual(check.call_args.kwargs["train_chunks"], ["train"])
        self.assertEqual(check.call_args.kwargs["validation_chunks"], ["validation"])
        controller.return_value.prepare.assert_called_once_with(
            "stage",
            trajectory="trajectory",
            timeline_playing=False,
            preflight=controller.return_value.preflight.return_value,
            check_report=check_report,
        )
        self.assertIs(run.call_args.kwargs["prepared_run"], prepared)
        self.assertTrue(run.call_args.kwargs["instance_local_writeback"])
        self.assertIs(runner.last_prepared, prepared)
        self.assertIs(runner.last_result, result)
        self.assertEqual(
            progress,
            [
                (0.0, "Enabling runtime support."),
                (0.0, "Preparing the solve: preflight..."),
                (0.0, "Preparing the solve: motion data segments..."),
                (0.0, "Preparing the solve: data and identifiability..."),
                (0.0, "Preparing the solve: simulation setup..."),
            ],
        )
        self.assertEqual(iterations, [(3, 0.5)])

    async def test_each_stage_of_preparation_is_drawn_before_it_runs(self) -> None:
        """A stage blocks the UI thread, so the window gets frames to draw its name before it starts."""
        frame = {"count": 0}
        events: list[tuple[str, int]] = []

        async def count_frames() -> None:
            app = omni.kit.app.get_app()
            while True:
                await app.next_update_async()
                frame["count"] += 1

        def record(name: str) -> Mock:
            return Mock(side_effect=lambda *_args, **_kwargs: events.append((name, frame["count"])))

        controller = _preparing_controller(_prepared([1.0], ["joint stiffness"]))
        gates = controller.return_value
        gates.preflight.side_effect = lambda **_kwargs: events.append(("preflight", frame["count"])) or Mock()
        gates.build_rollout_chunks.side_effect = lambda *_args: events.append(("segments", frame["count"])) or (
            ["train"],
            [],
            [],
        )
        gates.prepare.side_effect = lambda *_args, **_kwargs: events.append(("prepare", frame["count"])) or _prepared(
            [1.0], ["joint stiffness"]
        )
        shown: list[tuple[str, int]] = []
        counter = asyncio.ensure_future(count_frames())
        try:
            with (
                patch.object(solve_runner, "ensure_required_runtime_extensions_async", AsyncMock(return_value=[])),
                patch.object(solve_runner, "SysIdRunController", controller),
                patch.object(solve_runner, "build_sysid_check_report", record("check")),
                patch.object(solve_runner, "_log_check_summary"),
                patch.object(solve_runner, "run_sysid", AsyncMock(return_value=_result([2.0]))),
            ):
                await _run(
                    solve_runner.SolveRunner(), lambda _fraction, message: shown.append((message, frame["count"]))
                )
        finally:
            counter.cancel()
        # The gates run in the controller's order, one stage each.
        self.assertEqual([name for name, _frame in events], ["preflight", "segments", "check", "prepare"])
        for (_message, shown_at), (_name, ran_at) in zip(shown[1:], events, strict=True):
            self.assertGreaterEqual(ran_at - shown_at, solve_runner.STAGE_DRAW_FRAMES - 1)

    async def test_a_cancel_between_stages_of_preparation_stops_before_the_next_stage(self) -> None:
        """A Cancel pressed while a stage name is drawn ends the solve with nothing prepared or written."""
        controller = _preparing_controller(_prepared([1.0], ["joint stiffness"]))
        runner = solve_runner.SolveRunner()

        def cancel_when_the_check_is_named(_fraction: float, message: str) -> None:
            if solve_runner.STAGE_CHECK in message:
                runner.cancel()

        with (
            patch.object(solve_runner, "ensure_required_runtime_extensions_async", AsyncMock(return_value=[])),
            patch.object(solve_runner, "SysIdRunController", controller),
            patch.object(solve_runner, "build_sysid_check_report") as check,
            patch.object(solve_runner, "run_sysid", AsyncMock(return_value=_result([1.0]))) as run,
        ):
            with self.assertRaises(asyncio.CancelledError):
                await _run(runner, cancel_when_the_check_is_named)
        controller.return_value.build_rollout_chunks.assert_called_once()
        check.assert_not_called()
        controller.return_value.prepare.assert_not_called()
        run.assert_not_called()
        self.assertIsNone(runner.last_prepared)
        self.assertIsNone(runner.last_result)

    async def test_a_preflight_error_stops_preparation_at_its_stage(self) -> None:
        preflight = SysIdRunPreflight()
        preflight.add_error("robot", "Robot prim is missing.")
        controller = _preparing_controller(_prepared([1.0], ["joint stiffness"]), preflight)
        progress: list[str] = []
        with (
            patch.object(solve_runner, "ensure_required_runtime_extensions_async", AsyncMock(return_value=[])),
            patch.object(solve_runner, "SysIdRunController", controller),
            patch.object(solve_runner, "build_sysid_check_report") as check,
            patch.object(solve_runner, "run_sysid", AsyncMock()) as run,
        ):
            with self.assertRaisesRegex(ValueError, "Robot prim is missing"):
                await _run(solve_runner.SolveRunner(), lambda _fraction, message: progress.append(message))
        self.assertEqual(progress[-1], "Preparing the solve: preflight...")
        controller.return_value.build_rollout_chunks.assert_not_called()
        check.assert_not_called()
        controller.return_value.prepare.assert_not_called()
        run.assert_not_called()

    async def test_readiness_stages_are_named_in_gate_order_and_end_at_a_blocker(self) -> None:
        report = Mock(presolve=None, telemetry_quality={})
        report.decision.return_value = SysIdCheckDecision(True)
        blocked = SysIdRunPreflight()
        blocked.add_error("robot", "Robot prim is missing.")
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", side_effect=[SysIdRunPreflight(), blocked]),
            patch.object(solve_runner, "SysIdRunController", _chunk_controller([object()], [])),
            patch.object(solve_runner, "build_sysid_check_report", return_value=report),
        ):
            passing = list(
                solve_runner.readiness_stages(
                    SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True
                )
            )
            stopped = list(
                solve_runner.readiness_stages(
                    SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True
                )
            )
        self.assertEqual(passing, [solve_runner.STAGE_PREFLIGHT, solve_runner.STAGE_SEGMENTS, solve_runner.STAGE_CHECK])
        self.assertEqual(stopped, [solve_runner.STAGE_PREFLIGHT])

    async def test_abandoned_stages_do_not_run(self) -> None:
        ran: list[str] = []
        shown: list[str] = []

        def stages():  # noqa: ANN202
            for name in ("first", "second", "third"):
                yield name
                ran.append(name)
            return "done"

        self.assertEqual(await solve_runner.run_stages(stages(), shown.append), "done")
        self.assertEqual((shown, ran), (["first", "second", "third"], ["first", "second", "third"]))

        ran.clear()
        with self.assertRaises(solve_runner.StagesAbandonedError):
            await solve_runner.run_stages(stages(), shown.append, lambda: len(ran) < 1)
        self.assertEqual(ran, ["first"])

    async def test_cancel_before_preparation_stops_before_the_solve(self) -> None:
        controller = _preparing_controller(_prepared([1.0], ["joint stiffness"]))
        runner = solve_runner.SolveRunner()

        async def _enable(_simulation: object) -> list[str]:
            runner.cancel()
            return []

        with (
            patch.object(solve_runner, "ensure_required_runtime_extensions_async", _enable),
            patch.object(solve_runner, "SysIdRunController", controller),
            patch.object(solve_runner, "run_sysid", AsyncMock(return_value=_result([1.0]))) as run,
        ):
            with self.assertRaises(asyncio.CancelledError):
                await runner.run(
                    SysIdRunSpec(),
                    stage=None,
                    trajectory=None,
                    timeline_playing=True,
                    on_progress=lambda *_: None,
                    on_iteration=lambda *_: None,
                )
        controller.return_value.preflight.assert_not_called()
        controller.return_value.prepare.assert_not_called()
        run.assert_not_called()
        self.assertIsNone(runner.last_result)

    async def test_export_requires_a_completed_run(self) -> None:
        with self.assertRaises(ValueError):
            solve_runner.SolveRunner().export_report("report.json")

    async def test_results_list_each_parameter_with_its_confidence(self) -> None:
        prepared = _prepared([1.0, 4.0], ["joint_1 stiffness", "joint_2 damping"])
        result = _result(
            [1.5, 3.0],
            parameter_confidence={
                "entries": [{"index": 0, "verdict": "well_constrained", "at_noise_floor": True}],
            },
            tuned_validation_metrics=[SimpleNamespace(name="validation 1", position_rmse=0.01, velocity_rmse=0.2)],
        )
        state = solve_runner.results_state(ResultsOutcome.COMPLETE, prepared=prepared, result=result)
        self.assertEqual(state.outcome, ResultsOutcome.COMPLETE)
        self.assertEqual(state.final_cost, "2.500000e-01")
        self.assertEqual(
            [(row.name, row.initial_value, row.final_value, row.delta, row.confidence) for row in state.parameters],
            [
                ("joint_1 stiffness", "1", "1.5", "+0.5", "Well constrained; at noise floor"),
                ("joint_2 damping", "4", "3", "-1", "Not estimated"),
            ],
        )
        # Every value reads as a sentence, as the other values of the window do.
        self.assertEqual(
            [(row.label, row.value) for row in state.validation_evidence],
            [
                ("Source", "Held-out validation"),
                ("validation 1", "Position RMSE 1.000e-02, velocity RMSE 2.000e-01"),
            ],
        )

    async def test_results_without_validation_or_a_verdict_read_as_sentences(self) -> None:
        prepared = _prepared([1.0], ["joint_1 stiffness"])
        result = _result([1.5], parameter_confidence={"entries": [{"index": 0}]})
        state = solve_runner.results_state(ResultsOutcome.COMPLETE, prepared=prepared, result=result)
        self.assertEqual([row.confidence for row in state.parameters], ["Unknown"])
        self.assertEqual(
            [(row.label, row.value) for row in state.validation_evidence],
            [("Validation", "No validation chunks were configured.")],
        )

    async def test_results_without_a_run_show_only_the_outcome(self) -> None:
        state = solve_runner.results_state(ResultsOutcome.FAILED)
        self.assertEqual(state.outcome, ResultsOutcome.FAILED)
        self.assertEqual(state.parameters, ())

    async def test_run_names_the_provenance_sidecar_next_to_the_telemetry(self) -> None:
        """A sidecar without a destination is skipped by the backend, so the run names one."""

        async def solved_outputs(spec: SysIdRunSpec) -> object:
            controller = _preparing_controller(_prepared([1.0], ["joint stiffness"]))
            with (
                patch.object(solve_runner, "ensure_required_runtime_extensions_async", AsyncMock(return_value=[])),
                patch.object(solve_runner, "SysIdRunController", controller),
                patch.object(solve_runner, "build_sysid_check_report", return_value=_check_report()),
                patch.object(solve_runner, "run_sysid", AsyncMock(return_value=_result([2.0]))) as run,
            ):
                await solve_runner.SolveRunner().run(
                    spec,
                    stage="stage",
                    trajectory="trajectory",
                    timeline_playing=False,
                    on_progress=lambda _fraction, _message: None,
                    on_iteration=lambda _iteration, _cost: None,
                )
            return run.call_args.args[0].outputs

        # A folder that is absolute on every platform; "/data" has no drive on Windows.
        folder = Path(tempfile.gettempdir()).resolve() / "run"
        spec = SysIdRunSpec()
        spec.telemetry.source_path = str(folder / "telemetry.csv")
        self.assertEqual(Path((await solved_outputs(spec)).provenance_path), folder / "telemetry_sysid_provenance.json")
        # The caller's specification is left as it was.
        self.assertEqual(spec.outputs.provenance_path, "")

        spec.outputs.provenance_path = "/elsewhere/provenance.json"
        self.assertEqual((await solved_outputs(spec)).provenance_path, "/elsewhere/provenance.json")

        spec.outputs.provenance_path = ""
        spec.outputs.export_provenance_sidecar = False
        self.assertEqual((await solved_outputs(spec)).provenance_path, "")

    async def test_report_path_prefers_telemetry_then_file_stage(self) -> None:
        # Folders that are absolute on every platform; "/data" has no drive on Windows.
        root = Path(tempfile.gettempdir()).resolve()
        stage_path = str(root / "stages" / "robot.usd")
        spec = SysIdRunSpec()
        spec.telemetry.source_path = str(root / "run" / "telemetry.csv")
        self.assertEqual(
            solve_runner.default_report_path(spec, stage_path), root / "run" / "telemetry_sysid_report.json"
        )
        spec.telemetry.source_path = ""
        self.assertEqual(
            solve_runner.default_report_path(spec, stage_path), root / "stages" / "robot_sysid_report.json"
        )
        # Without telemetry or a saved stage there is no folder of the run's own.
        self.assertEqual(solve_runner.default_report_path(spec, "anon:0x1"), Path.home() / "sysid_report.json")
        # The bundled sample recording sits inside the extension, which is no place for results.
        spec.telemetry.source_path = str(solve_runner._EXTENSION_ROOT / "data" / "sample_motion_data" / "telemetry.csv")
        self.assertEqual(
            solve_runner.default_report_path(spec, "anon:0x1"), Path.home() / "telemetry_sysid_report.json"
        )

    async def test_check_suggestions_become_applicable_warnings(self) -> None:
        report = Mock(
            presolve={
                "feedforward": {
                    "recommended": "gravity",
                    "configured": "none",
                    "residual_rms": {"none": 2.0, "gravity": 0.1},
                }
            },
            telemetry_quality={},
        )
        report.decision.return_value = SysIdCheckDecision(True)
        with (
            patch.object(solve_runner, "preflight_sysid_run_spec", return_value=SysIdRunPreflight()),
            patch.object(solve_runner, "SysIdRunController", _chunk_controller([object()], [])),
            patch.object(solve_runner, "build_sysid_check_report", return_value=report),
        ):
            report = _readiness(SysIdRunSpec(), stage=object(), trajectory=object(), timeline_playing=True)
        self.assertEqual([finding.kind for finding in report.findings], [FindingKind.ACTIONABLE_WARNING])
        self.assertEqual(report.findings[0].suggestion.value, "gravity")
        self.assertTrue(report.summary)

    async def test_run_spec_export_round_trips_next_to_the_report(self) -> None:
        spec = SysIdRunSpec()
        spec.solver.max_iterations = 7
        with tempfile.TemporaryDirectory() as directory:
            spec.telemetry.source_path = str(Path(directory) / "nested" / "telemetry.csv")
            path = solve_runner.default_run_spec_path(spec)
            self.assertEqual(path.parent, solve_runner.default_report_path(spec).parent)
            self.assertEqual(path.name, "telemetry_sysid_run_spec.json")
            written = solve_runner.export_run_spec(spec, path)
            restored = SysIdRunSpec.from_dict(json.loads(written.read_text(encoding="utf-8")))
        self.assertEqual(restored.to_dict(), spec.to_dict())
