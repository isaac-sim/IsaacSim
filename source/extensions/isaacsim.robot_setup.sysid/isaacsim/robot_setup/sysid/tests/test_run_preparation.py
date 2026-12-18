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

# ruff: noqa: D101, D102

"""Shared preparation behavior and dependency direction."""

from __future__ import annotations

import ast
import asyncio
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import omni.kit.test
import torch
from isaacsim.robot_setup.sysid.run_spec import ParameterRunSpec, SysIdRunSpec

from ..calibration.analytical_presolve import AnalyticalPresolveResult
from ..calibration.optimizers.cma_es import CmaEsOptimizer
from ..calibration.parameter_space import ParameterSpace
from ..contracts.trajectory import TrajectoryDataset
from ..host import check_report
from ..host import controller as run_controller
from ..host import preparation
from ..host.check_report import (
    VERDICT_NOT_IDENTIFIABLE,
    ParameterIdentifiabilityVerdict,
    SysIdCheckBlockedError,
    SysIdCheckDecision,
    SysIdCheckReport,
)
from ..ingest.trajectory_segments import (
    TelemetryChunkRunSpec,
    TrajectoryChunk,
    build_trajectory_chunks,
    make_default_train_chunk,
)


class RunPreparationTests(omni.kit.test.AsyncTestCase):
    """Characterize shared parameter preparation and its import boundary."""

    async def test_diagnostics_do_not_import_controller(self) -> None:
        """Diagnostics must be usable below orchestration without a reverse import."""
        tree = ast.parse(Path(check_report.__file__).read_text())
        imports = [node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)]
        self.assertNotIn("run_controller", imports)

    async def test_vectors_preserve_selection_order_values_and_dtype(self) -> None:
        """Vector order follows the request, including repeated parameter families."""
        spec = SysIdRunSpec()
        spec.parameters.selected = [
            ParameterRunSpec(param_type="joint_damping", dof_index=2, initial=1.5, min=0.5, max=3.0),
            ParameterRunSpec(param_type="joint_friction", dof_index=0, initial=0.2, min=0.0, max=1.0),
        ]
        entries, initial, lower, upper = preparation.optimizer_vectors(spec)
        self.assertEqual([entry.dof_index for entry in entries], [2, 0])
        self.assertEqual([entry.param_type.value for entry in entries], ["joint_damping", "joint_friction"])
        for actual, expected in [(initial, [1.5, 0.2]), (lower, [0.5, 0.0]), (upper, [3.0, 1.0])]:
            self.assertEqual(actual.dtype, torch.float32)
            torch.testing.assert_close(actual, torch.tensor(expected, dtype=torch.float32))

    async def test_empty_selection_requires_explicit_permission(self) -> None:
        """Keep empty-selection diagnostics and the explicit empty-vector escape hatch."""
        spec = SysIdRunSpec()
        with self.assertRaisesRegex(ValueError, "Run spec must select at least one parameter"):
            preparation.optimizer_vectors(spec)
        entries, initial, lower, upper = preparation.optimizer_vectors(spec, allow_empty=True)
        self.assertEqual(entries, [])
        self.assertEqual([tensor.numel() for tensor in (initial, lower, upper)], [0, 0, 0])
        self.assertIsNot(initial, lower)
        self.assertIsNot(lower, upper)

    async def test_invalid_bounds_precede_invalid_initial_diagnostic(self) -> None:
        """Keep validation order when both bounds and the initial value are invalid."""
        spec = SysIdRunSpec()
        row = ParameterRunSpec(param_type="joint_friction", dof_index=0, initial=5.0, min=2.0, max=1.0)
        spec.parameters.selected = [row]
        with self.assertRaisesRegex(ValueError, "min .* must be less than max"):
            preparation.optimizer_vectors(spec)
        row.min, row.max = 0.0, 1.0
        with self.assertRaisesRegex(ValueError, "initial .* must be within"):
            preparation.optimizer_vectors(spec)


class _PreparationBridge:
    """Track an acquired runtime's lifetime across injected preparation failures."""

    device = torch.device("cpu")
    supports_arbitrary_candidate_batch = False

    def __init__(self, failure: str = "", cleanup_fails: bool = False) -> None:
        self.failure = failure
        self.cleanup_fails = cleanup_fails
        self.cleanup_count = 0
        self.closed = False

    def set_trajectory(self, trajectory: TrajectoryDataset) -> None:
        if self.failure == "trajectory":
            raise ValueError("trajectory failure")
        if self.failure == "cancel":
            raise asyncio.CancelledError()

    def validate_parameter_entries(self, entries: list) -> None:
        if self.failure == "validation":
            raise ValueError("validation failure")

    def cleanup(self, remove_clones: bool = True) -> None:
        self.cleanup_count += 1
        self.closed = True
        if self.cleanup_fails:
            raise RuntimeError("secondary cleanup failure")


class PreparationOwnershipTests(omni.kit.test.AsyncTestCase):
    """The controller owns acquired resources until a prepared run is returned."""

    def _prepare(
        self,
        bridge: _PreparationBridge,
        failure: str = "",
        optimizer: CmaEsOptimizer | None = None,
        *,
        report: object | None = None,
        ignore_check_blockers: bool = False,
        enforce_check: bool = True,
        supplied_report: object | None = None,
    ):
        spec = SysIdRunSpec()
        spec.solver.ignore_check_blockers = ignore_check_blockers
        spec.parameters.selected = [
            ParameterRunSpec(param_type="joint_friction", dof_index=0, initial=1.0, min=0.0, max=2.0)
        ]
        trajectory = TrajectoryDataset(
            times=np.array([0.0, 0.01]),
            positions=np.zeros((2, 1)),
            velocities=np.zeros((2, 1)),
            commands=np.zeros((2, 1)),
        )
        chunk = TrajectoryChunk(make_default_train_chunk(trajectory), trajectory, 2, 0.01)
        optimizer = optimizer or CmaEsOptimizer()
        attach_bridge = optimizer.set_bridge

        def fail_after_attachment(bridge):
            attach_bridge(bridge)
            raise ValueError("partial_attachment failure")

        def preflight_errors() -> None:
            if failure == "preflight":
                raise ValueError("preflight failure")

        # Records every runtime acquisition, so a test can tell a refused run never paid for one.
        self.bridge_factory = Mock(return_value=bridge)
        self.resample = Mock(
            return_value=([chunk], [], []),
            side_effect=ValueError("resampling failure") if failure in ("preflight", "resampling") else None,
        )
        controller = run_controller.SysIdRunController(
            spec, optimizer_factory=lambda backend: optimizer, bridge_factory=self.bridge_factory
        )
        if report is None:
            report = SimpleNamespace(
                summary_lines=lambda: [], telemetry_quality_report=None, decision=lambda: SysIdCheckDecision(True)
            )
        with ExitStack() as stack:
            stack.enter_context(
                patch.object(controller, "preflight", return_value=SimpleNamespace(raise_for_errors=preflight_errors))
            )
            stack.enter_context(patch.object(run_controller, "_physics_dt", return_value=0.01))
            stack.enter_context(patch.object(run_controller, "_resample_chunks_for_rollout", self.resample))
            stack.enter_context(
                patch.object(
                    run_controller, "build_parameter_space", return_value=(ParameterSpace.for_robot(1), [], [])
                )
            )
            self.build_check = stack.enter_context(
                patch.object(
                    run_controller,
                    "build_sysid_check_report",
                    return_value=report,
                    side_effect=ValueError("check failure") if failure == "check" else None,
                )
            )
            if failure == "attachment":
                stack.enter_context(patch.object(optimizer, "set_bridge", side_effect=ValueError("attachment failure")))
            if failure == "partial_attachment":
                stack.enter_context(patch.object(optimizer, "set_bridge", side_effect=fail_after_attachment))
            if failure == "config":
                stack.enter_context(
                    patch.object(run_controller, "OptimizerConfig", side_effect=ValueError("config failure"))
                )
            if failure == "result":
                stack.enter_context(
                    patch.object(run_controller, "SysIdPreparedRun", side_effect=ValueError("result failure"))
                )
            return controller.prepare(
                object(),
                trajectory=trajectory,
                train_chunks=[chunk],
                validation_chunks=[],
                enforce_check=enforce_check,
                check_report=supplied_report,
            )

    @staticmethod
    def _blocked_report() -> SysIdCheckReport:
        return SysIdCheckReport(
            schema_version=1,
            ok=False,
            telemetry_quality={},
            presolve=None,
            parameter_verdicts=[
                ParameterIdentifiabilityVerdict(
                    index=0, name="friction[0]", param_type="joint_friction", verdict=VERDICT_NOT_IDENTIFIABLE
                )
            ],
            issues=[],
        )

    async def test_preflight_errors_are_raised_before_chunks_are_resampled(self) -> None:
        """The caller gets the preflight report, not the resampler error of the same bad setup."""
        bridge = _PreparationBridge()
        with self.assertRaisesRegex(ValueError, "preflight failure"):
            self._prepare(bridge, failure="preflight")
        self.resample.assert_not_called()
        self.bridge_factory.assert_not_called()
        # Without a preflight error the resampling failure is what stops the run, still before the bridge.
        with self.assertRaisesRegex(ValueError, "resampling failure"):
            self._prepare(bridge, failure="resampling")
        self.bridge_factory.assert_not_called()

    async def test_gate_failures_never_acquire_a_bridge(self) -> None:
        """A run refused by the Check, or whose Check cannot be built, does not pay for the bridge."""
        bridge = _PreparationBridge()
        with self.assertRaisesRegex(RuntimeError, "check failure"):
            self._prepare(bridge, failure="check")
        self.bridge_factory.assert_not_called()

        with self.assertRaisesRegex(SysIdCheckBlockedError, "friction\\[0\\]") as raised:
            self._prepare(bridge, report=self._blocked_report())
        self.assertFalse(raised.exception.decision.can_execute)
        self.bridge_factory.assert_not_called()
        self.assertEqual(bridge.cleanup_count, 0)

    async def test_blocked_check_still_prepares_when_ignored_or_not_enforced(self) -> None:
        for options in ({"ignore_check_blockers": True}, {"enforce_check": False}):
            with self.subTest(**options):
                bridge = _PreparationBridge()
                report = self._blocked_report()
                prepared = self._prepare(bridge, report=report, **options)
                self.bridge_factory.assert_called_once()
                # The session still sees the blocked decision and applies its own gate.
                self.assertIs(prepared.check_report, report)
                self.assertIs(prepared.bridge, bridge)
                prepared.optimizer.cleanup_bridge()

    async def test_a_supplied_check_report_is_enforced_and_not_built_again(self) -> None:
        """A caller that ran the Check as a step of its own hands the report in; the gate is the same."""
        bridge = _PreparationBridge()
        with self.assertRaisesRegex(SysIdCheckBlockedError, "friction\\[0\\]"):
            self._prepare(bridge, supplied_report=self._blocked_report())
        self.build_check.assert_not_called()
        self.bridge_factory.assert_not_called()

        passed = SimpleNamespace(
            summary_lines=lambda: [],
            telemetry_quality_report=None,
            presolve_result=None,
            decision=lambda: SysIdCheckDecision(True),
        )
        prepared = self._prepare(bridge, supplied_report=passed)
        self.build_check.assert_not_called()
        self.assertIs(prepared.check_report, passed)
        prepared.optimizer.cleanup_bridge()

    def _presolve_spec_and_trajectory(self) -> tuple[SysIdRunSpec, TrajectoryDataset]:
        """Return a two-chunk run that seeds from the analytical presolve, with its recording."""
        spec = SysIdRunSpec()
        spec.solver.optimizer = "cma_es"
        spec.solver.use_analytical_presolve = True
        spec.solver.max_rollout_steps = 30
        # The synthetic recording is not meant to pass the telemetry-quality gate.
        spec.solver.ignore_check_blockers = True
        spec.parameters.selected = [
            ParameterRunSpec(param_type="joint_friction", dof_index=0, initial=1.0, min=0.0, max=2.0)
        ]
        times = np.arange(100) * 0.01
        signal = np.sin(times)[:, np.newaxis]
        trajectory = TrajectoryDataset(
            times=times,
            positions=signal,
            velocities=np.cos(times)[:, np.newaxis],
            commands=1.1 * signal,
            torques=signal.copy(),
            residual_sample_weights=np.linspace(0.5, 1.0, 100),
        )
        spec.telemetry.chunks = [
            TelemetryChunkRunSpec(name="sweep", role="train", start=0.0, end=0.39),
            TelemetryChunkRunSpec(name="chirp", role="train", start=0.5, end=0.99),
        ]
        return spec, trajectory

    def _prepare_counting_presolves(self, *, check_presolve_fails: bool = False):
        """Prepare the two-chunk run and return it with the presolve and stacking calls of each module."""
        spec, trajectory = self._presolve_spec_and_trajectory()
        calls: dict[str, list[tuple]] = {check_report.__name__: [], run_controller.__name__: []}
        stack_calls: dict[str, int] = {check_report.__name__: 0, run_controller.__name__: 0}

        def presolve(owner: str):
            def run(presolve_trajectory, entries, theta_initial, *_args, max_steps=None, accelerations=None, **_kwargs):
                calls[owner].append((presolve_trajectory, max_steps, accelerations))
                if check_presolve_fails and owner == check_report.__name__:
                    raise ValueError("presolve failure")
                return AnalyticalPresolveResult(
                    theta_seed=torch.full_like(theta_initial, 1.25),
                    identifiable=[True for _ in entries],
                    rank=1,
                    condition=1.0,
                    column_norms=[1.0 for _ in entries],
                    target_source="measured_torque",
                    active_column_count=len(entries),
                )

            return run

        stack_training_data = check_report.stack_presolve_training_data

        def stacking(owner: str):
            def run(*args, **kwargs):
                stack_calls[owner] += 1
                return stack_training_data(*args, **kwargs)

            return run

        bridge = _PreparationBridge()
        controller = run_controller.SysIdRunController(
            spec, optimizer_factory=lambda backend: CmaEsOptimizer(), bridge_factory=lambda **kwargs: bridge
        )
        space = ParameterSpace.for_robot(1)
        with ExitStack() as stack:
            stack.enter_context(
                patch.object(controller, "preflight", return_value=SimpleNamespace(raise_for_errors=lambda: None))
            )
            stack.enter_context(patch.object(run_controller, "_physics_dt", return_value=0.01))
            # Each module resolves these names in its own namespace, so each is patched and counted apart.
            for module in (run_controller, check_report):
                stack.enter_context(patch.object(module, "build_parameter_space", return_value=(space, [], [])))
                stack.enter_context(patch.object(module, "build_fixed_base_context_from_usd", return_value=None))
                stack.enter_context(
                    patch.object(module, "run_analytical_presolve", side_effect=presolve(module.__name__))
                )
                stack.enter_context(patch.object(module, "stack_presolve_training_data", stacking(module.__name__)))
            prepared = controller.prepare(object(), trajectory=trajectory)
        self.addCleanup(prepared.optimizer.cleanup_bridge)
        return prepared, calls, stack_calls

    async def test_presolve_runs_once_and_seeds_the_solve_from_the_check(self) -> None:
        """The Check's presolve is the solver seed: one stacking, one presolve per preparation."""
        prepared, calls, stack_calls = self._prepare_counting_presolves()

        self.assertEqual(len(prepared.train_chunks), 2)
        self.assertEqual(len(calls[check_report.__name__]), 1)
        self.assertEqual(calls[run_controller.__name__], [])
        self.assertEqual(stack_calls, {check_report.__name__: 1, run_controller.__name__: 0})
        # The seed is the result the Check computed, not a copy of a second run.
        self.assertIs(prepared.analytical_presolve, prepared.check_report.presolve_result)
        torch.testing.assert_close(prepared.config.theta_initial, torch.tensor([1.25]))
        torch.testing.assert_close(prepared.config.theta_fallback, torch.tensor([1.0]))
        torch.testing.assert_close(prepared.theta_authored_initial, torch.tensor([1.0]))
        self.assertNotIn("presolve_result", prepared.check_report.to_dict())

        seed_trajectory, seed_steps, seed_accelerations = calls[check_report.__name__][0]
        # Two chunks, each capped at the rollout step budget.
        self.assertEqual(seed_steps, 60)
        self.assertEqual(seed_trajectory.positions.shape[0], 60)
        self.assertEqual(seed_accelerations.shape[0], 60)
        self.assertTrue(np.all(np.diff(seed_trajectory.times) > 0.0))
        # The stacked rows are the resampled chunks the session trains on.
        first, second = (chunk.trajectory.positions[:30] for chunk in prepared.train_chunks)
        np.testing.assert_array_equal(seed_trajectory.positions[:30], first)
        np.testing.assert_array_equal(seed_trajectory.positions[30:], second)
        # The Check report carries the verdict source it read from that data.
        self.assertEqual(prepared.check_report.presolve["target_source"], "measured_torque")

    async def test_seeding_presolve_runs_when_the_check_has_no_result(self) -> None:
        """A Check whose presolve failed leaves no result, so the solve setup computes the seed itself."""
        prepared, calls, _stack_calls = self._prepare_counting_presolves(check_presolve_fails=True)

        self.assertIsNone(prepared.check_report.presolve_result)
        self.assertEqual(len(calls[check_report.__name__]), 1)
        self.assertEqual(len(calls[run_controller.__name__]), 1)
        check_trajectory, check_steps, check_accelerations = calls[check_report.__name__][0]
        seed_trajectory, seed_steps, seed_accelerations = calls[run_controller.__name__][0]
        # Both read the same stacked regression input.
        self.assertEqual((check_steps, seed_steps), (60, 60))
        for name in ("times", "positions", "velocities", "commands", "torques", "residual_sample_weights"):
            np.testing.assert_array_equal(getattr(check_trajectory, name), getattr(seed_trajectory, name), err_msg=name)
        np.testing.assert_array_equal(check_accelerations, seed_accelerations)
        torch.testing.assert_close(prepared.config.theta_initial, torch.tensor([1.25]))

    async def test_followup_preparation_failures_release_acquired_bridge(self) -> None:
        for phase in ("trajectory", "validation", "attachment", "config", "result"):
            with self.subTest(phase=phase):
                bridge = _PreparationBridge(failure=phase)
                with self.assertRaisesRegex(ValueError, phase + " failure"):
                    self._prepare(bridge, failure=phase)
                self.assertTrue(bridge.closed)
                self.assertEqual(bridge.cleanup_count, 1)

    async def test_followup_preparation_cancellation_releases_bridge(self) -> None:
        bridge = _PreparationBridge(failure="cancel")
        with self.assertRaises(asyncio.CancelledError):
            self._prepare(bridge)
        self.assertTrue(bridge.closed)
        self.assertEqual(bridge.cleanup_count, 1)

    async def test_followup_cleanup_error_does_not_replace_preparation_error(self) -> None:
        bridge = _PreparationBridge(failure="validation", cleanup_fails=True)
        with self.assertRaisesRegex(ValueError, "validation failure"):
            self._prepare(bridge)
        self.assertTrue(bridge.closed)
        self.assertEqual(bridge.cleanup_count, 1)

    async def test_followup_successful_preparation_transfers_cleanup_to_optimizer(self) -> None:
        bridge = _PreparationBridge()
        prepared = self._prepare(bridge)
        self.assertIs(prepared.bridge, bridge)
        self.assertFalse(bridge.closed)
        prepared.optimizer.cleanup_bridge()
        self.assertTrue(bridge.closed)
        self.assertEqual(bridge.cleanup_count, 1)

    async def test_followup_failed_preparation_detaches_optimizer_for_reuse(self) -> None:
        """A reused injected optimizer must not retain or clean the failed bridge twice."""
        for phase in ("config", "partial_attachment"):
            with self.subTest(phase=phase):
                optimizer = CmaEsOptimizer()
                bridge = _PreparationBridge()
                with self.assertRaisesRegex(ValueError, phase + " failure"):
                    self._prepare(bridge, failure=phase, optimizer=optimizer)
                self.assertTrue(bridge.closed)
                self.assertEqual(bridge.cleanup_count, 1)
                self.assertIsNot(optimizer.get_bridge(), bridge)
                replacement = _PreparationBridge()
                prepared = self._prepare(replacement, optimizer=optimizer)
                self.assertEqual(bridge.cleanup_count, 1)
                self.assertIs(prepared.optimizer.get_bridge(), replacement)
                prepared.optimizer.cleanup_bridge()
                self.assertEqual(replacement.cleanup_count, 1)

    async def test_standalone_newton_uses_the_stage_newton_timestep(self) -> None:
        """A standalone Newton rollout steps at the rate the stage authors for Newton."""
        from pxr import Sdf, Usd

        stage = Usd.Stage.CreateInMemory()
        scene = stage.DefinePrim("/World/PhysicsScene", "PhysicsScene")
        scene.CreateAttribute("newton:timeStepsPerSecond", Sdf.ValueTypeNames.Int).Set(1000)
        with patch("isaacsim.robot_setup.sysid.runtimes.kit_services.get_physics_dt", return_value=1.0 / 60.0):
            self.assertAlmostEqual(run_controller._physics_dt(stage, standalone_newton=True), 0.001)
            # The application's own physics scene still decides for the in-app engine.
            self.assertAlmostEqual(run_controller._physics_dt(stage), 1.0 / 60.0)
            # A scene with the Newton scene schema applied carries the rate without authoring it.
            applied = Usd.Stage.CreateInMemory()
            applied.DefinePrim("/World/PhysicsScene", "PhysicsScene").AddAppliedSchema("NewtonSceneAPI")
            rate = applied.GetPrimAtPath("/World/PhysicsScene").GetAttribute("newton:timeStepsPerSecond")
            if rate and rate.HasValue():
                self.assertAlmostEqual(
                    run_controller._physics_dt(applied, standalone_newton=True), 1.0 / float(rate.Get())
                )
            # Without a Newton rate the previous resolution applies.
            self.assertAlmostEqual(
                run_controller._physics_dt(Usd.Stage.CreateInMemory(), standalone_newton=True), 1.0 / 60.0
            )

        spec = SysIdRunSpec()
        spec.simulation.engine = "newton"
        with patch.object(run_controller, "_physics_dt", return_value=0.001) as resolve:
            self.assertEqual(run_controller.SysIdRunController(spec)._rollout_physics_dt(stage), 0.001)
        resolve.assert_called_once_with(stage, standalone_newton=True)

    async def test_standalone_newton_rollouts_keep_the_recording_rate(self) -> None:
        """A fast Newton timestep must not shrink the part of each segment the rollout budget covers."""
        times = np.arange(0.0, 10.0 + 1e-9, 0.02)
        columns = np.zeros((times.shape[0], 1))
        trajectory = TrajectoryDataset(times=times, positions=columns, velocities=columns, commands=columns)
        chunk = build_trajectory_chunks(trajectory, [make_default_train_chunk(trajectory)])[0]
        newton = SysIdRunSpec()
        newton.simulation.engine = "newton"
        with patch.object(run_controller, "_physics_dt", return_value=0.001):
            sample_dt = run_controller.SysIdRunController(newton)._rollout_sample_dt(None, trajectory)
            # The in-app engine takes one physics step per sample.
            self.assertEqual(
                run_controller.SysIdRunController(SysIdRunSpec())._rollout_sample_dt(None, trajectory), 0.001
            )
            # A recording faster than the physics rate is not sampled finer than the physics step.
            fast = TrajectoryDataset(
                times=np.arange(0.0, 1.0, 0.0005),
                positions=np.zeros((2000, 1)),
                velocities=np.zeros((2000, 1)),
                commands=np.zeros((2000, 1)),
            )
            self.assertEqual(run_controller.SysIdRunController(newton)._rollout_sample_dt(None, fast), 0.001)
        self.assertAlmostEqual(sample_dt, 0.02)

        train, _validation, _diagnostics = run_controller._resample_chunks_for_rollout(
            [chunk],
            [],
            physics_dt=sample_dt,
            sampling_config=newton.sampling.to_config(),
            require_uniform=True,
            max_rollout_steps=800,
        )
        self.assertAlmostEqual(train[0].duration_seconds, 10.0)
        self.assertEqual(train[0].sample_count, 501)
