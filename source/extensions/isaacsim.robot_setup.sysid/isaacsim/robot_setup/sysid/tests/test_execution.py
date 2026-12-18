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

"""Tests for the public direct execution API."""

from __future__ import annotations

import asyncio
import tempfile
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import AsyncMock, Mock, patch

import isaacsim.robot_setup.sysid.execution as execution
import isaacsim.robot_setup.sysid.host.authoring as run_authoring
import isaacsim.robot_setup.sysid.host.session as run_session
import isaacsim.robot_setup.sysid.runtimes.kit_services as runtime
import omni.kit.test
import torch
from isaacsim.robot_setup.sysid.contracts.actuator_compatibility import (
    SIMULATION_ENGINE_ISAAC_SIM,
    SIMULATION_ENGINE_NEWTON,
)
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec

from ..calibration.optimizers.optimizer_base import OptimizationIterationStatus
from ..host.check_report import (
    VERDICT_NOT_IDENTIFIABLE,
    ParameterIdentifiabilityVerdict,
    SysIdCheckBlockedError,
    SysIdCheckReport,
)
from ..ingest.trajectory_segments import ChunkValidationMetric, TelemetryChunkRunSpec, TrajectoryChunk
from ..usd.write_layer import PhysicsWriteTargets


def _snapshot_capable_layer() -> SimpleNamespace:
    # Writeback refuses to run against a layer it cannot snapshot for rollback.
    return SimpleNamespace(
        ExportToString=Mock(return_value="authored"),
        ImportFromString=Mock(return_value=True),
    )


def _evaluator(**members: Any) -> SimpleNamespace:
    """Stand in for the optimizer's rollout evaluator; no stop is requested unless a test sets one."""
    return SimpleNamespace(cancel_requested=False, **members)


def _blocked_check_prepared_run(optimizer: SimpleNamespace) -> SimpleNamespace:
    blocked_report = SysIdCheckReport(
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
    return SimpleNamespace(
        simulation_engine=SIMULATION_ENGINE_ISAAC_SIM,
        config=SimpleNamespace(trajectory=SimpleNamespace(times=[]), theta_initial=[1.0], param_entries=[]),
        optimizer=optimizer,
        validation_chunks=[],
        train_chunks=[],
        stage=None,
        check_report=blocked_report,
    )


class TestExecution(omni.kit.test.AsyncTestCase):

    async def test_evaluator_resolution_failure_still_cleans_up(self) -> None:
        """An evaluator failure belongs inside the session cleanup lifetime."""
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(side_effect=RuntimeError("evaluator unavailable")),
            cleanup_bridge_async=AsyncMock(),
        )
        prepared = SimpleNamespace(config=SimpleNamespace(param_entries=[]), optimizer=optimizer)
        session = run_session.SysIdRunSession(prepared)
        with self.assertRaisesRegex(RuntimeError, "evaluator unavailable"):
            await session.run_async()
        optimizer.cleanup_bridge_async.assert_awaited_once_with(remove_clones=True)
        self.assertEqual(session.state, run_session.RunState.ERROR)

    async def test_reset_cancel_failure_still_cleans_up(self) -> None:
        """A failing cancellation reset must not leave the bridge attached or the session running."""
        optimizer = SimpleNamespace(
            reset_cancel=Mock(side_effect=RuntimeError("reset failed")),
            run_async=AsyncMock(),
            cleanup_bridge_async=AsyncMock(),
        )
        prepared = SimpleNamespace(config=SimpleNamespace(param_entries=[]), optimizer=optimizer)
        session = run_session.SysIdRunSession(prepared)
        with self.assertRaisesRegex(RuntimeError, "reset failed"):
            await session.run_async()
        optimizer.run_async.assert_not_awaited()
        optimizer.cleanup_bridge_async.assert_awaited_once_with(remove_clones=True)
        self.assertEqual(session.state, run_session.RunState.ERROR)

    async def test_run_sysid_refuses_blocked_check_and_cleans_up(self) -> None:
        """Automation enforces the shared Check decision before optimizing."""
        optimizer = SimpleNamespace(reset_cancel=Mock(), run_async=AsyncMock(), cleanup_bridge_async=AsyncMock())
        spec = SysIdRunSpec()
        spec.simulation.engine = SIMULATION_ENGINE_ISAAC_SIM
        with self.assertRaisesRegex(SysIdCheckBlockedError, "friction\\[0\\]") as raised:
            await execution.run_sysid(spec, prepared_run=_blocked_check_prepared_run(optimizer))
        self.assertFalse(raised.exception.decision.can_execute)
        optimizer.run_async.assert_not_awaited()
        optimizer.cleanup_bridge_async.assert_awaited_once_with(remove_clones=True)

    async def test_ignore_check_blockers_lets_the_solve_start(self) -> None:
        """The run-spec escape hatch solves despite Check blockers."""
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator()),
            run_async=AsyncMock(side_effect=asyncio.CancelledError()),
            cleanup_bridge_async=AsyncMock(),
        )
        spec = SysIdRunSpec()
        spec.simulation.engine = SIMULATION_ENGINE_ISAAC_SIM
        spec.solver.ignore_check_blockers = True
        with self.assertRaises(asyncio.CancelledError):
            await execution.run_sysid(spec, prepared_run=_blocked_check_prepared_run(optimizer))
        optimizer.run_async.assert_awaited_once()
        optimizer.cleanup_bridge_async.assert_awaited_once_with(remove_clones=True)

    async def test_cancellation_skips_authoring_and_cleans_up_once(self) -> None:
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator()),
            run_async=AsyncMock(side_effect=asyncio.CancelledError()),
            cleanup_bridge_async=AsyncMock(),
        )
        prepared = SimpleNamespace(
            config=SimpleNamespace(trajectory=SimpleNamespace(times=[]), theta_initial=[1.0], param_entries=[]),
            optimizer=optimizer,
            validation_chunks=[],
            train_chunks=[],
            stage=None,
        )
        session = run_session.SysIdRunSession(prepared)
        with patch.object(run_authoring, "write_optimized_parameters_to_usd") as write:
            with self.assertRaises(asyncio.CancelledError):
                await session.run_async()
        write.assert_not_called()
        optimizer.cleanup_bridge_async.assert_awaited_once_with(remove_clones=True)
        self.assertEqual(session.state, run_session.RunState.CANCELLED)

    async def test_stop_requested_after_the_last_rollout_writes_nothing(self) -> None:
        """A stop the rollouts no longer see must not reach the stage; the best result is still returned."""
        root_layer = _snapshot_capable_layer()
        stage = SimpleNamespace(
            GetRootLayer=lambda: root_layer,
            GetSessionLayer=lambda: None,
            GetEditTarget=lambda: root_layer,
        )
        final = OptimizationIterationStatus(iteration=2, cost=0.5, damping=0.1, accepted=True, theta=[1.5])
        evaluator = _evaluator()
        bridge = SimpleNamespace(apply_accepted_parameters_to_live_articulation=Mock(return_value=True))

        async def solve(_config: Any, on_iteration: Any = None, on_progress: Any = None) -> OptimizationIterationStatus:
            # The optimizer's own stop checks have all passed when the request arrives.
            evaluator.cancel_requested = True
            return final

        def prepared_run() -> SimpleNamespace:
            optimizer = SimpleNamespace(
                reset_cancel=Mock(),
                get_evaluator=Mock(return_value=evaluator),
                run_async=solve,
                get_bridge=Mock(return_value=bridge),
                cleanup_bridge_async=AsyncMock(),
            )
            return SimpleNamespace(
                config=SimpleNamespace(trajectory=SimpleNamespace(times=[]), param_entries=[object()]),
                optimizer=optimizer,
                stage=stage,
                parameter_space=object(),
                link_paths=["/Robot/link"],
                joint_paths=[],
                validation_chunks=[],
                train_chunks=[],
                physics_backend="physx",
                physics_solver="",
                backend_label="LM",
            )

        def session_for(prepared: SimpleNamespace) -> Any:
            return run_session.SysIdRunSession(
                prepared,
                apply_params_to_usd=True,
                write_usd_provenance=True,
                export_provenance_sidecar=True,
                provenance_sidecar_path="provenance.json",
                robot_path="/Robot",
                compute_parameter_confidence=False,
                instance_local_writeback=True,
            )

        with (
            patch.object(run_authoring, "write_optimized_parameters_to_usd", return_value=True) as write,
            patch.object(run_authoring, "_write_provenance", return_value="provenance.json") as provenance,
        ):
            prepared = prepared_run()
            session = session_for(prepared)
            result = await session.run_async()

            write.assert_not_called()
            provenance.assert_not_called()
            bridge.apply_accepted_parameters_to_live_articulation.assert_not_called()
            root_layer.ImportFromString.assert_not_called()
            self.assertTrue(result.cancelled)
            self.assertFalse(result.parameters_written)
            self.assertFalse(result.live_parameters_applied)
            self.assertEqual(result.provenance_path, "")
            self.assertEqual(result.selected_status.theta, [1.5])
            self.assertEqual(session.state, run_session.RunState.CANCELLED)
            prepared.optimizer.cleanup_bridge_async.assert_awaited_once_with(remove_clones=True)

            # The same run without a stop request authors parameters and provenance.
            evaluator.cancel_requested = False

            async def solve_to_completion(
                _config: Any, on_iteration: Any = None, on_progress: Any = None
            ) -> OptimizationIterationStatus:
                return final

            prepared = prepared_run()
            prepared.optimizer.run_async = solve_to_completion
            session = session_for(prepared)
            result = await session.run_async()
            write.assert_called_once()
            provenance.assert_called_once()
            self.assertFalse(result.cancelled)
            self.assertTrue(result.parameters_written)
            self.assertEqual(session.state, run_session.RunState.DONE)

    async def test_session_solves_then_validates_authored_and_tuned_before_writeback(self) -> None:
        events: list[str] = []
        final = OptimizationIterationStatus(
            iteration=1,
            cost=0.25,
            damping=0.1,
            accepted=True,
            theta=[1.5],
        )

        async def evaluate(
            _config: Any, _chunks: Any, theta_values: Any, on_progress: Any = None
        ) -> list[list[SimpleNamespace]]:
            grouped = []
            for theta in theta_values:
                value = float(torch.as_tensor(theta).reshape(-1)[0])
                events.append(f"validate:{value:.1f}")
                metric = ChunkValidationMetric(
                    "holdout", "validation", "step", 0.0, 1.0, 10, value, value, value, value
                )
                grouped.append([SimpleNamespace(metric=metric, rollout=None)])
            return grouped

        async def solve(_config: Any, on_iteration: Any = None, on_progress: Any = None) -> OptimizationIterationStatus:
            events.append("solve")
            return final

        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator(evaluate_validation_parameter_sets_with_rollouts=evaluate)),
            run_async=solve,
            get_bridge=Mock(return_value=None),
            cleanup_bridge_async=AsyncMock(),
        )
        config = SimpleNamespace(
            trajectory=SimpleNamespace(times=[]),
            theta_initial=torch.tensor([1.2]),
            theta_authored_initial=torch.tensor([1.0]),
            param_entries=[],
        )
        prepared = SimpleNamespace(
            config=config,
            optimizer=optimizer,
            stage=object(),
            parameter_space=object(),
            link_paths=["/Robot/link"],
            validation_chunks=[object()],
            train_chunks=[],
            theta_authored_initial=torch.tensor([1.0]),
            physics_backend="physx",
            physics_solver="mujoco",
        )
        session = run_session.SysIdRunSession(
            prepared,
            apply_params_to_usd=True,
            write_usd_provenance=False,
            compute_parameter_confidence=False,
        )

        def write(*_args: Any, **_kwargs: Any) -> bool:
            events.append("write")
            return True

        with patch.object(run_authoring, "write_optimized_parameters_to_usd", side_effect=write):
            result = await session.run_async()

        self.assertEqual(events, ["solve", "validate:1.0", "validate:1.5", "write"])
        self.assertTrue(result.validation_comparison["available"])
        self.assertEqual(result.untuned_validation_metrics[0].extra["parameter_state"], "untuned")
        self.assertEqual(result.tuned_validation_metrics[0].extra["parameter_state"], "tuned")

    async def test_engines_resolve_explicit_or_current_kit_stage(self) -> None:
        for engine in (SIMULATION_ENGINE_ISAAC_SIM, SIMULATION_ENGINE_NEWTON):
            with self.subTest(engine=engine):
                spec = SysIdRunSpec()
                spec.simulation.engine = engine
                spec.stage.input_path = "robot.usd"
                opened_stage, current_stage = object(), object()
                with (
                    patch.object(runtime, "open_stage_async", AsyncMock(return_value=opened_stage)) as opener,
                    patch.object(runtime, "get_current_stage", return_value=current_stage) as current,
                ):
                    self.assertIs(await execution._resolve_stage(spec, engine), opened_stage)
                    opener.assert_awaited_once_with("robot.usd")
                    current.assert_not_called()
                    spec.stage.input_path = ""
                    self.assertIs(await execution._resolve_stage(spec, engine), current_stage)
                    current.return_value = None
                    with self.assertRaisesRegex(RuntimeError, "active USD stage"):
                        await execution._resolve_stage(spec, engine)

    async def test_prepared_run_engine_must_match_spec(self) -> None:
        spec = SysIdRunSpec()
        prepared = SimpleNamespace(simulation_engine=SIMULATION_ENGINE_NEWTON)

        with self.assertRaisesRegex(ValueError, "simulation engine does not match"):
            await execution.run_sysid(spec, prepared_run=prepared)

    async def test_requested_usd_writeback_fails_closed_when_nothing_is_written(self) -> None:
        final = OptimizationIterationStatus(
            iteration=1,
            cost=1.0,
            damping=0.1,
            accepted=True,
            theta=[1.0],
        )
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator()),
            run_async=AsyncMock(return_value=final),
            get_bridge=Mock(return_value=None),
            cleanup_bridge_async=AsyncMock(),
        )
        prepared = SimpleNamespace(
            config=SimpleNamespace(),
            optimizer=optimizer,
            stage=object(),
            parameter_space=object(),
            link_paths=["/World/robot/link"],
        )
        session = run_session.SysIdRunSession(
            prepared,
            apply_params_to_usd=True,
            write_usd_provenance=False,
            compute_parameter_confidence=False,
        )

        with (
            patch.object(run_authoring, "write_optimized_parameters_to_usd", return_value=False),
            self.assertRaisesRegex(RuntimeError, "no selected parameter was written"),
        ):
            await session.run_async()

        self.assertEqual(session.state, run_session.RunState.ERROR)
        optimizer.cleanup_bridge_async.assert_awaited_once_with(remove_clones=True)

    async def test_instance_local_writeback_targets_root_and_refreshes_live_physx(self) -> None:
        root_layer = _snapshot_capable_layer()
        stage = SimpleNamespace(
            GetRootLayer=lambda: root_layer,
            GetSessionLayer=lambda: None,
            GetEditTarget=lambda: root_layer,
        )
        final = OptimizationIterationStatus(
            iteration=1,
            cost=1.0,
            damping=0.1,
            accepted=True,
            theta=[1.5],
        )
        bridge = SimpleNamespace(apply_accepted_parameters_to_live_articulation=Mock(return_value=True))
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator()),
            run_async=AsyncMock(return_value=final),
            get_bridge=Mock(return_value=bridge),
            cleanup_bridge_async=AsyncMock(),
        )
        entries = [object()]
        prepared = SimpleNamespace(
            config=SimpleNamespace(trajectory=SimpleNamespace(times=[]), param_entries=entries),
            optimizer=optimizer,
            stage=stage,
            parameter_space=object(),
            link_paths=["/Robot/link"],
            validation_chunks=[],
            train_chunks=[],
            physics_backend="physx",
            physics_solver="",
        )
        session = run_session.SysIdRunSession(
            prepared,
            apply_params_to_usd=True,
            write_usd_provenance=False,
            robot_path="/Robot",
            compute_parameter_confidence=False,
            instance_local_writeback=True,
        )

        with (
            patch.object(run_authoring, "resolve_multiphysics_write_targets") as resolver,
            patch.object(run_authoring, "write_optimized_parameters_to_usd", return_value=True) as writer,
        ):
            result = await session.run_async()

        resolver.assert_not_called()
        self.assertIs(writer.call_args.kwargs["neutral_write_layer"], root_layer)
        self.assertIs(writer.call_args.kwargs["solver_write_layer"], root_layer)
        bridge.apply_accepted_parameters_to_live_articulation.assert_called_once_with([1.5], entries)
        self.assertTrue(result.parameters_written)
        self.assertTrue(result.live_parameters_applied)

    async def test_late_failure_restores_root_and_multiphysics_layers(self) -> None:
        class Layer:
            def __init__(self, content: str) -> None:
                self.content = content

            def ExportToString(self) -> str:  # noqa: N802
                return self.content

            def ImportFromString(self, content: str) -> bool:  # noqa: N802
                self.content = content
                return True

        class EditTarget:
            def __init__(self, layer: Layer) -> None:
                self.layer = layer

            def GetLayer(self) -> Layer:  # noqa: N802
                return self.layer

        root_layer = Layer("root-authored")
        neutral_layer = Layer("neutral-authored")
        solver_layer = Layer("solver-authored")
        stage = SimpleNamespace(
            GetRootLayer=lambda: root_layer,
            GetSessionLayer=lambda: None,
            GetEditTarget=lambda: EditTarget(neutral_layer),
        )
        targets = PhysicsWriteTargets(neutral=EditTarget(neutral_layer), solver=EditTarget(solver_layer))
        final = OptimizationIterationStatus(
            iteration=1,
            cost=1.0,
            damping=0.1,
            accepted=True,
            theta=[1.0],
        )
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator()),
            run_async=AsyncMock(return_value=final),
            get_bridge=Mock(return_value=None),
            cleanup_bridge_async=AsyncMock(),
        )
        prepared = SimpleNamespace(
            config=SimpleNamespace(trajectory=SimpleNamespace(times=[]), param_entries=[]),
            optimizer=optimizer,
            stage=stage,
            parameter_space=object(),
            link_paths=["/Robot/link"],
            validation_chunks=[],
            train_chunks=[],
            physics_backend="physx",
            physics_solver="mujoco",
            backend_label="LM",
        )
        session = run_session.SysIdRunSession(
            prepared,
            apply_params_to_usd=True,
            write_usd_provenance=True,
            robot_path="/Robot",
            compute_parameter_confidence=False,
        )

        def mutate_layers(*_args: Any, **kwargs: Any) -> bool:
            root_layer.content = "root-tuned"
            kwargs["neutral_write_layer"].GetLayer().content = "neutral-tuned"
            kwargs["solver_write_layer"].GetLayer().content = "solver-tuned"
            return True

        with (
            patch.object(run_authoring, "resolve_multiphysics_write_targets", return_value=targets),
            patch.object(run_authoring, "write_optimized_parameters_to_usd", side_effect=mutate_layers),
            patch.object(run_authoring, "_write_provenance", side_effect=RuntimeError("provenance failed")),
        ):
            with self.assertRaisesRegex(RuntimeError, "provenance failed"):
                await session.run_async()

        self.assertEqual(root_layer.content, "root-authored")
        self.assertEqual(neutral_layer.content, "neutral-authored")
        self.assertEqual(solver_layer.content, "solver-authored")
        self.assertEqual(session.state, run_session.RunState.ERROR)

    async def test_late_failure_restores_live_physx_parameters(self) -> None:
        root_layer = SimpleNamespace(
            ExportToString=Mock(return_value="authored"),
            ImportFromString=Mock(return_value=True),
        )
        stage = SimpleNamespace(
            GetRootLayer=Mock(return_value=root_layer),
            GetSessionLayer=Mock(return_value=None),
            GetEditTarget=Mock(return_value=root_layer),
        )
        final = OptimizationIterationStatus(
            iteration=1,
            cost=1.0,
            damping=0.1,
            accepted=True,
            theta=[1.5],
        )
        bridge = SimpleNamespace(
            apply_accepted_parameters_to_live_articulation=Mock(return_value=True),
            restore_parameters_on_live_articulation=Mock(return_value=True),
        )
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator()),
            run_async=AsyncMock(return_value=final),
            get_bridge=Mock(return_value=bridge),
            cleanup_bridge_async=AsyncMock(),
        )
        entries = [object()]
        authored = torch.tensor([1.0])
        prepared = SimpleNamespace(
            config=SimpleNamespace(trajectory=SimpleNamespace(times=[]), param_entries=entries),
            optimizer=optimizer,
            stage=stage,
            parameter_space=object(),
            link_paths=["/Robot/link"],
            joint_paths=[],
            validation_chunks=[],
            train_chunks=[],
            theta_authored_initial=authored,
            physics_backend="physx",
            physics_solver="",
            backend_label="LM",
        )
        session = run_session.SysIdRunSession(
            prepared,
            apply_params_to_usd=True,
            write_usd_provenance=True,
            robot_path="/Robot",
            compute_parameter_confidence=False,
            instance_local_writeback=True,
        )

        with (
            patch.object(run_authoring, "write_optimized_parameters_to_usd", return_value=True),
            patch.object(run_authoring, "_write_provenance", side_effect=RuntimeError("provenance failed")),
            self.assertRaisesRegex(RuntimeError, "provenance failed"),
        ):
            await session.run_async()

        bridge.restore_parameters_on_live_articulation.assert_called_once_with(authored, entries)

    async def test_snapshot_rejects_write_target_without_rollback_support(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "Cannot snapshot write-target layer"):
            run_authoring._snapshot_stage_layers(object(), ["/Robot/joint"], object())

    async def test_prim_scoped_snapshot_restores_changed_and_created_specs(self) -> None:
        from pxr import Sdf, Usd

        stage = Usd.Stage.CreateInMemory()
        root_layer = stage.GetRootLayer()
        joint = stage.DefinePrim("/World/Robot/joint")
        joint.CreateAttribute("test:value", Sdf.ValueTypeNames.Float, custom=True).Set(1.0)
        snapshots = run_authoring._snapshot_stage_layers(
            stage,
            ["/World/Robot/joint", "/World/Robot/created"],
            root_layer,
        )

        self.assertEqual(len(snapshots), 1)
        self.assertIsNone(snapshots[0].serialized_content)
        joint.GetAttribute("test:value").Set(9.0)
        stage.DefinePrim("/World/Robot/created")

        run_authoring._restore_stage_layers(snapshots)

        self.assertEqual(stage.GetPrimAtPath("/World/Robot/joint").GetAttribute("test:value").Get(), 1.0)
        self.assertFalse(stage.GetPrimAtPath("/World/Robot/created").IsValid())

    async def test_snapshot_maps_stage_paths_into_payload_layer_specs(self) -> None:
        from pxr import Sdf, Usd

        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            physics_path = root / "physics.usda"
            physx_path = root / "physx.usda"
            stage_path = root / "robot.usda"

            physics_stage = Usd.Stage.CreateNew(str(physics_path))
            payload_robot = physics_stage.DefinePrim("/PayloadRobot", "Xform")
            joint = physics_stage.DefinePrim("/PayloadRobot/joint", "Xform")
            joint.CreateAttribute("test:value", Sdf.ValueTypeNames.Float, custom=True).Set(1.0)
            physics_stage.SetDefaultPrim(payload_robot)
            physics_stage.Save()

            physx_layer = Sdf.Layer.CreateNew(str(physx_path))
            physx_layer.defaultPrim = "PayloadRobot"
            physx_layer.subLayerPaths = ["physics.usda"]
            physx_layer.Save()

            root_layer = Sdf.Layer.CreateNew(str(stage_path))
            robot_spec = Sdf.CreatePrimInLayer(root_layer, Sdf.Path("/Robot"))
            robot_spec.specifier = Sdf.SpecifierDef
            robot_spec.typeName = "Xform"
            root_layer.defaultPrim = "Robot"
            physics_variants = Sdf.VariantSetSpec(robot_spec, "Physics")
            robot_spec.variantSetNameList.Append("Physics")
            physx_variant = Sdf.VariantSpec(physics_variants, "physx")
            physx_variant.primSpec.payloadList.Prepend(Sdf.Payload("./physx.usda"))
            root_layer.Save()

            stage = Usd.Stage.Open(str(stage_path))
            stage.GetPrimAtPath("/Robot").GetVariantSet("Physics").SetVariantSelection("physx")
            targets = run_authoring.resolve_multiphysics_write_targets(stage, "/Robot", solver_layer_name="physx")
            self.assertIsNotNone(targets)
            snapshots = run_authoring._snapshot_stage_layers(stage, ["/Robot/joint"], targets.neutral)

            with Usd.EditContext(stage, targets.neutral):
                stage.GetPrimAtPath("/Robot/joint").GetAttribute("test:value").Set(9.0)
            self.assertEqual(physics_stage.GetAttributeAtPath("/PayloadRobot/joint.test:value").Get(), 9.0)

            run_authoring._restore_stage_layers(snapshots)

            self.assertEqual(physics_stage.GetAttributeAtPath("/PayloadRobot/joint.test:value").Get(), 1.0)

    async def test_training_replay_without_a_holdout_keeps_every_prepared_training_chunk(self) -> None:
        def chunk(name: str, start: float, end: float) -> TrajectoryChunk:
            trajectory = SimpleNamespace(times=[start, end])
            return TrajectoryChunk(
                spec=TelemetryChunkRunSpec(name=name, role="train", start=start, end=end),
                trajectory=trajectory,
                sample_count=2,
                duration_seconds=end - start,
            )

        training = [chunk("sweep", 0.0, 1.0), chunk("chirp", 2.0, 3.0)]

        replay = run_session._training_replay_validation_chunks(SimpleNamespace(train_chunks=training))

        self.assertEqual([item.spec.name for item in replay], ["Training replay: sweep", "Training replay: chirp"])
        self.assertEqual([item.spec.role for item in replay], ["validation", "validation"])
        self.assertEqual([item.trajectory for item in replay], [item.trajectory for item in training])
        self.assertEqual(run_session._training_replay_validation_chunks(SimpleNamespace(train_chunks=[])), [])

    async def test_provenance_only_failure_restores_its_edit_target(self) -> None:
        class Layer:
            def __init__(self) -> None:
                self.content = "authored"

            def ExportToString(self) -> str:  # noqa: N802
                return self.content

            def ImportFromString(self, content: str) -> bool:  # noqa: N802
                self.content = content
                return True

        layer = Layer()
        stage = SimpleNamespace(
            GetSessionLayer=Mock(return_value=None),
            GetEditTarget=Mock(return_value=layer),
        )
        final = OptimizationIterationStatus(
            iteration=1,
            cost=1.0,
            damping=0.1,
            accepted=True,
            theta=[1.0],
        )
        optimizer = SimpleNamespace(
            reset_cancel=Mock(),
            get_evaluator=Mock(return_value=_evaluator()),
            run_async=AsyncMock(return_value=final),
            get_bridge=Mock(return_value=None),
            cleanup_bridge_async=AsyncMock(),
        )
        prepared = SimpleNamespace(
            config=SimpleNamespace(trajectory=SimpleNamespace(times=[]), param_entries=[]),
            optimizer=optimizer,
            stage=stage,
            parameter_space=object(),
            link_paths=[],
            joint_paths=[],
            validation_chunks=[],
            train_chunks=[],
            physics_backend="physx",
            physics_solver="",
            backend_label="LM",
        )
        session = run_session.SysIdRunSession(
            prepared,
            apply_params_to_usd=False,
            write_usd_provenance=True,
            robot_path="/Robot",
            compute_parameter_confidence=False,
        )

        def fail_provenance(*_args: Any, **_kwargs: Any) -> str:
            layer.content = "partial-provenance"
            raise RuntimeError("provenance failed")

        with (
            patch.object(run_authoring, "_write_provenance", side_effect=fail_provenance),
            self.assertRaisesRegex(RuntimeError, "provenance failed"),
        ):
            await session.run_async()

        self.assertEqual(layer.content, "authored")
