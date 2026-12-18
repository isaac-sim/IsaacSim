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

"""Focused preflight validation tests."""

from __future__ import annotations

import json
import tempfile
from pathlib import Path
from unittest.mock import patch

import numpy as np
import omni.kit.test
from isaacsim.robot_setup.sysid.run_spec import ParameterRunSpec, SysIdRunSpec, TelemetryChunkRunSpec

from ..calibration.parameter_apply import decode_theta_to_apply_state
from ..contracts.trajectory import TrajectoryDataset
from ..host.preflight import (
    SysIdRunPreflight,
    _check_newton_usd_actuator_schemas,
    _check_outputs,
    _check_parameters,
    _check_residuals,
    _check_sampling,
    _check_solver,
    _check_telemetry,
    preflight_sysid_run_spec,
)


class _FakeRelationship:
    def __init__(self, targets: list[str]) -> None:
        self._targets = targets

    def GetTargets(self) -> list[str]:  # noqa: N802
        return self._targets


class _FakeActuatorPrim:
    def __init__(self, path: str, schemas: list[str], targets: list[str]) -> None:
        self._path = path
        self._schemas = schemas
        self._targets = targets

    def GetAppliedSchemas(self) -> list[str]:  # noqa: N802
        return self._schemas

    def GetRelationship(self, name: str) -> _FakeRelationship | None:  # noqa: N802
        return _FakeRelationship(self._targets) if name == "newton:targets" else None

    def GetPath(self) -> str:  # noqa: N802
        return self._path


class _FakeActuatorStage:
    def __init__(self, prims: list[_FakeActuatorPrim]) -> None:
        self._prims = prims

    def Traverse(self) -> list[_FakeActuatorPrim]:  # noqa: N802
        return self._prims


class PreflightValidationTests(omni.kit.test.AsyncTestCase):
    """Reject non-finite values even for programmatically constructed specs."""

    async def test_isaac_sim_newton_availability_check_fails_closed_on_runtime_error(self) -> None:
        """Reject Newton when the runtime cannot verify that its physics engine is registered."""
        spec = SysIdRunSpec()
        spec.simulation.physics_backend = "newton"

        with patch(
            "isaacsim.core.simulation_manager.SimulationManager.get_available_physics_engines",
            side_effect=RuntimeError("registry unavailable"),
        ):
            result = preflight_sysid_run_spec(spec, allow_empty_parameters=True)

        errors = [issue for issue in result.errors if issue.code == "isaac_sim_newton_unavailable"]
        self.assertEqual(len(errors), 1)
        self.assertIn("registry unavailable", errors[0].message)

    async def test_issues_name_the_run_spec_section_they_concern(self) -> None:
        """A front end reports each issue where that part of the run specification is edited."""
        spec = SysIdRunSpec()
        spec.simulation.robot_prim_path = ""
        spec.solver.max_iterations = 0
        spec.telemetry.command_alignment_seconds = float("nan")
        spec.simulation.clone_spacing = 0.0

        result = preflight_sysid_run_spec(spec)

        sections = {issue.code: issue.section for issue in result.issues}
        self.assertEqual(sections["robot_prim_path"], "robot")
        self.assertEqual(sections["command_alignment"], "telemetry")
        self.assertEqual(sections["clone_spacing"], "simulation")
        self.assertEqual(sections["parameters_selected"], "parameters")
        self.assertEqual(sections["solver_iterations"], "solver")
        self.assertTrue(all(issue.section for issue in result.issues))

    async def test_isaac_hosted_newton_rejects_friction_before_rollout(self) -> None:
        """Keep a tensor-backend limitation behind the shared UI/headless Check gate."""
        spec = SysIdRunSpec()
        spec.simulation.engine = "isaac_sim"
        spec.simulation.physics_backend = "newton"
        spec.parameters.selected = [
            ParameterRunSpec(param_type="joint_friction", dof_index=0, initial=1.0, min=0.5, max=1.5)
        ]
        result = SysIdRunPreflight()

        _check_parameters(spec, result)

        self.assertIn("isaac_sim_newton_joint_friction", {issue.code for issue in result.errors})

    async def test_direct_mujoco_rejects_joint_limit_scales_before_rollout(self) -> None:
        """Mirror the direct bridge contract in shared preflight."""
        spec = SysIdRunSpec()
        spec.simulation.engine = "newton"
        spec.simulation.newton.solver = "mujoco"
        spec.parameters.selected = [
            ParameterRunSpec(param_type="joint_limit_lower_scale", dof_index=0, initial=1.0, min=0.5, max=1.5)
        ]
        result = SysIdRunPreflight()

        _check_parameters(spec, result)

        self.assertIn("parameter_backend_unsupported", {issue.code for issue in result.errors})

    async def test_direct_newton_rejects_unavailable_pose_and_contact_residuals(self) -> None:
        """Reject residuals that neither direct bridge can simulate."""
        spec = SysIdRunSpec()
        spec.simulation.engine = "newton"
        spec.residuals.end_effector_pose_weight = 1.0
        spec.residuals.contact_force_weight = 1.0
        result = SysIdRunPreflight()

        _check_residuals(spec, result, trajectory=None)

        codes = {issue.code for issue in result.errors}
        self.assertIn("residual_backend_end_effector_pose", codes)
        self.assertIn("residual_backend_contact_force", codes)

    async def test_isaac_hosted_newton_rejects_unavailable_force_residuals(self) -> None:
        """Do not treat Newton's placeholder force tensors as measured state."""
        spec = SysIdRunSpec()
        spec.simulation.physics_backend = "newton"
        spec.residuals.torque_weight = 1.0
        spec.residuals.contact_force_weight = 1.0
        result = SysIdRunPreflight()

        _check_residuals(spec, result, trajectory=None)

        codes = {issue.code for issue in result.errors}
        self.assertIn("residual_backend_torque", codes)
        self.assertIn("residual_backend_contact_force", codes)

    async def test_preflight_rejects_nonfinite_solver_and_residual_values(self) -> None:
        """Prevent NaN and infinity from bypassing schema validation."""
        spec = SysIdRunSpec()
        spec.solver.epsilon = float("nan")
        spec.solver.damping_initial = float("inf")
        spec.residuals.position_weight = 1.0
        spec.residuals.velocity_weight = float("nan")
        result = SysIdRunPreflight()

        _check_solver(spec, result)
        _check_residuals(spec, result, trajectory=None)

        self.assertIn("solver_epsilon", {issue.code for issue in result.errors})
        self.assertIn("solver_damping", {issue.code for issue in result.errors})
        self.assertIn("residual_weight", {issue.code for issue in result.errors})

    async def test_preflight_rejects_invalid_validation_thresholds(self) -> None:
        """Validate configurable comparison thresholds for programmatic callers."""
        spec = SysIdRunSpec()
        spec.outputs.validation_relative_change_threshold = float("nan")
        spec.outputs.validation_absolute_change_threshold = -1.0
        result = SysIdRunPreflight()

        _check_outputs(spec, result)

        codes = {issue.code for issue in result.errors}
        self.assertIn("validation_relative_change_threshold", codes)
        self.assertIn("validation_absolute_change_threshold", codes)

    async def test_preflight_without_stage_or_input_path_fails_closed(self) -> None:
        """Do not report a run as ready when no stage can validate the robot articulation."""
        spec = SysIdRunSpec()
        spec.telemetry.source_path = "telemetry.csv"
        spec.stage.input_path = ""

        result = preflight_sysid_run_spec(
            spec,
            stage=None,
            source_exists_fn=lambda *_args: True,
            allow_empty_parameters=True,
        )

        stage_issues = [issue for issue in result.issues if issue.code == "stage_input_path"]
        self.assertEqual([issue.severity for issue in stage_issues], ["error"])
        self.assertFalse(result.ok)

    async def test_resampling_off_is_rejected_when_the_runtime_needs_even_timestamps(self) -> None:
        """Report at preflight what would otherwise stop the run when it is prepared."""
        spec = SysIdRunSpec()
        spec.simulation.engine = "newton"
        spec.simulation.newton.solver = "mujoco"
        spec.sampling.mode = "off"

        def codes(times: list[float]) -> set[str]:
            count = len(times)
            trajectory = TrajectoryDataset(
                times=np.asarray(times),
                positions=np.zeros((count, 1)),
                velocities=np.zeros((count, 1)),
                commands=np.zeros((count, 1)),
            )
            result = SysIdRunPreflight()
            _check_sampling(spec, result, trajectory=trajectory)
            return {issue.code for issue in result.errors}

        uneven = [0.0, 0.1, 0.25, 0.3, 0.4]
        self.assertEqual(codes(uneven), {"sampling_off_nonuniform_timestamps"})
        self.assertEqual(codes([0.0, 0.1, 0.2, 0.3, 0.4]), set())

        # Resampling fixes the grid, and the in-app engine does not need an even one.
        spec.sampling.mode = "auto"
        self.assertEqual(codes(uneven), set())
        spec.sampling.mode = "off"
        spec.simulation.engine = "isaac_sim"
        self.assertEqual(codes(uneven), set())

    async def test_sample_weights_must_fit_the_rollouts_they_weight(self) -> None:
        """Weights are applied per rollout sample, after segmenting and the rollout step limit."""
        count = 40
        trajectory = TrajectoryDataset(
            times=np.arange(count) * 0.02,
            positions=np.zeros((count, 1)),
            velocities=np.zeros((count, 1)),
            commands=np.zeros((count, 1)),
        )
        spec = SysIdRunSpec()
        spec.simulation.engine = "newton"
        spec.simulation.newton.solver = "mujoco"
        spec.sampling.mode = "off"
        spec.solver.max_rollout_steps = 25

        def messages(weight_count: int) -> list[str]:
            spec.residuals.sample_weights = [1.0] * weight_count
            result = SysIdRunPreflight()
            _check_residuals(spec, result, trajectory=trajectory)
            return [issue.message for issue in result.errors if issue.code == "residual_sample_weights"]

        # One value per raw sample does not fit a rollout the step limit shortens.
        self.assertEqual(len(messages(count)), 1)
        self.assertIn("25 samples", messages(count)[0])
        self.assertEqual(messages(25), [])

        # Rollouts of different lengths cannot share one list.
        spec.telemetry.chunks = [
            TelemetryChunkRunSpec(name="Train", role="train", start=0.0, end=0.38),
            TelemetryChunkRunSpec(name="Hold", role="validation", start=0.4, end=0.78),
        ]
        self.assertEqual(messages(20), [])
        spec.telemetry.chunks[1].end = 0.6
        self.assertIn("different lengths", messages(20)[0])

    async def test_preflight_rejects_nonfinite_trajectory_channels(self) -> None:
        """Protect callers that construct trajectory objects directly."""
        trajectory = TrajectoryDataset(
            times=np.asarray([0.0, 0.1]),
            positions=np.asarray([[0.0], [np.nan]]),
            velocities=np.zeros((2, 1)),
            commands=np.zeros((2, 1)),
        )
        result = SysIdRunPreflight()

        _check_telemetry(SysIdRunSpec(), result, trajectory=trajectory, source_exists_fn=lambda *_args: True)

        self.assertIn("telemetry_nonfinite", {issue.code for issue in result.errors})

    async def test_preflight_rejects_mismatched_shapes_and_nonmonotonic_time(self) -> None:
        """Validate hand-built trajectories as strictly as ingestion-built trajectories."""
        trajectory = TrajectoryDataset(
            times=np.asarray([0.0, 0.1, 0.05]),
            positions=np.zeros((3, 1)),
            velocities=np.zeros((2, 1)),
            commands=np.zeros((3, 1)),
            contact_forces=np.zeros((2, 3)),
        )
        result = SysIdRunPreflight()

        _check_telemetry(SysIdRunSpec(), result, trajectory=trajectory, source_exists_fn=lambda *_args: True)

        codes = {issue.code for issue in result.errors}
        self.assertIn("telemetry_shape", codes)
        self.assertIn("telemetry_time_order", codes)

    async def test_lerobot_preflight_reports_missing_pyarrow(self) -> None:
        """Surface the optional LeRobot reader dependency before loading data."""
        spec = SysIdRunSpec()
        spec.telemetry.source_type = "lerobot"
        spec.telemetry.source_path = "dataset"
        result = SysIdRunPreflight()

        with patch("isaacsim.robot_setup.sysid.host.preflight.importlib.util.find_spec", return_value=None):
            _check_telemetry(spec, result, trajectory=None, source_exists_fn=lambda *_args: True)

        self.assertIn("lerobot_pyarrow_missing", {issue.code for issue in result.errors})

    async def test_preflight_rejects_invalid_topic_mapping_file(self) -> None:
        """Validate topic mappings before the run reaches ingestion."""
        with tempfile.TemporaryDirectory(prefix="sysid_preflight_mapping_") as tmp_dir:
            root = Path(tmp_dir)
            source = root / "telemetry.mcap"
            source.write_bytes(b"")
            mapping = root / "topic_map.json"
            mapping.write_text(
                json.dumps({"position_topic": "/joint_states", "torque_sematic": "external"}),
                encoding="utf-8",
            )
            spec = SysIdRunSpec()
            spec.telemetry.source_type = "mcap"
            spec.telemetry.source_path = str(source)
            spec.telemetry.mapping_path = str(mapping)
            result = SysIdRunPreflight()

            _check_telemetry(spec, result, trajectory=None, source_exists_fn=None)

        self.assertIn("mapping_invalid", {issue.code for issue in result.errors})

    async def test_newton_usd_actuator_schema_validation_reports_all_structural_conflicts(self) -> None:
        """Report controller, target, duplicate-target, clamp, and unsupported-schema conflicts."""
        stage = _FakeActuatorStage(
            [
                _FakeActuatorPrim(
                    "/Robot/MultipleControllers",
                    ["NewtonPDControlAPI", "NewtonPIDControlAPI"],
                    ["/Robot/JointA"],
                ),
                _FakeActuatorPrim("/Robot/MissingTarget", ["NewtonPDControlAPI"], []),
                _FakeActuatorPrim("/Robot/FirstClaim", ["NewtonPDControlAPI"], ["/Robot/JointB"]),
                _FakeActuatorPrim("/Robot/SecondClaim", ["NewtonPIDControlAPI"], ["/Robot/JointB"]),
                _FakeActuatorPrim(
                    "/Robot/MultipleClamps",
                    ["NewtonPDControlAPI", "NewtonMaxEffortClampingAPI", "NewtonEffortSpeedClampingAPI"],
                    ["/Robot/JointC"],
                ),
                _FakeActuatorPrim(
                    "/Robot/UnsupportedClamp",
                    ["NewtonPositionBasedClampingAPI"],
                    [],
                ),
            ]
        )
        result = SysIdRunPreflight()

        _check_newton_usd_actuator_schemas(stage, result)

        codes = {issue.code for issue in result.errors}
        self.assertIn("newton_actuator_controller_schema", codes)
        self.assertIn("newton_actuator_target", codes)
        self.assertIn("newton_actuator_duplicate_target", codes)
        self.assertIn("newton_actuator_clamp_schema", codes)
        self.assertIn("newton_unsupported_usd_actuator_schema", codes)

    async def test_solver_fields_of_the_wrong_type_are_reported_not_raised(self) -> None:
        """A null, string, boolean, or out-of-range solver value becomes a preflight error."""
        fields = {
            "bo_initial_samples": (None, "8", True, 0, 1.5),
            "bo_candidate_count": (None, "8", True, 0),
            "bo_batch_size": (None, "8", True, 0),
            "gd_num_restarts": (None, "2", True, 0),
            "gd_learning_rate": (None, "0.1", True, 0.0, -1.0, float("nan")),
            "cma_population_size": ("8", True, 0, 2.5),
            "cma_batch_size": ("8", True, 0),
            "cma_seed": (None, "1", -1),
            "bo_seed": (None, -1),
            "gd_seed": (None, -1),
        }
        for name, values in fields.items():
            for value in values:
                with self.subTest(field=name, value=value):
                    spec = SysIdRunSpec()
                    setattr(spec.solver, name, value)
                    result = SysIdRunPreflight()

                    _check_solver(spec, result)

                    self.assertEqual([issue.code for issue in result.errors], [f"solver_{name}"])

        defaults = SysIdRunPreflight()
        _check_solver(SysIdRunSpec(), defaults)
        self.assertEqual(defaults.issues, [])
        explicit = SysIdRunSpec()
        explicit.solver.cma_population_size = 12
        explicit.solver.cma_batch_size = 4
        _check_solver(explicit, defaults)
        self.assertEqual(defaults.issues, [])

    async def test_parameter_indices_the_decoder_rejects_are_reported(self) -> None:
        """Preflight and the theta decoder agree on which joint and link indices are usable."""
        num_joints = 2
        trajectory = TrajectoryDataset(
            times=np.linspace(0.0, 1.0, 4),
            positions=np.zeros((4, num_joints), dtype=np.float32),
            velocities=np.zeros((4, num_joints), dtype=np.float32),
            commands=np.zeros((4, num_joints), dtype=np.float32),
        )
        # (parameter type, dof_index, link_index, component_index, expected error code or None)
        rows = [
            ("joint_stiffness", -1, -1, 0, "parameter_dof_index"),
            ("joint_stiffness", 0, -1, 0, None),
            ("joint_damping", 1, -1, 0, None),
            ("joint_friction", 2, -1, 0, "parameter_dof_index"),
            ("joint_armature", -1, -1, 0, "parameter_dof_index"),
            ("joint_limit_lower_scale", -1, -1, 0, "parameter_dof_index"),
            ("actuator_command_delay_seconds", -1, -1, 0, None),
            ("actuator_command_delay_seconds", 1, -1, 0, None),
            ("actuator_command_delay_seconds", 2, -1, 0, "parameter_dof_index"),
            ("actuator_command_delay_seconds", -2, -1, 0, "parameter_dof_index"),
            ("link_mass", -1, -1, 0, None),
            ("link_mass", -1, 0, 0, None),
            ("link_mass", -1, -2, 0, "parameter_link_index"),
            ("link_com_offset_x", -1, -3, 0, "parameter_link_index"),
            ("link_inertia_log_cholesky", -1, -1, 5, None),
            ("link_inertia_log_cholesky", -1, -1, 6, "parameter_component_index"),
        ]
        index_codes = {"parameter_dof_index", "parameter_link_index", "parameter_component_index", "parameter_index"}
        for param_type, dof_index, link_index, component_index, expected in rows:
            with self.subTest(param_type=param_type, dof_index=dof_index, link_index=link_index):
                item = ParameterRunSpec(
                    param_type=param_type,
                    dof_index=dof_index,
                    link_index=link_index,
                    component_index=component_index,
                    initial=1.0,
                    min=0.5,
                    max=1.5,
                )
                spec = SysIdRunSpec()
                spec.parameters.selected = [item]
                result = SysIdRunPreflight()

                _check_parameters(spec, result, trajectory=trajectory)

                codes = [issue.code for issue in result.errors if issue.code in index_codes]
                self.assertEqual(codes, [expected] if expected else [])
                decode = lambda: decode_theta_to_apply_state(num_joints, 1, [item.to_entry()], np.ones(1))  # noqa: E731
                if expected:
                    with self.assertRaises(ValueError):
                        decode()
                else:
                    decode()

    async def test_default_joint_parameter_row_is_reported_without_telemetry(self) -> None:
        """A row left at the default all-joints index fails preflight even before telemetry is loaded."""
        spec = SysIdRunSpec()
        spec.parameters.selected = [ParameterRunSpec(param_type="joint_damping", initial=1.0, min=0.5, max=1.5)]

        result = preflight_sysid_run_spec(spec)

        errors = [issue for issue in result.errors if issue.code == "parameter_dof_index"]
        self.assertEqual(len(errors), 1)
        self.assertEqual(errors[0].section, "parameters")
        self.assertIn("parameters.selected[0]", errors[0].message)

    async def test_link_and_joint_indices_are_checked_against_the_stage(self) -> None:
        """Without telemetry, the robot on the stage bounds joint and link indices."""
        from pxr import Usd, UsdPhysics

        stage = Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/Robot", "Xform")
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        for name in ("base", "link1"):
            UsdPhysics.RigidBodyAPI.Apply(stage.DefinePrim(f"/Robot/{name}", "Xform"))
        UsdPhysics.RevoluteJoint.Define(stage, "/Robot/joint1")
        spec = SysIdRunSpec()
        spec.simulation.robot_prim_path = "/Robot"

        def index_errors(**indices: int) -> list[str]:
            param_type = "link_mass" if "link_index" in indices else "joint_friction"
            spec.parameters.selected = [
                ParameterRunSpec(param_type=param_type, initial=1.0, min=0.5, max=1.5, **indices)
            ]
            result = SysIdRunPreflight()
            _check_parameters(spec, result, stage=stage)
            return [issue.code for issue in result.errors if issue.code.startswith("parameter_")]

        self.assertEqual(index_errors(link_index=1), [])
        self.assertEqual(index_errors(link_index=2), ["parameter_link_index"])
        self.assertEqual(index_errors(dof_index=0), [])
        self.assertEqual(index_errors(dof_index=1), ["parameter_dof_index"])

    async def test_parameter_rows_of_the_wrong_type_are_reported_not_raised(self) -> None:
        """Non-integer indices and non-numeric bounds become preflight errors."""
        spec = SysIdRunSpec()
        spec.parameters.selected = [
            ParameterRunSpec(param_type="joint_friction", dof_index="0", initial=1.0, min=0.5, max=1.5),
            ParameterRunSpec(param_type="joint_friction", dof_index=0, initial=1.0, min=None, max="2"),
        ]
        result = SysIdRunPreflight()

        _check_parameters(spec, result)

        self.assertEqual([issue.code for issue in result.errors], ["parameter_index", "parameter_bounds"])
