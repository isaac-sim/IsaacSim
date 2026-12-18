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

# ruff: noqa: ANN001, ANN202, D101, D102

"""End-to-end solve on a self-built pendulum with no mocked collaborator.

A sim-to-sim identification at the smallest useful scale: telemetry is rolled
out from a known drive-damping value on the standalone Newton MuJoCo engine,
written to CSV, and then identified by the production path (CSV ingest, run
controller, Newton MuJoCo bridge, Levenberg-Marquardt, run session, USD
authoring) starting from the value authored on the stage.
"""

from __future__ import annotations

import json
import math
import tempfile
from pathlib import Path

import numpy as np
import omni.kit.test
import torch
from isaacsim.robot_setup.sysid.contracts.actuator_compatibility import NEWTON_SOLVER_MUJOCO, SIMULATION_ENGINE_NEWTON
from isaacsim.robot_setup.sysid.execution import run_sysid
from isaacsim.robot_setup.sysid.run_spec import ParameterRunSpec, SysIdRunSpec
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

from ..calibration.optimizers.optimizer_config import OptimizerBackend
from ..contracts.trajectory import TrajectoryDataset
from ..host.controller import SysIdRunController
from ..host.preparation import build_parameter_space, optimizer_vectors
from ..host.session import SysIdRunResult

_ROBOT_PATH = "/World/Robot"
_JOINT_PATH = f"{_ROBOT_PATH}/joint"
_DAMPING_ATTR = "drive:angular:physics:damping"

_RATE_HZ = 100
_NUM_SAMPLES = 150
# Effective drive gains per radian; USD angular drives are authored per degree.
_STIFFNESS = 10.0
_AUTHORED_DAMPING = 0.5
_STIFFNESS_ATTR_VALUE = _STIFFNESS * math.pi / 180.0
_DAMPING_ATTR_VALUE = _AUTHORED_DAMPING * math.pi / 180.0

# The identified parameter is a scale on the authored drive damping. The stage
# authors scale 1; the telemetry is generated at _TRUE_SCALE.
_SEED_SCALE = 1.0
_TRUE_SCALE = 1.8
_SCALE_BOUNDS = (0.2, 5.0)
_MAX_ITERATIONS = 8
# Seeded sensor noise, so the optimum is a noisy fit rather than an exact replay.
_NOISE_SEED = 7
_POSITION_NOISE = 1.0e-3
_VELOCITY_NOISE = 1.0e-2


def _author_pendulum(directory: Path) -> tuple[Usd.Stage, Sdf.Layer, Sdf.Layer]:
    """Author a fixed-base pendulum asset and a scene that composes it under a tuning layer.

    The scene root layer sublayers an empty ``tuning.usda`` over ``robot.usda``,
    so a write can be steered to a layer that is neither the root nor the asset.

    Args:
        directory: Directory receiving the three layers.

    Returns:
        The opened scene stage, the tuning layer, and the robot asset layer.
    """
    robot_path = directory / "robot.usda"
    robot_stage = Usd.Stage.CreateNew(str(robot_path))
    UsdGeom.SetStageUpAxis(robot_stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(robot_stage, 1.0)
    robot_stage.SetDefaultPrim(UsdGeom.Xform.Define(robot_stage, "/World").GetPrim())

    scene = UsdPhysics.Scene.Define(robot_stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr((0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr(9.81)
    # The standalone Newton rollout steps at the rate the stage authors for Newton.
    scene.GetPrim().CreateAttribute("newton:timeStepsPerSecond", Sdf.ValueTypeNames.Int).Set(_RATE_HZ)

    robot = UsdGeom.Xform.Define(robot_stage, _ROBOT_PATH).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(robot)
    base = UsdGeom.Xform.Define(robot_stage, f"{_ROBOT_PATH}/base").GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    base_mass = UsdPhysics.MassAPI.Apply(base)
    base_mass.CreateMassAttr(1.0)
    base_mass.CreateDiagonalInertiaAttr((0.01, 0.01, 0.01))
    UsdPhysics.FixedJoint.Define(robot_stage, f"{_ROBOT_PATH}/root_joint").CreateBody1Rel().SetTargets([base.GetPath()])
    link = UsdGeom.Xform.Define(robot_stage, f"{_ROBOT_PATH}/link").GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(link)
    mass = UsdPhysics.MassAPI.Apply(link)
    mass.CreateMassAttr(1.0)
    mass.CreateCenterOfMassAttr((0.0, 0.0, -0.2))
    mass.CreateDiagonalInertiaAttr((0.01, 0.01, 0.01))

    joint = UsdPhysics.RevoluteJoint.Define(robot_stage, _JOINT_PATH)
    joint.CreateAxisAttr("Y")
    joint.CreateBody0Rel().SetTargets([base.GetPath()])
    joint.CreateBody1Rel().SetTargets([link.GetPath()])
    joint.CreateLocalPos0Attr((0.0, 0.0, 0.0))
    joint.CreateLocalPos1Attr((0.0, 0.0, 0.0))
    joint.CreateLowerLimitAttr(-170.0)
    joint.CreateUpperLimitAttr(170.0)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(_STIFFNESS_ATTR_VALUE)
    drive.CreateDampingAttr(_DAMPING_ATTR_VALUE)
    drive.CreateMaxForceAttr(100.0)
    robot_stage.GetRootLayer().Save()
    del robot_stage

    tuning_layer = Sdf.Layer.CreateNew(str(directory / "tuning.usda"))
    tuning_layer.Save()
    scene_layer = Sdf.Layer.CreateNew(str(directory / "scene.usda"))
    scene_layer.subLayerPaths = ["./tuning.usda", "./robot.usda"]
    scene_layer.Save()

    stage = Usd.Stage.Open(scene_layer)
    return stage, tuning_layer, Sdf.Layer.FindOrOpen(str(robot_path))


def _command_trajectory() -> TrajectoryDataset:
    """Two-tone position command that excites the damped response from rest.

    Returns:
        Trajectory holding the commands and a resting initial state.
    """
    times = np.arange(_NUM_SAMPLES, dtype=np.float64) / _RATE_HZ
    commands = 0.5 * np.sin(2.0 * np.pi * 1.0 * times) + 0.3 * np.sin(2.0 * np.pi * 2.3 * times)
    zeros = np.zeros((_NUM_SAMPLES, 1), dtype=np.float64)
    return TrajectoryDataset(times=times, positions=zeros, velocities=zeros.copy(), commands=commands[:, None])


def _run_spec(*, apply_to_usd: bool, telemetry_csv: str = "", mapping_json: str = "", provenance_path: str = ""):
    spec = SysIdRunSpec()
    spec.telemetry.source_path = telemetry_csv
    spec.telemetry.mapping_path = mapping_json
    spec.simulation.engine = SIMULATION_ENGINE_NEWTON
    spec.simulation.robot_prim_path = _ROBOT_PATH
    spec.simulation.newton.solver = NEWTON_SOLVER_MUJOCO
    spec.simulation.newton.device = "cpu"
    spec.parameters.selected = [
        ParameterRunSpec(
            param_type="joint_damping",
            dof_index=0,
            initial=_SEED_SCALE,
            min=_SCALE_BOUNDS[0],
            max=_SCALE_BOUNDS[1],
        )
    ]
    spec.solver.optimizer = OptimizerBackend.LEVENBERG_MARQUARDT.value
    spec.solver.max_iterations = _MAX_ITERATIONS
    spec.solver.max_rollout_steps = _NUM_SAMPLES
    spec.outputs.apply_parameters_to_usd = apply_to_usd
    spec.outputs.write_usd_provenance = apply_to_usd
    spec.outputs.export_provenance_sidecar = bool(provenance_path)
    spec.outputs.provenance_path = provenance_path
    return spec


async def _record_truth_telemetry(stage: Usd.Stage, directory: Path) -> tuple[str, str]:
    """Roll the pendulum out at the true damping and save the result as CSV telemetry.

    Args:
        stage: Stage holding the pendulum at its authored (seed) damping.
        directory: Directory receiving the CSV and its column mapping.

    Returns:
        Paths of the telemetry CSV and the column-mapping JSON.
    """
    spec = _run_spec(apply_to_usd=False)
    source = _command_trajectory()
    parameter_space, link_paths, joint_paths = build_parameter_space(spec, stage, source)
    entries, _initial, _lower, _upper = optimizer_vectors(spec)
    bridge = SysIdRunController(spec)._create_bridge(
        stage=stage,
        parameter_space=parameter_space,
        link_paths=link_paths,
        joint_paths=joint_paths,
        residual_cfg=spec.residuals.to_config(),
    )
    try:
        bridge.set_trajectory(source)
        result = await bridge.run_rollout_async(
            torch.tensor([[_TRUE_SCALE]], dtype=torch.float32),
            entries,
            torch.as_tensor(source.commands, dtype=torch.float32),
            _NUM_SAMPLES,
        )
        positions = result.positions[0].detach().cpu().numpy().astype(np.float64)
        velocities = result.velocities[0].detach().cpu().numpy().astype(np.float64)
    finally:
        bridge.cleanup(remove_clones=True)
    if positions.shape != (_NUM_SAMPLES, 1) or not np.all(np.isfinite(positions)):
        raise RuntimeError(f"Truth rollout is unusable: shape {positions.shape}.")
    rng = np.random.default_rng(_NOISE_SEED)
    positions = positions + rng.normal(0.0, _POSITION_NOISE, positions.shape)
    velocities = velocities + rng.normal(0.0, _VELOCITY_NOISE, velocities.shape)

    csv_path = directory / "telemetry.csv"
    matrix = np.column_stack([source.times, positions[:, 0], velocities[:, 0], source.commands[:, 0]])
    np.savetxt(csv_path, matrix, delimiter=",", header="time,position_0,velocity_0,command_0", comments="", fmt="%.15g")
    mapping_path = directory / "column_map.json"
    mapping_path.write_text(
        json.dumps(
            {
                "time_column": "time",
                "position_columns": ["position_0"],
                "velocity_columns": ["velocity_0"],
                "command_columns": ["command_0"],
                "joint_names": ["joint"],
            }
        ),
        encoding="utf-8",
    )
    return str(csv_path), str(mapping_path)


class EndToEndSolveTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix="sysid_e2e_")
        self._dir = Path(self._tmp.name)
        self._stage, self._tuning_layer, self._robot_layer = _author_pendulum(self._dir)
        self._csv, self._mapping = await _record_truth_telemetry(self._stage, self._dir)

    async def tearDown(self) -> None:
        self._stage = None
        self._tuning_layer = None
        self._robot_layer = None
        self._tmp.cleanup()

    def _layer_contents(self) -> dict[str, str]:
        return {
            "root": self._stage.GetRootLayer().ExportToString(),
            "tuning": self._tuning_layer.ExportToString(),
            "robot": self._robot_layer.ExportToString(),
            "session": self._stage.GetSessionLayer().ExportToString(),
        }

    async def _solve(self, spec: SysIdRunSpec) -> tuple[SysIdRunResult, list]:
        controller = SysIdRunController(spec)
        trajectory = controller.load_trajectory()
        prepared = controller.prepare(self._stage, trajectory=trajectory, timeline_playing=None)
        self.assertEqual(prepared.resolved_backend, OptimizerBackend.LEVENBERG_MARQUARDT)
        self.assertEqual(type(prepared.bridge).__name__, "NewtonSysIdBridge")
        self.assertEqual(prepared.joint_paths, [_JOINT_PATH])
        statuses: list = []
        result = await run_sysid(spec, on_iteration=statuses.append, prepared_run=prepared)
        return result, statuses

    def _assert_identified(self, result: SysIdRunResult, statuses: list) -> float:
        self.assertTrue(statuses, msg="the optimizer reported no iteration")
        # The first status is the first accepted step, so the launch cost is not in the stream.
        reported = [float(status.cost) for status in statuses if status.accepted]
        self.assertGreater(len(reported), 1)
        self.assertEqual(reported, sorted(reported, reverse=True), msg=f"accepted costs rose: {reported}")
        final_cost = float(result.selected_status.cost)
        self.assertTrue(result.selected_status.accepted)
        self.assertEqual(final_cost, reported[-1])
        self.assertLess(final_cost, 0.01 * reported[0], msg=f"cost {reported[0]} -> {final_cost}")

        # The replay of the authored and the identified values on the training data agrees.
        self.assertEqual(result.validation_artifact_source, "training_chunks_fallback")
        self.assertEqual(len(result.untuned_validation_metrics), 1)
        self.assertEqual(len(result.tuned_validation_metrics), 1)
        untuned, tuned = result.untuned_validation_metrics[0], result.tuned_validation_metrics[0]
        self.assertLess(tuned.cost, 0.01 * untuned.cost, msg=f"replay cost {untuned.cost} -> {tuned.cost}")
        self.assertLess(tuned.position_rmse, 0.2 * untuned.position_rmse)
        self.assertLess(tuned.velocity_rmse, 0.4 * untuned.velocity_rmse)
        self.assertGreater(untuned.cost, reported[0])

        # The post-solve sensitivity analysis ran on the same evaluator.
        confidence = result.parameter_confidence.get("entries", [])
        self.assertEqual([entry["param_type"] for entry in confidence], ["joint_damping"])
        self.assertGreater(confidence[0]["cost_minus"], confidence[0]["cost_baseline"])
        self.assertGreater(confidence[0]["cost_plus"], confidence[0]["cost_baseline"])

        identified = float(result.selected_status.theta[0])
        self.assertLess(
            abs(identified - _TRUE_SCALE),
            0.1 * abs(_SEED_SCALE - _TRUE_SCALE),
            msg=f"identified damping scale {identified}, truth {_TRUE_SCALE}, seed {_SEED_SCALE}",
        )
        return identified

    async def test_solve_identifies_damping_and_writes_it_to_the_targeted_layer(self) -> None:
        provenance_path = str(self._dir / "provenance.json")
        spec = _run_spec(
            apply_to_usd=True,
            telemetry_csv=self._csv,
            mapping_json=self._mapping,
            provenance_path=provenance_path,
        )
        before = self._layer_contents()

        with Usd.EditContext(self._stage, self._tuning_layer):
            result, statuses = await self._solve(spec)

        identified = self._assert_identified(result, statuses)
        self.assertTrue(result.parameters_written)

        # The accepted value is authored as an override in the targeted layer only.
        joint_spec = self._tuning_layer.GetPrimAtPath(_JOINT_PATH)
        self.assertIsNotNone(joint_spec, msg="the joint has no opinion in the targeted layer")
        self.assertIn(_DAMPING_ATTR, joint_spec.attributes)
        authored = float(joint_spec.attributes[_DAMPING_ATTR].default)
        self.assertAlmostEqual(authored / _DAMPING_ATTR_VALUE, identified, delta=1e-4 * identified)
        after = self._layer_contents()
        self.assertEqual(after["root"], before["root"])
        self.assertEqual(after["robot"], before["robot"])
        self.assertEqual(after["session"], before["session"])
        self.assertEqual(
            float(self._robot_layer.GetPrimAtPath(_JOINT_PATH).attributes[_DAMPING_ATTR].default),
            np.float32(_DAMPING_ATTR_VALUE),
        )

        # The composed stage resolves the identified value, near the truth.
        composed = float(self._stage.GetPrimAtPath(_JOINT_PATH).GetAttribute(_DAMPING_ATTR).Get())
        self.assertAlmostEqual(composed, authored)
        self.assertAlmostEqual(composed / _DAMPING_ATTR_VALUE, _TRUE_SCALE, delta=0.08)

        # Provenance is recorded alongside, on the robot prim and in the sidecar.
        robot_spec = self._tuning_layer.GetPrimAtPath(_ROBOT_PATH)
        self.assertIsNotNone(robot_spec)
        self.assertAlmostEqual(
            float(robot_spec.attributes["isaac:sysid:finalCost"].default), float(result.selected_status.cost)
        )
        self.assertEqual(result.provenance_path, provenance_path)
        self.assertTrue(Path(provenance_path).is_file())
        self.assertEqual(self._stage.GetEditTarget().GetLayer(), self._stage.GetRootLayer())

    async def test_solve_with_writeback_disabled_leaves_the_stage_unchanged(self) -> None:
        spec = _run_spec(apply_to_usd=False, telemetry_csv=self._csv, mapping_json=self._mapping)
        before = self._layer_contents()

        with Usd.EditContext(self._stage, self._tuning_layer):
            result, statuses = await self._solve(spec)

        self._assert_identified(result, statuses)
        self.assertFalse(result.parameters_written)
        self.assertEqual(result.provenance_path, "")
        self.assertEqual(self._layer_contents(), before)
        self.assertTrue(self._tuning_layer.empty)
        composed = float(self._stage.GetPrimAtPath(_JOINT_PATH).GetAttribute(_DAMPING_ATTR).Get())
        self.assertEqual(composed, np.float32(_DAMPING_ATTR_VALUE))
