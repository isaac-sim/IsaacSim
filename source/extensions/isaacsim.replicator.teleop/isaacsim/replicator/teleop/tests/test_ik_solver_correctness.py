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

"""Numerical regression tests for bounded IK and effective solver tuning."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import patch

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import omni.kit.test
import omni.usd
import warp as wp
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.replicator.teleop import CoordinateSystem, IKMethod, IKSolverType, RobotIKController, TeleopManager
from isaacsim.replicator.teleop.controllers._utils import ema_blend, quat_error_wxyz, read_link_origin_jacobian
from isaacsim.replicator.teleop.controllers.lm_ik import LMIKController, _linearize_pose_error
from isaacsim.replicator.teleop.controllers.position_ik import PositionBasedIKController, _differential_ik
from isaacsim.replicator.teleop.controllers.timing import IKTiming
from isaacsim.replicator.teleop.controllers.velocity_ik import VelocityBasedIKController
from pxr import Gf, UsdGeom, UsdPhysics


def _array(value: np.ndarray) -> SimpleNamespace:
    return SimpleNamespace(numpy=lambda: np.asarray(value))


def _rz(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _planar(q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    a, b = q
    position = np.array([np.cos(a) + np.cos(a + b), np.sin(a) + np.sin(a + b), 0.0])
    jacobian = np.zeros((6, 2))
    jacobian[:2] = [[-np.sin(a) - np.sin(a + b), -np.sin(a + b)], [np.cos(a) + np.cos(a + b), np.cos(a + b)]]
    jacobian[5] = 1.0
    return position, _rz(a + b), jacobian


def _linear(q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    return np.asarray(q), np.eye(3), np.vstack((np.eye(3), np.zeros((3, 3))))


class _Robot:
    def __init__(self, model: object, q: tuple, lower: float = -np.pi, upper: float = np.pi) -> None:
        self.model = model
        self.q = np.asarray(q, dtype=np.float64)
        self.num_dofs = len(q)
        self.lower = np.full(len(q), lower)
        self.upper = np.full(len(q), upper)
        self.limits_available = True
        self.jacobian_bias = 0.0

    def get_dof_positions(self) -> SimpleNamespace:
        """Read the fixture joint state."""
        return _array(self.q[None, :])

    def get_dof_limits(self) -> tuple:
        """Read real fixture bounds or simulate an unavailable limit read."""
        if not self.limits_available:
            raise RuntimeError("test joint limits unavailable")
        return _array(self.lower[None, :]), _array(self.upper[None, :])

    def get_link_coms(self, *, link_indices: list) -> tuple:
        """Return the fixture's zero local COM offsets."""
        return _array(np.zeros((1, 1, 3))), _array(np.array([[[1.0, 0.0, 0.0, 0.0]]]))

    def get_jacobian_matrices(self) -> SimpleNamespace:
        """Read the independent measured Jacobian."""
        return _array((self.model(self.q)[2] + self.jacobian_bias)[None, None, :, :])

    def get_world_poses(self) -> tuple:
        """Read the fixture end-effector pose."""
        position, rotation, _jacobian = self.model(self.q)
        quat = transform_utils.rotation_matrix_to_quaternion(rotation, dtype=wp.float64, device="cpu").numpy()
        return _array(position[None, :]), _array(quat.reshape(1, 4))


def _lm(robot: _Robot, **kwargs: object) -> LMIKController:
    return LMIKController(robot, robot, 1, robot.num_dofs, forward_kinematics=robot.model, **kwargs)


class TestIKSolverCorrectness(omni.kit.test.AsyncTestCase):
    """Check numerical outcomes independently of UI callbacks and physics drives."""

    async def test_jacobian_is_shifted_from_com_to_link_origin(self) -> None:
        """A rotated local COM offset must not masquerade as link-origin motion."""
        raw = np.zeros((1, 1, 6, 1))
        raw[0, 0, 0, 0] = -0.2
        raw[0, 0, 5, 0] = 1.0
        robot = SimpleNamespace(
            num_dofs=1,
            get_jacobian_matrices=lambda: _array(raw),
            get_link_coms=lambda **_kwargs: (_array(np.array([[[0.2, 0.0, 0.0]]])), None),
        )
        quat = np.array([[np.cos(np.pi / 4), 0.0, 0.0, np.sin(np.pi / 4)]])
        result, offset = read_link_origin_jacobian(robot, 1, np.array([0]), quat)
        np.testing.assert_allclose(result[0, :3, 0], np.zeros(3), atol=1e-8)
        self.assertEqual(result[0, 5, 0], 1.0)
        np.testing.assert_array_equal(raw[0, 0, 0], [-0.2])
        np.testing.assert_array_equal(offset, [[0.2, 0.0, 0.0]])

    async def test_rotation_error_is_full_angle_and_quaternion_sign_invariant(self) -> None:
        """Rotation error is full angle and quaternion sign invariant."""
        identity = np.array([[1.0, 0.0, 0.0, 0.0]])
        for angle in (1e-7, np.pi / 2, np.pi):
            goal = np.array([[np.cos(angle / 2), 0.0, 0.0, np.sin(angle / 2)]])
            expected = np.array([[0.0, 0.0, angle]])
            np.testing.assert_allclose(quat_error_wxyz(goal, identity), expected, atol=1e-10)
            np.testing.assert_allclose(quat_error_wxyz(-goal, identity), expected, atol=1e-10)
        exact_pi = np.array([[0.0, 0.0, 0.0, -1.0]])
        np.testing.assert_allclose(quat_error_wxyz(exact_pi, identity), [[0, 0, np.pi]])

    async def test_quaternion_filter_handles_antipodal_samples_and_normalizes_each_batch(self) -> None:
        """Quaternion filter handles antipodal samples and normalizes each batch."""
        current = np.array([[1.0, 0, 0, 0], [0, 0, 0, 1.0]])
        blended = ema_blend(current, -current, 0.5, normalize=True)
        np.testing.assert_allclose(blended, current)
        np.testing.assert_allclose(np.linalg.norm(blended, axis=-1), [1.0, 1.0])

    async def test_lm_recomputes_nonlinear_poses_and_reaches_a_curved_chain_target(self) -> None:
        """Lm recomputes nonlinear poses and reaches a curved chain target."""
        robot = _Robot(_planar, (0.3, 0.6))
        solver = _lm(robot, max_iters=50)
        target = _planar(np.array([1.2, -0.8]))[0]
        solver.set_target(tuple(target), None, dt=1 / 60)
        command = solver.compute(dt=1 / 60)
        self.assertIsNotNone(command)
        np.testing.assert_allclose(_planar(command)[0], target, atol=1e-4)
        self.assertTrue(solver.converged)
        self.assertTrue(solver.solution_valid)
        self.assertGreater(solver.iterations, 1)
        np.testing.assert_array_equal(robot.q, [0.3, 0.6])

    async def test_lm_joint_step_cap_and_hard_limits_do_not_report_false_convergence(self) -> None:
        """Lm joint step cap and hard limits do not report false convergence."""
        robot = _Robot(_linear, (0, 0, 0), lower=-0.2, upper=0.2)
        solver = _lm(robot, timing=IKTiming(max_joint_speed=3.0))
        solver.set_target((1, 0, 0), None, dt=1 / 60)
        command = solver.compute(dt=1 / 60)
        np.testing.assert_allclose(command, [0.05, 0, 0], atol=1e-8)
        self.assertFalse(solver.converged)
        self.assertAlmostEqual(solver.residual_norm, 0.95)
        solver.timing.max_joint_speed = 0
        command = solver.compute(dt=1 / 60)
        np.testing.assert_allclose(command, [0.2, 0, 0], atol=1e-8)
        self.assertFalse(solver.converged)
        self.assertAlmostEqual(solver.residual_norm, 0.8)

    async def test_lm_damping_and_scale_change_the_next_command(self) -> None:
        """Lm damping and scale change the next command."""
        robot = _Robot(_linear, (0, 0, 0))
        solver = _lm(robot, max_iters=1, damping=0.1)
        solver.set_target((1, 0, 0), None, dt=1 / 60)
        low_damping = solver.compute(dt=1 / 60)[0]
        solver.damping = 2.0
        high_damping = solver.compute(dt=1 / 60)[0]
        self.assertLess(high_damping, low_damping)
        solver.scale = 0.25
        self.assertAlmostEqual(solver.compute(dt=1 / 60)[0], 0.25 * high_damping)
        solver.scale = 0.0
        np.testing.assert_allclose(solver.compute(dt=1 / 60), robot.q)

    async def test_lm_solves_an_exact_half_turn(self) -> None:
        """Lm solves an exact half turn."""

        def hinge(q: np.ndarray) -> tuple:
            """Hinge."""
            jacobian = np.zeros((6, 1))
            jacobian[5, 0] = 1.0
            return np.zeros(3), _rz(q[0]), jacobian

        robot = _Robot(hinge, (0,))
        solver = _lm(robot)
        solver.set_target((0, 0, 0), (0, 0, 1, 0), dt=1 / 60)
        command = solver.compute(dt=1 / 60)
        self.assertIsNotNone(command)
        self.assertAlmostEqual(abs(command[0]), np.pi, places=3)
        self.assertTrue(solver.converged)

    async def test_lm_refuses_missing_limits_or_disagreeing_model(self) -> None:
        """Lm refuses missing limits or disagreeing model."""
        robot = _Robot(_linear, (0, 0, 0))
        robot.limits_available = False
        solver = _lm(robot)
        solver.set_target((1, 0, 0), None, dt=1 / 60)
        self.assertIsNone(solver.compute(dt=1 / 60))
        self.assertFalse(solver.reachable)
        robot.limits_available = True
        robot.jacobian_bias = 0.1
        self.assertIsNone(solver.compute(dt=1 / 60))
        self.assertFalse(solver.solution_valid)
        robot.jacobian_bias = 0
        self.assertIsNotNone(solver.compute(dt=1 / 60))

    async def test_lm_model_refusal_is_logged_once_while_its_measurements_change(self) -> None:
        """Repeat the refusal warning only for a different failure, not for every new measurement."""
        robot = _Robot(_linear, (0, 0, 0))
        solver = _lm(robot)
        solver.set_target((1, 0, 0), None, dt=1 / 60)
        with patch("isaacsim.replicator.teleop.controllers.lm_ik.carb.log_warn") as warn:
            for bias in (0.1, 0.2, 0.3):
                robot.jacobian_bias = bias
                self.assertIsNone(solver.compute(dt=1 / 60))
            self.assertEqual(warn.call_count, 1)
            robot.limits_available = False
            solver._lo = solver._hi = None
            self.assertIsNone(solver.compute(dt=1 / 60))
            self.assertEqual(warn.call_count, 2)

    async def test_lm_singular_model_returns_finite_hold_without_claiming_convergence(self) -> None:
        """Lm singular model returns finite hold without claiming convergence."""

        def singular(q: np.ndarray) -> tuple:
            """Singular."""
            return np.zeros(3), np.eye(3), np.zeros((6, len(q)))

        robot = _Robot(singular, (0, 0))
        solver = _lm(robot)
        solver.set_target((1, 0, 0), None, dt=1 / 60)
        np.testing.assert_allclose(solver.compute(dt=1 / 60), robot.q)
        self.assertFalse(solver.converged)
        self.assertTrue(solver.solution_valid)

    async def test_rotation_residual_linearization_matches_finite_differences(self) -> None:
        """Rotation residual linearization matches finite differences."""
        q = np.array([0.7, -0.4, 0.6])
        goal = (
            transform_utils.euler_angles_to_quaternion(np.array([0.4, 1.4, -0.5]), dtype=wp.float64, device="cpu")
            .numpy()
            .reshape(1, 4)
        )

        def model(values: np.ndarray) -> tuple:
            """Model."""
            rz = _rz(values[0])
            cy, sy = np.cos(values[1]), np.sin(values[1])
            cx, sx = np.cos(values[2]), np.sin(values[2])
            ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
            axes = np.column_stack(([0, 0, 1], rz @ np.array([0, 1, 0]), rz @ ry @ np.array([1, 0, 0])))
            quat = transform_utils.rotation_matrix_to_quaternion(rz @ ry @ rx, dtype=wp.float64, device="cpu").numpy()
            error = np.r_[np.zeros(3), quat_error_wxyz(goal, quat.reshape(1, 4))[0]]
            return error, np.vstack((np.zeros((3, 3)), axes))

        error, geometric = model(q)
        analytic = _linearize_pose_error(error, geometric)
        for column in range(3):
            step = np.eye(3)[column] * 1e-6
            numeric = (model(q + step)[0] - model(q - step)[0]) / (2e-6)
            np.testing.assert_allclose(-analytic[:, column], numeric, atol=1e-5)

    async def test_position_only_differential_ik_does_not_constrain_rotation(self) -> None:
        """Position only differential ik does not constrain rotation."""
        jacobian = np.zeros((1, 6, 2))
        jacobian[0, 0, :] = [1, 1]
        jacobian[0, 5, :] = [1, 1]
        delta = _differential_ik(
            jacobian, np.zeros((1, 3)), np.array([[1, 0, 0, 0]]), np.array([[1, 0, 0]]), method="pseudoinverse"
        )
        np.testing.assert_allclose(delta, [[0.5, 0.5]])

    async def test_velocity_filter_is_effective_and_svd_supports_non_square_jacobians(self) -> None:
        """Velocity filter is effective and svd supports non square jacobians."""
        robot = _Robot(_planar, (0.3, 0.6))
        solver = VelocityBasedIKController(
            robot,
            robot,
            1,
            2,
            method="singular-value-decomposition",
            timing=IKTiming(smoothing_time=(1 / 60) / np.log(2)),
        )
        solver.set_target((0, 0, 0), None, dt=1 / 60)
        solver.set_target((2, 0, 0), None, dt=1 / 60)
        np.testing.assert_allclose(solver._goal_position, [[1, 0, 0]])
        command = solver.compute(dt=1 / 60)
        self.assertIsNotNone(command)
        self.assertEqual(command.shape, (2,))
        self.assertTrue(np.all(np.isfinite(command)))

    async def test_differential_solvers_respect_limits_and_reject_nonfinite_state(self) -> None:
        """Differential solvers respect limits and reject nonfinite state."""
        for cls in (PositionBasedIKController, VelocityBasedIKController):
            robot = _Robot(_linear, (0, 0, 0), lower=-0.05, upper=0.05)
            solver = cls(robot, robot, 1, 3, method="damped-least-squares", timing=IKTiming(max_joint_speed=1.2))
            solver.set_target((10, 0, 0), None, dt=1 / 60)
            command = solver.compute(dt=1 / 60)
            self.assertTrue(np.all(np.abs(command) <= 0.02000001))
            self.assertTrue(solver.solution_valid)
            robot.q[0] = float("nan")
            self.assertIsNone(solver.compute(dt=1 / 60))
            self.assertFalse(solver.reachable)

    async def test_joint_limits_refresh_after_a_physics_reset(self) -> None:
        """A new physics lifecycle must not reuse the previous joint bounds."""
        for cls in (PositionBasedIKController, VelocityBasedIKController, LMIKController):
            robot = _Robot(_linear, (0, 0, 0))
            solver = _lm(robot) if cls is LMIKController else cls(robot, robot, 1, 3)
            solver.set_target((1, 0, 0), None, dt=1 / 60)
            self.assertIsNotNone(solver.compute(dt=1 / 60))
            robot.upper[:] = 0.001
            solver.reset()
            solver.set_target((1, 0, 0), None, dt=1 / 60)
            self.assertLessEqual(float(solver.compute(dt=1 / 60)[0]), 0.00100001)

    async def test_controller_tuning_reaches_running_solvers_and_exposes_capabilities(self) -> None:
        """Controller tuning reaches running solvers and exposes capabilities."""
        controller = RobotIKController()
        self.assertFalse(controller.is_solution_valid("left"))
        self.assertFalse(controller.is_reachable("left"))
        robot = _Robot(_linear, (0, 0, 0))
        arm = controller._arm("left")
        arm.ctrl = PositionBasedIKController(robot, robot, 1, 3)
        controller.set_scale("left", 0.3)
        controller.set_damping("left", 0.7)
        self.assertEqual(arm.ctrl.scale, 0.3)
        self.assertEqual(arm.ctrl.damping, 0.7)
        controller.set_ik_method("left", IKMethod.SVD)
        self.assertNotIn("damping", controller.get_supported_settings("left"))
        controller.set_ik_method("left", IKMethod.DAMPED_LEAST_SQUARES)
        self.assertIn("damping", controller.get_supported_settings("left"))
        arm.solver_type = IKSolverType.LEVENBERG_MARQUARDT
        arm.ctrl = _lm(robot)
        controller.set_scale("left", 0.4)
        controller.set_damping("left", 0.8)
        self.assertEqual(arm.ctrl.scale, 0.4)
        self.assertEqual(arm.ctrl.damping, 0.8)
        self.assertNotIn("gain", controller.get_supported_settings("left"))
        arm.solver_type = IKSolverType.VELOCITY_BASED
        arm.ctrl = VelocityBasedIKController(robot, robot, 1, 3)
        controller.set_target_smoothing_time("left", 0.1)
        self.assertEqual(arm.ctrl.timing.smoothing_time, 0.1)
        self.assertNotIn("scale", controller.get_supported_settings("left"))
        # Capability metadata does not require the optional PINK backend to be installed.
        with patch.object(controller, "get_solver_availability", return_value=(True, "")):
            switched, message = controller.set_solver_type("left", IKSolverType.PINK)
        self.assertTrue(switched, message)
        self.assertIn("pink_response_rate", controller.get_supported_settings("left"))
        self.assertNotIn("pink_task_gain", controller.get_supported_settings("left"))
        for setter in (controller.set_scale, controller.set_damping):
            with self.assertRaises(ValueError):
                setter("left", float("nan"))

    async def test_unavailable_solver_preserves_active_solver_and_capabilities(self) -> None:
        """An unavailable optional backend must leave the current solver usable."""
        controller = RobotIKController()
        switched, message = controller.set_solver_type("left", IKSolverType.VELOCITY_BASED)
        self.assertTrue(switched, message)
        arm = controller._arm("left")
        robot = _Robot(_linear, (0, 0, 0))
        arm.ctrl = VelocityBasedIKController(robot, robot, 1, 3)
        previous_ctrl = arm.ctrl
        previous_settings = controller.get_supported_settings("left")
        reason = "PINK backend is unavailable"
        with patch.object(controller, "get_solver_availability", return_value=(False, reason)):
            switched, message = controller.set_solver_type("left", IKSolverType.PINK)
        self.assertFalse(switched)
        self.assertEqual(message, reason)
        self.assertEqual(controller.get_solver_type("left"), IKSolverType.VELOCITY_BASED)
        self.assertIs(arm.ctrl, previous_ctrl)
        self.assertEqual(controller.get_supported_settings("left"), previous_settings)


class TestIKNonlinearPhysics(omni.kit.test.AsyncTestCase):
    """Compare authored-chain LM with real PhysX poses on a rotated, offset arm."""

    async def setUp(self) -> None:
        """Build a fixed-base two-joint PhysX fixture."""
        await stage_utils.create_new_stage_async()
        stage = omni.usd.get_context().get_stage()
        scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        scene.CreateGravityMagnitudeAttr(0.0)
        root = UsdGeom.Xform.Define(stage, "/World/IKRobot")
        root.AddTranslateOp().Set(Gf.Vec3d(0.2, 0.3, 0.1))
        root.AddRotateZOp().Set(30.0)
        for name, distance in (("base", 0.0), ("link1", 0.5), ("tool", 1.0)):
            body = UsdGeom.Cube.Define(stage, f"/World/IKRobot/{name}")
            body.CreateSizeAttr(0.1)
            body.AddTranslateOp().Set(Gf.Vec3d(distance, 0.0, 0.0))
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(1.0)
        for name, parent, child, parent_offset in (("shoulder", "base", "link1", 0.0), ("elbow", "link1", "tool", 0.0)):
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"/World/IKRobot/{name}")
            joint.CreateBody0Rel().SetTargets([f"/World/IKRobot/{parent}"])
            joint.CreateBody1Rel().SetTargets([f"/World/IKRobot/{child}"])
            joint.CreateLocalPos0Attr(Gf.Vec3f(parent_offset, 0.0, 0.0))
            joint.CreateLocalPos1Attr(Gf.Vec3f(-0.5, 0.0, 0.0))
            joint.CreateAxisAttr("Z")
            joint.CreateLowerLimitAttr(-170.0)
            joint.CreateUpperLimitAttr(170.0)
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(3000.0)
            drive.CreateDampingAttr(120.0)
            drive.CreateMaxForceAttr(1000.0)
        anchor = UsdPhysics.FixedJoint.Define(stage, "/World/IKRobot/anchor")
        anchor.CreateBody1Rel().SetTargets(["/World/IKRobot/base"])
        anchor.CreateLocalPos0Attr(Gf.Vec3f(0.2, 0.3, 0.1))
        anchor.CreateLocalRot0Attr(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), 30).GetQuat()))
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        app_utils.play()
        await app_utils.update_app_async(steps=5)
        self.robot = Articulation("/World/IKRobot/anchor")
        self.ee = RigidPrim("/World/IKRobot/tool", reset_xform_op_properties=False)
        self.ee_index = int(self.robot.get_link_indices("tool").numpy().item())
        names = list(self.robot.dof_names)
        self.chain_indices = [names.index("shoulder"), names.index("elbow")]
        initial = np.array([0.4, -0.7])
        self.robot.set_dof_positions(initial, dof_indices=self.chain_indices)
        self.robot.set_dof_position_targets(initial, dof_indices=self.chain_indices)
        await app_utils.update_app_async(steps=10)

    async def tearDown(self) -> None:
        """Stop simulation and release the fixture stage."""
        app_utils.stop()
        await app_utils.update_app_async(steps=1)
        if omni.usd.get_context().get_stage() is not None:
            stage_utils.close_stage()
            await app_utils.update_app_async(steps=1)

    async def test_lm_tracks_real_rotated_chain_with_reversed_dof_order(self) -> None:
        """Lm tracks real rotated chain with reversed dof order."""
        from isaacsim.replicator.teleop.arm_workspace import build_arm_kinematics

        chain = build_arm_kinematics("/World/IKRobot/anchor", "tool")
        local = chain.compute_poses(np.array([[0.8, -1.2]]))[0][0]
        root_rotation = _rz(np.pi / 6)
        target = np.array([0.2, 0.3, 0.1]) + root_rotation @ local
        controlled = self.chain_indices[::-1]
        solver = LMIKController(
            self.robot,
            self.ee,
            self.ee_index,
            2,
            arm_dof_indices=controlled,
            timing=IKTiming(max_joint_speed=3.0),
        )
        solver.set_target(tuple(target), None, dt=1 / 60)
        timings = []
        for _ in range(120):
            start = time.perf_counter()
            command = solver.compute(dt=1 / 60)
            timings.append(time.perf_counter() - start)
            self.assertIsNotNone(command, solver._last_error)
            self.assertTrue(solver.solution_valid)
            self.robot.set_dof_position_targets(command, dof_indices=controlled)
            await app_utils.update_app_async(steps=1)
        actual = self.ee.get_world_poses()[0].numpy().reshape(3)
        error = float(np.linalg.norm(actual - target))
        self.assertLess(error, 0.005, f"Real PhysX end-effector error: {error}")
        carb.log_info(
            f"[IK correctness] Rotated PhysX arm error={error:.6f}m; "
            f"warm LM median={1000*np.median(timings[1:]):.3f}ms, max={1000*max(timings[1:]):.3f}ms"
        )

    async def test_physics_callback_tracks_at_60_and_120_hz_without_render_updates(self) -> None:
        """Real joints converge through pre-step control even with many steps per render."""
        from unittest.mock import patch

        from isaacsim.replicator.teleop.arm_workspace import build_arm_kinematics
        from isaacsim.replicator.teleop.teleop_input import (
            TeleopControllerState,
            TeleopFrame,
            TeleopInputMode,
            TeleopPose,
        )

        from .test_teleop_input import _SequenceProvider

        chain = build_arm_kinematics("/World/IKRobot/anchor", "tool")
        local = chain.compute_poses(np.array([[0.65, -0.95]]))[0][0]
        target = np.array([0.2, 0.3, 0.1]) + _rz(np.pi / 6) @ local
        angle = np.pi / 6 + 0.65 - 0.95
        orientation = (0.0, 0.0, float(np.sin(angle / 2)), float(np.cos(angle / 2)))
        frame = TeleopFrame(
            sequence_id=1,
            monotonic_time_ns=0,
            input_mode=TeleopInputMode.LIVE,
            right=TeleopControllerState(source_aim_pose=TeleopPose.from_values(tuple(target), orientation)),
        )
        physics_scene = SimulationManager.get_physics_scene_object(
            stage_utils.get_current_stage().GetPrimAtPath("/World/PhysicsScene")
        )
        previous_dt = physics_scene.get_dt()
        solver_types = [IKSolverType.POSITION_BASED, IKSolverType.VELOCITY_BASED, IKSolverType.LEVENBERG_MARQUARDT]
        if RobotIKController.get_solver_availability(IKSolverType.PINK)[0]:
            solver_types.append(IKSolverType.PINK)
        try:
            for solver_type in solver_types:
                endpoints = []
                for hz in (60, 120):
                    with self.subTest(solver=solver_type.value, hz=hz):
                        app_utils.pause(commit=True)
                        physics_scene.set_dt(1.0 / hz)
                        app_utils.play(commit=True)
                        initial = np.array([0.4, -0.7])
                        self.robot.set_dof_positions(initial, dof_indices=self.chain_indices)
                        self.robot.set_dof_velocities(np.zeros(2), dof_indices=self.chain_indices)
                        self.robot.set_dof_position_targets(initial, dof_indices=self.chain_indices)
                        SimulationManager.step(steps=hz // 4)
                        manager = TeleopManager(interactive=False)
                        controller = RobotIKController()
                        try:
                            manager.set_coordinate_system(CoordinateSystem.RAW)
                            manager.set_ik_controller(controller)
                            controller.set_articulation_path("right", "/World/IKRobot/anchor")
                            controller.set_ee_link_name("right", "tool")
                            controller.set_solver_type("right", solver_type)
                            controller.set_max_joint_speed("right", 1.8)
                            self.assertTrue(controller.enable("right"))
                            provider = _SequenceProvider(frame)
                            with patch.object(manager, "_subscribe_xr_command_bus"):
                                self.assertTrue(manager.connect_provider(provider))
                            manager._on_update(None)
                            with patch.object(controller, "update_targets", wraps=controller.update_targets) as apply:
                                SimulationManager.step(steps=2 * hz)
                            self.assertEqual(apply.call_count, 2 * hz)
                            self.assertEqual(provider.poll_count, 1)
                            actual = self.ee.get_world_poses()[0].numpy().reshape(3)
                            error = float(np.linalg.norm(actual - target))
                            carb.log_info(f"[Teleop timing] {solver_type.value} at {hz} Hz: error={error:.6f}m")
                            self.assertLess(error, 0.005)
                            endpoints.append(actual)
                        finally:
                            manager.destroy()
                self.assertEqual(len(endpoints), 2)
                np.testing.assert_allclose(*endpoints, atol=0.002)
        finally:
            app_utils.pause(commit=True)
            physics_scene.set_dt(previous_dt)
            app_utils.play(commit=True)
