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

"""Verify differential IK state mapping, solver options, timing, and USD tool frames."""

from __future__ import annotations

import contextlib
import tempfile
import unittest
from collections.abc import Iterator
from pathlib import Path

import carb
import newton
import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.robot_motion.controllers import DifferentialIKController
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, SignalKey
from pxr import Gf, Usd, UsdGeom, UsdPhysics

_CONTROLLER_MODULE = "isaacsim.robot_motion.controllers.impl.differential_ik_controller"


@contextlib.contextmanager
def _capture_carb_records(source: str) -> Iterator[list[tuple[int, str]]]:
    """Collect the level and message of each Carbonite log record emitted by a module.

    Args:
        source: Module name that Carbonite reports as the record source.

    Yields:
        List that receives ``(level, message)`` for each matching record.
    """
    records: list[tuple[int, str]] = []

    def capture(record_source: str, level: int, filename: str, line_number: int, message: str) -> None:
        if record_source == source:
            records.append((level, message))

    carb_logging = carb.logging.acquire_logging()
    handle = carb_logging.add_logger(capture)
    try:
        yield records
    finally:
        carb_logging.remove_logger(handle)


def _create_robot(device: str) -> tuple[RobotSpec, newton.Model]:
    """Create orthogonal unit-Jacobian sliders for analytic velocity checks."""
    if device == "cuda:0" and not wp.is_cuda_available():
        raise unittest.SkipTest("CUDA is unavailable.")
    builder = newton.ModelBuilder()
    joints = []
    parent = -1
    for name, axis in zip(["x", "y", "z"], [wp.vec3(1, 0, 0), wp.vec3(0, 1, 0), wp.vec3(0, 0, 1)], strict=True):
        body = builder.add_link(mass=1.0, inertia=wp.mat33(1, 0, 0, 0, 1, 0, 0, 0, 1))
        joints.append(
            builder.add_joint_prismatic(
                parent=parent, child=body, axis=axis, label=name, limit_lower=-4.0, limit_upper=4.0
            )
        )
        parent = body
    builder.add_articulation(joints)
    builder.add_site(parent, label="robot/tool")
    return RobotSpec(joint_space=["z", "y", "x"], site_space=["unused", "tool"]), builder.finalize(device=device)


def _create_usd_robot() -> Usd.Stage:
    """Create a translated USD slider with a nested, rotated ordinary tool transform."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/Robot")
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    base = UsdGeom.Xform.Define(stage, "/Robot/base")
    base.AddTranslateOp().Set(Gf.Vec3d(2, 3, 1))
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    base_mass = UsdPhysics.MassAPI.Apply(base.GetPrim())
    base_mass.CreateMassAttr(1.0)
    base_mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1, 1, 1))
    fixed = UsdPhysics.FixedJoint.Define(stage, "/Robot/fixed")
    fixed.CreateBody1Rel().SetTargets([base.GetPath()])
    fixed.CreateLocalPos0Attr(Gf.Vec3f(2, 3, 1))
    body = UsdGeom.Xform.Define(stage, "/Robot/slider")
    body.AddTranslateOp().Set(Gf.Vec3d(2, 3, 1))
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
    mass.CreateMassAttr(1.0)
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1, 1, 1))
    joint = UsdPhysics.PrismaticJoint.Define(stage, "/Robot/slide")
    joint.CreateBody0Rel().SetTargets([base.GetPath()])
    joint.CreateBody1Rel().SetTargets([body.GetPath()])
    joint.CreateAxisAttr("X")
    mount = UsdGeom.Xform.Define(stage, "/Robot/slider/mount")
    mount.AddTranslateOp().Set(Gf.Vec3d(0.2, 0, 0))
    tool = UsdGeom.Xform.Define(stage, "/Robot/slider/mount/tool")
    tool.AddTranslateOp().Set(Gf.Vec3d(0, 0.3, 0))
    tool.AddRotateZOp().Set(30.0)
    return stage


class TestDifferentialIKController(omni.kit.test.AsyncTestCase):
    """Validate differential IK solvers, integration, USD factories, and CPU/CUDA execution."""

    async def test_strided_live_signal(self) -> None:
        """Read updated strided bandwidth views during CPU and CUDA graph replay."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                gain = SignalKey("tracking_gain", wp.float32, (2,))
                spec = RobotSpec(joint_space=spec.joint_space, site_space=spec.site_space, signals=[gain])
                controller = DifferentialIKController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x", "y"],
                    tool_site_name="tool",
                    bandwidth=gain,
                    damping=0.1,
                    use_internal_integration=False,
                    axis_weight=wp.spatial_vector(1, 1, 0, 0, 0, 0),
                )
                measured = spec.joint_state(
                    positions=wp.zeros(3, dtype=wp.float32, device=device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                buffer = wp.zeros((1, 4), dtype=wp.float32, device=device)
                view = buffer[:, ::2]
                self.assertFalse(view.is_contiguous)
                target = spec.state(
                    sites=spec.spatial_state(
                        names=["tool"],
                        positions=wp.array([[1.0, 2.0, 0.0]], dtype=wp.float32, device=device),
                    ),
                    tracking_gain=view,
                )
                self.assertTrue(controller.reset(t=0.0))
                for step, value in enumerate((2.0, 5.0), start=1):
                    # Skipped elements must not leak into the controller's gain vector.
                    buffer.assign(wp.array([[value, 999.0, value + 1.0, 999.0]], dtype=wp.float32, device=device))
                    result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1 * step)
                    self.assertEqual(result.joints.velocity_names, ["y", "x"])
                    np.testing.assert_allclose(
                        result.joints.velocities.numpy(),
                        [2 * (value + 1) / 1.01, value / 1.01],
                        atol=1e-5,
                    )

    async def test_selected_joint_order_and_integration(self) -> None:
        """Map reordered full measurements to selected outputs and integrate from measurements."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = DifferentialIKController(
                    robot_spec=spec,
                    use_internal_integration=False,
                    model=model,
                    controlled_joint_names=["y", "x"],
                    tool_site_name="tool",
                    bandwidth=wp.array([2.0, 3.0], dtype=wp.float32, device=model.device),
                    damping=0.1,
                    axis_weight=wp.spatial_vector(1, 1, 0, 0, 0, 0),
                )
                measured = spec.joint_state(
                    positions=wp.array([3.0, 2.0, 1.0], dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[2.0, 4.0, 3.0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                self.assertTrue(controller.reset(t=1.0))
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=1.25)
                self.assertEqual(result.joints.position_names, ["y", "x"])
                self.assertEqual(result.joints.velocity_names, ["y", "x"])
                expected_velocity = np.array([4.0, 3.0]) / 1.01
                np.testing.assert_allclose(result.joints.velocities.numpy(), expected_velocity, atol=1e-5)
                np.testing.assert_allclose(
                    result.joints.positions.numpy(), [2.0, 1.0] + 0.25 * expected_velocity, atol=1e-5
                )
                saved = result.joints.positions.numpy().copy()
                next_result = controller.forward(estimated_state=measured, setpoint_state=target, t=1.5)
                np.testing.assert_allclose(next_result.joints.positions.numpy(), saved, atol=1e-5)
                controller.forward(estimated_state=measured, setpoint_state=target, t=2.0)
                np.testing.assert_array_equal(result.joints.positions.numpy(), saved)

    async def test_all_solver_methods(self) -> None:
        """Forward every solver's options and reduce a reachable position error."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                for options in [
                    {"ik_method": "damped_least_squares", "damping": 0.1},
                    {"ik_method": "pseudo_inverse", "damping": None},
                    {"ik_method": "transpose", "damping": None},
                    {
                        "ik_method": "adaptive_damping",
                        "damping": None,
                        "adaptive_damping_min": 0.01,
                        "adaptive_damping_max": 0.2,
                        "adaptive_damping_threshold": 0.1,
                    },
                    {"ik_method": "truncated_svd", "damping": None, "truncated_svd_threshold": 0.01},
                ]:
                    with self.subTest(options=options):
                        spec, model = _create_robot(device)
                        controller = DifferentialIKController(
                            robot_spec=spec,
                            use_internal_integration=False,
                            model=model,
                            controlled_joint_names=["x", "y", "z"],
                            tool_site_name="tool",
                            bandwidth=1.0,
                            axis_weight=wp.spatial_vector(1, 1, 1, 0, 0, 0),
                            **options,
                        )
                        measured = spec.joint_state(
                            positions=wp.zeros(3, dtype=wp.float32, device=model.device),
                            velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                            as_robot_state=True,
                        )
                        target = spec.spatial_state(
                            names=["tool"],
                            positions=wp.array([[1, 2, 3]], dtype=wp.float32, device=model.device),
                            as_robot_state=True,
                        )
                        controller.reset(t=0.0)
                        result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1)
                        self.assertLess(
                            np.linalg.norm(np.array([1, 2, 3]) - result.joints.positions.numpy()),
                            np.linalg.norm([1, 2, 3]),
                        )

    async def test_orientation_quaternion_order(self) -> None:
        """Convert scalar-first target quaternions into the correct positive yaw velocity."""
        builder = newton.ModelBuilder()
        body = builder.add_link(mass=1.0, inertia=wp.mat33(1, 0, 0, 0, 1, 0, 0, 0, 1))
        joint = builder.add_joint_revolute(parent=-1, child=body, axis=wp.vec3(0, 0, 1), label="yaw")
        builder.add_articulation([joint])
        builder.add_site(body, label="tool")
        spec = RobotSpec(joint_space=["yaw"], site_space=["tool"])
        controller = DifferentialIKController(
            robot_spec=spec,
            use_internal_integration=False,
            model=builder.finalize(device="cpu"),
            controlled_joint_names=["yaw"],
            tool_site_name="tool",
            bandwidth=1.0,
            damping=0.1,
            axis_weight=wp.spatial_vector(0, 0, 0, 0, 0, 1),
        )
        measured = spec.joint_state(
            positions=wp.zeros(1, dtype=wp.float32, device="cpu"),
            velocities=wp.zeros(1, dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        target = spec.spatial_state(
            names=["tool"],
            orientations=wp.array([[np.cos(0.25), 0, 0, np.sin(0.25)]], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        controller.reset(t=0.0)
        result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1)
        np.testing.assert_allclose(result.joints.velocities.numpy(), [0.5 / 1.01], atol=1e-5)

    async def test_missing_feedback_and_timing(self) -> None:
        """Require full feedback and preserve the integration clock after invalid calls."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = DifferentialIKController(
                    robot_spec=spec,
                    use_internal_integration=False,
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    bandwidth=1.0,
                    damping=0.0,
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                )
                measured = spec.joint_state(
                    positions=wp.zeros(3, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                partial = spec.joint_state(
                    names=["x"],
                    positions=wp.zeros(1, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(1, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0.0))
                controller.reset(t=0.0)
                self.assertIsNone(controller.forward(estimated_state=partial, setpoint_state=target, t=0.1))
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=None, t=0.2))
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=-1.0))
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=float("nan")))
                self.assertFalse(controller.reset(t=float("inf")))
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.3)
                np.testing.assert_allclose(result.joints.positions.numpy(), [0.3], atol=1e-6)
                repeated = controller.forward(estimated_state=measured, setpoint_state=target, t=0.3)
                np.testing.assert_allclose(repeated.joints.positions.numpy(), [0.0], atol=1e-6)
                np.testing.assert_allclose(repeated.joints.velocities.numpy(), [1.0], atol=1e-6)

    async def test_live_gains_require_signals_on_every_call(self) -> None:
        """Read declared live signals, reject omissions, and ignore compatibility kwargs."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                spec = RobotSpec(
                    joint_space=spec.joint_space,
                    site_space=spec.site_space,
                    signals=[
                        SignalKey("tracking_gain", wp.float32, (1,)),
                        SignalKey("task_regularization", wp.float32),
                    ],
                )
                controller = DifferentialIKController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    use_internal_integration=False,
                    bandwidth=SignalKey("tracking_gain", wp.float32, (1,)),
                    damping=SignalKey("task_regularization", wp.float32),
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                )
                measured = spec.joint_state(
                    positions=wp.zeros(3, dtype=wp.float32, device=device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                sites = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=device),
                )
                signals = {
                    "tracking_gain": wp.array([[2.0]], dtype=wp.float32, device=device),
                    "task_regularization": wp.array([0.1], dtype=wp.float32, device=device),
                }
                target = spec.state(sites=sites, signals=signals)
                controller.reset(t=0.0)
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1)
                np.testing.assert_allclose(result.joints.velocities.numpy(), [2.0 / 1.01], atol=1e-5)
                for missing in signals:
                    incomplete = spec.state(sites=sites, signals={k: v for k, v in signals.items() if k != missing})
                    with _capture_carb_records(_CONTROLLER_MODULE) as records:
                        self.assertIsNone(
                            controller.forward(estimated_state=measured, setpoint_state=incomplete, t=0.2)
                        )
                    self.assertEqual(len(records), 1)
                    level, message = records[0]
                    self.assertEqual(level, carb.logging.LEVEL_WARN)
                    self.assertTrue(message.startswith(f"Differential IK requires the live signal {missing!r} for "))
                    self.assertTrue(message.endswith(" on every call."))
                result = controller.forward(
                    estimated_state=measured,
                    setpoint_state=target,
                    t=0.2,
                    bandwidth=1000.0,
                )
                np.testing.assert_allclose(result.joints.velocities.numpy(), [2.0 / 1.01], atol=1e-5)
                self.assertIsNone(
                    controller.forward(
                        estimated_state=measured,
                        setpoint_state=spec.state(sites=sites),
                        t=0.3,
                        bandwidth=signals["tracking_gain"],
                        damping=signals["task_regularization"],
                    )
                )
                self.assertTrue(controller.reset(t=0.2, bandwidth=1000.0))
                self.assertIsNotNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0.2))

    async def test_live_signal_declaration_validation(self) -> None:
        """Reject undeclared live gains and incompatible signal types or dimensions."""
        base_spec, model = _create_robot("cpu")
        for signals in (
            [],
            [SignalKey("tracking_gain", wp.float64, (1,))],
            [SignalKey("tracking_gain", wp.float32)],
            [SignalKey("tracking_gain", wp.float32, (2,))],
        ):
            with self.subTest(signals=signals), self.assertRaisesRegex(ValueError, "bandwidth"):
                DifferentialIKController(
                    robot_spec=RobotSpec(
                        joint_space=base_spec.joint_space, site_space=base_spec.site_space, signals=signals
                    ),
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    bandwidth=signals[0] if signals else SignalKey("tracking_gain", wp.float32, (1,)),
                    damping=0.1,
                )

    async def test_live_inputs_require_explicit_signal_keys(self) -> None:
        """Reject implicit live inputs and signal bindings for disabled solver inputs."""
        spec, model = _create_robot("cpu")
        with self.assertRaisesRegex(ValueError, "bandwidth"):
            DifferentialIKController(
                robot_spec=spec,
                model=model,
                controlled_joint_names=["x"],
                tool_site_name="tool",
                bandwidth=None,
                damping=0.1,
            )
        damping_signal = SignalKey("unused_damping", wp.float32)
        spec = RobotSpec(joint_space=spec.joint_space, site_space=spec.site_space, signals=[damping_signal])
        with self.assertRaisesRegex(ValueError, "disabled"):
            DifferentialIKController(
                robot_spec=spec,
                model=model,
                controlled_joint_names=["x"],
                tool_site_name="tool",
                bandwidth=1.0,
                damping=damping_signal,
                ik_method="transpose",
            )

    async def test_null_space_posture_and_live_gains(self) -> None:
        """Track a posture on an unconstrained axis while preserving the primary task."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                spec = RobotSpec(
                    joint_space=spec.joint_space,
                    site_space=spec.site_space,
                    signals=[
                        SignalKey("posture_gain", wp.float32, (2,)),
                        SignalKey("posture_regularization", wp.float32),
                    ],
                )
                controller = DifferentialIKController(
                    robot_spec=spec,
                    use_internal_integration=False,
                    model=model,
                    controlled_joint_names=["y", "x"],
                    tool_site_name="tool",
                    bandwidth=1.0,
                    damping=0.1,
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                    use_null_space_posture_control=True,
                    null_space_stiffness=SignalKey("posture_gain", wp.float32, (2,)),
                    null_space_damping=SignalKey("posture_regularization", wp.float32),
                    null_space_axes=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                )
                measured = spec.joint_state(
                    positions=wp.zeros(3, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                sites = spec.spatial_state(
                    names=["tool"], positions=wp.array([[0, 0, 0]], dtype=wp.float32, device=model.device)
                )
                target = spec.state(
                    sites=sites,
                    joints=spec.joint_state(
                        names=["x", "y"], positions=wp.array([0, 1], dtype=wp.float32, device=model.device)
                    ),
                )
                controller.reset(t=0.0)
                stiffness = wp.array([2, 3], dtype=wp.float32, device=model.device)
                damping = wp.array([0.1], dtype=wp.float32, device=model.device)
                signals = {"posture_gain": stiffness.reshape((1, 2)), "posture_regularization": damping}
                target = spec.state(sites=target.sites, joints=target.joints, signals=signals)
                self.assertIsNone(
                    controller.forward(
                        estimated_state=measured,
                        setpoint_state=spec.state(sites=sites, signals=signals),
                        t=0.1,
                    )
                )
                result = controller.forward(
                    estimated_state=measured,
                    setpoint_state=target,
                    t=0.1,
                )
                np.testing.assert_allclose(result.joints.velocities.numpy(), [2, 0], atol=1e-5)

    async def test_joint_limits_from_model_and_update(self) -> None:
        """Use model limits in controlled order and update the soft avoidance objective."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = DifferentialIKController(
                    robot_spec=spec,
                    use_internal_integration=False,
                    model=model,
                    controlled_joint_names=["y", "x"],
                    tool_site_name="tool",
                    bandwidth=1.0,
                    damping=0.1,
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                    use_joint_limit_avoidance=True,
                    joint_limit_avoidance_gain=1.0,
                    joint_limit_avoidance_margin=1.0,
                    null_space_damping=0.1,
                )
                measured = spec.joint_state(
                    positions=wp.array([0, 3.5, 0], dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[0, 3.5, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                controller.reset(t=0.0)
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1)
                np.testing.assert_allclose(result.joints.velocities.numpy(), [-1.75, 0], atol=1e-5)
                controller.set_joint_limits(
                    joint_pos_lower=wp.array([-8, -4], dtype=wp.float32, device=model.device),
                    joint_pos_upper=wp.array([8, 4], dtype=wp.float32, device=model.device),
                )
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.2)
                np.testing.assert_allclose(result.joints.velocities.numpy(), [0, 0], atol=1e-5)

    async def test_usd_stage_tool_frame_import(self) -> None:
        """Import a nested ordinary transform without stage edits and preserve its world pose."""
        usd_robot = _create_usd_robot()
        spec = RobotSpec(joint_space=["slide"], site_space=["tool"])
        before = usd_robot.GetRootLayer().ExportToString()
        controller = DifferentialIKController.from_usd_stage(
            stage=usd_robot,
            prim_path="/Robot",
            tool_prim_path="/Robot/slider/mount/tool",
            robot_spec=spec,
            use_internal_integration=False,
            controlled_joint_names=["slide"],
            bandwidth=1.0,
            damping=0.1,
            device="cpu",
        )
        self.assertEqual(usd_robot.GetRootLayer().ExportToString(), before)
        world = UsdGeom.XformCache().GetLocalToWorldTransform(usd_robot.GetPrimAtPath("/Robot/slider/mount/tool"))
        quat = world.ExtractRotationQuat()
        measured = spec.joint_state(
            positions=wp.zeros(1, dtype=wp.float32, device="cpu"),
            velocities=wp.zeros(1, dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        target = spec.spatial_state(
            names=["tool"],
            positions=wp.array([list(world.ExtractTranslation())], dtype=wp.float32, device="cpu"),
            orientations=wp.array([[quat.GetReal(), *quat.GetImaginary()]], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        controller.reset(t=0.0)
        result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1)
        np.testing.assert_allclose(result.joints.velocities.numpy(), [0], atol=1e-5)
        np.testing.assert_allclose(controller._controller.tool_pose_world.numpy()[0, :3], [2.2, 3.3, 1], atol=1e-5)

    async def test_usd_file_tool_frame_import(self) -> None:
        """Import a tool transform from a USD file and preserve its world pose."""
        usd_robot = _create_usd_robot()
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        spec = RobotSpec(joint_space=["slide"], site_space=["tool"])
        before = usd_robot.GetRootLayer().ExportToString()
        path = tmp_path / "robot.usda"
        usd_robot.GetRootLayer().Export(str(path))
        controller = DifferentialIKController.from_usd_file(
            file_path=path,
            prim_path="/Robot",
            tool_prim_path="/Robot/slider/mount/tool",
            robot_spec=spec,
            use_internal_integration=False,
            controlled_joint_names=["slide"],
            bandwidth=1.0,
            damping=0.1,
            device="cpu",
        )
        self.assertEqual(usd_robot.GetRootLayer().ExportToString(), before)
        world = UsdGeom.XformCache().GetLocalToWorldTransform(usd_robot.GetPrimAtPath("/Robot/slider/mount/tool"))
        quat = world.ExtractRotationQuat()
        measured = spec.joint_state(
            positions=wp.zeros(1, dtype=wp.float32, device="cpu"),
            velocities=wp.zeros(1, dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        target = spec.spatial_state(
            names=["tool"],
            positions=wp.array([list(world.ExtractTranslation())], dtype=wp.float32, device="cpu"),
            orientations=wp.array([[quat.GetReal(), *quat.GetImaginary()]], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        controller.reset(t=0.0)
        result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1)
        np.testing.assert_allclose(result.joints.velocities.numpy(), [0], atol=1e-5)
        np.testing.assert_allclose(controller._controller.tool_pose_world.numpy()[0, :3], [2.2, 3.3, 1], atol=1e-5)

    async def test_usd_tool_outside_robot(self) -> None:
        """Reject a tool frame outside the imported robot subtree."""
        usd_robot = _create_usd_robot()
        UsdGeom.Xform.Define(usd_robot, "/Elsewhere/tool")
        with self.assertRaisesRegex(ValueError, "inside"):
            DifferentialIKController.from_usd_stage(
                stage=usd_robot,
                prim_path="/Robot",
                tool_prim_path="/Elsewhere/tool",
                robot_spec=RobotSpec(joint_space=["slide"], site_space=["tool"]),
                controlled_joint_names=["slide"],
                bandwidth=1.0,
                damping=0.1,
            )

    async def test_usd_tool_without_body(self) -> None:
        """Reject a tool frame that is not attached to an imported rigid body."""
        usd_robot = _create_usd_robot()
        UsdGeom.Xform.Define(usd_robot, "/Robot/tool")
        with self.assertRaisesRegex(ValueError, "rigid body"):
            DifferentialIKController.from_usd_stage(
                stage=usd_robot,
                prim_path="/Robot",
                tool_prim_path="/Robot/tool",
                robot_spec=RobotSpec(joint_space=["slide"], site_space=["tool"]),
                controlled_joint_names=["slide"],
                bandwidth=1.0,
                damping=0.1,
            )

    async def test_usd_scaled_tool(self) -> None:
        """Reject scale in the tool's relative transform rather than silently dropping it."""
        usd_robot = _create_usd_robot()
        UsdGeom.Xformable(usd_robot.GetPrimAtPath("/Robot/slider/mount/tool")).AddScaleOp().Set(Gf.Vec3d(2))
        with self.assertRaisesRegex(ValueError, "scale"):
            DifferentialIKController.from_usd_stage(
                stage=usd_robot,
                prim_path="/Robot",
                tool_prim_path="/Robot/slider/mount/tool",
                robot_spec=RobotSpec(joint_space=["slide"], site_space=["tool"]),
                controlled_joint_names=["slide"],
                bandwidth=1.0,
                damping=0.1,
            )

    async def test_missing_model_site(self) -> None:
        """Reject a declared site that does not exist in the internal model."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                with self.assertRaisesRegex(ValueError, "exactly one model site"):
                    DifferentialIKController(
                        robot_spec=spec,
                        use_internal_integration=False,
                        model=model,
                        controlled_joint_names=["x"],
                        tool_site_name="unused",
                        bandwidth=1.0,
                        damping=0.1,
                    )

    async def test_solver_validation_propagates(self) -> None:
        """Let Newton reject damping supplied for a solver that does not use it."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                with self.assertRaisesRegex(ValueError, "damping"):
                    DifferentialIKController(
                        robot_spec=spec,
                        use_internal_integration=False,
                        model=model,
                        controlled_joint_names=["x"],
                        tool_site_name="tool",
                        bandwidth=1.0,
                        damping=0.1,
                        ik_method="transpose",
                    )

    async def test_missing_active_orientation(self) -> None:
        """Require orientation when rotational task axes are active."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = DifferentialIKController(
                    robot_spec=spec,
                    use_internal_integration=False,
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    bandwidth=1.0,
                    damping=0.1,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(3, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                controller.reset(t=0.0)
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0.1))

    async def test_incompatible_spec_preserves_clock(self) -> None:
        """Reject incompatible specs without changing the integration clock."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = DifferentialIKController(
                    robot_spec=spec,
                    use_internal_integration=False,
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    bandwidth=1.0,
                    damping=0.0,
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                )
                measured = spec.joint_state(
                    positions=wp.zeros(3, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                incompatible = RobotSpec(joint_space=["other"], site_space=["tool"]).spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                controller.reset(t=0.0)
                self.assertFalse(controller.reset(setpoint_state=incompatible, t=0.5))
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=incompatible, t=0.5))
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=1.0)
                np.testing.assert_allclose(result.joints.positions.numpy(), [1.0], atol=1e-6)

    async def test_invalid_joint_selection(self) -> None:
        """Reject empty, duplicate, and unknown controlled-joint selections."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                for names in [[], ["x", "x"], ["missing"]]:
                    with self.subTest(names=names):
                        spec, model = _create_robot(device)
                        with self.assertRaises(ValueError):
                            DifferentialIKController(
                                robot_spec=spec,
                                use_internal_integration=False,
                                model=model,
                                controlled_joint_names=names,
                                tool_site_name="tool",
                                bandwidth=1.0,
                                damping=0.1,
                            )

    async def test_missing_site_declaration(self) -> None:
        """Require the tool site in the shared robot interface."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                robot = _create_robot(device)
                _, model = robot
                with self.assertRaisesRegex(ValueError, "site_space"):
                    DifferentialIKController(
                        robot_spec=RobotSpec(joint_space=["x", "y", "z"]),
                        model=model,
                        controlled_joint_names=["x"],
                        tool_site_name="tool",
                        bandwidth=1.0,
                        damping=0.1,
                    )

    async def test_duplicate_site_names(self) -> None:
        """Reject ambiguous site leaf names instead of selecting the first match."""
        builder = newton.ModelBuilder()
        body = builder.add_link(mass=1.0, inertia=wp.mat33(1, 0, 0, 0, 1, 0, 0, 0, 1))
        joint = builder.add_joint_prismatic(parent=-1, child=body, axis=wp.vec3(1, 0, 0), label="x")
        builder.add_articulation([joint])
        builder.add_site(body, label="first/tool")
        builder.add_site(body, label="second/tool")
        with self.assertRaisesRegex(ValueError, "exactly one model site"):
            DifferentialIKController(
                robot_spec=RobotSpec(joint_space=["x"], site_space=["tool"]),
                model=builder.finalize(device="cpu"),
                controlled_joint_names=["x"],
                tool_site_name="tool",
                bandwidth=1.0,
                damping=0.1,
            )

    async def test_usd_missing_tool(self) -> None:
        """Reject a tool prim path that does not exist."""
        usd_robot = _create_usd_robot()
        with self.assertRaisesRegex(ValueError, "tool_prim_path"):
            DifferentialIKController.from_usd_stage(
                stage=usd_robot,
                prim_path="/Robot",
                tool_prim_path="/Robot/missing",
                robot_spec=RobotSpec(joint_space=["slide"], site_space=["missing"]),
                controlled_joint_names=["slide"],
                bandwidth=1.0,
                damping=0.1,
            )

    async def test_usd_missing_file(self) -> None:
        """Report a missing USD file as a clear value error."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        with self.assertRaisesRegex(ValueError, "Cannot open USD file"):
            DifferentialIKController.from_usd_file(
                file_path=tmp_path / "missing.usda",
                prim_path="/Robot",
                tool_prim_path="/Robot/tool",
                robot_spec=RobotSpec(joint_space=["slide"], site_space=["tool"]),
                controlled_joint_names=["slide"],
                bandwidth=1.0,
                damping=0.1,
            )

    async def test_usd_rotated_body_frame(self) -> None:
        """Resolve tool offsets and Jacobian directions correctly for a rotated robot body."""
        usd_robot = _create_usd_robot()
        for path in ("/Robot/base", "/Robot/slider"):
            UsdGeom.Xformable(usd_robot.GetPrimAtPath(path)).AddRotateZOp().Set(90.0)
        UsdPhysics.FixedJoint(usd_robot.GetPrimAtPath("/Robot/fixed")).CreateLocalRot0Attr(
            Gf.Quatf(np.cos(np.pi / 4), Gf.Vec3f(0, 0, np.sin(np.pi / 4)))
        )
        spec = RobotSpec(joint_space=["slide"], site_space=["tool"])
        controller = DifferentialIKController.from_usd_stage(
            stage=usd_robot,
            prim_path="/Robot",
            tool_prim_path="/Robot/slider/mount/tool",
            robot_spec=spec,
            use_internal_integration=False,
            controlled_joint_names=["slide"],
            bandwidth=1.0,
            damping=0.1,
            axis_weight=wp.spatial_vector(1, 1, 1, 0, 0, 0),
            device="cpu",
        )
        world = UsdGeom.XformCache().GetLocalToWorldTransform(usd_robot.GetPrimAtPath("/Robot/slider/mount/tool"))
        goal = np.asarray(world.ExtractTranslation()) + np.array([0, 0.1, 0])
        target = spec.spatial_state(
            names=["tool"], positions=wp.array([goal], dtype=wp.float32, device="cpu"), as_robot_state=True
        )
        measured = spec.joint_state(
            positions=wp.zeros(1, dtype=wp.float32, device="cpu"),
            velocities=wp.zeros(1, dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        controller.reset(t=0.0)
        result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.1)
        np.testing.assert_allclose(result.joints.velocities.numpy(), [0.1 / 1.01], atol=1e-5)

    async def test_usd_scaled_body_frame(self) -> None:
        """Reject body scaling that would otherwise silently change the tool offset."""
        usd_robot = _create_usd_robot()
        UsdGeom.Xformable(usd_robot.GetPrimAtPath("/Robot/slider")).AddScaleOp().Set(Gf.Vec3d(2))
        with self.assertRaisesRegex(ValueError, "body world transform"):
            DifferentialIKController.from_usd_stage(
                stage=usd_robot,
                prim_path="/Robot",
                tool_prim_path="/Robot/slider/mount/tool",
                robot_spec=RobotSpec(joint_space=["slide"], site_space=["tool"]),
                controlled_joint_names=["slide"],
                bandwidth=1.0,
                damping=0.1,
                device="cpu",
            )

    async def test_internal_integration_uses_previous_commands(self) -> None:
        """Advance the default internal state despite stale controlled-joint measurements."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = DifferentialIKController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    bandwidth=1.0,
                    damping=None,
                    ik_method="transpose",
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                )
                measured = spec.joint_state(
                    names=["x", "y", "z"],
                    positions=wp.zeros(3, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                self.assertTrue(controller.reset(estimated_state=measured, t=0.0))
                first = controller.forward(estimated_state=measured, setpoint_state=target, t=0.5)
                np.testing.assert_allclose(first.joints.positions.numpy(), [0.5])

                # Failed calls and resets must not advance either the clock or the internal state.
                self.assertIsNone(controller.forward(estimated_state=measured, t=0.75))
                self.assertFalse(controller.reset(t=100.0))
                measured = spec.joint_state(
                    names=["x", "y", "z"],
                    positions=wp.array([0, 2, 3], dtype=wp.float32, device=model.device),
                    velocities=wp.array([0, 4, 5], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                second = controller.forward(estimated_state=measured, setpoint_state=target, t=1.0)
                np.testing.assert_allclose(second.joints.positions.numpy(), [0.75])
                np.testing.assert_allclose(second.joints.velocities.numpy(), [0.5])

                # Only the controlled joint is internal; the other model joints remain measured.
                np.testing.assert_allclose(controller._input.joint_q.numpy(), [0.5, 2, 3])
                np.testing.assert_allclose(controller._input.joint_qd.numpy(), [1, 4, 5])
                np.testing.assert_allclose(first.joints.positions.numpy(), [0.5])

    async def test_internal_integration_reset_resynchronizes(self) -> None:
        """Reset internal integration to a measured pose and preserve positions at repeated timestamps."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = DifferentialIKController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    bandwidth=1.0,
                    damping=None,
                    ik_method="transpose",
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                )
                self.assertFalse(controller.reset(t=0.0))
                measured = spec.joint_state(
                    names=["x", "y", "z"],
                    positions=wp.array([0.2, 0, 0], dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                self.assertTrue(controller.reset(estimated_state=measured, t=0.0))
                first = controller.forward(estimated_state=measured, setpoint_state=target, t=0.5)
                np.testing.assert_allclose(first.joints.positions.numpy(), [0.6])
                repeated = controller.forward(estimated_state=measured, setpoint_state=target, t=0.5)
                np.testing.assert_allclose(repeated.joints.positions.numpy(), [0.6])
                self.assertTrue(controller.reset(estimated_state=measured, t=1.0))
                reset_result = controller.forward(estimated_state=measured, setpoint_state=target, t=1.5)
                np.testing.assert_allclose(reset_result.joints.positions.numpy(), [0.6])

    async def test_graph_uses_current_timestep_and_live_gains(self) -> None:
        """Replay with new gain arrays and changing timesteps, including after internal-state reset."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                spec = RobotSpec(
                    joint_space=spec.joint_space,
                    site_space=spec.site_space,
                    signals=[SignalKey("tracking_gain", wp.float32, (1,))],
                )
                controller = DifferentialIKController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    bandwidth=SignalKey("tracking_gain", wp.float32, (1,)),
                    damping=0.1,
                    axis_weight=wp.spatial_vector(1, 0, 0, 0, 0, 0),
                )
                self.assertIsNotNone(controller._graph)
                measured = spec.joint_state(
                    positions=wp.zeros(3, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(3, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                self.assertTrue(controller.reset(estimated_state=measured, t=0.0))
                first = controller.forward(
                    estimated_state=measured,
                    setpoint_state=spec.state(
                        sites=target.sites,
                        signals={
                            "tracking_gain": wp.array([[1]], dtype=wp.float32, device=model.device),
                        },
                    ),
                    t=0.1,
                )
                first_position = 0.1 / 1.01
                np.testing.assert_allclose(first.joints.positions.numpy(), [first_position], atol=1e-6)
                second = controller.forward(
                    estimated_state=measured,
                    setpoint_state=spec.state(
                        sites=target.sites,
                        signals={
                            "tracking_gain": wp.array([[2]], dtype=wp.float32, device=model.device),
                        },
                    ),
                    t=0.35,
                )
                second_velocity = 2 * (1 - first_position) / 1.01
                np.testing.assert_allclose(
                    second.joints.positions.numpy(), [first_position + 0.25 * second_velocity], atol=1e-6
                )
                self.assertTrue(controller.reset(estimated_state=measured, t=1.0))
                reset_result = controller.forward(
                    estimated_state=measured,
                    setpoint_state=spec.state(
                        sites=target.sites,
                        signals={
                            "tracking_gain": wp.array([[3]], dtype=wp.float32, device=model.device),
                        },
                    ),
                    t=1.2,
                )
                np.testing.assert_allclose(reset_result.joints.positions.numpy(), [0.6 / 1.01], atol=1e-6)
                np.testing.assert_allclose(first.joints.positions.numpy(), [first_position], atol=1e-6)
