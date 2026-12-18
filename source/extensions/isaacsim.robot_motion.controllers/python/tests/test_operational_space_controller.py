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

"""Verify operational-space state mapping, frame conversions and graph replay."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import newton
import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.robot_motion.controllers import OperationalSpaceController
from isaacsim.robot_motion.controllers.tests.test_differential_ik_controller import _create_usd_robot
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, SignalKey, combine_robot_states
from pxr import Gf, UsdGeom, UsdPhysics


def _create_robot(device: str, redundant: bool = False) -> tuple[RobotSpec, newton.Model]:
    """Build three sliders and three hinges with an identity TCP Jacobian at zero pose."""
    if device == "cuda:0" and not wp.is_cuda_available():
        raise unittest.SkipTest("CUDA is unavailable.")
    builder = newton.ModelBuilder(gravity=wp.vec3(0.0, 0.0, 0.0))
    names = ["x", "y", "z", "rx", "ry", "rz"]
    axes = [wp.vec3(1, 0, 0), wp.vec3(0, 1, 0), wp.vec3(0, 0, 1)] * 2
    if redundant:
        names.append("extra")
        axes.append(wp.vec3(1, 0, 0))
    parent = -1
    joints = []
    for index, (name, axis) in enumerate(zip(names, axes, strict=True)):
        body = builder.add_link(mass=1.0, inertia=wp.mat33(1, 0, 0, 0, 1, 0, 0, 0, 1))
        add_joint = builder.add_joint_prismatic if index < 3 or index == 6 else builder.add_joint_revolute
        joints.append(add_joint(parent=parent, child=body, axis=axis, label=name))
        parent = body
    builder.add_articulation(joints)
    builder.add_site(parent, label="tool")
    return RobotSpec(joint_space=list(reversed(names)), site_space=["sensor", "tool"]), builder.finalize(device=device)


class TestOperationalSpaceController(omni.kit.test.AsyncTestCase):
    """Exercise analytic motion and wrench tasks on CPU and CUDA."""

    async def test_strided_live_signal(self) -> None:
        """Read updated strided spatial-gain views during CPU and CUDA graph replay."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                gain = SignalKey("tracking_gain", wp.float32, (6,))
                spec = RobotSpec(joint_space=spec.joint_space, site_space=spec.site_space, signals=[gain])
                controller = OperationalSpaceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x", "y"],
                    tool_site_name="tool",
                    motion_stiffness=gain,
                    motion_damping=0.0,
                    use_inertia_decoupling=False,
                    use_gravity_compensation=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(6, dtype=wp.float32, device=device),
                    velocities=wp.zeros(6, dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                buffer = wp.zeros((1, 12), dtype=wp.float32, device=device)
                view = buffer[:, ::2]
                self.assertFalse(view.is_contiguous)
                target = spec.state(
                    sites=spec.spatial_state(
                        names=["tool"],
                        positions=wp.array([[1.0, 2.0, 0.0]], dtype=wp.float32, device=device),
                        orientations=wp.array([[1.0, 0.0, 0.0, 0.0]], dtype=wp.float32, device=device),
                    ),
                    tracking_gain=view,
                )
                for value in (2.0, 5.0):
                    # Skipped elements must not leak into the controller's six-axis gain vector.
                    buffer.assign(
                        wp.array(
                            [[value, 999.0, value + 1.0, 999.0] + [0.0, 999.0] * 4], dtype=wp.float32, device=device
                        )
                    )
                    result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                    self.assertEqual(result.joints.effort_names, ["y", "x"])
                    np.testing.assert_allclose(result.joints.efforts.numpy(), [2 * (value + 1), value], atol=1e-5)

    async def test_motion_and_selected_joint_order(self) -> None:
        """Reorder full joint measurements and return only the selected efforts."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = OperationalSpaceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["y", "x"],
                    tool_site_name="tool",
                    motion_stiffness=2.0,
                    motion_damping=3.0,
                    use_inertia_decoupling=False,
                    use_gravity_compensation=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(6, device=device),
                    velocities=wp.zeros(6, device=device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 2, 0]], dtype=wp.float32, device=device),
                    orientations=wp.array([[1, 0, 0, 0]], dtype=wp.float32, device=device),
                    linear_velocities=wp.array([[1, 0, 0]], dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                self.assertIsNotNone(controller._graph)
                self.assertTrue(controller.reset(t=0.0))
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                self.assertIsNotNone(controller._graph)
                self.assertEqual(result.joints.effort_names, ["y", "x"])
                np.testing.assert_allclose(result.joints.efforts.numpy(), [4, 5], atol=1e-5)
                stationary = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 2, 0]], dtype=wp.float32, device=device),
                    orientations=wp.array([[1, 0, 0, 0]], dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                second = controller.forward(estimated_state=measured, setpoint_state=stationary, t=0.1)
                np.testing.assert_allclose(second.joints.efforts.numpy(), [4, 2], atol=1e-5)
                np.testing.assert_allclose(result.joints.efforts.numpy(), [4, 5], atol=1e-5)

    async def test_sensor_rotation_and_moment_shift(self) -> None:
        """Rotate sensor forces and shift moments to the TCP without compensating the reading."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = OperationalSpaceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x", "y", "z", "rx", "ry", "rz"],
                    tool_site_name="tool",
                    sensor_site_name="sensor",
                    sensor_pose_tcp=wp.transform(
                        wp.vec3(1, 0, 0), wp.quat_from_axis_angle(wp.vec3(0, 0, 1), np.pi / 2)
                    ),
                    motion_stiffness=0.0,
                    motion_damping=0.0,
                    use_inertia_decoupling=False,
                    use_gravity_compensation=False,
                    use_wrench_feedback=True,
                    wrench_stiffness=1.0,
                    motion_selection_axes=wp.spatial_vector(0, 0, 0, 0, 0, 0),
                    wrench_selection_axes=wp.spatial_vector(1, 1, 1, 1, 1, 1),
                )
                joints = spec.joint_state(
                    positions=wp.zeros(6, device=device),
                    velocities=wp.zeros(6, device=device),
                    as_robot_state=True,
                )
                sensor = spec.spatial_state(
                    names=["sensor"],
                    forces=wp.array([[1, 0, 0]], dtype=wp.float32, device=device),
                    moments=wp.array([[0, 0, 2]], dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                measured = combine_robot_states(joints, sensor)
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.zeros((1, 3), device=device),
                    orientations=wp.array([[1, 0, 0, 0]], dtype=wp.float32, device=device),
                    forces=wp.zeros((1, 3), device=device),
                    moments=wp.zeros((1, 3), device=device),
                    as_robot_state=True,
                )
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                np.testing.assert_allclose(result.joints.efforts.numpy(), [-3, 0, 0, 0, -1, 0], atol=1e-5)

                # Graph replay must recompute the sensor orientation from the latest measured joints.
                rotated_joints = spec.joint_state(
                    positions=wp.array([np.pi / 2, 0, 0, 0, 0, 0], dtype=wp.float32, device=device),
                    velocities=wp.zeros(6, device=device),
                    as_robot_state=True,
                )
                result = controller.forward(
                    estimated_state=combine_robot_states(rotated_joints, sensor),
                    setpoint_state=target,
                    t=0.1,
                )
                np.testing.assert_allclose(result.joints.efforts.numpy(), [-3, 0, 0, 0, 0, 1], atol=1e-5)
                self.assertIsNone(controller.forward(estimated_state=joints, setpoint_state=target, t=0.2))

    async def test_constant_operational_frame_is_snapshotted(self) -> None:
        """Keep motion and wrench frames fixed if the caller mutates its constructor array."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                frame = wp.array([wp.transform_identity()], dtype=wp.transform, device=device)
                controller = OperationalSpaceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x", "y", "z", "rx", "ry", "rz"],
                    tool_site_name="tool",
                    motion_stiffness=1.0,
                    motion_damping=0.0,
                    operational_frame_pose_world=frame,
                    use_inertia_decoupling=False,
                    use_gravity_compensation=False,
                    use_wrench_feedforward=True,
                    wrench_selection_axes=wp.spatial_vector(1, 1, 1, 1, 1, 1),
                )
                measured = spec.joint_state(
                    positions=wp.zeros(6, device=device),
                    velocities=wp.zeros(6, device=device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[1, 0, 0]], dtype=wp.float32, device=device),
                    orientations=wp.array([[1, 0, 0, 0]], dtype=wp.float32, device=device),
                    forces=wp.array([[2, 0, 0]], dtype=wp.float32, device=device),
                    moments=wp.zeros((1, 3), device=device),
                    as_robot_state=True,
                )

                # Mutate before the first graph replay and again before the next replay.
                for angle in (np.pi / 2, np.pi):
                    frame.assign(
                        wp.array(
                            [wp.transform(wp.vec3(0, 0, 0), wp.quat_from_axis_angle(wp.vec3(0, 0, 1), angle))],
                            dtype=wp.transform,
                            device=device,
                        )
                    )
                    result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                    np.testing.assert_allclose(result.joints.efforts.numpy(), [0, 0, 0, 0, 0, 3], atol=1e-5)

    async def test_live_operational_frame_and_wrench(self) -> None:
        """Rotate desired wrenches with live frames without shifting moments by the frame translation."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                frame_signal = SignalKey("task_frame", wp.float32, (7,))
                spec = RobotSpec(joint_space=spec.joint_space, site_space=spec.site_space, signals=[frame_signal])
                controller = OperationalSpaceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["x", "y", "z", "rx", "ry", "rz"],
                    tool_site_name="tool",
                    motion_stiffness=0.0,
                    motion_damping=0.0,
                    operational_frame_pose_world=frame_signal,
                    use_inertia_decoupling=False,
                    use_gravity_compensation=False,
                    use_wrench_feedforward=True,
                    wrench_selection_axes=wp.spatial_vector(1, 1, 1, 1, 1, 1),
                )
                measured = spec.joint_state(
                    positions=wp.zeros(6, device=device),
                    velocities=wp.zeros(6, device=device),
                    as_robot_state=True,
                )
                target = spec.spatial_state(
                    names=["tool"],
                    positions=wp.zeros((1, 3), device=device),
                    orientations=wp.array([[1, 0, 0, 0]], dtype=wp.float32, device=device),
                    forces=wp.array([[2, 0, 0]], dtype=wp.float32, device=device),
                    moments=wp.array([[1, 0, 0]], dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                for angle, expected in ((0.0, [2, 0, 0, 1, 0, 0]), (np.pi / 2, [0, 2, 0, 0, 1, 0])):
                    frame = wp.array(
                        [wp.transform(wp.vec3(10, 20, 30), wp.quat_from_axis_angle(wp.vec3(0, 0, 1), angle))],
                        dtype=wp.transform,
                        device=device,
                    )
                    result = controller.forward(
                        estimated_state=measured,
                        setpoint_state=spec.state(sites=target.sites, task_frame=frame.view(wp.float32)),
                        t=0.0,
                    )
                    np.testing.assert_allclose(result.joints.efforts.numpy(), expected[::-1], atol=1e-5)
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0.0))

    async def test_live_gains_and_missing_state(self) -> None:
        """Require every live input and reject malformed arrays or incomplete measurements."""
        spec, model = _create_robot("cpu")
        gain_signal = SignalKey("tracking_gain", wp.float32, (6,))
        spec = RobotSpec(joint_space=spec.joint_space, site_space=spec.site_space, signals=[gain_signal])
        controller = OperationalSpaceController(
            robot_spec=spec,
            model=model,
            controlled_joint_names=["x"],
            tool_site_name="tool",
            motion_stiffness=gain_signal,
            motion_damping=0.0,
            use_inertia_decoupling=False,
            use_gravity_compensation=False,
        )
        measured = spec.joint_state(
            positions=wp.zeros(6, device="cpu"), velocities=wp.zeros(6, device="cpu"), as_robot_state=True
        )
        target = spec.spatial_state(
            names=["tool"],
            positions=wp.array([[1, 0, 0]], dtype=wp.float32, device="cpu"),
            orientations=wp.array([[1, 0, 0, 0]], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        for gain in (2, 5):
            result = controller.forward(
                estimated_state=measured,
                setpoint_state=spec.state(
                    sites=target.sites, tracking_gain=wp.full((1, 6), gain, dtype=wp.float32, device="cpu")
                ),
                t=0.0,
            )
            np.testing.assert_allclose(result.joints.efforts.numpy(), [gain], atol=1e-5)
        self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0.0))
        self.assertIsNone(
            controller.forward(
                estimated_state=measured, setpoint_state=target, t=0.0, motion_stiffness=wp.ones(6, device="cpu")
            )
        )
        result = controller.forward(
            estimated_state=measured,
            setpoint_state=spec.state(sites=target.sites, tracking_gain=wp.full((1, 6), 5.0, device="cpu")),
            t=0.0,
            motion_stiffness=1000.0,
        )
        np.testing.assert_allclose(result.joints.efforts.numpy(), [5.0], atol=1e-5)
        self.assertTrue(controller.reset(t=0.0, motion_stiffness=wp.ones((1, 6), device="cpu")))
        for value in (wp.zeros((1, 6), dtype=wp.float64, device="cpu"), wp.zeros((1, 5), device="cpu")):
            with self.subTest(dtype=value.dtype, shape=value.shape), self.assertRaises(ValueError):
                spec.state(sites=target.sites, tracking_gain=value)
        self.assertIsNone(controller.forward(estimated_state=measured, t=0.0))
        missing_velocity = spec.joint_state(positions=wp.zeros(6, device="cpu"), as_robot_state=True)
        self.assertIsNone(controller.forward(estimated_state=missing_velocity, setpoint_state=target, t=0.0))

    async def test_live_signal_declarations(self) -> None:
        """Require explicit, declared keys with the correct gain type and shape."""
        base_spec, model = _create_robot("cpu")
        for key, signals in (
            (None, []),
            (SignalKey("gain", wp.float32, (6,)), []),
            (SignalKey("gain", wp.float64, (6,)), [SignalKey("gain", wp.float64, (6,))]),
            (SignalKey("gain", wp.float32, (5,)), [SignalKey("gain", wp.float32, (5,))]),
        ):
            with self.subTest(key=key, signals=signals), self.assertRaisesRegex(ValueError, "motion_stiffness"):
                OperationalSpaceController(
                    robot_spec=RobotSpec(
                        joint_space=base_spec.joint_space, site_space=base_spec.site_space, signals=signals
                    ),
                    model=model,
                    controlled_joint_names=["x"],
                    tool_site_name="tool",
                    motion_stiffness=key,
                    motion_damping=0.0,
                    use_inertia_decoupling=False,
                )

    async def test_disabled_live_signal(self) -> None:
        """Reject signal bindings for disabled wrench feedback."""
        spec, model = _create_robot("cpu")
        key = SignalKey("force_gain", wp.float32, (6,))
        spec = RobotSpec(joint_space=spec.joint_space, site_space=spec.site_space, signals=[key])
        with self.assertRaisesRegex(ValueError, "disabled"):
            OperationalSpaceController(
                robot_spec=spec,
                model=model,
                controlled_joint_names=["x"],
                tool_site_name="tool",
                motion_stiffness=1.0,
                motion_damping=0.0,
                wrench_stiffness=key,
                use_inertia_decoupling=False,
            )

    async def test_usd_tool_sensor_and_gravity(self) -> None:
        """Import ordinary tool/sensor transforms and gravity without changing the stage."""
        stage = _create_usd_robot()
        sensor = UsdGeom.Xform.Define(stage, "/Robot/slider/mount/tool/sensor")
        sensor.AddTranslateOp().Set(Gf.Vec3d(0.1, 0.2, 0.3))
        sensor.AddRotateZOp().Set(90.0)
        scene = UsdPhysics.Scene.Define(stage, "/Scene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, -1, 0))
        scene.CreateGravityMagnitudeAttr(3.0)
        spec = RobotSpec(joint_space=["slide"], site_space=["tool", "sensor"])
        original = stage.GetRootLayer().ExportToString()
        controller = OperationalSpaceController.from_usd_stage(
            stage=stage,
            prim_path="/Robot",
            tool_prim_path="/Robot/slider/mount/tool",
            sensor_prim_path=str(sensor.GetPath()),
            robot_spec=spec,
            controlled_joint_names=["slide"],
            motion_stiffness=1.0,
            motion_damping=0.0,
            use_wrench_feedback=True,
            wrench_stiffness=1.0,
            wrench_selection_axes=wp.spatial_vector(1, 1, 1, 1, 1, 1),
            use_inertia_decoupling=False,
            device="cpu",
        )
        np.testing.assert_allclose(np.asarray(controller._sensor_pose_tcp)[:3], [0.1, 0.2, 0.3], atol=1e-6)
        np.testing.assert_allclose(
            controller._model.gravity.numpy(),
            np.tile([0, -3, 0], (controller._model.world_count + 1, 1)),
            atol=1e-6,
        )
        self.assertEqual(stage.GetRootLayer().ExportToString(), original)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "robot.usda"
            stage.GetRootLayer().Export(str(path))
            loaded = OperationalSpaceController.from_usd_file(
                file_path=path,
                prim_path="/Robot",
                tool_prim_path="/Robot/slider/mount/tool",
                sensor_prim_path=str(sensor.GetPath()),
                robot_spec=spec,
                controlled_joint_names=["slide"],
                motion_stiffness=1.0,
                motion_damping=0.0,
                use_wrench_feedback=True,
                wrench_stiffness=1.0,
                wrench_selection_axes=wp.spatial_vector(1, 1, 1, 1, 1, 1),
                use_inertia_decoupling=False,
                device="cpu",
            )
            np.testing.assert_allclose(np.asarray(loaded._sensor_pose_tcp), np.asarray(controller._sensor_pose_tcp))

    async def test_usd_rejects_moving_sensor(self) -> None:
        """Reject a sensor separated from the tool by a moving joint."""
        stage = _create_usd_robot()
        UsdGeom.Xform.Define(stage, "/Robot/base/sensor")
        with self.assertRaisesRegex(ValueError, "fixed joints"):
            OperationalSpaceController.from_usd_stage(
                stage=stage,
                prim_path="/Robot",
                tool_prim_path="/Robot/slider/mount/tool",
                sensor_prim_path="/Robot/base/sensor",
                robot_spec=RobotSpec(joint_space=["slide"], site_space=["tool", "sensor"]),
                controlled_joint_names=["slide"],
                motion_stiffness=1.0,
                motion_damping=0.0,
                use_inertia_decoupling=False,
                device="cpu",
            )

    async def test_matches_newton_with_dynamics_and_null_space(self) -> None:
        """Match direct Newton efforts with inertia, gravity, hybrid selection and live posture gains."""
        from newton.controllers import ControllerOperationalSpace

        for device in ("cpu", "cuda:0"):
            for partial_inertia in (False, True):
                with self.subTest(device=device, partial_inertia=partial_inertia):
                    spec, model = _create_robot(device, redundant=True)
                    model.set_gravity((0, 0, -9.81))
                    names = ["x", "y", "z", "rx", "ry", "rz", "extra"]
                    options = {
                        "motion_stiffness": None,
                        "motion_damping": None,
                        "use_inertia_decoupling": True,
                        "use_partial_inertia_decoupling": partial_inertia,
                        "use_gravity_compensation": True,
                        "use_wrench_feedforward": True,
                        "use_wrench_feedback": True,
                        "wrench_stiffness": None,
                        "use_motion_wrench_projection": True,
                        "motion_selection_axes": wp.spatial_vector(1, 1, 0, 1, 1, 1),
                        "wrench_selection_axes": wp.spatial_vector(0, 0, 1, 0, 0, 0),
                        "linear_selection_frame_operational": None,
                        "angular_selection_frame_operational": None,
                        "use_null_space_control": True,
                        "null_space_stiffness": None,
                        "null_space_damping": None,
                    }
                    signal_options = {
                        "motion_stiffness": SignalKey("tracking_gain", wp.float32, (6,)),
                        "motion_damping": SignalKey("tracking_damping", wp.float32, (6,)),
                        "wrench_stiffness": SignalKey("force_gain", wp.float32, (6,)),
                        "null_space_stiffness": SignalKey("posture_gain", wp.float32, (7,)),
                        "null_space_damping": SignalKey("posture_damping", wp.float32, (7,)),
                        "linear_selection_frame_operational": SignalKey("linear_frame", wp.float32, (4,)),
                        "angular_selection_frame_operational": SignalKey("angular_frame", wp.float32, (4,)),
                    }
                    spec = RobotSpec(
                        joint_space=spec.joint_space, site_space=spec.site_space, signals=list(signal_options.values())
                    )
                    controller = OperationalSpaceController(
                        robot_spec=spec,
                        model=model,
                        controlled_joint_names=names,
                        tool_site_name="tool",
                        **(options | signal_options),
                    )
                    self.assertIsNotNone(controller._graph)
                    reference = ControllerOperationalSpace(
                        model=model, joints=list(range(7)), tool_sites="tool", **options
                    )
                    inputs, outputs = reference.input(), reference.output()
                    positions = np.array([0.1, -0.2, 0.3, 0.1, -0.2, 0.1, 0.2], dtype=np.float32)
                    velocities = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7], dtype=np.float32)
                    measured = spec.joint_state(
                        names=names,
                        positions=wp.array(positions, device=device),
                        velocities=wp.array(velocities, device=device),
                        as_robot_state=True,
                    )
                    measured = combine_robot_states(
                        measured,
                        spec.spatial_state(
                            names=["tool"],
                            forces=wp.zeros((1, 3), device=device),
                            moments=wp.zeros((1, 3), device=device),
                            as_robot_state=True,
                        ),
                    )
                    target = spec.spatial_state(
                        names=["tool"],
                        positions=wp.array([[0.4, 0.2, 0.1]], dtype=wp.float32, device=device),
                        orientations=wp.array([[1, 0, 0, 0]], dtype=wp.float32, device=device),
                        forces=wp.array([[0, 0, 2]], dtype=wp.float32, device=device),
                        moments=wp.zeros((1, 3), device=device),
                        as_robot_state=True,
                    )
                    target = combine_robot_states(
                        target, spec.joint_state(names=names, positions=wp.ones(7, device=device), as_robot_state=True)
                    )
                    inputs.joint_q.assign(positions)
                    inputs.joint_qd.assign(velocities)
                    inputs.desired_tool_pose_operational.assign(
                        wp.array(
                            [wp.transform(wp.vec3(0.4, 0.2, 0.1), wp.quat(0, 0, 0, 1))],
                            dtype=wp.transform,
                            device=device,
                        )
                    )
                    inputs.desired_wrench_world.assign(
                        wp.array([wp.spatial_vector(0, 0, 2, 0, 0, 0)], dtype=wp.spatial_vector, device=device)
                    )
                    inputs.joint_q_des_null.fill_(1.0)
                    for gain in (2.0, 4.0):
                        live = {
                            "motion_stiffness": wp.array(
                                [wp.spatial_vector(10, 10, 10, 10, 10, 10)], dtype=wp.spatial_vector, device=device
                            ),
                            "motion_damping": wp.array(
                                [wp.spatial_vector(2, 2, 2, 2, 2, 2)], dtype=wp.spatial_vector, device=device
                            ),
                            "wrench_stiffness": wp.array(
                                [wp.spatial_vector(gain, gain, gain, gain, gain, gain)],
                                dtype=wp.spatial_vector,
                                device=device,
                            ),
                            "null_space_stiffness": wp.full(7, gain, dtype=wp.float32, device=device),
                            "null_space_damping": wp.ones(7, device=device),
                            "linear_selection_frame_operational": wp.array(
                                [wp.quat_from_axis_angle(wp.vec3(1, 0, 0), gain / 10)], dtype=wp.quat, device=device
                            ),
                            "angular_selection_frame_operational": wp.array(
                                [wp.quat_from_axis_angle(wp.vec3(0, 1, 0), gain / 10)], dtype=wp.quat, device=device
                            ),
                        }
                        for name, value in live.items():
                            wp.copy(getattr(inputs, name), value)
                        reference.step(inputs=inputs, outputs=outputs, dt=0.0)
                        live_target = spec.state(
                            sites=target.sites,
                            joints=target.joints,
                            tracking_gain=live["motion_stiffness"].view(wp.float32),
                            tracking_damping=live["motion_damping"].view(wp.float32),
                            force_gain=live["wrench_stiffness"].view(wp.float32),
                            posture_gain=live["null_space_stiffness"].reshape((1, 7)),
                            posture_damping=live["null_space_damping"].reshape((1, 7)),
                            linear_frame=live["linear_selection_frame_operational"].view(wp.float32),
                            angular_frame=live["angular_selection_frame_operational"].view(wp.float32),
                        )
                        result = controller.forward(estimated_state=measured, setpoint_state=live_target, t=0.0)
                        self.assertTrue(np.all(np.isfinite(result.joints.efforts.numpy())))
                        np.testing.assert_allclose(
                            result.joints.efforts.numpy(), outputs.joint_f.numpy()[::-1], atol=1e-4
                        )

                    for missing in signal_options.values():
                        incomplete = spec.state(
                            sites=target.sites,
                            joints=target.joints,
                            signals={key: value for key, value in live_target.signals.items() if key != missing},
                        )
                        with self.subTest(missing=missing.name):
                            self.assertIsNone(
                                controller.forward(estimated_state=measured, setpoint_state=incomplete, t=0.1)
                            )

    async def test_usd_accepts_sensor_on_fixed_link(self) -> None:
        """Allow a wrist sensor and tool on different links joined rigidly."""
        stage = _create_usd_robot()
        body = UsdGeom.Xform.Define(stage, "/Robot/sensor_body")
        body.AddTranslateOp().Set(Gf.Vec3d(2, 3, 1))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
        mass.CreateMassAttr(1.0)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1, 1, 1))
        fixed = UsdPhysics.FixedJoint.Define(stage, "/Robot/sensor_mount")
        fixed.CreateBody0Rel().SetTargets(["/Robot/slider"])
        fixed.CreateBody1Rel().SetTargets([body.GetPath()])
        UsdGeom.Xform.Define(stage, "/Robot/sensor_body/sensor")
        controller = OperationalSpaceController.from_usd_stage(
            stage=stage,
            prim_path="/Robot",
            tool_prim_path="/Robot/slider/mount/tool",
            sensor_prim_path="/Robot/sensor_body/sensor",
            robot_spec=RobotSpec(joint_space=["slide"], site_space=["tool", "sensor"]),
            controlled_joint_names=["slide"],
            motion_stiffness=1.0,
            motion_damping=0.0,
            use_inertia_decoupling=False,
            device="cpu",
        )
        self.assertEqual(controller._sensor_site_name, "sensor")

    async def test_operational_pose_and_twist(self) -> None:
        """Interpret desired pose and twist in a translated and rotated operational frame."""
        spec, model = _create_robot("cpu")
        controller = OperationalSpaceController(
            robot_spec=spec,
            model=model,
            controlled_joint_names=["x", "y"],
            tool_site_name="tool",
            motion_stiffness=2.0,
            motion_damping=3.0,
            use_inertia_decoupling=False,
            use_gravity_compensation=False,
            operational_frame_pose_world=wp.transform(
                wp.vec3(2, 3, 0), wp.quat_from_axis_angle(wp.vec3(0, 0, 1), np.pi / 2)
            ),
        )
        measured = spec.joint_state(
            positions=wp.array([0, 0, 0, 0, 3, 2], dtype=wp.float32, device="cpu"),
            velocities=wp.zeros(6, device="cpu"),
            as_robot_state=True,
        )
        target = spec.spatial_state(
            names=["tool"],
            positions=wp.array([[1, 0, 0]], dtype=wp.float32, device="cpu"),
            orientations=wp.array([[np.sqrt(0.5), 0, 0, -np.sqrt(0.5)]], dtype=wp.float32, device="cpu"),
            linear_velocities=wp.array([[1, 0, 0]], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
        np.testing.assert_allclose(result.joints.efforts.numpy(), [5, 0], atol=1e-5)
