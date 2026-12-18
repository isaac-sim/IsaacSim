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

"""Verify selected-joint control with whole-model measurements."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import newton
import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.robot_motion.controllers import JointImpedanceController
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, SignalKey
from pxr import Gf, Usd, UsdGeom, UsdPhysics


def _create_robot(device: str) -> tuple[RobotSpec, newton.Model]:
    """Create a two-link planar robot with simple mass and length properties."""
    if device == "cuda:0" and not wp.is_cuda_available():
        raise unittest.SkipTest("CUDA is unavailable.")

    # Two 1 m, 1 kg links rotate in the XY plane; gravity points along -Y.
    # Each COM is halfway along its link, with rod inertia Izz = m L² / 12.
    builder = newton.ModelBuilder(gravity=wp.vec3(0.0, -10.0, 0.0))
    links = []
    for index in range(2):
        links.append(
            builder.add_link(
                xform=wp.transform(wp.vec3(float(index), 0.0, 0.0), wp.quat_identity()),
                mass=1.0,
                com=wp.vec3(0.5, 0.0, 0.0),
                inertia=wp.mat33(0.01, 0.0, 0.0, 0.0, 1.0 / 12.0, 0.0, 0.0, 0.0, 1.0 / 12.0),
            )
        )
    shoulder = builder.add_joint_revolute(
        parent=-1,
        child=links[0],
        axis=wp.vec3(0.0, 0.0, 1.0),
        armature=0.0,
        label="robot/shoulder",
    )
    elbow = builder.add_joint_revolute(
        parent=links[0],
        child=links[1],
        axis=wp.vec3(0.0, 0.0, 1.0),
        armature=0.0,
        parent_xform=wp.transform(wp.vec3(1.0, 0.0, 0.0), wp.quat_identity()),
        label="robot/elbow",
    )
    builder.add_articulation([shoulder, elbow])
    return RobotSpec(joint_space=["elbow", "shoulder"]), builder.finalize(device=device)


def _create_usd_robot() -> Usd.Stage:
    """Create a USD articulation with two unit-length, unit-mass links."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr(10.0)
    root = UsdGeom.Xform.Define(stage, "/World/Robot")
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    for index, name in enumerate(["upper", "forearm"]):
        link = UsdGeom.Xform.Define(stage, f"/World/Robot/{name}")
        link.AddTranslateOp().Set(Gf.Vec3d(index, 0, 0))
        UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(link.GetPrim())
        mass.CreateMassAttr(1.0)
        mass.CreateCenterOfMassAttr(Gf.Vec3f(0.5, 0, 0))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.01, 1.0 / 12.0, 1.0 / 12.0))
        mass.CreatePrincipalAxesAttr(Gf.Quatf(1))
    shoulder = UsdPhysics.RevoluteJoint.Define(stage, "/World/Robot/shoulder")
    shoulder.CreateBody1Rel().SetTargets(["/World/Robot/upper"])
    shoulder.CreateAxisAttr("Z")
    elbow = UsdPhysics.RevoluteJoint.Define(stage, "/World/Robot/elbow")
    elbow.CreateBody0Rel().SetTargets(["/World/Robot/upper"])
    elbow.CreateBody1Rel().SetTargets(["/World/Robot/forearm"])
    elbow.CreateLocalPos0Attr(Gf.Vec3f(1, 0, 0))
    elbow.CreateAxisAttr("Z")
    return stage


class TestJointImpedanceController(omni.kit.test.AsyncTestCase):
    """Validate impedance control, dynamics, USD factories, and CPU/CUDA execution."""

    async def test_strided_live_signal(self) -> None:
        """Read updated strided stiffness views during CPU and CUDA graph replay."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                gain = SignalKey("tracking_gain", wp.float32, (2,))
                spec = RobotSpec(joint_space=spec.joint_space, signals=[gain])
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=gain,
                    damping=0.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, dtype=wp.float32, device=device),
                    velocities=wp.zeros(2, dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                buffer = wp.zeros((1, 4), dtype=wp.float32, device=device)
                view = buffer[:, ::2]
                self.assertFalse(view.is_contiguous)
                target = spec.state(
                    joints=spec.joint_state(
                        names=["shoulder", "elbow"],
                        positions=wp.array([1.0, 2.0], dtype=wp.float32, device=device),
                    ),
                    tracking_gain=view,
                )
                for value in (2.0, 5.0):
                    # Skipped elements must not leak into the controller's gain vector.
                    buffer.assign(wp.array([[value, 999.0, value + 1.0, 999.0]], dtype=wp.float32, device=device))
                    result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                    np.testing.assert_allclose(result.joints.efforts.numpy(), [2 * (value + 1), value], atol=1e-5)

    async def test_subset_order_and_omitted_velocity(self) -> None:
        """Verify joint-name ordering and zero desired velocities when omitted after a nonzero target."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["elbow", "shoulder"],
                    stiffness=wp.array([10.0, 20.0], dtype=wp.float32, device=model.device),
                    damping=2.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([1, 3], dtype=wp.float32, device="cpu"),
                    velocities=wp.array([0.5, 1.5], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                target = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([2, 5], dtype=wp.float32, device="cpu"),
                    velocities=wp.array([1, 2], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0)
                efforts = dict(zip(result.joints.effort_names, result.joints.efforts.numpy()))
                self.assertEqual(efforts, {"elbow": 21.0, "shoulder": 21.0})
                target = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([2, 5], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=1)
                efforts = dict(zip(result.joints.effort_names, result.joints.efforts.numpy()))
                self.assertEqual(efforts, {"elbow": 17.0, "shoulder": 19.0})

    async def test_live_gains_update_in_controlled_joint_order(self) -> None:
        """Apply both live gains in controlled order and read new values during CPU and CUDA graph replay."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                stiffness = SignalKey("tracking_gain", wp.float32, (2,))
                damping = SignalKey("velocity_gain", wp.float32, (2,))
                spec = RobotSpec(joint_space=spec.joint_space, signals=[stiffness, damping])
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=stiffness,
                    damping=damping,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                self.assertIsNotNone(controller._graph)
                measured = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.zeros(2, device=device),
                    velocities=wp.array([1, 2], dtype=wp.float32, device=device),
                    as_robot_state=True,
                )
                joints = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([1, 2], dtype=wp.float32, device=device),
                    velocities=wp.array([3, 5], dtype=wp.float32, device=device),
                )
                for kp, kd, expected in (([10, 20], [1, 2], [46, 12]), ([20, 30], [3, 4], [72, 26])):
                    target = spec.state(
                        joints=joints,
                        tracking_gain=wp.array([kp], dtype=wp.float32, device=device),
                        velocity_gain=wp.array([kd], dtype=wp.float32, device=device),
                    )
                    result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                    np.testing.assert_allclose(result.joints.efforts.numpy(), expected, atol=1e-5)
                for incomplete in (
                    spec.state(joints=joints, tracking_gain=target.signals[stiffness]),
                    spec.state(joints=joints, velocity_gain=target.signals[damping]),
                ):
                    self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=incomplete, t=0.1))
                self.assertIsNotNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0.2))
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0, stiffness=1.0)
                np.testing.assert_allclose(result.joints.efforts.numpy(), [72, 26], atol=1e-5)
                self.assertIsNone(
                    controller.forward(
                        estimated_state=measured,
                        setpoint_state=spec.state(joints=joints),
                        t=0.0,
                        stiffness=target.signals[stiffness],
                        damping=target.signals[damping],
                    )
                )
                self.assertTrue(controller.reset(t=0.0, damping=1.0))

    async def test_fixed_stiffness_with_live_damping(self) -> None:
        """Control a subset with fixed stiffness and caller-named live damping."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                damping = SignalKey("operator_damping", wp.float32, (1,))
                spec = RobotSpec(joint_space=spec.joint_space, signals=[damping])
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["elbow"],
                    stiffness=10.0,
                    damping=damping,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, device=device),
                    velocities=wp.ones(2, device=device),
                    as_robot_state=True,
                )
                target = spec.state(
                    joints=spec.joint_state(names=["elbow"], positions=wp.ones(1, device=device)),
                    operator_damping=wp.array([[3.0]], dtype=wp.float32, device=device),
                )
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                np.testing.assert_allclose(result.joints.efforts.numpy(), [7.0], atol=1e-5)

    async def test_live_gain_declarations(self) -> None:
        """Reject implicit live gains, undeclared keys, and incompatible signal types or shapes."""
        spec, model = _create_robot("cpu")
        for name in ("stiffness", "damping"):
            for key, signals in (
                (None, []),
                (SignalKey("gain", wp.float32, (2,)), []),
                (SignalKey("gain", wp.float64, (2,)), [SignalKey("gain", wp.float64, (2,))]),
                (SignalKey("gain", wp.float32, (1,)), [SignalKey("gain", wp.float32, (1,))]),
            ):
                with self.subTest(name=name, key=key, signals=signals), self.assertRaisesRegex(ValueError, name):
                    JointImpedanceController(
                        robot_spec=RobotSpec(joint_space=spec.joint_space, signals=signals),
                        model=model,
                        controlled_joint_names=["shoulder", "elbow"],
                        **({"stiffness": 10.0, "damping": 2.0} | {name: key}),
                    )

    async def test_usd_factories_accept_live_gains(self) -> None:
        """Preserve caller-defined gain keys through both USD factories."""
        stage = _create_usd_robot()
        stiffness = SignalKey("tracking_gain", wp.float32, (2,))
        spec = RobotSpec(joint_space=["elbow", "shoulder"], signals=[stiffness])
        directory = self.enterContext(tempfile.TemporaryDirectory())
        path = Path(directory) / "robot.usda"
        stage.GetRootLayer().Export(str(path))
        for factory, source in (
            (JointImpedanceController.from_usd_stage, {"stage": stage}),
            (JointImpedanceController.from_usd_file, {"file_path": path}),
        ):
            with self.subTest(factory=factory.__name__):
                controller = factory(
                    **source,
                    prim_path="/World/Robot",
                    robot_spec=spec,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=stiffness,
                    damping=0.0,
                    device="cpu",
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, device="cpu"),
                    velocities=wp.zeros(2, device="cpu"),
                    as_robot_state=True,
                )
                target = spec.state(
                    joints=spec.joint_state(
                        names=["shoulder", "elbow"],
                        positions=wp.array([1, 2], dtype=wp.float32, device="cpu"),
                    ),
                    tracking_gain=wp.array([[2, 3]], dtype=wp.float32, device="cpu"),
                )
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0.0)
                np.testing.assert_allclose(result.joints.efforts.numpy(), [6.0, 2.0], atol=1e-5)

    async def test_uncontrolled_measurements_still_required(self) -> None:
        """Verify partial control still requires measurements for uncontrolled model joints."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["elbow"],
                    stiffness=10.0,
                    damping=0.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                target = spec.joint_state(
                    names=["elbow"],
                    positions=wp.array([2.0], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                measured = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([0.0, 1.0], dtype=wp.float32, device="cpu"),
                    velocities=wp.array([0.0, 0.0], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                result = controller.forward(estimated_state=measured, setpoint_state=target, t=0)
                self.assertEqual(result.joints.effort_names, ["elbow"])
                np.testing.assert_allclose(result.joints.efforts.numpy(), [10.0])
                measured = spec.joint_state(
                    names=["elbow"],
                    positions=wp.array([1.0], dtype=wp.float32, device="cpu"),
                    velocities=wp.array([0.0], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0))

    async def test_invalid_controlled_joints(self) -> None:
        """Reject empty, duplicate, or unknown controlled-joint selections."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                for names in [[], ["shoulder", "shoulder"], ["missing"]]:
                    with self.subTest(names=names):
                        spec, model = _create_robot(device)
                        with self.assertRaises(ValueError):
                            JointImpedanceController(
                                robot_spec=spec,
                                model=model,
                                controlled_joint_names=names,
                                stiffness=wp.array([10.0, 20.0], dtype=wp.float32, device=model.device),
                                damping=2.0,
                                use_gravity_compensation=False,
                                use_coriolis_compensation=False,
                                use_inertia_decoupling=False,
                            )

    async def test_dynamics_effects(self) -> None:
        """Check each dynamics option against analytic two-link efforts with the option enabled and disabled."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                for effect in ["gravity", "coriolis", "inertia"]:
                    with self.subTest(effect=effect):
                        spec, model = _create_robot(device)

                        # At q = [0, 0], both links extend horizontally along +X.
                        positions = [0.0, np.pi / 2.0] if effect == "coriolis" else [0.0, 0.0]
                        velocities = [1.0, 1.0] if effect == "coriolis" else [0.0, 0.0]
                        target_positions = [1.0, 0.0] if effect == "inertia" else positions
                        measured = spec.joint_state(
                            names=["shoulder", "elbow"],
                            positions=wp.array(positions, dtype=wp.float32, device="cpu"),
                            velocities=wp.array(velocities, dtype=wp.float32, device="cpu"),
                            as_robot_state=True,
                        )
                        target = spec.joint_state(
                            names=["shoulder", "elbow"],
                            positions=wp.array(target_positions, dtype=wp.float32, device="cpu"),
                            as_robot_state=True,
                        )
                        for enabled in [False, True]:
                            controller = JointImpedanceController(
                                robot_spec=spec,
                                model=model,
                                controlled_joint_names=["shoulder", "elbow"],
                                stiffness=1.0,
                                damping=0.0,
                                use_gravity_compensation=enabled and effect == "gravity",
                                use_coriolis_compensation=enabled and effect == "coriolis",
                                use_inertia_decoupling=enabled and effect == "inertia",
                            )
                            result = controller.forward(estimated_state=measured, setpoint_state=target, t=0)
                            efforts = dict(zip(result.joints.effort_names, result.joints.efforts.numpy()))
                            actual = [efforts["shoulder"], efforts["elbow"]]
                            if not enabled:
                                expected = [1.0, 0.0] if effect == "inertia" else [0.0, 0.0]
                            elif effect == "gravity":

                                # g * [m1*L1/2 + m2*(L1 + L2/2), m2*L2/2].
                                expected = [20.0, 5.0]
                            elif effect == "coriolis":

                                # h = m2*L1*L2/2*sin(q2) = 1/2; C = [-h*(2*v1*v2 + v2²), h*v1²].
                                expected = [-1.5, 0.5]
                            else:

                                # M(0) = [[8/3, 5/6], [5/6, 1/3]]; PD acceleration = [1, 0].
                                expected = [8.0 / 3.0, 5.0 / 6.0]
                            np.testing.assert_allclose(actual, expected, rtol=1e-5, atol=1e-6)

    async def test_usd_factories_gravity(self) -> None:
        """Verify stage and file imports include unsaved edits and gravity from outside the robot subtree."""
        for source in ["stage", "file"]:
            with self.subTest(source=source):
                usd_robot = _create_usd_robot()
                spec = RobotSpec(joint_space=["elbow", "shoulder"])

                # Include an unsaved edit in the stage input and its exported file.
                UsdPhysics.Scene(usd_robot.GetPrimAtPath("/World/physicsScene")).GetGravityMagnitudeAttr().Set(20.0)
                if source == "stage":
                    controller = JointImpedanceController.from_usd_stage(
                        stage=usd_robot,
                        prim_path="/World/Robot",
                        robot_spec=spec,
                        controlled_joint_names=["elbow", "shoulder"],
                        stiffness=0.0,
                        damping=0.0,
                        device="cpu",
                        use_coriolis_compensation=False,
                        use_inertia_decoupling=False,
                    )
                else:
                    directory = self.enterContext(tempfile.TemporaryDirectory())
                    file_path = Path(directory) / "robot.usda"
                    usd_robot.GetRootLayer().Export(str(file_path))
                    controller = JointImpedanceController.from_usd_file(
                        file_path=file_path,
                        prim_path="/World/Robot",
                        robot_spec=spec,
                        controlled_joint_names=["elbow", "shoulder"],
                        stiffness=0.0,
                        damping=0.0,
                        device="cpu",
                        use_coriolis_compensation=False,
                        use_inertia_decoupling=False,
                    )
                state = spec.joint_state(
                    positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                result = controller.forward(estimated_state=state, setpoint_state=state, t=0)
                efforts = dict(zip(result.joints.effort_names, result.joints.efforts.numpy()))
                np.testing.assert_allclose([efforts["shoulder"], efforts["elbow"]], [40.0, 10.0], atol=1e-5)

    async def test_usd_stage_missing_robot_prim(self) -> None:
        """Reject a robot prim path that does not exist in the stage."""
        usd_robot = _create_usd_robot()
        with self.assertRaisesRegex(ValueError, "Robot prim does not exist"):
            JointImpedanceController.from_usd_stage(
                stage=usd_robot,
                prim_path="/World/Missing",
                robot_spec=RobotSpec(joint_space=["shoulder", "elbow"]),
                controlled_joint_names=["elbow"],
                stiffness=1.0,
                damping=0.0,
                device="cpu",
            )

    async def test_usd_stage_unsupported_units(self) -> None:
        """Reject a centimetre stage because import requires metre units."""
        usd_robot = _create_usd_robot()
        UsdGeom.SetStageMetersPerUnit(usd_robot, 0.01)
        with self.assertRaisesRegex(ValueError, "stage units of metres and kilograms"):
            JointImpedanceController.from_usd_stage(
                stage=usd_robot,
                prim_path="/World/Robot",
                robot_spec=RobotSpec(joint_space=["shoulder", "elbow"]),
                controlled_joint_names=["elbow"],
                stiffness=1.0,
                damping=0.0,
                device="cpu",
            )

    async def test_usd_stage_multiple_scenes_without_gravity_override(self) -> None:
        """Reject multiple physics scenes when no explicit gravity vector is supplied."""
        usd_robot = _create_usd_robot()
        UsdPhysics.Scene.Define(usd_robot, "/World/otherScene")
        with self.assertRaisesRegex(ValueError, "Multiple physics scenes require an explicit gravity vector"):
            JointImpedanceController.from_usd_stage(
                stage=usd_robot,
                prim_path="/World/Robot",
                robot_spec=RobotSpec(joint_space=["shoulder", "elbow"]),
                controlled_joint_names=["elbow"],
                stiffness=1.0,
                damping=0.0,
                device="cpu",
            )

    async def test_usd_gravity_override_and_partial_control(self) -> None:
        """Verify explicit gravity resolves scene ambiguity and produces efforts only for selected joints."""
        usd_robot = _create_usd_robot()
        UsdPhysics.Scene.Define(usd_robot, "/World/otherScene")
        spec = RobotSpec(joint_space=["shoulder", "elbow"])
        controller = JointImpedanceController.from_usd_stage(
            stage=usd_robot,
            prim_path="/World/Robot",
            robot_spec=spec,
            controlled_joint_names=["elbow"],
            stiffness=0.0,
            damping=0.0,
            device="cpu",
            gravity=(0.0, -4.0, 0.0),
            use_coriolis_compensation=False,
            use_inertia_decoupling=False,
        )
        measured = spec.joint_state(
            positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
            velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        target = spec.joint_state(
            names=["elbow"],
            positions=wp.zeros(1, dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        result = controller.forward(estimated_state=measured, setpoint_state=target, t=0)
        self.assertEqual(result.joints.effort_names, ["elbow"])
        np.testing.assert_allclose(result.joints.efforts.numpy(), [2.0], atol=1e-5)

    async def test_usd_file_missing(self) -> None:
        """Report a clear error when the USD file cannot be opened."""
        directory = self.enterContext(tempfile.TemporaryDirectory())
        with self.assertRaisesRegex(ValueError, "Cannot open USD file"):
            JointImpedanceController.from_usd_file(
                file_path=Path(directory) / "missing.usda",
                prim_path="/World/Robot",
                robot_spec=RobotSpec(joint_space=["shoulder", "elbow"]),
                controlled_joint_names=["elbow"],
                stiffness=1.0,
                damping=0.0,
                device="cpu",
            )

    async def test_missing_target(self) -> None:
        """Reject a call with no target state."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=1.0,
                    damping=1.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=None, t=0))

    async def test_target_without_positions(self) -> None:
        """Reject a velocity-only target because target positions are required."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=1.0,
                    damping=1.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                target = spec.joint_state(
                    names=["shoulder", "elbow"],
                    velocities=wp.ones(2, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0))

    async def test_target_missing_controlled_joint_position(self) -> None:
        """Reject a target that omits the controlled ``elbow`` position."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=1.0,
                    damping=1.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                target = spec.joint_state(
                    names=["shoulder"],
                    positions=wp.ones(1, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0))

    async def test_target_with_partial_velocities(self) -> None:
        """Reject target velocities supplied for only one of the two controlled joints."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=1.0,
                    damping=1.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                target = spec.joint_state(
                    positions=(["shoulder", "elbow"], wp.ones(2, dtype=wp.float32, device="cpu")),
                    velocities=(["shoulder"], wp.ones(1, dtype=wp.float32, device="cpu")),
                    as_robot_state=True,
                )
                self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0))

    async def test_incompatible_state_specs(self) -> None:
        """Reject incompatible measured or target specs in both ``reset`` and ``forward``."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                for incompatible in ["estimated", "setpoint"]:
                    with self.subTest(incompatible=incompatible):
                        spec, model = _create_robot(device)
                        controller = JointImpedanceController(
                            robot_spec=spec,
                            model=model,
                            controlled_joint_names=["elbow"],
                            stiffness=1.0,
                            damping=0.0,
                            use_gravity_compensation=False,
                            use_coriolis_compensation=False,
                            use_inertia_decoupling=False,
                        )
                        other_spec = RobotSpec(joint_space=["elbow", "shoulder", "gripper"])
                        measured_spec = other_spec if incompatible == "estimated" else spec
                        target_spec = other_spec if incompatible == "setpoint" else spec
                        measured = measured_spec.joint_state(
                            names=["shoulder", "elbow"],
                            positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
                            velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
                            as_robot_state=True,
                        )
                        target = target_spec.joint_state(
                            names=["elbow"],
                            positions=wp.zeros(1, dtype=wp.float32, device="cpu"),
                            as_robot_state=True,
                        )
                        self.assertFalse(controller.reset(estimated_state=measured, setpoint_state=target, t=0))
                        self.assertIsNone(controller.forward(estimated_state=measured, setpoint_state=target, t=0))

    async def test_unsupported_topology(self) -> None:
        """Reject floating bases, ball joints, and models containing multiple articulations."""
        for topology in ["floating", "ball", "multiple_articulations"]:
            with self.subTest(topology=topology):
                builder = newton.ModelBuilder()
                link = builder.add_link(mass=1.0, inertia=wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
                if topology == "floating":
                    joint = builder.add_joint_free(child=link, label="joint")
                elif topology == "ball":
                    joint = builder.add_joint_ball(parent=-1, child=link, label="joint")
                else:
                    joint = builder.add_joint_revolute(parent=-1, child=link, label="joint")
                builder.add_articulation([joint])
                if topology == "multiple_articulations":
                    other_link = builder.add_link(
                        mass=1.0,
                        inertia=wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
                    )
                    other_joint = builder.add_joint_revolute(parent=-1, child=other_link, label="other")
                    builder.add_articulation([other_joint])
                model = builder.finalize(device="cpu")
                message = "exactly one articulation" if topology == "multiple_articulations" else "fixed-base"
                with self.assertRaisesRegex(ValueError, message):
                    JointImpedanceController(
                        robot_spec=RobotSpec(joint_space=["joint", "other"]),
                        model=model,
                        controlled_joint_names=["joint"],
                        stiffness=1.0,
                        damping=0.0,
                    )

    async def test_returned_efforts_are_independent(self) -> None:
        """Verify later controller calls do not overwrite previously returned efforts."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["elbow"],
                    stiffness=10.0,
                    damping=0.0,
                    use_gravity_compensation=False,
                    use_coriolis_compensation=False,
                    use_inertia_decoupling=False,
                )
                measured = spec.joint_state(
                    positions=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    velocities=wp.zeros(2, dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                first_target = spec.joint_state(
                    names=["elbow"],
                    positions=wp.array([1.0], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                first = controller.forward(estimated_state=measured, setpoint_state=first_target, t=0)
                np.testing.assert_allclose(first.joints.efforts.numpy(), [10.0])
                second_target = spec.joint_state(
                    names=["elbow"],
                    positions=wp.array([3.0], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                second = controller.forward(estimated_state=measured, setpoint_state=second_target, t=1)
                np.testing.assert_allclose(second.joints.efforts.numpy(), [30.0])

                # Read the original state again after Newton has reused its output buffer.
                np.testing.assert_allclose(first.joints.efforts.numpy(), [10.0])

    async def test_repeated_dynamics_updates(self) -> None:
        """Check CPU and CUDA graphs use changing measurements and targets for all dynamics terms."""
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                spec, model = _create_robot(device)
                controller = JointImpedanceController(
                    robot_spec=spec,
                    model=model,
                    controlled_joint_names=["shoulder", "elbow"],
                    stiffness=1.0,
                    damping=0.0,
                )
                self.assertIsNotNone(controller._graph)
                measured = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([0.0, np.pi / 2.0], dtype=wp.float32, device=model.device),
                    velocities=wp.array([1.0, 1.0], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([1.0, np.pi / 2.0], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                first = controller.forward(estimated_state=measured, setpoint_state=target, t=0)

                self.assertEqual(first.joints.effort_names, ["elbow", "shoulder"])

                # At a right-angle elbow, combine inertia [5/3, 1/3], Coriolis [-3/2, 1/2], and gravity [15, 0].
                np.testing.assert_allclose(first.joints.efforts.numpy(), [5.0 / 6.0, 91.0 / 6.0], atol=1e-5)
                measured = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.zeros(2, dtype=wp.float32, device=model.device),
                    velocities=wp.zeros(2, dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                target = spec.joint_state(
                    names=["shoulder", "elbow"],
                    positions=wp.array([0.0, 1.0], dtype=wp.float32, device=model.device),
                    as_robot_state=True,
                )
                second = controller.forward(estimated_state=measured, setpoint_state=target, t=1)

                # With horizontal links at rest, combine inertia [5/6, 1/3] and gravity [20, 5].
                np.testing.assert_allclose(second.joints.efforts.numpy(), [16.0 / 3.0, 125.0 / 6.0], atol=1e-5)
                np.testing.assert_allclose(first.joints.efforts.numpy(), [5.0 / 6.0, 91.0 / 6.0], atol=1e-5)
