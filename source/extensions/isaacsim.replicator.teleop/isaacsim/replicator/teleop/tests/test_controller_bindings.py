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

"""Regression evidence for exact joint binding and temporary grasp configuration."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import MagicMock, PropertyMock, patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.replicator.teleop import (
    CoordinateSystem,
    GraspConfig,
    GraspController,
    IKSolverType,
    JointMapping,
    RobotIKController,
    TeleopManager,
)
from isaacsim.replicator.teleop.controllers.joint_binding import bind_joint_paths
from pxr import Gf, UsdGeom, UsdPhysics


class TestJointPathBinding(omni.kit.test.AsyncTestCase):
    """Use paths only when they describe articulation DOF order coherently."""

    def test_unavailable_sdk_metadata_reports_a_binding_error(self) -> None:
        """Stopped preview metadata failures become diagnostics rather than uncaught SDK errors."""
        robot = MagicMock()
        robot.is_physics_tensor_entity_valid.return_value = False
        with patch.object(type(robot), "dof_names", new_callable=PropertyMock, create=True) as names:
            names.side_effect = TypeError("object of type 'NoneType' has no len()")
            with self.assertRaisesRegex(ValueError, "DOF metadata is unavailable"):
                bind_joint_paths(robot, ["/Hand/joint"])

    def test_exact_paths_distinguish_repeated_joint_names(self) -> None:
        """The right arm cannot resolve to the left arm's identically named joint."""
        robot = SimpleNamespace(dof_names=["joint", "joint"], dof_paths=[["/Left/joint", "/Right/joint"]])
        self.assertEqual(bind_joint_paths(robot, ["/Right/joint"]), [1])
        robot.dof_names = ["joint", "joint_0"]
        robot.is_physics_tensor_entity_valid = lambda: True
        self.assertEqual(bind_joint_paths(robot, ["/Right/joint"]), [1])

    def test_incomplete_assembled_metadata_allows_only_unique_name_fallback(self) -> None:
        """A truncated USD table cannot shift runtime columns or guess duplicate names."""
        robot = SimpleNamespace(dof_names=["arm", "finger", "mimic"], dof_paths=[["/Wrong/finger"]])
        self.assertEqual(bind_joint_paths(robot, ["/Robot/arm"]), [0])
        robot.dof_names = ["finger", "finger", "mimic"]
        with self.assertRaisesRegex(ValueError, "Cannot bind"):
            bind_joint_paths(robot, ["/Robot/finger"])


class TestLiveIKRebinding(omni.kit.test.AsyncTestCase):
    """Recreate the solver safely when Play reorders an arm's DOF columns."""

    def _bound_arm(self, controller: RobotIKController) -> object:
        arm = controller._arm("right")
        arm.running = arm.enabled = True
        arm.robot = MagicMock(dof_names=["shoulder", "elbow"])
        arm.ctrl = MagicMock()
        arm.arm_dof_paths = ["/Robot/elbow"]
        arm.arm_dof_indices = [0]
        arm.arm_dof_names = ["shoulder"]
        return arm

    def _update(self, controller: RobotIKController) -> None:
        with (
            patch.object(app_utils, "is_playing", return_value=True),
            patch("isaacsim.replicator.teleop.controllers.robot_ik.bind_joint_paths", return_value=[1]),
        ):
            controller.update_targets(None, None, (0.3, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0), dt=1 / 60)

    def test_rebinding_releases_the_previous_solver(self) -> None:
        """The replaced solver is reset and the new one receives the target."""
        controller = RobotIKController()
        arm = self._bound_arm(controller)
        previous = arm.ctrl
        replacement = MagicMock()
        replacement.compute.return_value = None
        with patch.object(controller, "_create_solver", return_value=replacement):
            self._update(controller)
        previous.reset.assert_called_once()
        self.assertIs(arm.ctrl, replacement)
        self.assertEqual(arm.arm_dof_indices, [1])
        replacement.set_target.assert_called_once()

    def test_failed_rebinding_suspends_and_retries_on_the_next_play(self) -> None:
        """A solver that cannot be recreated pauses the side instead of raising from the physics step."""
        controller = RobotIKController()
        arm = self._bound_arm(controller)
        previous = arm.ctrl
        with (
            patch.object(controller, "_create_solver", side_effect=RuntimeError("no solver")),
            patch("isaacsim.replicator.teleop.controllers.robot_ik.carb.log_error") as log_error,
        ):
            self._update(controller)
        log_error.assert_called_once()
        self.assertFalse(arm.running)
        self.assertFalse(arm.runtime_binding_checked)
        self.assertEqual(arm.arm_dof_indices, [0])
        self.assertIs(arm.ctrl, previous)
        previous.set_target.assert_not_called()


class TestGraspTemporaryOverrides(omni.kit.test.AsyncTestCase):
    """Configuration changes are removable and live tensor failures remain visible."""

    async def setUp(self) -> None:
        """Create a stopped-stage drive with authored defaults."""
        await stage_utils.create_new_stage_async()
        self.stage = stage_utils.get_current_stage()
        UsdGeom.Xform.Define(self.stage, "/World/Hand")
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, "/World/Hand/joint")
        self.drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        self.drive.CreateStiffnessAttr(11.0)
        self.drive.CreateDampingAttr(2.0)
        self.drive.CreateMaxForceAttr(50.0)
        self.drive.CreateTargetPositionAttr(0.0)
        self.controller = GraspController()

    async def tearDown(self) -> None:
        """Remove owned layers and close the procedural stage."""
        self.controller.remove_all()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    def test_overrides_restore_without_editing_authored_layers(self) -> None:
        """Removing or replacing a grasp configuration restores the composed defaults."""
        original = self.stage.GetRootLayer().ExportToString()
        before = list(self.stage.GetSessionLayer().subLayerPaths)
        for stiffness in (100.0, 200.0):
            config = GraspConfig(joints=[JointMapping("joint", drive_stiffness=stiffness)])
            self.assertTrue(self.controller.configure("/World/Hand", "right", config))
            self.assertEqual(self.drive.GetStiffnessAttr().Get(), stiffness)
            self.assertEqual(self.stage.GetRootLayer().ExportToString(), original)
            self.assertEqual(len(self.stage.GetSessionLayer().subLayerPaths), len(before) + 1)
        self.controller.remove_all()
        self.controller.remove_all()
        self.assertEqual(self.drive.GetStiffnessAttr().Get(), 11.0)
        self.assertEqual(list(self.stage.GetSessionLayer().subLayerPaths), before)

    def test_live_tensor_failure_does_not_fall_back_to_usd(self) -> None:
        """A live failure cannot silently edit a drive target in a different backend."""
        config = GraspConfig(joints=[JointMapping("joint", target_range=(0, 90))])
        self.assertTrue(self.controller.configure("/World/Hand", "right", config))
        state = self.controller._side("right")
        state.articulation = MagicMock()
        state.articulation.is_physics_tensor_entity_valid.return_value = True
        state.articulation.set_dof_position_targets.side_effect = RuntimeError("write failed")
        state.art_joint_map = {"/World/Hand/joint": (config.joints[0], 0)}
        state.runtime_bound = True
        state.input_value = 1.0
        with (
            patch("isaacsim.replicator.teleop.controllers.grasp.app_utils.is_playing", return_value=True),
            patch(
                "isaacsim.replicator.teleop.controllers.grasp.stage_utils.get_current_stage",
                side_effect=AssertionError("No USD lookup in live control"),
            ),
            self.assertRaisesRegex(RuntimeError, "Tensor target write failed"),
        ):
            self.controller._apply_input(state)
        self.assertEqual(self.drive.GetTargetPositionAttr().Get(), 0.0)
        np.testing.assert_allclose(state.articulation.set_dof_position_targets.call_args.args[0], [[np.pi / 2]])


class TestLiveGraspFailureIsolation(omni.kit.test.AsyncTestCase):
    """A grasp side that cannot bind live is stopped without breaking the physics step."""

    def test_live_failure_disables_only_that_side(self) -> None:
        """Stop the failing side once and keep processing the other side."""
        grasp = MagicMock(is_enabled=True)
        grasp.is_side_tracking_enabled.return_value = True
        grasp.get_side_drive_settings.return_value = ("trigger", None, None)
        grasp.set_input.side_effect = [RuntimeError("Cannot bind live grasp"), None]
        snapshot = SimpleNamespace(inputs=SimpleNamespace(trigger_value=0.5))
        notify = MagicMock()
        with patch("isaacsim.replicator.teleop.teleop_manager.carb.log_error") as log_error:
            TeleopManager._update_grasp_inputs(
                SimpleNamespace(_grasp_controller=grasp, _notify=notify), snapshot, snapshot
            )
        grasp.set_side_tracking_enabled.assert_called_once_with("left", False)
        self.assertEqual(grasp.set_input.call_count, 2)
        log_error.assert_called_once()
        notify.assert_called_once_with("grasp_failure", "left", "Cannot bind live grasp")


class TestRepeatedNamesInPhysics(omni.kit.test.AsyncTestCase):
    """Exercise duplicated arm/link names on one real fixed-base articulation."""

    async def setUp(self) -> None:
        """Create two one-joint branches with identical leaf names."""
        await stage_utils.create_new_stage_async()
        stage = stage_utils.get_current_stage()
        UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").CreateGravityMagnitudeAttr(0.0)
        for path, position in (
            ("/World/Dual/base", (0, 0, 0)),
            ("/World/Dual/Left/tip", (0.2, 0.2, 0)),
            ("/World/Dual/Right/tip", (0.2, -0.2, 0)),
        ):
            body = UsdGeom.Cube.Define(stage, path)
            body.CreateSizeAttr(0.05)
            body.AddTranslateOp().Set(Gf.Vec3d(*position))
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(1.0)
        anchor = UsdPhysics.FixedJoint.Define(stage, "/World/Dual/anchor")
        anchor.CreateBody1Rel().SetTargets(["/World/Dual/base"])
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        for side, offset in (("Left", 0.2), ("Right", -0.2)):
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"/World/Dual/{side}/joint")
            joint.CreateBody0Rel().SetTargets(["/World/Dual/base"])
            joint.CreateBody1Rel().SetTargets([f"/World/Dual/{side}/tip"])
            joint.CreateLocalPos0Attr(Gf.Vec3f(0, offset, 0))
            joint.CreateLocalPos1Attr(Gf.Vec3f(-0.2, 0, 0))
            joint.CreateAxisAttr("Z")
            joint.CreateLowerLimitAttr(-90)
            joint.CreateUpperLimitAttr(90)
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            drive.CreateStiffnessAttr(1000)
            drive.CreateDampingAttr(100)
            drive.CreateMaxForceAttr(1000)
        app_utils.play()
        await app_utils.update_app_async(steps=5)
        self.robot = Articulation("/World/Dual/anchor")

    async def tearDown(self) -> None:
        """Stop physics and discard the fixture."""
        app_utils.stop()
        await app_utils.update_app_async()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    async def test_ik_binds_one_branch_by_absolute_end_effector_path(self) -> None:
        """An IK command moves the selected branch and leaves its sibling untouched."""
        controller = RobotIKController()
        controller.set_coordinate_system(CoordinateSystem.RAW)
        controller.set_articulation_path("left", "/World/Dual")
        controller.set_ee_link_name("left", "/World/Dual/Left/tip")
        result = controller.validate("left")
        self.assertTrue(result.valid, result.message)
        self.assertEqual(result.arm_dof_paths, ["/World/Dual/Left/joint"])
        controller.set_articulation_path("right", "/World/Dual")
        controller.set_ee_link_name("right", "/World/Dual/Right/tip")
        right = controller.validate("right")
        self.assertTrue(right.valid, right.message)
        self.assertEqual(right.arm_dof_paths, ["/World/Dual/Right/joint"])
        self.assertTrue(set(result.arm_dof_indices).isdisjoint(right.arm_dof_indices))
        self.assertTrue(controller.enable("left"))
        target = (0.2 * np.cos(0.3), 0.2 + 0.2 * np.sin(0.3), 0.0)
        indices = bind_joint_paths(self.robot, ["/World/Dual/Left/joint", "/World/Dual/Right/joint"])
        before = self.robot.get_dof_positions().numpy()[0, indices[1]]
        try:
            for _ in range(80):
                controller.update_targets(
                    target, None, None, None, dt=SimulationManager.get_physics_scenes()[0].get_dt()
                )
                await app_utils.update_app_async()
            joints = self.robot.get_dof_positions().numpy()[0]
            self.assertAlmostEqual(float(joints[indices[0]]), 0.3, delta=0.02)
            self.assertAlmostEqual(float(joints[indices[1]]), float(before), delta=1e-4)
            controller.set_solver_type("right", IKSolverType.LEVENBERG_MARQUARDT)
            self.assertTrue(controller.enable("right"))
            right_target = (target[0], -0.2 + 0.2 * np.sin(0.3), 0.0)
            for _ in range(80):
                controller.update_targets(
                    None, None, right_target, None, dt=SimulationManager.get_physics_scenes()[0].get_dt()
                )
                await app_utils.update_app_async()
            final = self.robot.get_dof_positions().numpy()[0]
            self.assertAlmostEqual(float(final[indices[1]]), 0.3, delta=0.02)
            self.assertAlmostEqual(float(final[indices[0]]), float(joints[indices[0]]), delta=1e-4)
        finally:
            controller.destroy("left")
            controller.destroy("right")

    async def test_grasp_binds_only_the_selected_branch(self) -> None:
        """Commands and scripted reports share the selected branch's exact native binding."""
        from isaacsim.replicator.teleop.scripted_arm import _resolve_arm_grasp_dofs

        controller = GraspController()
        indices = bind_joint_paths(self.robot, ["/World/Dual/Left/joint", "/World/Dual/Right/joint"])
        try:
            for branch, selected, sibling in (("Left", indices[0], indices[1]), ("Right", indices[1], indices[0])):
                side = branch.lower()
                self.robot.set_dof_position_targets(np.zeros((1, len(self.robot.dof_names))))
                name = "joint" if branch == "Left" else f"/World/Dual/{branch}/joint"
                self.assertTrue(
                    controller.configure(
                        f"/World/Dual/{branch}", side, GraspConfig(joints=[JointMapping(name, target_range=(0, 30))])
                    )
                )
                controller.set_side_tracking_enabled(side, True)
                controller.set_input(side, 1.0)
                targets = self.robot.get_dof_position_targets().numpy()[0]
                self.assertAlmostEqual(float(targets[selected]), np.pi / 6, delta=1e-6)
                self.assertAlmostEqual(float(targets[sibling]), 0.0, delta=1e-6)
                names, reported_indices = _resolve_arm_grasp_dofs({"grasp": controller}, side)
                self.assertEqual(reported_indices, [selected])
                self.assertEqual(names, [self.robot.dof_names[selected]])
                snapshot = controller.get_side_joint_bindings(side)
                self.assertEqual(snapshot, {f"/World/Dual/{branch}/joint": (names[0], selected)})
                snapshot.clear()
                self.assertTrue(controller.get_side_joint_bindings(side))
                controller.remove_all()
                self.assertEqual(controller.get_side_joint_bindings(side), {})
        finally:
            controller.remove_all()
