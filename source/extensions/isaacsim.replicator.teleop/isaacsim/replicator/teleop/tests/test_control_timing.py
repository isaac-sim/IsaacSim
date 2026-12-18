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

"""Verify physics-step control independently of render rate and elapsed wall time."""

from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import carb.eventdispatcher
import numpy as np
import omni.kit.test
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from isaacsim.replicator.teleop import CoordinateSystem, IKSolverType, RobotIKController, TeleopManager
from isaacsim.replicator.teleop.controllers.lm_ik import LMIKController
from isaacsim.replicator.teleop.controllers.locomotion import LocomotionController
from isaacsim.replicator.teleop.controllers.pink_ik import PinkIKController
from isaacsim.replicator.teleop.controllers.position_ik import PositionBasedIKController
from isaacsim.replicator.teleop.controllers.timing import IKTiming
from isaacsim.replicator.teleop.controllers.velocity_ik import VelocityBasedIKController
from isaacsim.replicator.teleop.teleop_input import (
    TeleopControllerState,
    TeleopFrame,
    TeleopInputMode,
    TeleopPollResult,
    TeleopPollStatus,
    TeleopPose,
)
from isaacsim.replicator.teleop.xr_anchor_manager import AnchorRotationMode, XrAnchorManager
from pxr import Gf

from .test_ik_solver_correctness import _linear, _Robot
from .test_teleop_input import _SequenceProvider


def _frame(mode: TeleopInputMode = TeleopInputMode.LIVE) -> TeleopFrame:
    pose = TeleopPose.from_values((0.4, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    return TeleopFrame(
        sequence_id=1,
        monotonic_time_ns=10,
        input_mode=mode,
        right=TeleopControllerState(source_aim_pose=pose, world_aim_pose=pose),
    )


class TestControlTiming(omni.kit.test.AsyncTestCase):
    """Check sample holding, replay pacing, lifecycle cleanup, and moving anchors."""

    def setUp(self) -> None:
        """Create an isolated manager and suppress transport-specific XR integration."""
        self.manager = TeleopManager(interactive=False)
        self.manager.set_coordinate_system(CoordinateSystem.RAW)
        self.manager._tracking_space_retry_failed = True
        self.ik = MagicMock()
        self.manager.set_ik_controller(self.ik)
        self.ik.reset_mock()
        self.playing = patch("isaacsim.replicator.teleop.teleop_manager.app_utils.is_playing", return_value=True)
        self.playing.start()
        self.xr = patch.object(self.manager, "_subscribe_xr_command_bus")
        self.xr.start()

    def tearDown(self) -> None:
        """Release every callback, including when an assertion fails."""
        self.manager.destroy()
        self.xr.stop()
        self.playing.stop()

    def test_one_input_sample_drives_every_physics_substep(self) -> None:
        """Several physics steps reuse one live sample without polling the device again."""
        provider = _SequenceProvider(_frame())
        floating = MagicMock()
        self.manager._floating_controller = floating
        self.manager._floating_tracking_enabled = True
        self.manager._right_floating_assigned = True
        self.assertTrue(self.manager.connect_provider(provider))
        self.manager._on_update(None)
        self.ik.update_targets.assert_not_called()
        for _ in range(4):
            self.manager._on_physics_step(1.0 / 240.0, None)
        self.assertEqual(provider.poll_count, 1)
        self.assertEqual(self.ik.update_targets.call_count, 4)
        self.assertEqual(self.ik.update_targets.call_args.kwargs, {"dt": 1.0 / 240.0})
        self.assertEqual(floating.apply_tracking.call_count, 4)

    def test_connect_during_play_activates_prepared_controllers(self) -> None:
        """Connecting live or replay input after Play must not wait for another Play event."""
        for mode in (TeleopInputMode.LIVE, TeleopInputMode.MCAP_REPLAY):
            with self.subTest(mode=mode), patch.object(self.manager, "_on_timeline_play") as activate:
                provider = _SequenceProvider(_frame(mode), mode)
                self.assertTrue(self.manager.connect_provider(provider))
                activate.assert_called_once_with()
                self.manager.disconnect()

    def test_connect_while_stopped_preserves_standby(self) -> None:
        """A stopped timeline only prepares input; it cannot activate floating motion."""
        with (
            patch("isaacsim.replicator.teleop.teleop_manager.app_utils.is_playing", return_value=False),
            patch.object(self.manager, "_on_timeline_play") as activate,
        ):
            self.assertTrue(self.manager.connect_provider(_SequenceProvider(_frame(), TeleopInputMode.LIVE)))
            activate.assert_not_called()

    def test_repeated_activation_preserves_a_running_floating_handle(self) -> None:
        """An existing runtime handle must survive a repeated activation request."""
        floating = MagicMock()
        floating.is_configured.return_value = True
        floating.is_running.return_value = True
        self.manager.set_floating_controller(floating)
        self.manager.set_floating_side_assigned("right", True)
        self.manager._on_timeline_play()
        floating.enable.assert_not_called()

    def test_replay_advances_only_on_physics_steps(self) -> None:
        """Render updates cannot consume replay frames or change its command sequence."""
        provider = _SequenceProvider(_frame(TeleopInputMode.MCAP_REPLAY), TeleopInputMode.MCAP_REPLAY)
        self.assertTrue(self.manager.connect_provider(provider))
        for _ in range(5):
            self.manager._on_update(None)
        self.assertEqual(provider.poll_count, 0)
        for _ in range(3):
            self.manager._on_physics_step(1.0 / 120.0, None)
        self.assertEqual(provider.poll_count, 3)
        self.assertEqual(self.ik.update_targets.call_count, 3)
        with patch("isaacsim.replicator.teleop.teleop_manager.app_utils.is_playing", return_value=False):
            self.manager._on_physics_step(1.0 / 120.0, None)
        self.assertEqual(provider.poll_count, 3)

    def test_paused_and_invalid_steps_apply_no_commands(self) -> None:
        """Paused physics and invalid timesteps must not integrate controller state."""
        self.manager.connect_provider(_SequenceProvider(_frame()))
        self.manager._on_update(None)
        for dt in (0.0, -0.1, float("nan"), float("inf")):
            self.manager._on_physics_step(dt, None)
        with patch("isaacsim.replicator.teleop.teleop_manager.app_utils.is_playing", return_value=False):
            self.manager._on_physics_step(1.0 / 60.0, None)
        self.ik.update_targets.assert_not_called()

    def test_pause_stops_motion_without_restoring_spawn_poses(self) -> None:
        """Pause retains floating and Teleport poses; Stop owns reset behavior."""
        self.manager.connect_provider(_SequenceProvider(_frame()))
        floating = MagicMock()
        locomotion = MagicMock()
        self.manager._floating_controller = floating
        self.manager._locomotion_controller = locomotion
        self.manager._on_simulation_pause_event(None)
        floating.reset_targets.assert_called_once_with()
        floating.disable.assert_not_called()
        locomotion.stop_motion.assert_called_once_with()
        locomotion.disable.assert_not_called()
        self.ik.stop_motion.assert_called_once_with()

    def test_manual_targets_follow_the_marker_origin_on_substeps(self) -> None:
        """Moving the Manual Control origin affects targets before another app poll."""
        self.manager.connect_provider(_SequenceProvider(_frame(TeleopInputMode.DEBUG)))
        self.manager._on_update(None)
        markers = MagicMock()
        self.manager._markers_manager = markers
        for offset in (0.1, 0.2):
            markers.get_marker_world_pose.return_value = ((offset, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
            self.manager._on_physics_step(1 / 120, None)
        self.assertEqual([call.args[2][0] for call in self.ik.update_targets.call_args_list], [0.1, 0.2])

    def test_disconnect_and_destroy_remove_owned_physics_callbacks(self) -> None:
        """A disconnected manager cannot command a held sample on later physics steps."""
        self.manager.connect_provider(_SequenceProvider(_frame()))
        callback_id = self.manager._physics_callback_id
        lifecycle_subscriptions = self.manager._simulation_subscriptions.copy()
        self.assertIn(callback_id, SimulationManager._callbacks)
        self.manager._on_update(None)
        self.manager.disconnect()
        self.assertNotIn(callback_id, SimulationManager._callbacks)
        self.manager._on_physics_step(1.0 / 60.0, None)
        self.ik.update_targets.assert_not_called()
        self.manager.destroy()
        self.assertEqual(self.manager._simulation_subscriptions, [])
        # Keeping a Python reference to a guard must not keep its observer active.
        self.manager._is_connected = True
        try:
            with patch.object(self.manager, "_on_timeline_play") as activate:
                carb.eventdispatcher.get_eventdispatcher().dispatch_event(
                    event_name=SimulationEvent.SIMULATION_STARTED.value
                )
                activate.assert_not_called()
        finally:
            self.manager._is_connected = False
            lifecycle_subscriptions.clear()

    def test_missing_input_clears_held_motion(self) -> None:
        """A failed poll stops velocity motion and prevents reuse of an older frame."""
        provider = _SequenceProvider(_frame())
        self.manager.connect_provider(provider)
        self.manager._on_update(None)
        floating = MagicMock()
        locomotion = MagicMock()
        self.manager._floating_controller = floating
        self.manager._locomotion_controller = locomotion
        with patch.object(provider, "poll", return_value=TeleopPollResult(TeleopPollStatus.NO_DATA)):
            self.manager._on_update(None)
        self.manager._on_physics_step(1.0 / 60.0, None)
        self.ik.update_targets.assert_not_called()
        floating.reset_targets.assert_called_once_with()
        locomotion.stop_motion.assert_called_once_with()

    def test_physics_steps_recompose_targets_after_locomotion(self) -> None:
        """Held source poses follow the current base transform on every substep."""
        offset = [0.0]

        def finalize(frame: TeleopFrame, *, dt: float | None = None) -> TeleopFrame:
            return replace(
                frame,
                right=replace(
                    frame.right, world_aim_pose=TeleopPose.from_values((offset[0], 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
                ),
            )

        def move(*_args: object, dt: float) -> None:
            offset[0] += dt

        locomotion = MagicMock()
        locomotion.update.side_effect = move
        self.manager._locomotion_controller = locomotion
        self.manager._locomotion_tracking_enabled = True
        self.manager.connect_provider(_SequenceProvider(_frame()))
        with patch.object(self.manager, "_finalize_source_frame", side_effect=finalize):
            self.manager._on_update(None)
            for _ in range(3):
                self.manager._on_physics_step(0.01, None)
        np.testing.assert_allclose(
            [call.args[2][0] for call in self.ik.update_targets.call_args_list], [0.01, 0.02, 0.03]
        )
        self.assertAlmostEqual(self.manager.last_input_frame.right.world_aim_pose.position[0], 0.03)

    def test_replay_joint_trajectory_ignores_render_grouping(self) -> None:
        """The same caller-paced replay and physics dt produce the same joint commands."""
        trajectories = []
        for render_updates in (1, 4):
            robot = _Robot(_linear, (0.0, 0.0, 0.0))
            solver = VelocityBasedIKController(robot, robot, 1, 3, gain=5.0)
            commands = []

            def control(_left: object, _left_rot: object, right: tuple, rot: tuple, *, dt: float) -> None:
                solver.set_target(right, rot, dt=dt)
                robot.q = solver.compute(dt=dt)
                commands.append(robot.q.copy())

            provider = _SequenceProvider(_frame(TeleopInputMode.MCAP_REPLAY), TeleopInputMode.MCAP_REPLAY)
            self.manager.connect_provider(provider)
            self.ik.update_targets.side_effect = control
            for _ in range(60):
                for _ in range(render_updates):
                    self.manager._on_update(None)
                self.manager._on_physics_step(1.0 / 120.0, None)
            self.assertEqual(provider.poll_count, 60)
            trajectories.append(np.asarray(commands))
            self.manager.disconnect()
        np.testing.assert_array_equal(*trajectories)


class TestSolverSimulationTime(omni.kit.test.AsyncTestCase):
    """Check explicit integration time and nominal 60 Hz tuning across backends."""

    def test_velocity_integration_uses_simulation_dt(self) -> None:
        """Wall-clock pauses must not affect the integration interval."""
        robot = _Robot(_linear, (0.0, 0.0, 0.0))
        solver = VelocityBasedIKController(robot, robot, 1, 3, method="pseudoinverse", gain=2.0)
        solver.set_target((0.1, 0.0, 0.0), None)
        np.testing.assert_allclose(solver.compute(dt=0.01), [0.002, 0.0, 0.0])
        np.testing.assert_allclose(solver.compute(dt=0.02), [0.004, 0.0, 0.0])
        with self.assertRaises(ValueError):
            solver.compute(dt=0.0)

    def test_filter_and_step_caps_preserve_simulated_time(self) -> None:
        """A higher physics rate preserves filter decay and maximum joint speed."""
        self.assertAlmostEqual(
            IKTiming(smoothing_time=0.2).retention(0.005) ** 2, IKTiming(smoothing_time=0.2).retention(0.01)
        )
        for kind in (PositionBasedIKController, VelocityBasedIKController, LMIKController):
            with self.subTest(solver=kind.__name__):
                endpoints = []
                for hz in (60, 120):
                    robot = _Robot(_linear, (0.0, 0.0, 0.0), lower=-10.0, upper=10.0)
                    kwargs = {"forward_kinematics": _linear} if kind is LMIKController else {}
                    solver = kind(robot, robot, 1, 3, timing=IKTiming(max_joint_speed=0.6), **kwargs)
                    for _ in range(hz // 2):
                        solver.set_target((2.0, 0.0, 0.0), None, dt=1 / hz)
                        before = robot.q.copy()
                        robot.q = solver.compute(dt=1 / hz)
                        self.assertLessEqual(np.max(np.abs(robot.q - before)), 0.6 / hz + 1e-10)
                    endpoints.append(robot.q)
                np.testing.assert_allclose(*endpoints, atol=1e-7)

    def test_filtering_has_the_same_decay_at_60_and_120_hz(self) -> None:
        """Held inputs are smoothed once per simulation step, with a fixed time constant."""
        for kind in (PositionBasedIKController, VelocityBasedIKController, LMIKController):
            endpoints = []
            for hz in (60, 120):
                robot = _Robot(_linear, (0.0, 0.0, 0.0))
                kwargs = {"forward_kinematics": _linear} if kind is LMIKController else {}
                solver = kind(robot, robot, 1, 3, timing=IKTiming(smoothing_time=1.6), **kwargs)
                solver.set_target((0.0, 0.0, 0.0), None, dt=1 / hz)
                for _ in range(hz // 10):
                    solver.set_target((1.0, 0.0, 0.0), None, dt=1 / hz)
                filtered = solver._goal_position if kind is VelocityBasedIKController else solver._filtered_position
                endpoints.append(filtered)
            np.testing.assert_allclose(*endpoints, atol=1e-12)

    def test_pink_receives_simulation_dt_for_qp_and_integration(self) -> None:
        """PINK receives the same dt used to integrate its returned joint velocity."""
        solver = object.__new__(PinkIKController)
        solver._filtered_position = np.zeros(3)
        solver._filtered_orientation = None
        solver._robot = _Robot(_linear, (0.0, 0.0, 0.0))
        solver._arm_dof_indices = solver._all_sim_to_pin = solver._sim_to_pin_ctrl = solver._pin_ctrl_to_sim = (
            np.arange(3)
        )
        solver._ee_task = MagicMock()
        solver._configuration = MagicMock()
        solver._tasks = []
        solver._solver_name = "daqp"
        solver.timing = IKTiming(response_rate=20.0)
        solver._solve_ik_fn = MagicMock(return_value=np.ones(3))
        with patch.object(solver, "_world_goal_to_root_frame_se3", return_value=None):
            np.testing.assert_allclose(solver.compute(dt=0.005), np.full(3, 0.005))
        self.assertEqual(solver._solve_ik_fn.call_args.args[2], 0.005)

    def test_teleport_locomotion_distance_is_independent_of_physics_rate(self) -> None:
        """Physical movement speeds describe the same distance at different step rates."""
        distances = []
        for hz in (60, 120):
            controller = LocomotionController()
            controller._running = True
            controller._base_xform = MagicMock()
            input_state = SimpleNamespace(inputs=SimpleNamespace(thumbstick_y=1.0))
            with patch.object(controller, "_apply_movement") as move:
                for _ in range(hz):
                    controller.update(input_state, None, dt=1 / hz)
            distances.append(sum(call.args[0] for call in move.call_args_list))
        self.assertAlmostEqual(*distances)

    def test_anchor_yaw_smoothing_uses_simulation_time(self) -> None:
        """Anchor smoothing must not vary with rendering speed or double-tick in previews."""
        results = []
        identity = Gf.Matrix4d(1.0)
        rotated = Gf.Matrix4d(1.0).SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 90.0))
        for hz in (60, 120):
            anchor = XrAnchorManager(rotation_mode=AnchorRotationMode.FOLLOW_PRIM_SMOOTHED)
            anchor._compute_rotation(identity, Gf.Quatd(1.0), dt=0.0)
            with patch("isaacsim.replicator.teleop.xr_anchor_manager.time.monotonic", side_effect=AssertionError):
                for _ in range(hz // 2):
                    anchor._compute_rotation(rotated, Gf.Quatd(1.0), dt=1.0 / hz)
                    # App-only refreshes while playing must not integrate another step.
                    result = anchor._compute_rotation(rotated, Gf.Quatd(1.0), dt=0.0)
            results.append(np.array([result.GetReal(), *result.GetImaginary()]))
        np.testing.assert_allclose(*results, atol=1e-10)

    def test_velocity_feedforward_is_cleared_on_suspend_switch_and_failed_solve(self) -> None:
        """A velocity command never remains active after tracking stops or changes backend."""
        controller = RobotIKController()
        arm = controller._arm("right")
        robot = _Robot(_linear, (0.0, 0.0, 0.0))
        arm.robot = MagicMock()
        arm.robot.get_dof_positions = robot.get_dof_positions
        arm.arm_dof_indices = [0, 1, 2]
        arm.solver_type = IKSolverType.VELOCITY_BASED
        arm.ctrl = MagicMock()
        arm.ctrl.compute.return_value = np.array([0.01, 0.0, 0.0])
        controller._apply_ik_result(arm, dt=0.005)
        np.testing.assert_array_equal(arm.robot.set_dof_velocity_targets.call_args.args[0], [2.0, 0.0, 0.0])
        controller.suspend("right")
        np.testing.assert_array_equal(arm.robot.set_dof_velocity_targets.call_args.args[0], np.zeros(3))

        controller._apply_ik_result(arm, dt=0.005)
        arm.ctrl.compute.return_value = None
        controller._apply_ik_result(arm, dt=0.005)
        np.testing.assert_array_equal(arm.robot.set_dof_velocity_targets.call_args.args[0], np.zeros(3))
        arm.ctrl.compute.return_value = np.array([0.01, 0.0, 0.0])
        controller._apply_ik_result(arm, dt=0.005)
        arm.solver_type = IKSolverType.POSITION_BASED
        controller._apply_ik_result(arm, dt=0.005)
        np.testing.assert_array_equal(arm.robot.set_dof_velocity_targets.call_args.args[0], np.zeros(3))
        position_calls = arm.robot.set_dof_position_targets.call_count
        arm.ctrl.compute.return_value = np.full(3, np.nan)
        controller._apply_ik_result(arm, dt=0.005)
        self.assertEqual(arm.robot.set_dof_position_targets.call_count, position_calls)

    def test_carry_toggle_survives_press_release_between_physics_steps(self) -> None:
        """Short button edges survive faster input sampling without repeating on substeps."""
        controller = LocomotionController()
        controller._running = True
        controller._base_xform = MagicMock()
        released = SimpleNamespace(inputs=SimpleNamespace(primary_click=False))
        pressed = SimpleNamespace(inputs=SimpleNamespace(primary_click=True))
        with patch.object(controller, "set_carry_tracking_space") as toggle:
            controller.process_input_events(pressed)
            controller.process_input_events(released)
            for _ in range(4):
                controller.update(released, None, dt=1 / 240)
        toggle.assert_called_once_with(True)


class TestPhysicalTimingSettings(omni.kit.test.AsyncTestCase):
    """Check physical-unit timing without assuming an experience rate."""

    def test_rates_and_smoothing_work_at_arbitrary_physics_intervals(self) -> None:
        """A target-rate limit and smoothing time keep their units across experiences."""
        endpoints = []
        for dt in (0.005, 0.02):
            robot = _Robot(_linear, (0.0, 0.0, 0.0), lower=-10, upper=10)
            timing = IKTiming(smoothing_time=0.12, max_joint_speed=0.7)
            solver = VelocityBasedIKController(robot, robot, 1, 3, timing=timing)
            solver.set_target((0, 0, 0), None, dt=dt)
            for _ in range(round(0.4 / dt)):
                solver.set_target((2, 0, 0), None, dt=dt)
                before = robot.q.copy()
                robot.q = solver.compute(dt=dt)
                self.assertLessEqual(np.max(np.abs(robot.q - before)), timing.max_joint_speed * dt + 1e-12)
            endpoints.append(solver._goal_position.copy())
        np.testing.assert_allclose(*endpoints, atol=1e-12)

    def test_omitted_dt_uses_the_active_scene_timestep(self) -> None:
        """Direct callers inherit the scene dt rather than a hard-coded frame period."""
        robot = _Robot(_linear, (0.0, 0.0, 0.0))
        solver = VelocityBasedIKController(robot, robot, 1, 3, method="pseudoinverse", gain=2.0)
        solver.set_target((0.1, 0, 0), None)
        with patch.object(
            SimulationManager, "get_physics_scenes", return_value=[SimpleNamespace(get_dt=lambda: 0.004)]
        ):
            np.testing.assert_allclose(solver.compute(), [0.0008, 0, 0])

    def test_multiple_scenes_require_an_explicit_interval(self) -> None:
        """An ambiguous scene cannot supply a silently selected control timestep."""
        from isaacsim.replicator.teleop.controllers.timing import resolve_control_dt

        with patch.object(SimulationManager, "get_physics_scenes", return_value=[object(), object()]):
            with self.assertRaisesRegex(ValueError, "Pass dt explicitly"):
                resolve_control_dt(None)
            self.assertEqual(resolve_control_dt(0.004), 0.004)
