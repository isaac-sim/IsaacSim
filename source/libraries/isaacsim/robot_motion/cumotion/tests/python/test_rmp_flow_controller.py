# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Test suite for RmpFlowController class."""

import cumotion
import isaacsim.robot_motion.cumotion as cu_mg
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
from stage_fixture import StandaloneStageTestCase


class TestRmpFlowControllerFranka(StandaloneStageTestCase):
    """Test suite for RmpFlowController with Franka robot."""

    def setUp(self) -> None:
        """Set up test environment before each test."""
        super().setUp()
        self.cumotion_robot = None
        self.world_binding = None
        self.addCleanup(self.release_native_resources)

        # Create cumotion robot configuration
        self.cumotion_robot = cu_mg.load_cumotion_supported_robot("franka")

        # Create world interface
        self.world_binding = mg.WorldBinding(
            self._local_context,
            world_interface=cu_mg.CumotionWorldInterface(),
            obstacle_strategy=mg.ObstacleStrategy(self._local_context),
            tracked_prims=[],
            tracked_collision_api=mg.TrackableApi.PHYSICS_COLLISION,
        )

        # Get robot joint space and site space
        self.robot_joint_space = self.cumotion_robot.controlled_joint_names
        self.robot_site_space = self.cumotion_robot.robot_description.tool_frame_names()

    def release_native_resources(self) -> None:
        """Finish device work before releasing native bindings."""
        try:
            wp.synchronize()
        finally:
            self.world_binding = None
            self.cumotion_robot = None

    # ============================================================================
    # Test initialization
    # ============================================================================

    def _joint_state(self, robot_spec: mg.RobotSpec, positions: np.ndarray) -> mg.RobotState:
        """Build a stationary state in cuMotion's controlled-joint order."""
        return robot_spec.joint_state(
            positions=wp.from_numpy(positions), velocities=wp.zeros(len(positions)), as_robot_state=True
        )

    def test_rmp_flow_controller_with_custom_tool_frame(self) -> None:
        """Test initialization with explicitly specified tool frame."""
        tool_frames = self.cumotion_robot.robot_description.tool_frame_names()
        self.assertGreater(len(tool_frames), 0)

        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            tool_frame=tool_frames[0],
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        self.assertIsNotNone(controller)

    def test_rmp_flow_controller_with_default_tool_frame(self) -> None:
        """Test initialization with default tool frame (None specified)."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            tool_frame=None,
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        self.assertIsNotNone(controller)

    def test_rmp_flow_controller_invalid_joint_space(self) -> None:
        """Test that invalid joint space raises ValueError."""
        # Create a joint space that doesn't contain all controlled joints
        invalid_joint_space = ["joint1", "joint2"]  # Not a superset of controlled joints

        with self.assertRaises(ValueError):
            cu_mg.RmpFlowController(
                cumotion_robot=self.cumotion_robot,
                cumotion_world_interface=self.world_binding.get_world_interface(),
                robot_spec=mg.RobotSpec(joint_space=invalid_joint_space, site_space=self.robot_site_space),
            )

    def test_rmp_flow_controller_invalid_tool_frame(self) -> None:
        """Test that tool frame not in robot_site_space raises ValueError."""
        invalid_tool_frame = "nonexistent_frame"

        with self.assertRaises(ValueError):
            cu_mg.RmpFlowController(
                cumotion_robot=self.cumotion_robot,
                cumotion_world_interface=self.world_binding.get_world_interface(),
                tool_frame=invalid_tool_frame,
                robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
            )

    def test_rmp_flow_controller_invalid_maximum_substep_size_zero(self) -> None:
        """Test that maximum_substep_size of zero raises ValueError."""
        with self.assertRaises(ValueError):
            cu_mg.RmpFlowController(
                cumotion_robot=self.cumotion_robot,
                cumotion_world_interface=self.world_binding.get_world_interface(),
                maximum_substep_size=0.0,
                robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
            )

    def test_rmp_flow_controller_invalid_maximum_substep_size_negative(self) -> None:
        """Test that a negative maximum_substep_size raises ValueError."""
        with self.assertRaises(ValueError):
            cu_mg.RmpFlowController(
                cumotion_robot=self.cumotion_robot,
                cumotion_world_interface=self.world_binding.get_world_interface(),
                maximum_substep_size=-0.01,
                robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
            )

    def test_rmp_flow_controller_with_custom_config_file(self) -> None:
        """Test initialization with custom configuration file."""
        # Note: This test assumes a config file exists. If not, it will use defaults.
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            rmp_flow_configuration_filename="rmp_flow.yaml",
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        self.assertIsNotNone(controller)

    # ============================================================================
    # Test reset method
    # ============================================================================

    def test_missing_estimate_on_reset(self) -> None:
        """Require measured joints on reset, while running without feedback after reset."""
        spec = mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space)
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=spec,
        )
        self.assertFalse(controller.reset(t=0.0))
        self.assertIsNone(controller.forward(t=0.0))

        default_positions = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimate = spec.joint_state(positions=wp.from_numpy(default_positions), as_robot_state=True)
        self.assertTrue(controller.reset(estimated_state=estimate, t=0.0))
        result = controller.forward(t=0.01)
        self.assertIsNotNone(result)
        self.assertEqual(result.robot_spec, spec)
        self.assertEqual(result.joints.position_names, spec.joint_space)

    def test_failed_reset_invalidates_previous_session(self) -> None:
        """Require a successful reset before issuing another command after a rejected reset."""
        spec = mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space)
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=spec,
        )
        positions = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimate = spec.joint_state(positions=wp.from_numpy(positions), as_robot_state=True)
        self.assertTrue(controller.reset(estimated_state=estimate, t=10.0))

        for invalid in (
            mg.RobotSpec(joint_space=["unrelated"]).joint_state(
                positions=wp.zeros(1, dtype=wp.float32), as_robot_state=True
            ),
            spec.joint_state(velocities=wp.zeros(len(spec.joint_space), dtype=wp.float32), as_robot_state=True),
        ):
            with self.subTest(invalid_spec=invalid.robot_spec != spec):
                previous = controller.forward(t=10.0)
                self.assertIsNotNone(previous)
                self.assertFalse(controller.reset(estimated_state=invalid, t=0.0))
                self.assertIsNone(controller.forward(estimated_state=estimate, t=0.1))
                self.assertTrue(controller.reset(estimated_state=estimate, t=10.0))
                recovered = controller.forward(t=10.0)
                self.assertIsNotNone(recovered)
                self.assertIsNot(recovered, previous)

    def test_reset_with_missing_joint_state(self) -> None:
        """Test reset with missing joint state returns False."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        # Create estimated state without joints
        estimated_state = controller.robot_spec.spatial_state(
            names=[self.robot_site_space[0]], positions=wp.zeros((1, 3), dtype=wp.float32), as_robot_state=True
        )

        success = controller.reset(estimated_state=estimated_state, t=0.0)

        self.assertFalse(success)

    def test_reset_with_partial_joint_state(self) -> None:
        """Test reset with partial joint state (missing some joints) returns False."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        # Create estimated state with only some joints
        partial_joint_names = self.cumotion_robot.controlled_joint_names[:3]
        partial_positions = np.zeros(len(partial_joint_names))
        estimated_state = controller.robot_spec.joint_state(
            names=partial_joint_names,
            positions=wp.from_numpy(partial_positions),
            velocities=wp.zeros(len(partial_joint_names)),
            as_robot_state=True,
        )

        success = controller.reset(estimated_state=estimated_state, t=0.0)

        self.assertFalse(success)

    # ============================================================================
    # Test forward method
    # ============================================================================

    def test_forward_before_reset_returns_none(self) -> None:
        """Test that forward returns None before reset."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        desired_state = controller.forward(estimated_state=estimated_state, t=0.1)

        self.assertIsNone(desired_state)

    def test_forward_after_reset(self) -> None:
        """Test forward after successful reset."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # Reset first
        success = controller.reset(estimated_state=estimated_state, t=0.0)
        self.assertTrue(success)

        # Now forward should work
        desired_state = controller.forward(estimated_state=estimated_state, t=0.1)

        self.assertIsNotNone(desired_state)
        self.assertIsNotNone(desired_state.joints)
        self.assertIsNotNone(desired_state.joints.positions)
        self.assertIsNotNone(desired_state.joints.velocities)
        self.assertEqual(len(desired_state.joints.position_names), len(self.cumotion_robot.controlled_joint_names))

    def test_repeated_timestamp_preserves_command(self) -> None:
        """Keep positions and zero velocities unchanged when no simulation time has elapsed."""
        robot_spec = mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space)
        controller = cu_mg.RmpFlowController(self.cumotion_robot, self.world_binding.get_world_interface(), robot_spec)
        q = self.cumotion_robot.robot_description.default_cspace_configuration()
        measured = robot_spec.joint_state(positions=wp.from_numpy(q), as_robot_state=True)
        self.assertTrue(controller.reset(estimated_state=measured, t=0.0))
        command = controller.forward(t=0.0)
        self.assertIsNotNone(command)
        np.testing.assert_allclose(command.joints.positions.numpy(), q, atol=1e-6)
        np.testing.assert_array_equal(command.joints.velocities.numpy(), np.zeros(len(q)))

    def test_unrelated_site_target_matches_no_setpoint(self) -> None:
        """Ignore another site's target while integrating over a nonzero timestep."""
        robot_spec = mg.RobotSpec(joint_space=self.robot_joint_space, site_space=[*self.robot_site_space, "other_tool"])
        controllers = [
            cu_mg.RmpFlowController(self.cumotion_robot, self.world_binding.get_world_interface(), robot_spec)
            for _ in range(2)
        ]
        q = self.cumotion_robot.robot_description.default_cspace_configuration()
        measured = robot_spec.joint_state(positions=wp.from_numpy(q), as_robot_state=True)
        unrelated = robot_spec.spatial_state(
            names=["other_tool"],
            positions=wp.array([[10.0, 0.0, 0.0]]),
            orientations=wp.array([[0.0, 0.0, 0.0, 1.0]]),
            as_robot_state=True,
        )
        for controller in controllers:
            self.assertTrue(controller.reset(estimated_state=measured, t=0.0))
        actual = controllers[0].forward(setpoint_state=unrelated, t=0.05)
        expected = controllers[1].forward(t=0.05)
        self.assertIsNotNone(actual)
        self.assertIsNotNone(expected)
        np.testing.assert_allclose(actual.joints.positions.numpy(), expected.joints.positions.numpy(), atol=1e-6)
        np.testing.assert_allclose(actual.joints.velocities.numpy(), expected.joints.velocities.numpy(), atol=1e-6)

    def test_forward_with_joint_attractor(self) -> None:
        """Test forward with joint space attractor in setpoint."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # Create setpoint with different joint positions
        q_target = q_default.copy()
        q_target[1] = np.pi / 4
        setpoint_state = self._joint_state(controller.robot_spec, q_target)

        # Reset first
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Forward with setpoint
        desired_state = controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=0.1)

        self.assertIsNotNone(desired_state)

    def test_forward_with_position_attractor(self) -> None:
        """Test forward with end-effector position attractor in setpoint."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # Get tool frame name
        tool_frame_name = self.cumotion_robot.robot_description.tool_frame_names()[0]

        # Create setpoint with tool frame position
        target_position = np.array([0.5, 0.0, 0.5])
        setpoint_state = controller.robot_spec.spatial_state(
            names=[tool_frame_name],
            positions=wp.array([target_position]),
            orientations=wp.array([[0.0, 0.0, 0.0, 1.0]]),
            linear_velocities=wp.array([[0.0, 0.0, 0.0]]),
            angular_velocities=wp.array([[0.0, 0.0, 0.0]]),
            as_robot_state=True,
        )

        # Reset first
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Forward with setpoint
        desired_state = controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=0.1)

        self.assertIsNotNone(desired_state)

    def test_forward_with_orientation_attractor(self) -> None:
        """Test forward with end-effector orientation attractor in setpoint."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # Get tool frame name
        tool_frame_name = self.cumotion_robot.robot_description.tool_frame_names()[0]

        # Create setpoint with tool frame orientation
        target_orientation = np.array([1.0, 0.0, 0.0, 0.0])  # Identity quaternion
        setpoint_state = controller.robot_spec.spatial_state(
            names=[tool_frame_name],
            positions=wp.array([[0.5, 0.0, 0.5]]),
            orientations=wp.array([np.asarray(target_orientation)[[1, 2, 3, 0]]]),
            linear_velocities=wp.array([[0.0, 0.0, 0.0]]),
            angular_velocities=wp.array([[0.0, 0.0, 0.0]]),
            as_robot_state=True,
        )

        # Reset first
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Forward with setpoint
        desired_state = controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=0.1)

        self.assertIsNotNone(desired_state)

    def test_forward_with_all_attractors(self) -> None:
        """Test forward with joint, position, and orientation attractors."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        tool_frame_name = self.cumotion_robot.robot_description.tool_frame_names()[0]

        # Create setpoint with joints, position, and orientation
        q_target = q_default.copy()
        q_target[1] = np.pi / 4
        setpoint_state = controller.robot_spec.state(
            joints=controller.robot_spec.joint_state(
                positions=wp.from_numpy(q_target),
                velocities=wp.zeros(len(self.cumotion_robot.controlled_joint_names)),
            ),
            sites=controller.robot_spec.spatial_state(
                names=[tool_frame_name],
                positions=wp.array([[0.5, 0.0, 0.5]]),
                orientations=wp.array([[0.0, 0.0, 0.0, 1.0]]),
                linear_velocities=wp.array([[0.0, 0.0, 0.0]]),
                angular_velocities=wp.array([[0.0, 0.0, 0.0]]),
            ),
        )

        # Reset first
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Forward with setpoint
        desired_state = controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=0.1)

        self.assertIsNotNone(desired_state)

    # ============================================================================
    # Test configuration access
    # ============================================================================

    def test_get_rmp_flow_config(self) -> None:
        """Test getting the RMPflow configuration."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        config = controller.get_rmp_flow_config()
        self.assertIsNotNone(config)
        self.assertIsInstance(config, cumotion.RmpFlowConfig)

    def test_modify_rmp_flow_config(self) -> None:
        """Write and read back a real parameter on the controller-owned RMPflow config."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )
        config = controller.get_rmp_flow_config()
        parameter = "cspace_target_rmp/damping_gain"
        updated = config.get_param(parameter) + 1.0
        config.set_param(parameter, updated)
        self.assertAlmostEqual(controller.get_rmp_flow_config().get_param(parameter), updated)

    # ============================================================================
    # Test edge cases
    # ============================================================================

    def test_multiple_forward_calls(self) -> None:
        """Test multiple consecutive forward calls."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # Reset
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Multiple forward calls
        for i in range(5):
            t = 0.1 * (i + 1)
            desired_state = controller.forward(estimated_state=estimated_state, t=t)
            self.assertIsNotNone(desired_state)

    def test_forward_with_very_small_time_step(self) -> None:
        """Test forward with very small time step."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # Reset
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Forward with very small time step
        desired_state = controller.forward(estimated_state=estimated_state, t=0.001)

        self.assertIsNotNone(desired_state)

    def test_forward_with_large_time_step(self) -> None:
        """Test forward with large time step."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # Reset
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Forward with large time step
        desired_state = controller.forward(estimated_state=estimated_state, t=1.0)

        self.assertIsNotNone(desired_state)

    def test_reset_twice(self) -> None:
        """Test resetting the controller twice."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        # First reset
        success1 = controller.reset(estimated_state=estimated_state, t=0.0)
        self.assertTrue(success1)

        # Second reset
        success2 = controller.reset(estimated_state=estimated_state, t=0.5)
        self.assertTrue(success2)

    def test_forward_with_changing_setpoint(self) -> None:
        """Test forward with changing setpoint over time."""
        controller = cu_mg.RmpFlowController(
            cumotion_robot=self.cumotion_robot,
            cumotion_world_interface=self.world_binding.get_world_interface(),
            robot_spec=mg.RobotSpec(joint_space=self.robot_joint_space, site_space=self.robot_site_space),
        )

        q_default = self.cumotion_robot.robot_description.default_cspace_configuration()
        estimated_state = self._joint_state(controller.robot_spec, q_default)

        tool_frame_name = self.cumotion_robot.robot_description.tool_frame_names()[0]

        # Reset
        controller.reset(estimated_state=estimated_state, t=0.0)

        # Forward with changing setpoints
        for i in range(3):
            target_position = np.array([0.4 + i * 0.1, 0.0, 0.5])
            setpoint_state = controller.robot_spec.spatial_state(
                names=[tool_frame_name],
                positions=wp.array([target_position]),
                orientations=wp.array([[0.0, 0.0, 0.0, 1.0]]),
                linear_velocities=wp.array([[0.0, 0.0, 0.0]]),
                angular_velocities=wp.array([[0.0, 0.0, 0.0]]),
                as_robot_state=True,
            )

            desired_state = controller.forward(
                estimated_state=estimated_state, setpoint_state=setpoint_state, t=0.1 * (i + 1)
            )
            self.assertIsNotNone(desired_state)
