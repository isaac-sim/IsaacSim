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

# Import extension python module we are testing with absolute import path, as if we are an external user (i.e. a different extension)

"""Verify trajectory follower setpoint generation.

The test checks trajectory assignment, reset requirements, start-time offsets,
initial and final joint setpoints, and cleanup behavior when requested times
fall outside the active trajectory interval.
"""

import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import omni.kit.test
import warp as wp


# Having a test class dervived from omni.kit.test.AsyncTestCase declared on the root of the module will make it auto-discoverable by omni.kit.test
class TestTrajectoryFollower(omni.kit.test.AsyncTestCase):
    """Test class for validating the TrajectoryFollower functionality in the motion generation module.

    This class contains comprehensive tests to verify that trajectory following works correctly,
    including trajectory creation, follower initialization, state tracking, timing validation,
    and error handling scenarios. The tests cover various edge cases such as times outside
    the trajectory bounds, proper reset behavior, and trajectory lifecycle management.

    The test validates that the TrajectoryFollower can:
    - Accept and store trajectories created from waypoint paths
    - Track trajectory state and report whether a trajectory is set
    - Follow trajectories with proper position and velocity interpolation
    - Handle timing constraints including start times and end times
    - Clean up trajectories when encountering invalid time requests
    - Require proper reset before trajectory execution
    """

    # Before running each test
    async def setUp(self) -> None:
        """Set up test fixtures before each test method is run."""

    # After running each test
    async def tearDown(self) -> None:
        """Clean up test fixtures after each test method is run."""

    async def test_trajectory_interface(self) -> None:
        """Require a shared spec without imposing base-class initialization."""

        class ConstantTrajectory(mg.Trajectory):
            def __init__(self, state: mg.RobotState) -> None:
                self._state = state

            @property
            def duration(self) -> float:
                return 1.0

            def get_target_state(self, time: float) -> mg.RobotState:
                return self._state

        completed = mg.SignalKey("trajectory_completed", wp.bool)
        speed = mg.SignalKey("speed", float)
        spec = mg.RobotSpec(signals=[completed, speed])
        values = wp.array([1.0], dtype=float, device="cpu")
        state = mg.RobotState(robot_spec=spec, signals={speed: values})
        with self.assertRaises(TypeError):
            ConstantTrajectory(state)

        class SpecTrajectory(ConstantTrajectory):
            @property
            def robot_spec(self) -> mg.RobotSpec:
                return self._state.robot_spec

        trajectory = SpecTrajectory(state)
        follower = mg.TrajectoryFollower(spec, completion_signal=completed)
        follower.set_trajectory(trajectory)
        self.assertTrue(follower.reset(t=0.0))
        result = follower.forward(t=0.5)
        self.assertFalse(result.signals[completed].numpy()[0])
        self.assertIs(result.signals[speed], values)
        self.assertNotIn(completed, state.signals)
        # Completion also remains readable without feedback.
        self.assertTrue(follower.forward(t=2.0).signals[completed].numpy()[0])
        conflicting_state = mg.RobotState(
            robot_spec=spec, signals={completed: wp.array([False], dtype=wp.bool, device="cpu")}
        )
        follower.set_trajectory(SpecTrajectory(conflicting_state))
        self.assertTrue(follower.reset(estimated_state=state, setpoint_state=None, t=0.0))
        self.assertIsNone(follower.forward(estimated_state=state, setpoint_state=None, t=0.5))

    async def test_trajectory_follower(self) -> None:
        """Test trajectory follower functionality including trajectory setting, state tracking, and time-based execution."""
        completed = mg.SignalKey("trajectory_completed", wp.bool)
        spec = mg.RobotSpec(joint_space=["joint_0"], signals=[completed])
        # create a trajectory:
        path = mg.Path(waypoints=np.array([[0.0], [1.0], [2.0]]))
        trajectory = path.to_minimal_time_joint_trajectory(
            max_velocities=np.array([0.5]),
            max_accelerations=np.array([0.1]),
            robot_spec=spec,
            active_joints=["joint_0"],
        )

        # create a trajectory follower:
        follower = mg.TrajectoryFollower(spec, completion_signal=completed)
        mg.TrajectoryFollower(
            mg.RobotSpec(joint_space=spec.joint_space, signals=[completed]), completion_signal=completed
        ).set_trajectory(trajectory)
        other_spec = mg.RobotSpec(joint_space=spec.joint_space, site_space=["extra"], signals=[completed])
        self.assertRaises(
            ValueError, mg.TrajectoryFollower(other_spec, completion_signal=completed).set_trajectory, trajectory
        )
        follower.set_trajectory(trajectory)

        # create a dummy robot state:
        robot_state = mg.RobotState(
            robot_spec=spec,
            joints=mg.JointState.from_name(
                robot_joint_space=["joint_0"],
                positions=(["joint_0"], wp.array([0.0])),
                velocities=(["joint_0"], wp.array([0.0])),
                efforts=(["joint_0"], wp.array([0.0])),
            ),
        )

        # Before calling forward, we must call reset.
        follower.reset(estimated_state=robot_state, setpoint_state=None, t=0.0)

        # by calling forward at t = 0.0, we should get the initial position:
        desired_state = follower.forward(estimated_state=robot_state, setpoint_state=None, t=0.0)
        self.assertIsNotNone(desired_state)
        self.assertFalse(desired_state.signals[completed].numpy()[0])
        self.assertEqual(desired_state.joints.position_names, ["joint_0"])
        self.assertTrue(np.allclose(desired_state.joints.positions.numpy(), np.array([0.0])))
        self.assertTrue(np.allclose(desired_state.joints.velocities.numpy(), np.array([0.0])))
        self.assertIsNone(desired_state.joints.efforts)

        # if we call forward at the end time of the trajectory, we should get the final position:
        desired_state = follower.forward(estimated_state=robot_state, setpoint_state=None, t=trajectory.duration)
        self.assertIsNotNone(desired_state)
        self.assertFalse(desired_state.signals[completed].numpy()[0])
        self.assertEqual(desired_state.joints.position_names, ["joint_0"])
        self.assertTrue(np.allclose(desired_state.joints.positions.numpy(), np.array([2.0])))
        self.assertTrue(np.allclose(desired_state.joints.velocities.numpy(), np.array([0.0])))
        self.assertIsNone(desired_state.joints.efforts)

        # if I set a trajectory, and then I reset,
        # we will still have a trajectory.
        follower.set_trajectory(trajectory)
        reset_value = follower.reset(estimated_state=robot_state, setpoint_state=None, t=0.0)
        self.assertTrue(reset_value)

        # if I set a trajectory, and then give a time before the start time of the trajectory, we should get an error,
        # and the trajectory will be deleted. The desired state should be None.
        follower.set_trajectory(trajectory)
        follower.reset(estimated_state=robot_state, setpoint_state=None, t=0.0)
        desired_state = follower.forward(estimated_state=robot_state, setpoint_state=None, t=-1.0)
        self.assertIsNone(desired_state)
        self.assertFalse(follower.reset(estimated_state=robot_state, setpoint_state=None, t=0.0))

        # After the end time, completion persists without joint or site commands.
        follower.set_trajectory(trajectory)
        follower.reset(estimated_state=robot_state, setpoint_state=None, t=0.0)
        for time in (trajectory.duration + 1.0, trajectory.duration + 2.0):
            desired_state = follower.forward(estimated_state=robot_state, setpoint_state=None, t=time)
            self.assertTrue(desired_state.signals[completed].numpy()[0])
            self.assertIsNone(desired_state.joints)
            self.assertIsNone(desired_state.sites)
        self.assertFalse(follower.reset(estimated_state=robot_state, setpoint_state=None, t=0.0))
        self.assertTrue(
            follower.forward(estimated_state=robot_state, setpoint_state=None, t=trajectory.duration + 3.0)
            .signals[completed]
            .numpy()[0]
        )
        self.assertIsNone(
            follower.forward(
                estimated_state=mg.RobotState(robot_spec=other_spec), setpoint_state=None, t=trajectory.duration + 3.0
            )
        )

        # if the trajectory is set with a start_time of 1.0,
        # then we should be at the end of the trajectory at
        # end_time + 1.0. There should still be a trajectory set.
        follower.set_trajectory(trajectory)
        follower.reset(estimated_state=robot_state, setpoint_state=None, t=1.0)
        desired_state = follower.forward(estimated_state=robot_state, setpoint_state=None, t=trajectory.duration + 1.0)
        self.assertIsNotNone(desired_state)
        self.assertFalse(desired_state.signals[completed].numpy()[0])
        self.assertEqual(desired_state.joints.position_names, ["joint_0"])
        self.assertTrue(np.allclose(desired_state.joints.positions.numpy(), np.array([2.0])))
        self.assertTrue(np.allclose(desired_state.joints.velocities.numpy(), np.array([0.0])))
        self.assertIsNone(desired_state.joints.efforts)

        # We cannot set a trajectory and then run it, if we didn't yet
        # call `reset`:
        follower.set_trajectory(trajectory)
        desired_state = follower.forward(estimated_state=robot_state, setpoint_state=None, t=0.0)
        self.assertIsNone(desired_state)

    async def test_completion_signal_validation(self) -> None:
        """Require a declared scalar boolean completion signal."""
        completed = mg.SignalKey("completed", wp.bool)
        spec = mg.RobotSpec(signals=[completed])

        # Pass the declared SignalKey, not just its name.
        with self.assertRaises(ValueError):
            mg.TrajectoryFollower(spec, completion_signal="completed")

        # A boolean key is not valid unless it is declared in the shared spec.
        undeclared_signal = mg.SignalKey("other", wp.bool)
        with self.assertRaises(ValueError):
            mg.TrajectoryFollower(spec, completion_signal=undeclared_signal)

        # Declaring an integer signal does not make it suitable for completion status.
        integer_signal = mg.SignalKey("completed", int)
        integer_spec = mg.RobotSpec(signals=[integer_signal])
        with self.assertRaises(ValueError):
            mg.TrajectoryFollower(integer_spec, completion_signal=integer_signal)

        # Completion must be a scalar boolean, not a vector containing one boolean.
        vector_signal = mg.SignalKey("completed", wp.bool, (1,))
        vector_spec = mg.RobotSpec(signals=[vector_signal])
        with self.assertRaises(ValueError):
            mg.TrajectoryFollower(vector_spec, completion_signal=vector_signal)

    async def test_missing_trajectory(self) -> None:
        """Report an error when no trajectory has been supplied."""
        completed = mg.SignalKey("completed", wp.bool)
        spec = mg.RobotSpec(signals=[completed])
        follower = mg.TrajectoryFollower(spec, completion_signal=completed)
        state = mg.RobotState(robot_spec=spec)

        # A valid completion signal does not make the follower ready to run.
        # Without a trajectory, forward fails rather than reporting completion.
        self.assertIsNone(follower.forward(estimated_state=state, setpoint_state=None, t=0.0))

        # Reset cannot initialize the follower until a trajectory has been set.
        self.assertFalse(follower.reset(estimated_state=state, setpoint_state=None, t=0.0))
