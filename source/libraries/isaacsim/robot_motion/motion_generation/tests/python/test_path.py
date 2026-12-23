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

"""Verify motion-generation ``Path`` construction and waypoint access.

The tests cover NumPy, Warp, and list-backed waypoint data, waypoint count and
retrieval APIs, and validation for malformed dimensions or out-of-range indices.
"""

import unittest

import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp


class TestPath(unittest.TestCase):
    """Test class for validating Path functionality in the motion generation extension.

    This test class validates the creation, manipulation, and indexing of Path objects from the
    isaacsim.robot_motion.motion_generation module. It tests various input formats including NumPy arrays,
    Warp arrays, and Python lists, while verifying error handling for invalid inputs.
    """

    # Before running each test
    def setUp(self) -> None:
        """Set up test fixtures before each test method is run."""

    # After running each test
    def tearDown(self) -> None:
        """Clean up after each test method is run."""

    def test_path(self) -> None:
        """Test Path creation and manipulation with various input types.

        Tests creating Path objects with NumPy arrays, Warp arrays, and lists.
        Verifies waypoint counting, retrieval, indexing, and error handling for invalid inputs.
        """
        # can create a path using numpy arrays:
        path = mg.Path(waypoints=np.array([[0.0], [1.0], [2.0]]))
        self.assertEqual(path.get_waypoints_count(), 3)
        self.assertTrue(np.allclose(path.get_waypoints().numpy(), np.array([[0.0], [1.0], [2.0]])))

        # can create a path using warp arrays:
        path = mg.Path(waypoints=wp.array([[0.0], [1.0], [2.0]]))
        self.assertEqual(path.get_waypoints_count(), 3)
        self.assertTrue(np.allclose(path.get_waypoints().numpy(), np.array([[0.0], [1.0], [2.0]])))

        # cannot create a path with a non-two-dimensional array:
        self.assertRaises(ValueError, mg.Path, waypoints=np.array([0.0, 1.0, 2.0]))
        self.assertRaises(ValueError, mg.Path, waypoints=wp.array([0.0, 1.0, 2.0]))
        self.assertRaises(ValueError, mg.Path, waypoints=[[[0.0, 1.0, 2.0]]])

        # can create a path using lists:
        path = mg.Path(waypoints=[[0.0], [1.0], [2.0]])
        self.assertEqual(path.get_waypoints_count(), 3)
        self.assertTrue(np.allclose(path.get_waypoints().numpy(), np.array([[0.0], [1.0], [2.0]])))

        # can index a path, and incorrect indices raise an error:
        self.assertTrue(np.allclose(path.get_waypoint_by_index(0), np.array([0.0])))
        self.assertTrue(np.allclose(path.get_waypoint_by_index(1), np.array([1.0])))
        self.assertTrue(np.allclose(path.get_waypoint_by_index(2), np.array([2.0])))
        self.assertRaises(IndexError, path.get_waypoint_by_index, 3)
        self.assertRaises(IndexError, path.get_waypoint_by_index, -1)

    def test_integer_waypoints_produce_floating_point_trajectories(self) -> None:
        """Preserve fractional timing and joint targets for integer waypoint inputs."""
        inputs = [
            [[0], [1]],
            np.array([[0], [1]], dtype=np.int64),
            np.array([[0], [1]], dtype=np.uint32),
        ]
        for device in ["cpu"] + (["cuda:0"] if wp.is_cuda_available() else []):
            inputs.append(wp.array([[0], [1]], dtype=wp.int64, device=device))
        for waypoints in inputs:
            with self.subTest(container=type(waypoints), device=getattr(waypoints, "device", "cpu")):
                path = mg.Path(waypoints)
                self.assertEqual(path.get_waypoints().dtype, wp.float64)
                self.assertEqual(str(path.get_waypoints().device), str(getattr(waypoints, "device", "cpu")))
                trajectory = path.to_minimal_time_joint_trajectory(
                    [1.0], [2.0], mg.RobotSpec(joint_space=["joint"]), ["joint"]
                )
                self.assertAlmostEqual(trajectory.duration, 1.5)
                midpoint = trajectory.get_target_state(0.75)
                np.testing.assert_allclose(midpoint.joints.positions.numpy(), [0.5])
                np.testing.assert_allclose(midpoint.joints.velocities.numpy(), [1.0])
                endpoint = trajectory.get_target_state(trajectory.duration)
                np.testing.assert_allclose(endpoint.joints.positions.numpy(), [1.0])
                np.testing.assert_allclose(endpoint.joints.velocities.numpy(), [0.0])

    def test_constraint_dtype_and_device_conversion(self) -> None:
        """Cast Warp constraints to waypoint precision while preserving the path device."""
        for device in ["cpu"] + (["cuda:0"] if wp.is_cuda_available() else []):
            with self.subTest(device=device):
                waypoints = wp.array([[0.0], [1.0], [2.0]], dtype=wp.float64, device=device)
                path = mg.Path(waypoints)
                self.assertIs(path.get_waypoints(), waypoints)
                velocities = wp.array([1.0], dtype=wp.float32, device=device)
                accelerations = wp.array([2.0], dtype=wp.float32, device=device)
                trajectory = path.to_minimal_time_joint_trajectory(
                    velocities, accelerations, mg.RobotSpec(joint_space=["joint"]), ["joint"]
                )
                reference = path.to_minimal_time_joint_trajectory(
                    [1.0], [2.0], mg.RobotSpec(joint_space=["joint"]), ["joint"]
                )
                self.assertAlmostEqual(trajectory.duration, reference.duration)
                self.assertIsNotNone(trajectory.get_target_state(trajectory.duration / 2))

    def test_host_inputs_use_cpu(self) -> None:
        """Host inputs retain their NumPy dtype and do not inherit the default CUDA device."""
        source = np.arange(12, dtype=np.float32).reshape(3, 4)[:, ::2]
        path = mg.Path(source)
        self.assertTrue(path.get_waypoints().device.is_cpu)
        self.assertEqual(path.get_waypoints().dtype, wp.float32)
        np.testing.assert_array_equal(path.get_waypoints().numpy(), source)
