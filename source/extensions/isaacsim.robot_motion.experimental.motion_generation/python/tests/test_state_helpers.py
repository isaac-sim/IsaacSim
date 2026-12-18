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

"""Verify state construction using a shared RobotSpec."""

import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation import (
    JointState,
    RobotSpec,
    RobotState,
    SignalKey,
    SpatialState,
)


class TestStateHelpers(omni.kit.test.AsyncTestCase):
    """Exercise full-space arrays, named subsets, and optional state wrapping."""

    def test_joint_state_without_names(self) -> None:
        """Use the spec's joint order when names are omitted."""
        spec = RobotSpec(joint_space=["shoulder", "elbow"])

        for device in wp.get_devices():
            with self.subTest(device=device):
                # Articulation-style arrays include a leading single-robot dimension.
                positions = wp.array([[0.25, 0.5]], dtype=wp.float32, device=device)
                velocities = wp.array([1.0, 2.0], dtype=wp.float32, device=device)
                joints = spec.joint_state(positions=positions, velocities=velocities)

                self.assertIsInstance(joints, JointState)
                self.assertEqual(joints.position_names, spec.joint_space)
                np.testing.assert_allclose(joints.positions.numpy(), [0.25, 0.5])
                np.testing.assert_allclose(joints.velocities.numpy(), [1.0, 2.0])
                self.assertIsNone(joints.efforts)

    def test_joint_state_named_subsets(self) -> None:
        """Map each quantity's names independently and optionally wrap the result."""
        spec = RobotSpec(joint_space=["shoulder", "elbow", "wrist"])

        # Supply positions in reverse order, and effort for a different joint.
        state = spec.joint_state(
            positions=(["wrist", "shoulder"], wp.array([0.75, 0.25], dtype=wp.float32)),
            efforts=(["elbow"], wp.array([2.0], dtype=wp.float32)),
            as_robot_state=True,
        )

        self.assertIsInstance(state, RobotState)
        self.assertIs(state.robot_spec, spec)
        self.assertEqual(state.joints.position_names, ["shoulder", "wrist"])
        np.testing.assert_allclose(state.joints.positions.numpy(), [0.25, 0.75])
        self.assertEqual(state.joints.effort_names, ["elbow"])
        self.assertIsNone(state.joints.velocities)
        self.assertIsNone(state.sites)
        self.assertEqual(state.signals, {})

    def test_spatial_state_without_names(self) -> None:
        """Use the spec's site order for full spatial arrays."""
        spec = RobotSpec(site_space=["base", "tool"])

        for device in wp.get_devices():
            with self.subTest(device=device):
                positions = wp.array([[0.0, 0.0, 0.0], [0.1, 0.2, 0.3]], dtype=wp.float32, device=device)
                sites = spec.spatial_state(positions=positions)

                self.assertIsInstance(sites, SpatialState)
                self.assertEqual(sites.position_names, spec.site_space)
                np.testing.assert_allclose(sites.positions.numpy(), positions.numpy())
                self.assertIsNone(sites.orientations)

    def test_spatial_state_named_subsets(self) -> None:
        """Combine full arrays and different site subsets in one spatial state."""
        spec = RobotSpec(site_space=["base", "tool"])
        angular_velocities = wp.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=wp.float32)

        state = spec.spatial_state(
            orientations=(["tool"], wp.array([[1.0, 0.0, 0.0, 0.0]], dtype=wp.float32)),
            linear_velocities=(["base"], wp.array([[0.1, 0.0, 0.0]], dtype=wp.float32)),
            angular_velocities=angular_velocities,
            as_robot_state=True,
        )

        self.assertIs(state.robot_spec, spec)
        self.assertEqual(state.sites.orientation_names, ["tool"])
        self.assertEqual(state.sites.linear_velocity_names, ["base"])
        self.assertEqual(state.sites.angular_velocity_names, spec.site_space)
        np.testing.assert_allclose(state.sites.angular_velocities.numpy(), angular_velocities.numpy())
        self.assertIsNone(state.joints)

    def test_state_with_signals(self) -> None:
        """Resolve signal names and retain the supplied substates and arrays."""
        image = SignalKey("wrist_image", wp.uint8, (3, 4, 4))
        enabled = SignalKey("enabled", wp.bool)
        spec = RobotSpec(joint_space=["elbow"], site_space=["tool"], signals=[image, enabled])
        joints = spec.joint_state(positions=wp.array([0.5], dtype=wp.float32))
        sites = spec.spatial_state(positions=wp.array([[0.1, 0.0, 0.3]], dtype=wp.float32))

        for device in wp.get_devices():
            with self.subTest(device=device):
                pixels = wp.zeros((1, 3, 4, 4), dtype=wp.uint8, device=device)
                flag = wp.array([True], dtype=wp.bool, device=device)
                signals = {"wrist_image": pixels, enabled: flag}
                state = spec.state(joints=joints, sites=sites, signals=signals)

                self.assertIs(state.robot_spec, spec)
                self.assertIs(state.joints, joints)
                self.assertIs(state.sites, sites)
                self.assertIs(state.signals[image], pixels)
                self.assertIs(state.signals[enabled], flag)
                # Resolving names must not modify the caller's dictionary.
                self.assertIn("wrist_image", signals)

    def test_invalid_state_data(self) -> None:
        """Preserve the constructors' checks for missing data and invalid layouts."""
        spec = RobotSpec(joint_space=["shoulder", "elbow"], site_space=["tool"])

        # A substate needs at least one quantity.
        with self.assertRaises(ValueError):
            spec.joint_state()
        with self.assertRaises(ValueError):
            spec.spatial_state()

        # Without names, the array must cover the full declared space.
        with self.assertRaises(ValueError):
            spec.joint_state(positions=wp.array([0.5], dtype=wp.float32))

        # Explicit names still have to belong to the spec.
        with self.assertRaises(ValueError):
            spec.joint_state(positions=(["unknown"], wp.array([0.5], dtype=wp.float32)))

        # Spatial positions require XYZ components.
        with self.assertRaises(ValueError):
            spec.spatial_state(positions=wp.array([[0.1, 0.2]], dtype=wp.float32))

        # Existing substates must have the same full layout, including order.
        reversed_spec = RobotSpec(joint_space=["elbow", "shoulder"])
        reversed_joints = reversed_spec.joint_state(positions=wp.array([0.1, 0.2], dtype=wp.float32))
        with self.assertRaises(ValueError):
            spec.state(joints=reversed_joints)

    def test_invalid_signal_data(self) -> None:
        """Reject unknown names, duplicate references, and incompatible signal arrays."""
        enabled = SignalKey("enabled", wp.bool)
        spec = RobotSpec(signals=[enabled])
        flag = wp.array([True], dtype=wp.bool)

        # A name must resolve to a signal already declared in the spec.
        with self.assertRaises(ValueError):
            spec.state(signals={"unknown": flag})

        # A key and its name cannot supply the same signal twice.
        with self.assertRaises(ValueError):
            spec.state(signals={enabled: flag, "enabled": flag})

        # Name lookup does not convert dtypes or relax the required robot dimension.
        with self.assertRaises(ValueError):
            spec.state(signals={"enabled": wp.array([1], dtype=wp.int32)})
        with self.assertRaises(ValueError):
            spec.state(signals={"enabled": wp.array([True, False], dtype=wp.bool)})

    def test_shared_joint_names(self) -> None:
        """Apply one ordered subset to every supplied joint quantity."""
        spec = RobotSpec(joint_space=["shoulder", "elbow", "wrist"])
        state = spec.joint_state(
            names=["wrist", "shoulder"],
            positions=wp.array([0.75, 0.25], dtype=wp.float32),
            velocities=wp.array([3.0, 1.0], dtype=wp.float32),
            efforts=wp.array([6.0, 2.0], dtype=wp.float32),
            as_robot_state=True,
        )

        # Every quantity is mapped from the shared input order into spec order.
        self.assertIs(state.robot_spec, spec)
        self.assertEqual(state.joints.position_names, ["shoulder", "wrist"])
        self.assertEqual(state.joints.velocity_names, ["shoulder", "wrist"])
        self.assertEqual(state.joints.effort_names, ["shoulder", "wrist"])
        np.testing.assert_allclose(state.joints.positions.numpy(), [0.25, 0.75])
        np.testing.assert_allclose(state.joints.velocities.numpy(), [1.0, 3.0])
        np.testing.assert_allclose(state.joints.efforts.numpy(), [2.0, 6.0])

    def test_shared_site_names(self) -> None:
        """Apply shared site names to poses and velocities."""
        spec = RobotSpec(site_space=["base", "left_tool", "right_tool"])
        sites = spec.spatial_state(
            names=["right_tool", "left_tool"],
            positions=wp.array([[3.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=wp.float32),
            angular_velocities=wp.array([[0.0, 0.0, 6.0], [0.0, 0.0, 2.0]], dtype=wp.float32),
        )

        self.assertEqual(sites.position_names, ["left_tool", "right_tool"])
        self.assertEqual(sites.angular_velocity_names, ["left_tool", "right_tool"])
        np.testing.assert_allclose(sites.positions.numpy(), [[1.0, 0.0, 0.0], [3.0, 0.0, 0.0]])
        np.testing.assert_allclose(sites.angular_velocities.numpy(), [[0.0, 0.0, 2.0], [0.0, 0.0, 6.0]])

    def test_shared_names_validation(self) -> None:
        """Reject ambiguous naming and preserve validation for named subsets."""
        spec = RobotSpec(joint_space=["shoulder", "elbow"], site_space=["tool"])
        q = wp.array([0.5], dtype=wp.float32)
        xyz = wp.array([[0.1, 0.0, 0.3]], dtype=wp.float32)

        # Even identical names cannot be given both globally and per field.
        with self.assertRaises(ValueError):
            spec.joint_state(names=["elbow"], positions=(["elbow"], q))
        with self.assertRaises(ValueError):
            spec.spatial_state(names=["tool"], positions=(["tool"], xyz))

        # Shared names still must belong to the spec and match the arrays.
        with self.assertRaises(ValueError):
            spec.joint_state(names=["unknown"], positions=q)
        with self.assertRaises(ValueError):
            spec.joint_state(names=["shoulder", "elbow"], positions=q)
        with self.assertRaises(ValueError):
            spec.spatial_state(names=["unknown"], positions=xyz)

    def test_signal_keywords(self) -> None:
        """Resolve keyword signals while retaining mapping access for reserved names."""
        enabled = SignalKey("enabled", wp.bool)
        image = SignalKey("camera.rgb", wp.uint8, (3, 4, 4))
        joint_sensor = SignalKey("joints", float)
        spec = RobotSpec(signals=[enabled, image, joint_sensor])
        flag = wp.array([True], dtype=wp.bool)
        pixels = wp.zeros((1, 3, 4, 4), dtype=wp.uint8)
        reading = wp.array([0.5], dtype=float)

        # Keywords and the mapping can supply different signals together.
        state = spec.state(enabled=flag, signals={"camera.rgb": pixels, "joints": reading})
        self.assertIs(state.signals[enabled], flag)
        self.assertIs(state.signals[image], pixels)
        self.assertIs(state.signals[joint_sensor], reading)
        self.assertIsNone(state.joints)

        # Typos must not silently declare new signals.
        with self.assertRaises(ValueError):
            spec.state(enabeld=flag)

        # Repeating a signal through both input forms is rejected, even for the same array.
        with self.assertRaises(ValueError):
            spec.state(enabled=flag, signals={"enabled": flag})
        with self.assertRaises(ValueError):
            spec.state(enabled=flag, signals={enabled: flag})

        # Keyword values use the same dtype validation as mapping values.
        with self.assertRaises(ValueError):
            spec.state(enabled=wp.array([1], dtype=int))
