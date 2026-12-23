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

"""Verify pose conversions and joint mappings between Isaac Sim and Pinocchio."""

from collections.abc import Callable

import numpy as np
import pinocchio as pin
import pytest
import warp as wp
from isaacsim.robot_motion.pink.impl.utils import (
    isaac_sim_position_quaternion_to_se3,
    map_joint_positions_to_pinocchio,
    map_pinocchio_velocity_to_joint_state,
    se3_to_isaac_sim_position_quaternion,
)


class TestSE3Conversions:
    """Test suite for isaac_sim_position_quaternion_to_se3 and se3_to_isaac_sim_position_quaternion."""

    def setup_method(self) -> None:
        """Prepare the SE3 Conversions test fixture."""

    def teardown_method(self) -> None:
        """Clean up the SE3 Conversions test fixture."""

    # ========================================================================
    # isaac_sim_position_quaternion_to_se3
    # ========================================================================

    def test_identity_transform(self) -> None:
        """Identity position and quaternion produce identity SE3."""
        se3 = isaac_sim_position_quaternion_to_se3(
            position=np.array([0.0, 0.0, 0.0]),
            quaternion=np.array([0.0, 0.0, 0.0, 1.0]),
        )
        assert np.allclose(se3.translation, [0.0, 0.0, 0.0])
        assert np.allclose(se3.rotation, np.eye(3))

    def test_translation_only(self) -> None:
        """Non-zero translation with identity rotation."""
        se3 = isaac_sim_position_quaternion_to_se3(
            position=np.array([1.0, 2.0, 3.0]),
            quaternion=np.array([0.0, 0.0, 0.0, 1.0]),
        )
        assert np.allclose(se3.translation, [1.0, 2.0, 3.0])
        assert np.allclose(se3.rotation, np.eye(3))

    def test_rotation_90_about_z(self) -> None:
        """90-degree rotation about Z axis."""
        # Isaac Sim quaternion (x, y, z, w): 90 deg about Z
        c = np.cos(np.pi / 4)
        s = np.sin(np.pi / 4)
        se3 = isaac_sim_position_quaternion_to_se3(
            position=np.zeros(3),
            quaternion=np.array([0.0, 0.0, s, c]),
        )
        expected_rot = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=float)
        assert np.allclose(se3.rotation, expected_rot, atol=1e-10)

    def test_rotation_90_about_y(self) -> None:
        """90-degree rotation about Y axis."""
        c = np.cos(np.pi / 4)
        s = np.sin(np.pi / 4)
        se3 = isaac_sim_position_quaternion_to_se3(
            position=np.zeros(3),
            quaternion=np.array([0.0, s, 0.0, c]),
        )
        expected_rot = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], dtype=float)
        assert np.allclose(se3.rotation, expected_rot, atol=1e-10)

    def test_accepts_warp_arrays(self) -> None:
        """Function accepts wp.array inputs."""
        se3 = isaac_sim_position_quaternion_to_se3(
            position=wp.array([1.0, 2.0, 3.0], dtype=wp.float32),
            quaternion=wp.array([0.0, 0.0, 0.0, 1.0], dtype=wp.float32),
        )
        assert np.allclose(se3.translation, [1.0, 2.0, 3.0], atol=1e-5)

    def test_accepts_lists(self) -> None:
        """Function accepts plain Python lists."""
        se3 = isaac_sim_position_quaternion_to_se3(
            position=[1.0, 0.0, 0.0],
            quaternion=[0.0, 0.0, 0.0, 1.0],
        )
        assert np.allclose(se3.translation, [1.0, 0.0, 0.0])

    def test_invalid_position_size(self) -> None:
        """ValueError for position with wrong number of elements."""
        with pytest.raises(ValueError):
            isaac_sim_position_quaternion_to_se3(
                position=np.array([1.0, 2.0]),
                quaternion=np.array([0.0, 0.0, 0.0, 1.0]),
            )

    def test_invalid_quaternion_size(self) -> None:
        """ValueError for quaternion with wrong number of elements."""
        with pytest.raises(ValueError):
            isaac_sim_position_quaternion_to_se3(
                position=np.array([0.0, 0.0, 0.0]),
                quaternion=np.array([1.0, 0.0, 0.0]),
            )

    # ========================================================================
    # se3_to_isaac_sim_position_quaternion
    # ========================================================================

    def test_identity_se3_to_pos_quat(self) -> None:
        """Identity SE3 produces zero translation and identity quaternion."""
        pos, quat = se3_to_isaac_sim_position_quaternion(pin.SE3.Identity())
        assert np.allclose(pos, [0.0, 0.0, 0.0])
        # Identity quaternion: w=1 or w=-1 (both valid)
        assert np.allclose(np.abs(quat), [0.0, 0.0, 0.0, 1.0], atol=1e-10)

    def test_translation_se3_to_pos_quat(self) -> None:
        """SE3 with translation only."""
        se3 = pin.SE3(np.eye(3), np.array([5.0, -3.0, 1.0]))
        pos, quat = se3_to_isaac_sim_position_quaternion(se3)
        assert np.allclose(pos, [5.0, -3.0, 1.0])

    # ========================================================================
    # Round-trip conversions
    # ========================================================================

    def test_round_trip_identity(self) -> None:
        """Round-trip conversion preserves identity transform."""
        original_pos = np.array([0.0, 0.0, 0.0])
        original_quat = np.array([0.0, 0.0, 0.0, 1.0])

        se3 = isaac_sim_position_quaternion_to_se3(original_pos, original_quat)
        pos_out, quat_out = se3_to_isaac_sim_position_quaternion(se3)

        assert np.allclose(pos_out, original_pos)
        assert np.allclose(quat_out, original_quat, atol=1e-10)

    def test_round_trip_arbitrary_pose(self) -> None:
        """Round-trip conversion preserves an arbitrary pose."""
        original_pos = np.array([1.5, -0.5, 0.75])
        c = np.cos(np.pi / 6)
        s = np.sin(np.pi / 6)
        original_quat = np.array([0.0, s, 0.0, c])

        se3 = isaac_sim_position_quaternion_to_se3(original_pos, original_quat)
        pos_out, quat_out = se3_to_isaac_sim_position_quaternion(se3)

        assert np.allclose(pos_out, original_pos, atol=1e-10)
        # Quaternion sign ambiguity: q and -q represent the same rotation
        sign = np.sign(quat_out[3]) * np.sign(original_quat[3])
        assert np.allclose(sign * quat_out, original_quat, atol=1e-10)

    def test_round_trip_complex_rotation(self) -> None:
        """Round-trip through a composed rotation about multiple axes."""
        original_pos = np.array([-2.0, 3.5, 0.1])
        # Compose three axis-angle rotations into a quaternion
        r1 = pin.Quaternion(pin.AngleAxis(0.3, np.array([1.0, 0.0, 0.0])))
        r2 = pin.Quaternion(pin.AngleAxis(0.7, np.array([0.0, 1.0, 0.0])))
        r3 = pin.Quaternion(pin.AngleAxis(-0.2, np.array([0.0, 0.0, 1.0])))
        r_composed = r1 * r2 * r3
        original_quat = np.array([r_composed.x, r_composed.y, r_composed.z, r_composed.w])

        se3 = isaac_sim_position_quaternion_to_se3(original_pos, original_quat)
        pos_out, quat_out = se3_to_isaac_sim_position_quaternion(se3)

        assert np.allclose(pos_out, original_pos, atol=1e-10)
        sign = np.sign(quat_out[3]) * np.sign(original_quat[3])
        assert np.allclose(sign * quat_out, original_quat, atol=1e-10)


class TestJointMapping:
    """Test suite for joint position mapping between Isaac Sim and Pinocchio."""

    def setup_method(self) -> None:
        """Prepare the Joint Mapping test fixture."""
        # Build a 3-revolute-joint model programmatically
        self.model = pin.Model()
        parent_id = 0
        for i in range(3):
            joint_name = f"joint{i + 1}"
            joint_placement = pin.SE3(np.eye(3), np.array([0.0, 0.0, 0.5 * (i > 0)]))
            joint_id = self.model.addJoint(parent_id, pin.JointModelRZ(), joint_placement, joint_name)
            self.model.appendBodyToJoint(joint_id, pin.Inertia.Random(), pin.SE3.Identity())
            parent_id = joint_id
        # Add EE frame
        self.model.addFrame(
            pin.Frame(
                "end_effector", parent_id, 0, pin.SE3(np.eye(3), np.array([0.0, 0.0, 0.5])), pin.FrameType.OP_FRAME
            )
        )

        # Build a mixed model with one Pinocchio unbounded revolute joint.
        self.continuous_model = pin.Model()
        parent_id = self.continuous_model.addJoint(0, pin.JointModelRZ(), pin.SE3.Identity(), "joint1")
        parent_id = self.continuous_model.addJoint(
            parent_id, pin.JointModelRUBZ(), pin.SE3.Identity(), "continuous_joint"
        )
        self.continuous_model.addJoint(parent_id, pin.JointModelRZ(), pin.SE3.Identity(), "joint3")

    def teardown_method(self) -> None:
        """Clean up the Joint Mapping test fixture."""

    def test_map_all_joints(self) -> None:
        """Mapping all joints produces correct q vector."""
        joint_names = ["joint1", "joint2", "joint3"]
        positions = np.array([0.1, 0.2, 0.3])
        q = map_joint_positions_to_pinocchio(joint_names, positions, self.model)
        assert np.allclose(q, [0.1, 0.2, 0.3])

    def test_map_partial_joints(self) -> None:
        """Mapping a subset fills unspecified joints from neutral."""
        joint_names = ["joint2"]
        positions = np.array([0.5])
        q = map_joint_positions_to_pinocchio(joint_names, positions, self.model)
        assert q[0] == pytest.approx(0.0, abs=1e-7, rel=0)
        assert q[1] == pytest.approx(0.5, abs=1e-7, rel=0)
        assert q[2] == pytest.approx(0.0, abs=1e-7, rel=0)

    def test_map_with_base_q(self) -> None:
        """Unspecified joints retain values from q_current."""
        q_current = np.array([1.0, 2.0, 3.0])
        joint_names = ["joint1"]
        positions = np.array([0.5])
        q = map_joint_positions_to_pinocchio(joint_names, positions, self.model, q_current=q_current)
        assert q[0] == pytest.approx(0.5, abs=1e-7, rel=0)
        assert q[1] == pytest.approx(2.0, abs=1e-7, rel=0)
        assert q[2] == pytest.approx(3.0, abs=1e-7, rel=0)

    def test_unknown_joint_ignored(self) -> None:
        """Joints not in the model are silently skipped."""
        joint_names = ["nonexistent_joint"]
        positions = np.array([1.0])
        q = map_joint_positions_to_pinocchio(joint_names, positions, self.model)
        assert np.allclose(q, pin.neutral(self.model))

    def test_warp_array_input(self) -> None:
        """Accepts warp arrays for joint positions."""
        joint_names = ["joint1", "joint2", "joint3"]
        positions = wp.array([0.1, 0.2, 0.3], dtype=wp.float32)
        q = map_joint_positions_to_pinocchio(joint_names, positions, self.model)
        assert np.allclose(q, [0.1, 0.2, 0.3], atol=1e-5)

    def test_map_continuous_joint_to_unit_circle(self) -> None:
        """Map a continuous joint angle to a unit-norm cosine and sine pair."""
        joint_names = ["joint1", "continuous_joint", "joint3"]
        positions = np.array([0.11, 0.22, 0.33])

        q = map_joint_positions_to_pinocchio(joint_names, positions, self.continuous_model)

        expected = np.array([0.11, np.cos(0.22), np.sin(0.22), 0.33])
        assert np.allclose(q, expected)
        assert np.dot(q[1:3], q[1:3]) == pytest.approx(1.0, abs=1e-7, rel=0)

    @pytest.mark.parametrize(
        ("mapping", "arguments"),
        [
            (
                map_joint_positions_to_pinocchio,
                {"joint_names": ["spherical_joint"], "joint_positions": np.array([0.1])},
            ),
            (
                map_pinocchio_velocity_to_joint_state,
                {
                    "velocity": np.zeros(3),
                    "controlled_joint_names": ["spherical_joint"],
                    "robot_joint_space": ["spherical_joint"],
                    "dt": 0.1,
                    "current_joint_positions": np.zeros(1),
                },
            ),
        ],
        ids=["position", "velocity"],
    )
    def test_mapping_rejects_multi_dof_joint(
        self, mapping: Callable[..., object], arguments: dict[str, object]
    ) -> None:
        """Reject a spherical joint that cannot be represented by one scalar command."""
        model = pin.Model()
        model.addJoint(0, pin.JointModelSpherical(), pin.SE3.Identity(), "spherical_joint")

        with pytest.raises(ValueError, match="nq=4, nv=3"):
            mapping(model=model, q_current=pin.neutral(model), **arguments)

    @pytest.mark.parametrize(
        ("position_size", "configuration_size", "message"),
        [
            (1, 3, "Expected one position for each of 2 joint names, got 1"),
            (2, 2, "Expected q_current of size 3, got 2"),
        ],
    )
    def test_position_mapping_rejects_wrong_vector_sizes(
        self, position_size: int, configuration_size: int, message: str
    ) -> None:
        """Reject inconsistent joint-position and base-configuration dimensions."""
        with pytest.raises(ValueError, match=message):
            map_joint_positions_to_pinocchio(
                ["joint1", "joint2"], np.zeros(position_size), self.model, q_current=np.zeros(configuration_size)
            )

    @pytest.mark.parametrize(
        ("field", "size", "message"),
        [
            ("velocity", 2, "Expected velocity of size 3, got 2"),
            ("q_current", 2, "Expected q_current of size 3, got 2"),
            ("current_joint_positions", 2, "Expected one current position for each of 1 controlled joint names, got 2"),
            ("q_integrated", 4, "Expected q_integrated of size 3, got 4"),
        ],
    )
    def test_velocity_mapping_rejects_wrong_vector_sizes(self, field: str, size: int, message: str) -> None:
        """Reject inconsistent tangent, configuration, and controlled-position dimensions."""
        arguments = {
            "velocity": np.zeros(self.model.nv),
            "q_current": pin.neutral(self.model),
            "current_joint_positions": np.zeros(1),
            "q_integrated": None,
        }
        arguments[field] = np.zeros(size)
        with pytest.raises(ValueError, match=message):
            map_pinocchio_velocity_to_joint_state(
                model=self.model, controlled_joint_names=["joint1"], robot_joint_space=["joint1"], dt=0.1, **arguments
            )

    @pytest.mark.parametrize("reuse_integration", [False, True])
    def test_map_continuous_velocity_to_unwrapped_position(self, reuse_integration: bool) -> None:
        """Preserve an unwrapped continuous angle when integration crosses pi.

        Args:
            reuse_integration: Map an already integrated configuration.
        """
        joint_names = ["joint1", "continuous_joint", "joint3"]
        current_positions = np.array([0.11, 3.0, 0.33])
        velocity = np.array([0.0, 0.4, 0.0])
        dt = 0.5
        q_current = map_joint_positions_to_pinocchio(joint_names, current_positions, self.continuous_model)

        joint_state = map_pinocchio_velocity_to_joint_state(
            velocity=velocity,
            model=self.continuous_model,
            controlled_joint_names=joint_names,
            robot_joint_space=joint_names,
            dt=dt,
            q_current=q_current,
            current_joint_positions=current_positions,
            q_integrated=pin.integrate(self.continuous_model, q_current, velocity * dt) if reuse_integration else None,
        )

        assert np.allclose(joint_state.positions.numpy(), [0.11, 3.2, 0.33], atol=1e-6)
        assert np.allclose(joint_state.velocities.numpy(), velocity, atol=1e-6)

    @pytest.mark.parametrize("reuse_integration", [False, True])
    def test_map_continuous_velocity_preserves_multiple_revolutions(self, reuse_integration: bool) -> None:
        """Preserve the revolution count of a continuous Isaac Sim joint position.

        Args:
            reuse_integration: Map an already integrated configuration.
        """
        joint_names = ["joint1", "continuous_joint", "joint3"]
        current_positions = np.array([0.0, 4.0 * np.pi + 0.51, 0.0])
        velocity = np.zeros(self.continuous_model.nv)
        q_current = map_joint_positions_to_pinocchio(joint_names, current_positions, self.continuous_model)

        joint_state = map_pinocchio_velocity_to_joint_state(
            velocity=velocity,
            model=self.continuous_model,
            controlled_joint_names=joint_names,
            robot_joint_space=joint_names,
            dt=0.1,
            q_current=q_current,
            current_joint_positions=current_positions,
            q_integrated=q_current if reuse_integration else None,
        )

        assert np.allclose(joint_state.positions.numpy(), current_positions, atol=1e-6)

    @pytest.mark.parametrize("reuse_integration", [False, True])
    def test_velocity_mapping_rejects_unknown_controlled_joint(self, reuse_integration: bool) -> None:
        """Reject an unknown controlled joint instead of commanding its measured position to zero.

        Args:
            reuse_integration: Whether the caller supplies an integrated configuration.
        """
        q = pin.neutral(self.model)
        with pytest.raises(ValueError, match="missing_joint"):
            map_pinocchio_velocity_to_joint_state(
                velocity=np.zeros(self.model.nv),
                model=self.model,
                controlled_joint_names=["joint1", "missing_joint"],
                robot_joint_space=["joint1", "missing_joint"],
                dt=0.1,
                q_current=q,
                current_joint_positions=np.array([0.0, 1.2]),
                q_integrated=q if reuse_integration else None,
            )


@pytest.mark.parametrize("quaternion", [[1, 0, 0, 1], [1e300, 0, 0, 1e300], [1e-300, 0, 0, 1e-300]])
def test_normalizes_finite_quaternions(quaternion: list[float]) -> None:
    """Finite nonzero quaternions produce proper rotations regardless of magnitude.

    Args:
        quaternion: Unnormalized scalar-first quaternion.
    """
    transform = isaac_sim_position_quaternion_to_se3([0, 0, 0], quaternion)
    np.testing.assert_allclose(transform.rotation, [[1, 0, 0], [0, 0, -1], [0, 1, 0]], atol=1e-14)
    assert np.linalg.det(transform.rotation) == pytest.approx(1.0)


@pytest.mark.parametrize("quaternion", [[0, 0, 0, 0], [np.nan, 0, 0, 0], [np.inf, 0, 0, 0]])
def test_rejects_invalid_quaternions(quaternion: list[float]) -> None:
    """Invalid orientations cannot reach a Pink task target.

    Args:
        quaternion: Zero or nonfinite quaternion.
    """
    with pytest.raises(ValueError):
        isaac_sim_position_quaternion_to_se3([0, 0, 0], quaternion)
