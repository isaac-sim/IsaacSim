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

"""Verify Pink controller initialization, targets, joint mapping, and solver behavior."""

import warnings
from pathlib import Path
from unittest.mock import Mock, patch

import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import pink
import pink.limits
import pink.tasks
import pinocchio as pin
import pytest
import warp as wp
from isaacsim.robot_motion.pink import PinkIKController, load_pink_robot

_TEST_URDF = """\
<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base_link">
    <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
  </link>
  <link name="link1">
    <visual><geometry><box size="0.1 0.1 0.5"/></geometry></visual>
  </link>
  <link name="link2">
    <visual><geometry><box size="0.1 0.1 0.5"/></geometry></visual>
  </link>
  <link name="end_effector">
    <visual><geometry><box size="0.05 0.05 0.05"/></geometry></visual>
  </link>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
  <joint name="joint3" type="revolute">
    <parent link="link2"/><child link="end_effector"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
</robot>
"""

_CONTINUOUS_TEST_URDF = _TEST_URDF.replace(
    """  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>""",
    """  <joint name="joint2" type="continuous">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 1 0"/>
    <limit effort="100" velocity="1.0"/>
  </joint>""",
)

_JOINT_NAMES = ["joint1", "joint2", "joint3"]
_TOOL_FRAME = "end_effector"
_SPEC = mg.RobotSpec(joint_space=_JOINT_NAMES, site_space=[_TOOL_FRAME])


def _joint_positions(positions: tuple[float, ...] | list[float] | np.ndarray = (0.0, 0.0, 0.0)) -> mg.RobotState:
    """Supply joint positions in the test robot's standard order."""
    return _SPEC.joint_state(positions=wp.array(positions, dtype=wp.float32), as_robot_state=True)


class TestPinkIKController:
    """Test suite for PinkIKController with a simple 3-joint test robot."""

    @pytest.fixture(autouse=True)
    def _robot_fixture(self, tmp_path: Path) -> None:
        """Create an isolated robot fixture with automatic cleanup.

        Args:
            tmp_path: Temporary directory owned by pytest.
        """
        self._tmpdir = tmp_path
        self._urdf_path = tmp_path / "robot.urdf"
        self._urdf_path.write_text(_TEST_URDF, encoding="utf-8")
        self.pink_robot = load_pink_robot(self._urdf_path)

    # ========================================================================
    # Initialization
    # ========================================================================

    def test_initialization_default(self) -> None:
        """Default initialization succeeds."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        assert controller is not None
        assert controller.get_frame_task() is not None
        assert controller.get_posture_task() is not None

    def test_shared_spec_with_signals_and_composition(self) -> None:
        """Keep the caller's full interface through Pink, composition, and state validation."""
        spec = mg.RobotSpec(
            joint_space=_JOINT_NAMES, site_space=[_TOOL_FRAME], signals=[mg.SignalKey("enabled", wp.bool)]
        )
        controller = PinkIKController(self.pink_robot, spec, tool_frame=_TOOL_FRAME, dt=0.01)
        composed = mg.SelectableController({0: controller}, 0)
        estimated = spec.joint_state(positions=wp.zeros(3, dtype=wp.float32), as_robot_state=True)
        assert controller.robot_spec is spec
        assert composed.reset(estimated_state=estimated, t=0.0)
        desired = composed.forward(estimated_state=estimated, t=0.01)
        assert desired is not None
        assert desired.robot_spec is spec
        assert desired.robot_spec.signals == spec.signals
        incompatible = _joint_positions()
        assert not controller.reset(estimated_state=incompatible, t=0.02)
        assert controller.forward(estimated_state=incompatible, t=0.02) is None

    def test_initialization_custom_costs(self) -> None:
        """Custom position, orientation, and posture costs are accepted."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            position_cost=2.0,
            orientation_cost=0.5,
            posture_cost=1e-2,
            dt=1.0 / 60.0,
        )
        assert controller is not None

    def test_initialization_no_posture_task(self) -> None:
        """Setting posture_cost=None disables the PostureTask."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            posture_cost=None,
            dt=1.0 / 60.0,
        )
        assert controller.get_posture_task() is None

    def test_initialization_with_extra_task(self) -> None:
        """Extra tasks are accepted at construction."""
        damping = pink.tasks.DampingTask(cost=1e-4)
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            extra_tasks=[damping],
            dt=1.0 / 60.0,
        )
        assert controller is not None

    def test_extra_limits_extend_default_limits(self) -> None:
        """Extra limits are additive and preserve PINK's default safety limits."""
        extra_limit = object()
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            extra_limits=[extra_limit],
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)

        limits = controller._get_limits()
        assert len(limits) == 3
        assert any(isinstance(limit, pink.limits.ConfigurationLimit) for limit in limits)
        assert any(isinstance(limit, pink.limits.VelocityLimit) for limit in limits)
        assert extra_limit in limits

    def test_invalid_joint_space(self) -> None:
        """ValueError when robot_joint_space doesn't contain all controlled joints."""
        with pytest.raises(ValueError):
            PinkIKController(
                pink_robot=self.pink_robot,
                robot_spec=mg.RobotSpec(joint_space=["joint1"], site_space=[_TOOL_FRAME]),
                tool_frame=_TOOL_FRAME,
                dt=1.0 / 60.0,
            )

    def test_controlled_joint_missing_from_model(self) -> None:
        """Reject a controlled joint even when the consumer space contains its unknown name."""
        self.pink_robot.controlled_joint_names.append("missing_joint")
        with pytest.raises(ValueError, match="missing_joint"):
            PinkIKController(
                pink_robot=self.pink_robot,
                robot_spec=mg.RobotSpec(joint_space=[*_JOINT_NAMES, "missing_joint"], site_space=[_TOOL_FRAME]),
                dt=1.0 / 60.0,
            )

    @pytest.mark.parametrize("changed_names", [["joint3", "joint2", "joint1"], ["joint1"]])
    def test_controlled_joint_names_are_snapshotted(self, changed_names: list[str]) -> None:
        """Keep command names and values consistent after the source robot's joint list changes.

        Args:
            changed_names: Replacement ordering or subset on the source robot.
        """
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions([0.1, 0.2, 0.3])
        assert controller.reset(estimated_state=state, t=0.0)
        expected = controller.forward(estimated_state=state, t=0.1)
        self.pink_robot.controlled_joint_names[:] = changed_names
        assert controller.reset(estimated_state=state, t=0.0)
        actual = controller.forward(estimated_state=state, t=0.1)
        assert actual is not None and expected is not None
        assert list(actual.joints.position_names) == _JOINT_NAMES
        assert list(actual.joints.velocity_names) == _JOINT_NAMES
        np.testing.assert_allclose(actual.joints.positions.numpy(), expected.joints.positions.numpy())
        np.testing.assert_allclose(actual.joints.velocities.numpy(), expected.joints.velocities.numpy())

    def test_invalid_tool_frame_not_in_site_space(self) -> None:
        """ValueError when tool_frame is not in robot_site_space."""
        with pytest.raises(ValueError):
            PinkIKController(
                pink_robot=self.pink_robot,
                robot_spec=_SPEC,
                tool_frame="nonexistent_frame",
                dt=1.0 / 60.0,
            )

    def test_invalid_tool_frame_not_in_model(self) -> None:
        """ValueError when tool_frame doesn't exist in the Pinocchio model."""
        with pytest.raises(ValueError):
            PinkIKController(
                pink_robot=self.pink_robot,
                robot_spec=mg.RobotSpec(joint_space=_JOINT_NAMES, site_space=["ghost_frame"]),
                tool_frame="ghost_frame",
                dt=1.0 / 60.0,
            )

    # ========================================================================
    # Reset
    # ========================================================================

    def test_reset_successful(self) -> None:
        """Reset returns True with valid joint positions."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        success = controller.reset(estimated_state=state, t=0.0)
        assert success

    def test_rejected_reset_disables_forward_until_next_reset(self) -> None:
        """A mismatched spec invalidates the previous IK session."""
        state = _joint_positions()
        controller = PinkIKController(
            pink_robot=self.pink_robot, robot_spec=state.robot_spec, tool_frame=_TOOL_FRAME, dt=1.0 / 60.0
        )
        assert controller.reset(estimated_state=state, t=0.0)
        assert not controller.reset(
            estimated_state=mg.RobotSpec(joint_space=["unrelated"]).joint_state(
                positions=wp.zeros(1, dtype=wp.float32), as_robot_state=True
            ),
            t=0.1,
        )
        assert controller.forward(estimated_state=state, t=0.2) is None
        assert controller.reset(estimated_state=state, t=0.3)
        assert controller.forward(estimated_state=state, t=0.4) is not None

    def test_missing_estimated_state(self) -> None:
        """Reject missing feedback before reset and during initialized execution."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )

        assert not controller.reset(t=0.0)
        assert controller.reset(estimated_state=_joint_positions(), t=0.0)
        assert controller.forward(t=0.01) is None

    def test_reset_with_missing_joints(self) -> None:
        """Reset returns False when estimated_state has no joints."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = controller.robot_spec.spatial_state(positions=wp.zeros((1, 3), dtype=wp.float32), as_robot_state=True)
        success = controller.reset(estimated_state=state, t=0.0)
        assert not (success)

    def test_reset_with_partial_joints(self) -> None:
        """Reset returns False when not all controlled joints are present."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        partial = controller.robot_spec.joint_state(
            names=["joint1"], positions=wp.array([0.0], dtype=wp.float32), as_robot_state=True
        )
        success = controller.reset(estimated_state=partial, t=0.0)
        assert not (success)

    def test_reset_twice(self) -> None:
        """Resetting twice both succeed."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        assert controller.reset(estimated_state=state, t=0.0)
        assert controller.reset(estimated_state=state, t=0.5)

    # ========================================================================
    # Forward
    # ========================================================================

    def test_forward_before_reset_returns_none(self) -> None:
        """Forward returns None before reset is called."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        result = controller.forward(estimated_state=state, t=0.1)
        assert result is None

    def test_repeated_forward_without_setpoint_holds_measured_state(self) -> None:
        """Hold the measured joint positions across repeated solves without a setpoint."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        positions = np.array([0.1, 0.2, -0.3])
        state = _joint_positions(positions)
        assert controller.reset(estimated_state=state, t=0.0)

        for step in range(1, 11):
            result = controller.forward(estimated_state=state, t=step / 60.0)
            assert result is not None
            assert result.joints.position_names == _JOINT_NAMES
            assert result.joints.velocity_names == _JOINT_NAMES
            np.testing.assert_allclose(result.joints.positions.numpy(), positions, atol=1e-6, rtol=0)
            np.testing.assert_allclose(result.joints.velocities.numpy(), np.zeros(3), atol=1e-6, rtol=0)

    def test_forward_with_continuous_joint(self) -> None:
        """Forward preserves a continuous joint angle and valid Pinocchio configuration."""
        urdf_path = self._tmpdir / "continuous_robot.urdf"
        with open(urdf_path, "w") as urdf_file:
            urdf_file.write(_CONTINUOUS_TEST_URDF)

        try:
            pink_robot = load_pink_robot(urdf_path)
            controller = PinkIKController(
                pink_robot=pink_robot,
                robot_spec=_SPEC,
                tool_frame=_TOOL_FRAME,
                dt=1.0 / 60.0,
            )
            positions = np.array([0.1, 4.0 * np.pi + 0.22, 0.3])
            state = _joint_positions(positions)

            assert controller.reset(estimated_state=state, t=0.0)
            joint = pink_robot.model.joints[pink_robot.model.getJointId("joint2")]
            continuous_configuration = controller._q[joint.idx_q : joint.idx_q + joint.nq]
            assert np.dot(continuous_configuration, continuous_configuration) == pytest.approx(1.0, abs=1e-7, rel=0)

            result = controller.forward(estimated_state=state, t=0.1)
            assert result is not None
            assert result.joints.positions.numpy()[1] == pytest.approx(positions[1], abs=1e-5, rel=0)
        finally:
            urdf_path.unlink()

    def test_reachable_pose_converges_with_command_feedback(self) -> None:
        """Converge to successive reachable tool poses while respecting joint limits."""
        model = self.pink_robot.model
        data = model.createData()
        frame_id = model.getFrameId(_TOOL_FRAME)
        controller = self._controller(posture_cost=0.0, gain=0.2)
        state = _SPEC.joint_state(positions=wp.zeros(model.nq, dtype=wp.float32), as_robot_state=True)
        assert controller.reset(estimated_state=state, t=0.0)
        for phase, q_target in enumerate(([0.2, 0.3, -0.25], [-0.15, 0.2, 0.1])):
            pin.framesForwardKinematics(model, data, np.array(q_target))
            target = data.oMf[frame_id].copy()
            setpoint = _SPEC.spatial_state(
                positions=wp.array([target.translation.astype(np.float32)]),
                orientations=wp.array([pin.Quaternion(target.rotation).coeffs().astype(np.float32)]),
                as_robot_state=True,
            )
            for step in range(120):
                state = controller.forward(
                    estimated_state=state, setpoint_state=setpoint, t=(phase * 120 + step + 1) / 60.0
                )
                assert state is not None
                positions = state.joints.positions.numpy().astype(np.float64)
                assert np.all(np.isfinite(positions))
                assert np.all(positions >= model.lowerPositionLimit - 1e-6)
                assert np.all(positions <= model.upperPositionLimit + 1e-6)

            pin.framesForwardKinematics(model, data, positions)
            final_error = np.linalg.norm(pin.log6(target.inverse() * data.oMf[frame_id]).vector)
            assert final_error < 1e-4, f"Failed to reach target {q_target}"

    @pytest.mark.parametrize("missing_joints", [True, False], ids=["no-joints", "partial-joints"])
    def test_missing_feedback_skips_solver_and_recovers(self, missing_joints: bool) -> None:
        """Return no command for incomplete feedback and resume when feedback is complete."""
        controller = self._controller()
        robot_spec = controller.robot_spec
        measured = robot_spec.joint_state(positions=wp.array([0.1, 0.2, 0.3], dtype=wp.float32), as_robot_state=True)
        assert controller.reset(estimated_state=measured, t=0.0)
        if missing_joints:
            incomplete = robot_spec.spatial_state(positions=wp.zeros((1, 3), dtype=wp.float32), as_robot_state=True)
        else:
            incomplete = robot_spec.joint_state(
                names=["joint1"], positions=wp.array([0.5], dtype=wp.float32), as_robot_state=True
            )

        with patch.object(pink, "solve_ik", wraps=pink.solve_ik) as solve:
            assert controller.forward(estimated_state=incomplete, t=0.1) is None
            solve.assert_not_called()
            result = controller.forward(estimated_state=measured, t=0.2)
            assert result is not None
            solve.assert_called_once()

        np.testing.assert_allclose(result.joints.positions.numpy(), [0.1, 0.2, 0.3], atol=1e-6)

    @pytest.mark.parametrize("component", ["position", "orientation"])
    @pytest.mark.parametrize("previous_target", [False, True], ids=["measured-pose", "requested-pose"])
    def test_partial_site_target(self, component: str, previous_target: bool) -> None:
        """Partial native targets preserve the other component and produce a command.

        Args:
            component: Pose component to update.
            previous_target: Seed a requested pose distinct from the measured pose.
        """
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        estimated = _joint_positions()
        controller.reset(estimated_state=estimated, t=0.0)
        task = controller.get_frame_task()
        measured = task.transform_target_to_world.copy()
        initial_position = np.array([0.3, -0.2, 0.8], dtype=np.float32)
        # A quarter turn around z, distinct from the measured orientation.
        initial_xyzw = np.array([0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)], dtype=np.float32)
        expected_rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        if previous_target:
            orientation = initial_xyzw
            target = _SPEC.spatial_state(
                positions=wp.array([initial_position]),
                orientations=wp.array([orientation]),
                as_robot_state=True,
            )
            assert controller.forward(estimated_state=estimated, setpoint_state=target, t=0.1) is not None
            np.testing.assert_allclose(task.transform_target_to_world.rotation, expected_rotation, atol=1e-6)
            np.testing.assert_allclose(task.transform_target_to_world.translation, initial_position)
        else:
            # Exercise Pink's unset-target fallback after configuration initialization.
            task.transform_target_to_world = None

        new_position = np.array([-0.1, 0.4, 0.7], dtype=np.float32)
        # A half turn around x exercises a different axis and scalar component.
        new_xyzw = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
        orientation = new_xyzw
        target = _SPEC.spatial_state(
            positions=([_TOOL_FRAME], wp.array([new_position])) if component == "position" else None,
            orientations=([_TOOL_FRAME], wp.array([orientation])) if component == "orientation" else None,
            as_robot_state=True,
        )
        assert controller.forward(estimated_state=estimated, setpoint_state=target, t=0.2) is not None
        actual = task.transform_target_to_world
        if component == "position":
            np.testing.assert_allclose(actual.translation, new_position)
            np.testing.assert_allclose(
                actual.rotation, expected_rotation if previous_target else measured.rotation, atol=1e-6
            )
        else:
            np.testing.assert_allclose(actual.rotation, np.diag([1.0, -1.0, -1.0]), atol=1e-6)
            np.testing.assert_allclose(
                actual.translation, initial_position if previous_target else measured.translation
            )

    def test_forward_returns_finite_values(self) -> None:
        """All output joint positions and velocities are finite."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)

        result = controller.forward(estimated_state=state, t=0.1)
        assert result is not None

        positions = result.joints.positions.numpy()
        velocities = result.joints.velocities.numpy()
        assert np.all(np.isfinite(positions))
        assert np.all(np.isfinite(velocities))

    def test_forward_with_none_setpoint(self) -> None:
        """Forward with None setpoint does not crash."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)

        result = controller.forward(estimated_state=state, t=0.1)
        assert result is not None

    def test_forward_with_joint_setpoint(self) -> None:
        """Forward with a joint-space setpoint updates the posture target."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            posture_cost=1.0,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)

        q_target = np.array([0.5, 0.3, -0.2], dtype=np.float32)
        setpoint = _joint_positions(q_target)

        result = controller.forward(estimated_state=state, setpoint_state=setpoint, t=0.1)
        assert result is not None

    # ========================================================================
    # Output structure
    # ========================================================================

    def test_output_robot_state_structure(self) -> None:
        """Output RobotState has joints populated but root/links/sites None."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)
        result = controller.forward(estimated_state=state, t=0.1)

        assert result is not None
        assert result.joints is not None
        assert result.sites is None

    def test_output_joint_names_match(self) -> None:
        """Output joint names match the controlled joint names."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)
        result = controller.forward(estimated_state=state, t=0.1)

        assert set(result.joints.position_names) == set(_JOINT_NAMES)
        assert set(result.joints.velocity_names) == set(_JOINT_NAMES)

    # ========================================================================
    # Solver selection
    # ========================================================================

    def test_osqp_solver(self) -> None:
        """Controller works with the osqp solver backend."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            solver="osqp",
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)
        result = controller.forward(estimated_state=state, t=0.1)
        assert result is not None

    def test_osqp_solver_does_not_emit_sparse_conversion_warning(self) -> None:
        """Suppress sparse conversion warnings during OSQP solves."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            solver="osqp",
            dt=1.0 / 60.0,
        )
        state = _joint_positions()
        controller.reset(estimated_state=state, t=0.0)

        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            result = controller.forward(estimated_state=state, t=0.1)

        assert result is not None
        assert not any(item.category.__name__ == "SparseConversionWarning" for item in caught)

    # ========================================================================
    # Task accessor
    # ========================================================================

    def test_get_frame_task_type(self) -> None:
        """get_frame_task returns a FrameTask instance."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            dt=1.0 / 60.0,
        )
        assert isinstance(controller.get_frame_task(), pink.tasks.FrameTask)

    def test_get_posture_task_type(self) -> None:
        """get_posture_task returns a PostureTask instance when configured."""
        controller = PinkIKController(
            pink_robot=self.pink_robot,
            robot_spec=_SPEC,
            tool_frame=_TOOL_FRAME,
            posture_cost=1e-3,
            dt=1.0 / 60.0,
        )
        assert isinstance(controller.get_posture_task(), pink.tasks.PostureTask)

    def _controller(self, *, robot_spec: mg.RobotSpec | None = None, **kwargs: object) -> PinkIKController:
        """Construct a controller for the test robot.

        Args:
            robot_spec: Shared interface for the controller and all measured and target states.
            **kwargs: Controller options to exercise.

        Returns:
            Controller with the test robot and timestep.
        """
        return PinkIKController(
            self.pink_robot,
            robot_spec or _SPEC,
            dt=1.0 / 60.0,
            **kwargs,
        )

    def test_default_tool_frame(self) -> None:
        """The default model frame can be reset and used for a solve."""
        controller = self._controller()
        state = _joint_positions()
        assert controller.get_frame_task().frame == _TOOL_FRAME
        assert controller.reset(estimated_state=state, t=0.0)
        assert controller.forward(estimated_state=state, t=0.1) is not None

    def test_partial_posture_preserves_previous_target(self) -> None:
        """A partial posture updates its joint and keeps the other requested values."""
        controller = self._controller()
        measured = _joint_positions()
        assert controller.reset(estimated_state=measured, t=0.0)
        full = _joint_positions([0.1, 0.2, 0.3])
        assert controller.forward(estimated_state=measured, setpoint_state=full, t=0.1) is not None
        partial = controller.robot_spec.joint_state(
            names=["joint2"], positions=wp.array([-0.4], dtype=wp.float32), as_robot_state=True
        )
        assert controller.forward(estimated_state=measured, setpoint_state=partial, t=0.2) is not None
        np.testing.assert_allclose(controller.get_posture_task().target_q, [0.1, -0.4, 0.3], atol=1e-7)

    def test_joint_layout_changes(self) -> None:
        """Reordered feedback values map through the shared ordered joint interface."""
        controller = self._controller()
        first = _joint_positions([0.1, 0.2, 0.3])
        assert controller.reset(estimated_state=first, t=0.0)
        second = controller.robot_spec.joint_state(
            names=list(reversed(_JOINT_NAMES)),
            positions=wp.array([0.6, 0.5, 0.4], dtype=wp.float32),
            as_robot_state=True,
        )
        observed = []
        controller._pre_step_callback = lambda configuration, target: observed.append(configuration.q.copy())
        assert controller.forward(estimated_state=second, t=0.1) is not None
        np.testing.assert_allclose(observed[0], [0.4, 0.5, 0.6], atol=1e-7)

    def test_callback_extra_task_and_barrier(self) -> None:
        """Callbacks see measured state and update tasks before a solve with barriers."""
        from pink.barriers import PositionBarrier

        extra = pink.tasks.PostureTask(cost=1.0)
        barrier = PositionBarrier(_TOOL_FRAME, p_min=np.array([-2.0, -2.0, -2.0]), p_max=np.array([2.0, 2.0, 2.0]))
        received = []

        def update(configuration: pink.Configuration, target: mg.RobotState | None) -> None:
            """Set the extra task from the current measured state.

            Args:
                configuration: Current measured configuration.
                target: Requested setpoint.
            """
            received.append((configuration.q.copy(), target))
            extra.set_target_from_configuration(configuration)

        controller = self._controller(extra_tasks=[extra], extra_barriers=[barrier], pre_step_callback=update)
        initial = _joint_positions()
        measured = _joint_positions([0.1, 0.2, 0.3])
        assert controller.reset(estimated_state=initial, t=0.0)
        with patch.object(pink, "solve_ik", wraps=pink.solve_ik) as solve:
            assert controller.forward(estimated_state=measured, setpoint_state=measured, t=0.1) is not None
        assert extra in solve.call_args.args[1]
        assert solve.call_args.kwargs["barriers"] == [barrier]
        np.testing.assert_allclose(received[0][0], [0.1, 0.2, 0.3], atol=1e-7)
        assert received[0][1] is measured

    def test_missing_solver_propagates(self) -> None:
        """An unavailable backend reports its original solver exception."""
        controller = self._controller(solver="missing_solver_backend")
        state = _joint_positions()
        assert controller.reset(estimated_state=state, t=0.0)
        with pytest.raises(Exception, match="missing_solver_backend") as raised:
            controller.forward(estimated_state=state, t=0.1)
        assert type(raised.value).__name__ == "SolverNotFound"

    def test_solver_failure_propagates(self) -> None:
        """Unexpected solver failures are observable by the controller caller."""
        controller = self._controller()
        state = _joint_positions()
        assert controller.reset(estimated_state=state, t=0.0)
        error = RuntimeError("solver failure diagnostic")
        with patch.object(pink, "solve_ik", side_effect=error), pytest.raises(RuntimeError) as raised:
            controller.forward(estimated_state=state, t=0.1)
        assert raised.value is error

    @pytest.mark.parametrize("tolerance", [-1.0, float("nan"), float("inf")])
    def test_invalid_joint_limit_tolerance(self, tolerance: float) -> None:
        """Reject an invalid measured-overshoot tolerance.

        Args:
            tolerance: Invalid tolerance supplied to the constructor.
        """
        with pytest.raises(ValueError, match="finite and nonnegative"):
            self._controller(joint_limit_tolerance=tolerance)

    def test_zero_joint_limit_tolerance(self) -> None:
        """Disabling tolerance exposes even small limit violations."""
        from pink.exceptions import NotWithinConfigurationLimits

        controller = self._controller(joint_limit_tolerance=0.0)
        state = _joint_positions([3.1401, 0.0, 0.0])
        assert controller.reset(estimated_state=state, t=0.0)
        with pytest.raises(NotWithinConfigurationLimits):
            controller.forward(estimated_state=state, t=0.1)

    def test_no_solution_propagates(self) -> None:
        """Pink's infeasible-QP diagnostic reaches the caller unchanged."""
        from pink.exceptions import NoSolutionFound

        controller = self._controller()
        state = _joint_positions()
        assert controller.reset(estimated_state=state, t=0.0)
        error = NoSolutionFound(problem=Mock(), results=Mock())
        with patch.object(pink, "solve_ik", side_effect=error), pytest.raises(NoSolutionFound) as raised:
            controller.forward(estimated_state=state, t=0.1)
        assert raised.value is error

    @pytest.mark.parametrize("backend", ["osqp", "alternative_backend"])
    def test_backend_delegates_without_filtering_other_warnings(self, backend: str) -> None:
        """Only sparse-conversion warnings are suppressed for OSQP.

        Args:
            backend: Solver backend requested by the controller.
        """
        controller = self._controller(solver=backend)
        state = _joint_positions()
        assert controller.reset(estimated_state=state, t=0.0)

        def solve(*args: object, **kwargs: object) -> np.ndarray:
            """Stand in for an optional backend without adding a dependency.

            Args:
                *args: Pink solver positional arguments.
                **kwargs: Pink solver keyword arguments.

            Returns:
                Zero joint velocity.
            """
            warnings.warn("backend diagnostic", UserWarning)
            return np.zeros(3)

        with (
            patch.object(pink, "solve_ik", side_effect=solve) as solver,
            pytest.warns(UserWarning, match="backend diagnostic"),
        ):
            assert controller.forward(estimated_state=state, t=0.1) is not None
        assert solver.call_args.kwargs["solver"] == backend

    @pytest.mark.parametrize("overshoot", [-1e-4, 1e-4])
    def test_franka_finger_overshoot(self, overshoot: float) -> None:
        """Small finger overshoot remains commandable with bounded output.

        Args:
            overshoot: Excursion below the lower or above the upper finger limit.
        """
        from isaacsim.robot_motion.pink import load_pink_supported_robot

        robot = load_pink_supported_robot("franka")
        names = robot.controlled_joint_names
        values = {"panda_joint2": -0.5, "panda_joint4": -1.5, "panda_joint6": 1.0}
        joint = robot.model.joints[robot.model.getJointId("panda_finger_joint1")]
        bound = (
            robot.model.lowerPositionLimit[joint.idx_q]
            if overshoot < 0
            else robot.model.upperPositionLimit[joint.idx_q]
        )
        values["panda_finger_joint1"] = bound + overshoot
        state = mg.RobotSpec(joint_space=names, site_space=["panda_hand"]).joint_state(
            positions=wp.array([values.get(name, 0.0) for name in names], dtype=wp.float32), as_robot_state=True
        )
        controller = PinkIKController(
            robot, mg.RobotSpec(joint_space=names, site_space=["panda_hand"]), tool_frame="panda_hand", dt=1.0 / 60.0
        )
        assert controller.reset(estimated_state=state, t=0.0)
        result = controller.forward(estimated_state=state, t=0.1)
        assert result is not None
        position = result.joints.positions.numpy()[result.joints.position_names.index("panda_finger_joint1")]
        assert (
            robot.model.lowerPositionLimit[joint.idx_q] - 1e-6
            <= position
            <= robot.model.upperPositionLimit[joint.idx_q] + 1e-6
        )

    def test_large_limit_violation_propagates(self) -> None:
        """Overshoot beyond tolerance still raises Pink's configuration error."""
        from pink.exceptions import NotWithinConfigurationLimits

        controller = self._controller()
        state = _joint_positions([3.2, 0.0, 0.0])
        assert controller.reset(estimated_state=state, t=0.0)
        with pytest.raises(NotWithinConfigurationLimits):
            controller.forward(estimated_state=state, t=0.1)

    @pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
    @pytest.mark.parametrize("complete_pose", [False, True])
    def test_invalid_position_preserves_target(self, value: float, complete_pose: bool) -> None:
        """Reject nonfinite positions before changing the target or calling the solver.

        Args:
            value: Nonfinite translation component.
            complete_pose: Supply an orientation along with the translation.
        """
        controller = self._controller()
        state = _joint_positions()
        assert controller.reset(estimated_state=state, t=0.0)
        previous = controller.get_frame_task().transform_target_to_world.copy()
        target = _SPEC.spatial_state(
            positions=([_TOOL_FRAME], wp.array([[value, 0.0, 0.5]], dtype=wp.float32)),
            orientations=([_TOOL_FRAME], wp.array([[0.0, 0.0, 0.0, 1.0]], dtype=wp.float32)) if complete_pose else None,
            as_robot_state=True,
        )
        with patch.object(pink, "solve_ik") as solve, pytest.raises(ValueError, match="finite"):
            controller.forward(estimated_state=state, setpoint_state=target, t=0.1)
        solve.assert_not_called()
        np.testing.assert_allclose(
            controller.get_frame_task().transform_target_to_world.homogeneous, previous.homogeneous
        )

    def test_collision_workspaces_are_independent(self) -> None:
        """Controllers retain their own collision results and copy configured active pairs."""
        path = self._tmpdir / "collision.urdf"
        path.write_text(_TEST_URDF.replace("visual>", "collision>"), encoding="utf-8")
        robot = load_pink_robot(path, build_collision_model=True)
        robot.collision_data.deactivateCollisionPair(0)
        first, second = [PinkIKController(robot, _SPEC, dt=0.01) for _ in range(2)]
        state = _joint_positions()
        assert first.reset(estimated_state=state, t=0.0)
        assert second.reset(estimated_state=state, t=0.0)
        first_data = first._configuration.collision_data
        assert first_data is not second._configuration.collision_data
        assert first_data is not robot.collision_data
        assert not first_data.activeCollisionPairs[0]
        first_data.activateCollisionPair(0)
        assert not second._configuration.collision_data.activeCollisionPairs[0]
        assert not robot.collision_data.activeCollisionPairs[0]
        placements = [pose.homogeneous.copy() for pose in first_data.oMg]
        assert second.forward(estimated_state=_joint_positions([0.5, -0.4, 0.2]), t=0.1) is not None
        for pose, expected in zip(first_data.oMg, placements, strict=True):
            np.testing.assert_allclose(pose.homogeneous, expected)

    def test_forward_computes_kinematics_and_integration_once(self) -> None:
        """A collision-enabled forward step performs one geometry update and one integration."""
        path = self._tmpdir / "collision.urdf"
        path.write_text(_TEST_URDF.replace("visual>", "collision>"), encoding="utf-8")
        robot = load_pink_robot(path, build_collision_model=True)
        controller = PinkIKController(robot, _SPEC, dt=0.01)
        state = _joint_positions()
        assert controller.reset(estimated_state=state, t=0.0)
        with (
            patch.object(pin, "integrate", wraps=pin.integrate) as integrate,
            patch.object(pin, "computeJointJacobians", wraps=pin.computeJointJacobians) as kinematics,
            patch.object(pin, "computeCollisions", wraps=pin.computeCollisions) as collisions,
            patch.object(pin, "computeDistances", wraps=pin.computeDistances) as distances,
        ):
            assert controller.forward(estimated_state=state, t=0.1) is not None
        assert integrate.call_count == kinematics.call_count == collisions.call_count == distances.call_count == 1

    @pytest.mark.parametrize("continuous", [False, True])
    def test_partial_control_constrains_uncommanded_velocity(self, continuous: bool) -> None:
        """Real solves cannot spend motion on an uncommanded joint, including nq != nv."""
        if continuous:
            self._urdf_path.write_text(_CONTINUOUS_TEST_URDF, encoding="utf-8")
            self.pink_robot = load_pink_robot(self._urdf_path)
        # Control in a different order from both model and feedback.
        controlled = ["joint3", "joint1"]
        self.pink_robot.controlled_joint_names = controlled
        controller = self._controller(position_cost=0.0, orientation_cost=0.0, posture_cost=1.0)
        state = _joint_positions([0.1, -0.2, 0.3])
        assert controller.reset(estimated_state=state, t=0.0)
        model = self.pink_robot.model
        controller.get_posture_task().set_target(pin.integrate(model, controller._q, np.full(model.nv, 0.2)))
        solve_ik = pink.solve_ik
        solved_velocities = []

        def record_solution(*args: object, **kwargs: object) -> np.ndarray:
            """Record the actual solver output before controller integration."""
            velocity = solve_ik(*args, **kwargs)
            solved_velocities.append(velocity.copy())
            return velocity

        with patch.object(pink, "solve_ik", side_effect=record_solution) as solve:
            result = controller.forward(estimated_state=state, t=0.1)
        assert result is not None
        velocity = solved_velocities[0]
        assert abs(velocity[1]) < 1e-5
        assert np.all(velocity[[2, 0]] > 0.1)
        assert list(result.joints.position_names) == ["joint1", "joint3"]
        np.testing.assert_allclose(result.joints.velocities.numpy(), velocity[[0, 2]], atol=1e-6)
        np.testing.assert_allclose(result.joints.positions.numpy(), [0.1, 0.3] + velocity[[0, 2]] / 60, atol=1e-6)
        # Without the equality constraint the same objective moves the omitted joint.
        unconstrained_options = {**solve.call_args.kwargs, "constraints": None}
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Converted matrix .*", category=UserWarning)
            unconstrained_velocity = solve_ik(*solve.call_args.args, **unconstrained_options)
        assert unconstrained_velocity[1] > 0.1

    @pytest.mark.parametrize("continuous", [False, True])
    def test_partial_control_uses_feedback_and_retains_unreported_positions(self, continuous: bool) -> None:
        """Omitted commands never advance state; optional model feedback updates it."""
        if continuous:
            self._urdf_path.write_text(_CONTINUOUS_TEST_URDF, encoding="utf-8")
            self.pink_robot = load_pink_robot(self._urdf_path)
        self.pink_robot.controlled_joint_names = ["joint3", "joint1"]
        model = self.pink_robot.model
        self.pink_robot.q0 = pin.integrate(model, pin.neutral(model), np.array([0.0, 0.2, 0.0]))
        observed = []
        controller = self._controller(
            robot_spec=mg.RobotSpec(joint_space=[*_JOINT_NAMES, "unrelated_joint"], site_space=[_TOOL_FRAME]),
            pre_step_callback=lambda configuration, _: observed.append(configuration.q.copy()),
        )
        partial_state = controller.robot_spec.joint_state(
            names=["joint1", "joint3"], positions=wp.array([0.1, 0.3], dtype=wp.float32), as_robot_state=True
        )
        assert controller.reset(estimated_state=partial_state, t=0.0)
        expected_initial = pin.integrate(model, pin.neutral(model), np.array([0.1, 0.2, 0.3]))
        np.testing.assert_allclose(controller._q, expected_initial, atol=1e-7)
        # Simulate solver residuals to ensure even these cannot accumulate internally.
        with patch.object(pink, "solve_ik", side_effect=lambda *args, **kwargs: np.array([0.1, 1e-6, 0.3])):
            assert controller.forward(estimated_state=partial_state, t=0.1) is not None
            full_state = controller.robot_spec.joint_state(
                names=["joint3", "unrelated_joint", "joint2", "joint1"],
                positions=wp.array([0.3, 9.0, -0.4, 0.1], dtype=wp.float32),
                as_robot_state=True,
            )
            assert controller.forward(estimated_state=full_state, t=0.2) is not None
            for step in range(3, 10):
                assert controller.forward(estimated_state=partial_state, t=step / 10) is not None
        expected_measured = pin.integrate(model, pin.neutral(model), np.array([0.1, -0.4, 0.3]))
        np.testing.assert_allclose(observed[0], expected_initial, atol=1e-7)
        for configuration in observed[1:]:
            np.testing.assert_allclose(configuration, expected_measured, atol=1e-7)
        np.testing.assert_allclose(controller._q, expected_measured, atol=1e-7)
        # Reset consumes full feedback too, and a later partial reset starts from q0.
        assert controller.reset(estimated_state=full_state, t=1.0)
        np.testing.assert_allclose(controller._q, expected_measured, atol=1e-7)
        assert controller.reset(estimated_state=partial_state, t=2.0)
        np.testing.assert_allclose(controller._q, expected_initial, atol=1e-7)
