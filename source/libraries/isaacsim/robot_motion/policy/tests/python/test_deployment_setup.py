# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Reset exported CPU state through the backend-neutral public articulation interface."""

from __future__ import annotations

from unittest.mock import Mock

import numpy as np
import pytest
import warp as wp
from isaacsim.robot_motion import policy


@pytest.mark.parametrize("entity_name", ["robot", "humanoid"])
def test_reset_articulation_restores_state_and_clears_drive_commands(entity_name: str) -> None:
    configuration = policy.PolicyEnvConfig(
        {
            "scene": {
                entity_name: {
                    "init_state": {
                        "pos": [1, 2, 3],
                        "rot": [1, 0, 0, 0],
                        "lin_vel": [0.1, 0.2, 0.3],
                        "ang_vel": [0.4, 0.5, 0.6],
                        "joint_pos": {"a": 0.25, "b": -0.5},
                        "joint_vel": {".*": 0.75},
                    }
                }
            }
        },
        quaternion_order="wxyz",
    )
    robot = Mock(paths=["/Robot"], dof_names=("b", "a"))
    policy.reset_articulation(robot, configuration, entity_name=entity_name, reset_root_pose=True)
    expected = {
        "set_dof_positions": [[-0.5, 0.25]],
        "set_dof_velocities": [[0.75, 0.75]],
        "set_dof_position_targets": [[-0.5, 0.25]],
        "set_dof_velocity_targets": [[0, 0]],
        "set_dof_efforts": [[0, 0]],
    }
    for name, values in expected.items():
        actual = getattr(robot, name).call_args.args[0]
        assert actual.dtype == wp.float32 and actual.device.is_cpu
        np.testing.assert_allclose(actual.numpy(), values)
    pose = robot.set_world_poses.call_args.kwargs
    np.testing.assert_allclose(pose["positions"].numpy(), [[1, 2, 3]])
    np.testing.assert_allclose(pose["orientations"].numpy(), [[0, 0, 0, 1]])
    assert pose["rotation_format"] == "xyzw"
    velocity = robot.set_velocities.call_args.kwargs
    np.testing.assert_allclose(velocity["linear_velocities"].numpy(), [[0.1, 0.2, 0.3]])
    np.testing.assert_allclose(velocity["angular_velocities"].numpy(), [[0.4, 0.5, 0.6]])


@pytest.mark.parametrize("paths", [[], ["/A", "/B"]])
def test_reset_requires_one_articulation_before_writing(paths: list[str]) -> None:
    robot = Mock(paths=paths)
    with pytest.raises(ValueError, match="one articulation"):
        policy.reset_articulation(robot, policy.PolicyEnvConfig({}))
    assert not robot.method_calls


def test_reset_rejects_unknown_entity_before_writing() -> None:
    robot = Mock(paths=["/Robot"], dof_names=("joint",))
    configuration = policy.PolicyEnvConfig({"scene": {"robot": {}}}, source_path="task_env.yaml")
    with pytest.raises(ValueError, match=r"task_env\.yaml.*scene\.robto"):
        policy.reset_articulation(robot, configuration, entity_name="robto")
    assert not robot.method_calls


@pytest.mark.parametrize("apply_exported_pose", [False, True])
@pytest.mark.parametrize("configured", [(), ("pos",), ("rot",), ("pos", "rot")])
def test_reset_preserves_root_pose_unless_explicitly_configured_and_requested(
    apply_exported_pose: bool, configured: tuple[str, ...]
) -> None:
    initial = {key: value for key, value in {"pos": [1, 2, 3], "rot": [0, 0, 1, 0]}.items() if key in configured}
    configuration = policy.PolicyEnvConfig({"scene": {"robot": {"init_state": initial}}}, quaternion_order="xyzw")
    robot = Mock(paths=["/Robot"], dof_names=("joint",))
    options = {"reset_root_pose": True} if apply_exported_pose else {}
    policy.reset_articulation(robot, configuration, **options)
    if not apply_exported_pose or not configured:
        robot.set_world_poses.assert_not_called()
    else:
        pose = robot.set_world_poses.call_args.kwargs
        for key, argument in (("pos", "positions"), ("rot", "orientations")):
            if key in configured:
                np.testing.assert_allclose(pose[argument].numpy(), [initial[key]])
            else:
                assert pose[argument] is None


@pytest.mark.parametrize("entity_name", ["robot", "humanoid"])
@pytest.mark.parametrize("pose", [{"rot": [1, 0, 0, 0]}, {"rot": [0, 0, 0, 0]}, {"pos": [float("nan"), 0, 0]}])
def test_default_reset_does_not_resolve_an_unapplied_root_pose(entity_name: str, pose: dict) -> None:
    configuration = policy.PolicyEnvConfig(
        {
            "scene": {
                entity_name: {
                    "init_state": {
                        **pose,
                        "joint_pos": {"joint": 0.25},
                        "lin_vel": [0.1, 0.2, 0.3],
                        "ang_vel": [0.4, 0.5, 0.6],
                    }
                }
            }
        }
    )
    robot = Mock(paths=["/Robot"], dof_names=("joint",))
    policy.reset_articulation(robot, configuration, entity_name=entity_name)
    robot.set_world_poses.assert_not_called()
    np.testing.assert_allclose(robot.set_dof_positions.call_args.args[0].numpy(), [[0.25]])
    velocity = robot.set_velocities.call_args.kwargs
    np.testing.assert_allclose(velocity["linear_velocities"].numpy(), [[0.1, 0.2, 0.3]])
    np.testing.assert_allclose(velocity["angular_velocities"].numpy(), [[0.4, 0.5, 0.6]])


def test_requested_reset_pose_requires_a_known_convention_before_writing() -> None:
    configuration = policy.PolicyEnvConfig({"scene": {"robot": {"init_state": {"rot": [1, 0, 0, 0]}}}})
    robot = Mock(paths=["/Robot"], dof_names=("joint",))
    with pytest.raises(ValueError, match="Unknown quaternion export convention"):
        policy.reset_articulation(robot, configuration, reset_root_pose=True)
    assert not robot.method_calls


@pytest.mark.parametrize("reset_root_pose", [False, True])
@pytest.mark.parametrize("field", ["lin_vel", "ang_vel"])
@pytest.mark.parametrize("value", [[1, 2], [0, float("nan"), 0], "invalid"])
def test_reset_validates_root_velocities_before_writing(reset_root_pose: bool, field: str, value: object) -> None:
    configuration = policy.PolicyEnvConfig({"scene": {"robot": {"init_state": {field: value}}}})
    robot = Mock(paths=["/Robot"], dof_names=("joint",))
    with pytest.raises(ValueError, match="Initial root"):
        policy.reset_articulation(robot, configuration, reset_root_pose=reset_root_pose)
    assert not robot.method_calls


def test_configure_only_writes_explicit_joint_properties() -> None:
    from unittest.mock import call

    configuration = policy.PolicyEnvConfig(
        {
            "scene": {
                "robot": {
                    "actuators": {
                        "motor": {
                            "joint_names_expr": [".*"],
                            "stiffness": {"a": None, "b": 2},
                            "damping": {"a": 1, "b": None},
                        }
                    }
                }
            }
        }
    )
    robot = Mock(dof_names=("a", "b"))
    policy.configure_articulation(robot, configuration)
    # The gains are read once, before the first write, and only the explicit values are written.
    assert robot.method_calls == [
        call.get_dof_gains(),
        call.set_dof_gains(stiffnesses=[[2]], dof_indices=[1]),
        call.set_dof_gains(dampings=[[1]], dof_indices=[0]),
    ]
    robot.set_dof_armatures.assert_not_called()
    robot.set_dof_max_efforts.assert_not_called()
    robot.set_dof_max_velocities.assert_not_called()
