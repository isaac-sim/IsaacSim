# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check joint reports go through the joint state sample, use current state, measured effort, and the asset's units."""

from __future__ import annotations

import math
from unittest.mock import Mock, patch

import main as example
import warp as wp


def _robot(positions: list[float], velocities: list[float], efforts: list[float]) -> Mock:
    """Make an articulation stand-in whose DOF order differs from the unit table.

    Args:
        positions: Position of each DOF.
        velocities: Velocity of each DOF.
        efforts: Measured effort of each DOF.

    Returns:
        The stand-in, with one row per getter as an articulation returns it.

    """
    robot = Mock()
    robot.dof_names = [example.SLIDE_DOF, example.SPIN_DOF]
    robot.num_dofs = 2
    robot.get_dof_positions.return_value = wp.array([positions], dtype=wp.float32, device="cpu")
    robot.get_dof_velocities.return_value = wp.array([velocities], dtype=wp.float32, device="cpu")
    robot.get_dof_projected_joint_forces.return_value = wp.array([efforts], dtype=wp.float32, device="cpu")
    # A commanded effort must never be substituted for the measured projected force.
    robot.get_dof_efforts.side_effect = AssertionError("Read commanded effort instead of measured effort")
    return robot


def main() -> None:
    """Report distinct getter values, then check that a non-finite state is rejected.

    Raises:
        AssertionError: If a report or the rejection of a non-finite state is wrong.

    """
    robot = _robot([1.25, -0.5], [-2.0, 3.0], [17.0, -19.0])
    with patch.object(example, "LOGGER") as logger:
        example._report(robot, 0.25, "Moving")
        lines = [call.args[0] for call in logger.report.call_args_list]
        assert lines[0] == "Moving at t = 0.250 s:"
        assert (
            lines[1].split()
            == ("PrismaticJoint (translation) position 1.2500 m velocity -2.0000 m/s effort 17.0000 N").split()
        )
        assert (
            lines[2].split()
            == ("RevoluteJoint (rotation ) position -0.5000 rad velocity 3.0000 rad/s effort -19.0000 N*m").split()
        )

        # A later report must read fresh getter data rather than retain the first report's arrays.
        robot.get_dof_projected_joint_forces.return_value = wp.array([[23.0, 29.0]], dtype=wp.float32, device="cpu")
        logger.report.reset_mock()
        example._report(robot, 0.5, "Later")
        lines = [call.args[0] for call in logger.report.call_args_list]
        assert lines[0] == "Later at t = 0.500 s:"
        assert lines[1].endswith("effort  23.0000 N")
        assert lines[2].endswith("effort  29.0000 N*m")

    assert robot.get_dof_positions.call_count == 2
    assert robot.get_dof_velocities.call_count == 2
    assert robot.get_dof_projected_joint_forces.call_count == 2
    robot.get_dof_efforts.assert_not_called()

    # The model's check rejects a state that is not finite, so nothing is reported from it.
    broken = _robot([0.0, math.nan], [0.0, 0.0], [0.0, 0.0])
    try:
        example._read_joint_state(broken)
    except RuntimeError:
        pass
    else:
        raise AssertionError("A non-finite joint state was accepted.")
    print("Joint state reporting tests passed.")


if __name__ == "__main__":
    main()
