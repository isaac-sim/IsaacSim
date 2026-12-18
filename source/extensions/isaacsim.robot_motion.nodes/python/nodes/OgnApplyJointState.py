# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Apply a RobotState's joint targets and efforts through articulation drives without teleporting."""

from __future__ import annotations

from typing import Any

import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
from isaacsim.core.experimental.prims import Articulation
from isaacsim.robot_motion.nodes.impl.graph import GraphNode
from isaacsim.robot_motion.nodes.impl.objects import resolve_object
from isaacsim.robot_motion.nodes.impl.runtime import joint_commands


class OgnApplyJointState(GraphNode):
    """Command articulation joint position/velocity targets and efforts through physics.

    Position and velocity inputs set drive targets, not the measured joint state.
    This node never teleports joints or the robot root. Tracking depends on the
    configured drives, joint limits, contacts, and simulation dynamics.
    """

    @staticmethod
    def compute(db: Any) -> bool:
        """Execute through the shared adapter lifecycle.

        Args:
            db: Generated OGN database.

        Returns:
            Whether any joint commands were successfully applied.
        """
        return GraphNode.compute_adapter(db, OgnApplyJointState)

    @staticmethod
    def clear_outputs(db: Any) -> None:
        """Leave execution-output management to the shared adapter.

        Args:
            db: Generated OGN database.
        """

    @staticmethod
    def evaluate(db: Any) -> bool:
        """Resolve a current state and apply only its supplied joint quantities.

        Args:
            db: Generated OGN database.

        Returns:
            True after applying commands, or False when the state has no joint commands.
        """
        state = db.per_instance_state
        desired = resolve_object(db.inputs.robotState, state.scope, mg.RobotState, time=db.inputs.time)
        names, positions, velocities, efforts = joint_commands(desired)
        if not (positions.size or velocities.size or efforts.size):
            return False
        if not db.inputs.robotPath:
            raise ValueError("Supply the articulation root through robotPath.")
        commands = (
            ("set_dof_position_targets", positions),
            ("set_dof_velocity_targets", velocities),
            ("set_dof_efforts", efforts),
        )
        # Validate every quantity before writing any targets. NaN entries encode absence.
        for _, values in commands:
            if np.any(np.abs(values[np.isfinite(values)]) > np.finfo(np.float32).max):
                raise ValueError("Joint commands must fit in float32 articulation targets.")
        signature = (desired.robot_spec, db.inputs.robotPath)
        if signature != state.signature:
            articulation = Articulation(db.inputs.robotPath)
            indices = articulation.get_dof_indices(names).numpy().reshape(-1)
            state.resource = articulation, indices
            state.signature = signature
        articulation, indices = state.resource
        for setter, values in commands:
            if values.size:
                present = np.isfinite(values)
                getattr(articulation, setter)(values[present], dof_indices=indices[present])
        return True
