# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Compose a RobotState using RobotSpec.joint_state."""

from __future__ import annotations

from typing import Any

import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.robot_motion.nodes.impl.graph import GraphNode
from isaacsim.robot_motion.nodes.impl.objects import resolve_object


class OgnComposeRobotStateFromJointState(GraphNode):
    """Compose joint quantities into a RobotState sharing the supplied spec."""

    @staticmethod
    def compute(db: Any) -> bool:
        """Execute through the shared adapter lifecycle.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid current result was produced.
        """
        return GraphNode.compute_adapter(db, OgnComposeRobotStateFromJointState)

    @staticmethod
    def clear_outputs(db: Any) -> None:
        """Clear the transient state output.

        Args:
            db: Generated OGN database.
        """
        db.outputs.robotState = 0

    @staticmethod
    def evaluate(db: Any) -> bool:
        """Create a state from the supplied joint arrays.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid state was published.
        """
        state = db.per_instance_state
        spec = resolve_object(db.inputs.robotSpec, state.scope, mg.RobotSpec)
        quantities = {}
        for field in ("positions", "velocities", "efforts"):
            values = np.asarray(getattr(db.inputs, field), dtype=np.float32)
            if values.size:
                quantities[field] = wp.array(values, dtype=wp.float32, device="cpu")
        result = spec.joint_state(names=list(db.inputs.names) or None, as_robot_state=True, **quantities)
        db.outputs.robotState = state.slot("robotState").publish(result, time=db.inputs.time)
        return True
