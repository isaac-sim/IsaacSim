# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Expose sparse RobotState commands for the existing Articulation Controller."""

from __future__ import annotations

from typing import Any

import isaacsim.robot_motion.experimental.motion_generation as mg
from isaacsim.robot_motion.nodes.impl.graph import GraphNode
from isaacsim.robot_motion.nodes.impl.objects import resolve_object
from isaacsim.robot_motion.nodes.impl.runtime import joint_commands


class OgnRobotStateToJointCommands(GraphNode):
    """Expose sparse RobotState commands for the existing Articulation Controller."""

    @staticmethod
    def compute(db: Any) -> bool:
        """Execute through the shared adapter lifecycle.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid current result was produced.
        """
        return GraphNode.compute_adapter(db, OgnRobotStateToJointCommands)

    @staticmethod
    def clear_outputs(db: Any) -> None:
        """Clear transient output pins.

        Args:
            db: Generated node database.
        """
        db.outputs.jointNames = []
        db.outputs.positionCommand = []
        db.outputs.velocityCommand = []
        db.outputs.effortCommand = []

    @staticmethod
    def evaluate(db: Any) -> bool:
        """Compute the current result.

        Args:
            db: Generated node database.

        Returns:
            Whether a valid output was produced.
        """
        state = db.per_instance_state
        result = resolve_object(db.inputs.robotState, state.scope, mg.RobotState, time=db.inputs.time)
        names, positions, velocities, efforts = joint_commands(result)
        if not (positions.size or velocities.size or efforts.size):
            return False
        db.outputs.jointNames = names
        db.outputs.positionCommand = positions
        db.outputs.velocityCommand = velocities
        db.outputs.effortCommand = efforts
        return True
