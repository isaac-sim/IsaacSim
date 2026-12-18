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

"""Execute any BaseController with complete RobotState inputs and outputs."""

from __future__ import annotations

from typing import Any

import isaacsim.robot_motion.experimental.motion_generation as mg
from isaacsim.robot_motion.nodes.impl.graph import GraphNode
from isaacsim.robot_motion.nodes.impl.objects import resolve_object


class OgnControllerRuntime(GraphNode):
    """Execute any BaseController with complete RobotState inputs and outputs."""

    @staticmethod
    def compute(db: Any) -> bool:
        """Execute through the shared adapter lifecycle.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid current result was produced.
        """
        return GraphNode.compute_adapter(db, OgnControllerRuntime)

    @staticmethod
    def clear_outputs(db: Any) -> None:
        """Clear transient output pins.

        Args:
            db: Generated node database.
        """
        db.outputs.desiredState = 0

    @staticmethod
    def evaluate(db: Any) -> bool:
        """Compute the current result.

        Args:
            db: Generated node database.

        Returns:
            Whether a valid output was produced.
        """
        state = db.per_instance_state
        controller = resolve_object(db.inputs.controller, state.scope, mg.BaseController)
        estimated = (
            resolve_object(db.inputs.estimatedState, state.scope, mg.RobotState, time=db.inputs.time)
            if db.inputs.estimatedState
            else None
        )
        setpoint = (
            resolve_object(db.inputs.setpointState, state.scope, mg.RobotState) if db.inputs.setpointState else None
        )
        arguments = resolve_object(db.inputs.arguments, state.scope, dict) if db.inputs.arguments else None
        desired = state.runner.step(controller, estimated, setpoint, db.inputs.time, db.inputs.reset, arguments)
        if desired is None:
            return False
        db.outputs.desiredState = state.slot("desiredState").publish(desired, time=db.inputs.time)
        return True
