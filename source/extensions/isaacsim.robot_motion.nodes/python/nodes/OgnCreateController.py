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

"""Construct a registered BaseController independently of its runtime."""

from __future__ import annotations

import json
from typing import Any

import isaacsim.robot_motion.experimental.motion_generation as mg
from isaacsim.robot_motion.nodes.impl.factories import construct_controller
from isaacsim.robot_motion.nodes.impl.graph import GraphNode
from isaacsim.robot_motion.nodes.impl.objects import resolve_object


class OgnCreateController(GraphNode):
    """Construct a registered BaseController independently of its runtime."""

    @staticmethod
    def compute(db: Any) -> bool:
        """Execute through the shared adapter lifecycle.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid current result was produced.
        """
        return GraphNode.compute_adapter(db, OgnCreateController)

    @staticmethod
    def clear_outputs(db: Any) -> None:
        """Clear transient output pins.

        Args:
            db: Generated node database.
        """
        db.outputs.controller = 0
        db.outputs.robotSpec = 0

    @staticmethod
    def evaluate(db: Any) -> bool:
        """Compute the current result.

        Args:
            db: Generated node database.

        Returns:
            Whether a valid output was produced.
        """
        state = db.per_instance_state
        if not db.inputs.factory:
            return False
        spec = resolve_object(db.inputs.robotSpec, state.scope, mg.RobotSpec)
        parameters = json.loads(db.inputs.parameters)
        if not isinstance(parameters, dict):
            raise ValueError("Controller parameters must be a JSON object.")
        signature = (spec, db.inputs.factory, db.inputs.parameters)
        if signature != state.signature:
            controller = construct_controller(db.inputs.factory, spec, parameters)
            state.resource = controller
            state.signature = signature
        db.outputs.controller = state.slot("controller").publish(state.resource)
        db.outputs.robotSpec = state.slot("robotSpec").publish(spec)
        return True
