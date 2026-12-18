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

"""Compose joint, spatial, and existing signal data into a RobotState."""

from __future__ import annotations

from typing import Any

import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.robot_motion.nodes.impl.graph import GraphNode
from isaacsim.robot_motion.nodes.impl.objects import resolve_object


class OgnComposeRobotState(GraphNode):
    """Compose joint, spatial, and existing signal data into a RobotState."""

    @staticmethod
    def compute(db: Any) -> bool:
        """Execute through the shared adapter lifecycle.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid current result was produced.
        """
        return GraphNode.compute_adapter(db, OgnComposeRobotState)

    @staticmethod
    def clear_outputs(db: Any) -> None:
        """Clear transient output pins.

        Args:
            db: Generated node database.
        """
        db.outputs.robotState = 0

    @staticmethod
    def evaluate(db: Any) -> bool:
        """Compute the current result.

        Args:
            db: Generated node database.

        Returns:
            Whether a valid output was produced.
        """
        state = db.per_instance_state
        spec = resolve_object(db.inputs.robotSpec, state.scope, mg.RobotSpec)
        joint_fields = {}
        for pin, field in (
            ("jointPositions", "positions"),
            ("jointVelocities", "velocities"),
            ("jointEfforts", "efforts"),
        ):
            values = np.asarray(getattr(db.inputs, pin), dtype=np.float32)
            if values.size:
                joint_fields[field] = wp.array(values, dtype=wp.float32, device="cpu")
        site_fields = {}
        for pin, field in (
            ("sitePositions", "positions"),
            ("siteOrientations", "orientations"),
            ("siteLinearVelocities", "linear_velocities"),
            ("siteAngularVelocities", "angular_velocities"),
            ("siteForces", "forces"),
            ("siteMoments", "moments"),
            ("siteForcePositions", "force_positions"),
        ):
            values = np.asarray(getattr(db.inputs, pin), dtype=np.float32)
            if values.size:
                site_fields[field] = wp.array(values, dtype=wp.float32, device="cpu")
        joints = spec.joint_state(names=list(db.inputs.jointNames) or None, **joint_fields) if joint_fields else None
        sites = spec.spatial_state(names=list(db.inputs.siteNames) or None, **site_fields) if site_fields else None
        result = mg.RobotState(spec, joints=joints, sites=sites)
        if db.inputs.baseState:
            base = resolve_object(db.inputs.baseState, state.scope, mg.RobotState, time=db.inputs.time)
            result = mg.combine_robot_states(base, result)
            if result is None:
                raise ValueError("Base state has a different RobotSpec or overlapping state entries.")
        db.outputs.robotState = state.slot("robotState").publish(result, time=db.inputs.time)
        return True
