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

"""Read named articulation joints and optional named-site world poses."""

from __future__ import annotations

from typing import Any

import isaacsim.robot_motion.experimental.motion_generation as mg
import warp as wp
from isaacsim.core.experimental.prims import Articulation, XformPrim
from isaacsim.robot_motion.nodes.impl.graph import GraphNode
from isaacsim.robot_motion.nodes.impl.objects import resolve_object


class OgnReadRobotState(GraphNode):
    """Read named articulation joints and optional named-site world poses."""

    @staticmethod
    def compute(db: Any) -> bool:
        """Execute through the shared adapter lifecycle.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid current result was produced.
        """
        return GraphNode.compute_adapter(db, OgnReadRobotState)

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
        site_names = list(db.inputs.siteNames)
        site_paths = list(db.inputs.sitePrimPaths)
        if len(site_names) != len(site_paths) or len(set(site_names)) != len(site_names):
            raise ValueError("Supply unique site names and one matching prim path per site.")
        if not set(site_names).issubset(spec.site_space):
            raise ValueError("Measured site names must be declared in the RobotSpec.")
        signature = (spec, db.inputs.robotPath, tuple(site_names), tuple(site_paths))
        if signature != state.signature:
            articulation = Articulation(db.inputs.robotPath)
            indices = articulation.get_dof_indices(spec.joint_space) if spec.joint_space else None
            sites = [XformPrim(path) for path in site_paths]
            state.resource = articulation, indices, sites
            state.signature = signature
        articulation, indices, sites = state.resource
        joints = None
        if spec.joint_space:
            positions = articulation.get_dof_positions(dof_indices=indices).numpy().reshape(-1)
            velocities = articulation.get_dof_velocities(dof_indices=indices).numpy().reshape(-1)
            fields = {
                "positions": wp.array(positions, dtype=wp.float32, device="cpu"),
                "velocities": wp.array(velocities, dtype=wp.float32, device="cpu"),
            }
            if db.inputs.readEfforts:
                efforts = articulation.get_dof_projected_joint_forces(dof_indices=indices).numpy().reshape(-1)
                fields["efforts"] = wp.array(efforts, dtype=wp.float32, device="cpu")
            joints = spec.joint_state(**fields)
        spatial = None
        if sites:
            poses = [site.get_world_poses() for site in sites]
            spatial = spec.spatial_state(
                names=site_names,
                positions=wp.array([pose[0].numpy()[0] for pose in poses], dtype=wp.float32, device="cpu"),
                orientations=wp.array([pose[1].numpy()[0] for pose in poses], dtype=wp.float32, device="cpu"),
            )
        result = mg.RobotState(spec, joints=joints, sites=spatial)
        db.outputs.robotState = state.slot("robotState").publish(result, time=db.inputs.time)
        return True
