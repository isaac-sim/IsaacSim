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

"""Execute a descriptor-supported locomotion policy once per physics tick."""

from __future__ import annotations

from typing import Any

import carb
import omni.graph.core as og
import omni.usd
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.policy.examples.graph.authoring import resolve_artifact_path
from isaacsim.robot.policy.examples.graph.state import PolicyState
from isaacsim.robot.policy.examples.ogn.OgnRunRobotPolicyDatabase import OgnRunRobotPolicyDatabase


class OgnRunRobotPolicy:
    """Thin OmniGraph adapter; policy observations, cadence, and actuators belong to the runner."""

    @staticmethod
    def initialize(context: Any, node: og.Node) -> None:
        """Configure the containing graph for physics-event-driven execution.

        Args:
            context: OmniGraph initialization context.
            node: Policy node being created or loaded.
        """
        graph = node.get_graph()
        if graph.get_pipeline_stage() != og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND:
            graph.change_pipeline_stage(og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND)
            carb.log_info(f"Set {graph.get_path_to_graph()} to On Demand for Run Robot Policy physics-step execution.")

    @staticmethod
    def internal_state() -> PolicyState:
        """Create independent controller state for one graph instance.

        Returns:
            Newly allocated policy state.
        """
        return PolicyState()

    @staticmethod
    def compute(db: Any) -> bool:
        """Resolve artifact inputs and advance the policy, latching failures until Stop.

        Args:
            db: Generated node database with inputs and per-instance state.

        Returns:
            Whether the invocation completed without an execution error.
        """
        state = db.per_instance_state
        if state.failed:
            return False
        # The warm-up physics step can pulse the graph before tensors exist.
        if SimulationManager.get_physics_simulation_view() is None:
            return True
        try:
            targets = db.inputs.targetPrim
            if len(targets) != 1:
                raise ValueError("Select exactly one prepared robot in targetPrim.")
            prim = omni.usd.get_context().get_stage().GetPrimAtPath(db.node.get_prim_path())
            signature = (
                str(targets[0]),
                resolve_artifact_path(prim, "modelPath", db.inputs.modelPath),
                resolve_artifact_path(prim, "envConfigPath", db.inputs.envConfigPath),
                resolve_artifact_path(prim, "descriptorPath", db.inputs.descriptorPath),
                db.inputs.modelSha256,
            )
            state.step(signature, db.inputs.command)
        except Exception as error:
            state.close()
            state.failed = True
            db.log_error(f"Robot policy failed: {error}")
            return False
        return True

    @staticmethod
    def release_instance(node: Any, graph_instance_id: int) -> None:
        """Release the model, actuator callbacks, and subscriptions when an instance is removed.

        Args:
            node: OmniGraph node being released.
            graph_instance_id: Graph instance identifier.
        """
        state = OgnRunRobotPolicyDatabase.get_internal_state(node, graph_instance_id)
        if state is not None:
            state.dispose()
