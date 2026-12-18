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

"""Verify the simulation time origin output.

Cover the reset-on-stop and monotonic clocks of the ``IsaacReadSimulationTime`` and
``IsaacReadSimulationTimeAnnotator`` nodes.
"""

import isaacsim.core.experimental.utils.app as app_utils
import omni.graph.core as og
import omni.kit.test
from isaacsim.core.experimental.utils.stage import create_new_stage_async
from isaacsim.core.simulation_manager import SimulationManager

ORIGIN = 1_786_968_000.0
NODE_TYPES = ("isaacsim.core.nodes.IsaacReadSimulationTime", "isaacsim.core.nodes.IsaacReadSimulationTimeAnnotator")


class TestReadSimulationTimeOrigin(omni.kit.test.AsyncTestCase):
    """Test the read simulation time nodes with a simulation time origin."""

    async def setUp(self) -> None:
        """Create a fresh stage and reset the origin."""
        super().setUp()
        await create_new_stage_async()
        SimulationManager.set_physics_dt(1.0 / 60.0)
        await app_utils.update_app_async()
        self.assertTrue(SimulationManager.set_simulation_time_origin(0.0))

    async def tearDown(self) -> None:
        """Stop the timeline and restore the default origin."""
        app_utils.stop()
        await app_utils.update_app_async(steps=3)
        SimulationManager.set_simulation_time_origin(0.0)
        super().tearDown()

    def _create_node(self, node_type: str, graph_path: str) -> tuple[og.Graph, og.Node]:
        """Create an on-demand graph holding one node of the given type."""
        keys = og.Controller.Keys
        graph, nodes, _, _ = og.Controller.edit(
            {"graph_path": graph_path, "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND},
            {keys.CREATE_NODES: [("ReadTime", node_type)]},
        )
        return graph, nodes[0]

    async def _read_node_time(self, graph: og.Graph, node: og.Node, reset_on_stop: bool) -> float:
        """Evaluate the graph with the given resetOnStop and return the node's simulation time output."""
        og.Controller.attribute("inputs:resetOnStop", node).set(reset_on_stop)
        await og.Controller.evaluate(graph)
        return og.Controller.attribute("outputs:simulationTime", node).get()

    async def _play_with_origin(self, origin: float) -> None:
        """Stop the timeline, set the origin, then play and step so the clocks are non-zero."""
        app_utils.stop()
        await app_utils.update_app_async(steps=3)
        self.assertTrue(SimulationManager.set_simulation_time_origin(origin))
        app_utils.play()
        await app_utils.update_app_async()
        SimulationManager.step(steps=30, update_fabric=False)

    async def test_node_output_includes_origin(self) -> None:
        """Verify both nodes output the zero-based clock plus the origin, for both clock modes."""
        iface = SimulationManager._simulation_manager_interface
        for index, node_type in enumerate(NODE_TYPES):
            graph, node = self._create_node(node_type, f"/time_origin_graph_{index}")
            for origin in (0.0, ORIGIN):
                await self._play_with_origin(origin)
                for reset_on_stop in (True, False):
                    clock = (
                        SimulationManager.get_simulation_time()
                        if reset_on_stop
                        else iface.get_simulation_time_monotonic()
                    )
                    msg = f"{node_type} origin={origin} resetOnStop={reset_on_stop}"
                    result = await self._read_node_time(graph, node, reset_on_stop)
                    self.assertAlmostEqual(result, origin + clock, delta=1e-6, msg=msg)

    async def test_reference_time_path_includes_origin(self) -> None:
        """Verify the rational reference-time lookup used by camera and lidar helpers also includes the origin."""
        iface = SimulationManager._simulation_manager_interface
        reference = (0, 1)
        for index, node_type in enumerate(NODE_TYPES):
            graph, node = self._create_node(node_type, f"/time_origin_reference_graph_{index}")
            og.Controller.attribute("inputs:referenceTimeNumerator", node).set(reference[0])
            og.Controller.attribute("inputs:referenceTimeDenominator", node).set(reference[1])
            for origin in (0.0, ORIGIN):
                await self._play_with_origin(origin)
                for reset_on_stop in (True, False):
                    lookup = (
                        iface.get_simulation_time_at_time(reference)
                        if reset_on_stop
                        else iface.get_simulation_time_monotonic_at_time(reference)
                    )
                    msg = f"{node_type} origin={origin} resetOnStop={reset_on_stop}"
                    result = await self._read_node_time(graph, node, reset_on_stop)
                    self.assertAlmostEqual(result, origin + lookup, delta=1e-6, msg=msg)

    async def test_node_output_at_origin_when_stopped(self) -> None:
        """Verify with the timeline stopped both nodes read exactly the origin."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        for index, node_type in enumerate(NODE_TYPES):
            graph, node = self._create_node(node_type, f"/time_origin_stopped_graph_{index}")
            self.assertEqual(await self._read_node_time(graph, node, True), ORIGIN, msg=node_type)
