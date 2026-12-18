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

"""Tests for the OgnZMQCameraHelper writer lifecycle."""

import isaacsim.core.experimental.utils.app as app_utils
import omni
import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import omni.replicator.core as rep
import omni.usd
from isaacsim.zmq.nodes.tests.test_publish_image import find_available_port
from pxr import UsdGeom


def _get_sdg_writer_node_paths() -> list[str]:
    """Return the prim paths of writer nodes in the Replicator SDG pipeline graphs.

    Returns:
        Sorted prim paths of the SDG pipeline nodes whose path contains ``Writer``.
    """
    return sorted(
        node.get_prim_path()
        for graph in og.get_all_graphs()
        if "SDGPipeline" in graph.get_path_to_graph()
        for node in graph.get_nodes()
        if "Writer" in node.get_prim_path()
    )


class TestZMQCameraHelper(omni.kit.test.AsyncTestCase):
    """Tests for OgnZMQCameraHelper node."""

    async def setUp(self) -> None:
        """Create a fresh stage and pick a free port."""
        super().setUp()
        await omni.usd.get_context().new_stage_async()
        await omni.kit.app.get_app().next_update_async()
        self.port = find_available_port()

    async def tearDown(self) -> None:
        """Stop the timeline and let deferred writer detaches finish."""
        app_utils.stop()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        super().tearDown()

    async def _update(self, num_frames: int = 30) -> None:
        """Advance the app by a number of frames.

        Args:
            num_frames: Number of app updates to run.
        """
        for _ in range(num_frames):
            await omni.kit.app.get_app().next_update_async()

    async def test_release_instance_detaches_writers(self) -> None:
        """Removing the helper graph while playing must detach its Replicator writers."""
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Camera.Define(stage, "/World/camera")
        render_product = rep.create.render_product("/World/camera", resolution=(64, 64))

        og.Controller.edit(
            {"graph_path": "/TestGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("CameraHelper", "isaacsim.zmq.nodes.ZMQCameraHelper"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("CameraHelper.inputs:renderProductPath", render_product.path),
                    ("CameraHelper.inputs:ip", "localhost"),
                    ("CameraHelper.inputs:port", self.port),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "CameraHelper.inputs:execIn"),
                ],
            },
        )

        app_utils.play()
        await self._update()
        self.assertTrue(_get_sdg_writer_node_paths(), "Expected the helper to attach a writer to the SDG pipeline")

        stage.RemovePrim("/TestGraph")
        await self._update()
        self.assertEqual(
            _get_sdg_writer_node_paths(), [], "Writers still attached after removing the helper graph while playing"
        )

        app_utils.stop()
        await self._update()
        self.assertEqual(_get_sdg_writer_node_paths(), [], "Writers still attached after stopping the timeline")
