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

"""Unit tests for the HSBCameraHelper writer lifecycle."""

from typing import Any
from unittest.mock import MagicMock, patch

import isaacsim.core.experimental.utils.app as app_utils
import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import omni.replicator.core as rep
import omni.usd
from isaacsim.core.nodes import BaseWriterNode
from pxr import UsdGeom


class TestHSBCameraHelper(omni.kit.test.AsyncTestCase):
    """Test the HSB camera helper OGN node."""

    async def setUp(self) -> None:
        """Set up test environment."""
        await omni.usd.get_context().new_stage_async()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Clean up test environment."""
        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()

    async def _update(self, num_frames: int = 5) -> None:
        """Advance the app by a number of frames.

        Args:
            num_frames: Number of app updates to run.
        """
        for _ in range(num_frames):
            await omni.kit.app.get_app().next_update_async()

    async def test_release_instance_detaches_writers(self) -> None:
        """Verify removing the helper graph while playing detaches its writer before the timeline stops."""
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Camera.Define(stage, "/World/camera")
        render_product = rep.create.render_product("/World/camera", resolution=(64, 64))

        og.Controller.edit(
            {"graph_path": "/TestGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("CameraHelper", "isaacsim.hsb.nodes.HSBCameraHelper"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("CameraHelper.inputs:renderProductPath", render_product.path),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "CameraHelper.inputs:execIn"),
                ],
            },
        )

        # Stand in for the HSB writer so the test does not need an HSB endpoint.
        writer = MagicMock()
        appended = []

        def append_writer(state: BaseWriterNode, _writer: Any) -> None:
            appended.append(writer)
            state._writers.append(writer)

        with (
            patch.object(rep.writers, "get", return_value=MagicMock()),
            patch.object(BaseWriterNode, "append_writer", append_writer),
            patch.object(BaseWriterNode, "attach_writers"),
        ):
            app_utils.play()
            await self._update()
        self.assertEqual(appended, [writer], "Expected the helper to append exactly one writer")
        writer.detach.assert_not_called()

        stage.RemovePrim("/TestGraph")
        await self._update()
        writer.detach.assert_called_once()

        app_utils.stop()
        await self._update()
        writer.detach.assert_called_once()
