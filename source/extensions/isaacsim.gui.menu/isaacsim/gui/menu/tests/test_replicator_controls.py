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

"""Exercise Replicator transport from empty scenes and external timeline controls."""

import carb.settings
import omni.kit.app
import omni.kit.test
import omni.kit.ui_test as ui_test
import omni.replicator.core as rep
import omni.ui as ui
import omni.usd
import usdrt
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.gui.menu.replicator_menu import PlayControlsWindow
from pxr import UsdGeom


class TestReplicatorControls(omni.kit.test.AsyncTestCase):
    """Check actual button clicks and the state displayed after each transition."""

    async def setUp(self) -> None:
        """Open the controls on a fresh stage with capture on play enabled."""
        self._capture_on_play = carb.settings.get_settings().get("/omni/replicator/captureOnPlay")
        rep.orchestrator.stop()
        app_utils.stop()
        await self._wait_for_status(rep.orchestrator.Status.STOPPED)
        await omni.usd.get_context().new_stage_async()
        rep.orchestrator.set_capture_on_play(True)
        ui.Workspace.show_window(PlayControlsWindow.TITLE, True)
        window = ui.Workspace.get_window(PlayControlsWindow.TITLE)
        window.position_x = 100
        window.position_y = 100
        await app_utils.update_app_async(steps=10)
        self._buttons = ui_test.find_all(f"{PlayControlsWindow.TITLE}//Frame/**/Button[*]")

    async def tearDown(self) -> None:
        """Close the test stage and controls, then restore capture settings."""
        rep.orchestrator.stop()
        app_utils.stop()
        await self._wait_for_status(rep.orchestrator.Status.STOPPED)
        ui.Workspace.show_window(PlayControlsWindow.TITLE, False)
        await omni.usd.get_context().close_stage_async()
        rep.orchestrator.set_capture_on_play(self._capture_on_play)
        await app_utils.update_app_async(steps=10)

    async def _wait_for_status(self, expected: rep.orchestrator.Status) -> None:
        """Wait for the expected state and let the UI settle."""
        for _ in range(180):
            if rep.orchestrator.get_status() == expected:
                await app_utils.update_app_async(steps=5)
                return
            await omni.kit.app.get_app().next_update_async()
        self.fail(f"Expected {expected}, got {rep.orchestrator.get_status()}")

    def _assert_play_icon(self, icon: str) -> None:
        """Check that the Play button displays the expected icon."""
        self.assertTrue(self._buttons[1].widget.image_url.endswith(icon))

    async def test_play_requires_existing_graph(self) -> None:
        """Disabled Play leaves the stage untouched; graph changes update availability."""
        stage = omni.usd.get_context().get_stage()
        layers_before = [layer.ExportToString() for layer in stage.GetLayerStack()]
        self.assertFalse(self._buttons[1].widget.enabled)
        await self._buttons[1].click()
        await app_utils.update_app_async(steps=10)
        self.assertEqual(rep.orchestrator.get_status(), rep.orchestrator.Status.STOPPED)
        self.assertEqual(layers_before, [layer.ExportToString() for layer in stage.GetLayerStack()])
        rep.utils.get_graph()
        await app_utils.update_app_async(steps=10)
        self.assertTrue(self._buttons[1].widget.enabled)
        omni.usd.get_context().get_stage().RemovePrim("/Replicator")
        await app_utils.update_app_async(steps=10)
        self.assertFalse(self._buttons[1].widget.enabled)

    async def test_stop_after_step_then_play(self) -> None:
        """Stop must restore the Play icon even in a scene without triggers."""
        self.assertFalse(rep.utils.get_replicator_graph_exists())
        await self._buttons[3].click()
        await self._wait_for_status(rep.orchestrator.Status.STEPPED)
        self._assert_play_icon("play.svg")
        await self._buttons[1].click()
        await self._wait_for_status(rep.orchestrator.Status.STARTED)
        self._assert_play_icon("pause.svg")
        await self._buttons[2].click()
        await self._wait_for_status(rep.orchestrator.Status.STOPPED)
        self._assert_play_icon("play.svg")

    async def test_play_pause_step_stop(self) -> None:
        """Buttons must drive scene changes, not just update status and icons."""
        UsdGeom.Cube.Define(omni.usd.get_context().get_stage(), "/World/TestCube")
        cube = rep.get.prims(path_pattern="^/World/TestCube$")
        with rep.trigger.on_frame():
            with cube:
                rep.modify.pose(position=rep.distribution.uniform((1, 1, 1), (2, 2, 2)))
        await app_utils.update_app_async(steps=10)
        await self._buttons[1].click()
        await self._wait_for_status(rep.orchestrator.Status.STARTED)
        self._assert_play_icon("pause.svg")

        fabric = usdrt.Usd.Stage.Attach(omni.usd.get_context().get_stage_id())
        transform = fabric.GetPrimAtPath("/World/TestCube").GetAttribute("omni:fabric:worldMatrix")
        self.assertTrue(all(1 <= value <= 2 for value in tuple(transform.Get()[3])[:3]))
        await self._buttons[1].click()
        await self._wait_for_status(rep.orchestrator.Status.PAUSED)
        self._assert_play_icon("play.svg")
        paused = tuple(transform.Get()[3])
        await app_utils.update_app_async(steps=10)
        self.assertEqual(tuple(transform.Get()[3]), paused)
        await self._buttons[3].click()
        await self._wait_for_status(rep.orchestrator.Status.STEPPED)
        self.assertNotEqual(tuple(transform.Get()[3]), paused)
        await self._buttons[1].click()
        await self._wait_for_status(rep.orchestrator.Status.STARTED)
        await self._buttons[2].click()
        await self._wait_for_status(rep.orchestrator.Status.STOPPED)
        self._assert_play_icon("play.svg")
        self.assertTrue(self._buttons[2].widget.checked)

    async def test_capture_on_play_disabled(self) -> None:
        """Preserve Replicator's independent playback when timeline capture is disabled."""
        rep.orchestrator.set_capture_on_play(False)
        rep.utils.get_graph()
        await app_utils.update_app_async(steps=10)
        await self._buttons[1].click()
        await self._wait_for_status(rep.orchestrator.Status.STARTED)
        self.assertTrue(app_utils.is_stopped())
        self._assert_play_icon("pause.svg")
        app_utils.play()
        await app_utils.update_app_async(steps=10)
        app_utils.pause()
        await app_utils.update_app_async(steps=10)
        self.assertEqual(rep.orchestrator.get_status(), rep.orchestrator.Status.STARTED)
        app_utils.stop()
        await app_utils.update_app_async(steps=10)
        self.assertEqual(rep.orchestrator.get_status(), rep.orchestrator.Status.STARTED)
