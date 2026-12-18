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

"""Verify the simulation time origin API.

Cover its default, read-back, validation, and persistence while ensuring simulation manager clocks stay zero-based.
"""

import math

import carb
import isaacsim.core.experimental.utils.app as app_utils
import omni.kit.test
from isaacsim.core.experimental.utils.stage import create_new_stage_async
from isaacsim.core.simulation_manager import SimulationManager

ORIGIN = 1_786_968_000.0
SIMULATION_TIME_ORIGIN_SETTING = "/exts/isaacsim.core.simulation_manager/simulation_time_origin"


class TestSimulationTimeOrigin(omni.kit.test.AsyncTestCase):
    """Test the simulation time origin API."""

    async def setUp(self) -> None:
        """Create a fresh stage with a known physics rate and reset the origin."""
        super().setUp()
        await create_new_stage_async()
        SimulationManager.set_physics_dt(1.0 / 60.0)
        await app_utils.update_app_async()
        self.assertTrue(SimulationManager.set_simulation_time_origin(0.0))
        self._settings = carb.settings.get_settings()

    @staticmethod
    async def _update(frames: int = 1) -> None:
        """Pump the given number of app updates.

        Args:
            frames: Number of application updates to await.
        """
        await app_utils.update_app_async(steps=frames)

    async def tearDown(self) -> None:
        """Stop the timeline and restore the default origin."""
        app_utils.stop()
        await self._update(3)
        self.assertTrue(SimulationManager.set_simulation_time_origin(0.0))
        super().tearDown()

    async def test_set_and_get_origin(self) -> None:
        """Verify the origin reads back and can be changed repeatedly."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)
        self.assertEqual(float(self._settings.get_as_string(SIMULATION_TIME_ORIGIN_SETTING)), ORIGIN)
        self.assertTrue(SimulationManager.set_simulation_time_origin(5.0))
        self.assertEqual(SimulationManager.get_simulation_time_origin(), 5.0)
        self.assertEqual(float(self._settings.get_as_string(SIMULATION_TIME_ORIGIN_SETTING)), 5.0)

    async def test_setting_updates_origin_while_stopped(self) -> None:
        """Verify a Carb setting change updates the simulation time origin while stopped."""
        self._settings.set_string(SIMULATION_TIME_ORIGIN_SETTING, str(ORIGIN))
        await self._update()
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)

    async def test_setting_change_rejected_while_running(self) -> None:
        """Verify a Carb setting change is restored while the timeline is playing."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(5.0))
        app_utils.play()
        await self._update(3)
        self._settings.set_string(SIMULATION_TIME_ORIGIN_SETTING, str(ORIGIN))
        await self._update()
        self.assertEqual(SimulationManager.get_simulation_time_origin(), 5.0)
        self.assertEqual(float(self._settings.get_as_string(SIMULATION_TIME_ORIGIN_SETTING)), 5.0)

    async def test_setting_change_rejected_while_paused(self) -> None:
        """Verify a Carb setting change is restored while the timeline is paused."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(5.0))
        app_utils.play()
        await self._update()
        app_utils.pause()
        await self._update(3)
        self._settings.set_string(SIMULATION_TIME_ORIGIN_SETTING, str(ORIGIN))
        await self._update()
        self.assertEqual(SimulationManager.get_simulation_time_origin(), 5.0)
        self.assertEqual(float(self._settings.get_as_string(SIMULATION_TIME_ORIGIN_SETTING)), 5.0)

    async def test_invalid_setting_change_is_restored(self) -> None:
        """Verify an invalid Carb setting change restores the applied origin."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        self._settings.set_string(SIMULATION_TIME_ORIGIN_SETTING, "nan")
        await self._update()
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)
        self.assertEqual(float(self._settings.get_as_string(SIMULATION_TIME_ORIGIN_SETTING)), ORIGIN)

    async def test_clocks_stay_zero_based(self) -> None:
        """Verify the origin does not offset the simulation manager clocks."""
        iface = SimulationManager._simulation_manager_interface
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        self.assertEqual(SimulationManager.get_simulation_time(), 0.0)
        app_utils.play()
        await app_utils.update_app_async()
        SimulationManager.step(steps=60, update_fabric=False)
        steps = SimulationManager.get_num_physics_steps()
        self.assertGreater(steps, 0)
        self.assertAlmostEqual(SimulationManager.get_simulation_time(), steps / 60.0, delta=1e-9)
        self.assertAlmostEqual(iface.get_simulation_time_monotonic(), steps / 60.0, delta=1e-9)

    async def test_set_rejected_while_running(self) -> None:
        """Verify the origin cannot be changed while the timeline is playing."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(5.0))
        app_utils.play()
        await self._update(3)
        self.assertFalse(SimulationManager.set_simulation_time_origin(ORIGIN))
        self.assertEqual(SimulationManager.get_simulation_time_origin(), 5.0)

    async def test_set_rejected_while_paused(self) -> None:
        """Verify the origin cannot be changed while the timeline is paused."""
        app_utils.play()
        await app_utils.update_app_async()
        app_utils.pause()
        await self._update(3)
        self.assertFalse(SimulationManager.set_simulation_time_origin(ORIGIN))
        self.assertEqual(SimulationManager.get_simulation_time_origin(), 0.0)

    async def test_set_allowed_again_after_stop(self) -> None:
        """Verify the origin can be set again once the timeline is stopped."""
        app_utils.play()
        await app_utils.update_app_async()
        app_utils.stop()
        await self._update(3)
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)

    async def test_set_allowed_after_manual_physics_step(self) -> None:
        """Verify manual physics stepping without the timeline does not lock the origin."""
        SimulationManager.initialize_physics()
        SimulationManager.step(steps=2, update_fabric=False)
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)

    async def test_origin_preserved_across_stop(self) -> None:
        """Verify stop does not reset the origin."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        app_utils.play()
        await app_utils.update_app_async()
        app_utils.stop()
        await app_utils.update_app_async()
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)

    async def test_origin_preserved_across_stage_attach(self) -> None:
        """Verify opening a new stage keeps the origin."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        await create_new_stage_async()
        await app_utils.update_app_async()
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)

    async def test_set_rejects_invalid_values(self) -> None:
        """Verify NaN, infinity, negative and int32-overflowing values are rejected and leave the origin unchanged."""
        self.assertTrue(SimulationManager.set_simulation_time_origin(ORIGIN))
        for bad in (math.nan, math.inf, -math.inf, -1.0, 2.0**31, 1.7e18):
            self.assertFalse(SimulationManager.set_simulation_time_origin(bad), msg=f"{bad} was accepted")
        self.assertEqual(SimulationManager.get_simulation_time_origin(), ORIGIN)
