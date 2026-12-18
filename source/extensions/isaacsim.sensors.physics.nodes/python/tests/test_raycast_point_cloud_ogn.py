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

"""Verify raycast point-cloud adapter lifecycle and ownership of shared sensors."""

import ctypes

import carb.settings
import numpy as np
import omni.graph.core as og
import omni.kit.test
import omni.usd
import usdrt.Sdf
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.sensors.experimental.physics import Raycast
from isaacsim.sensors.experimental.physics.impl.extension import get_raycast_sensor_interface
from pxr import Gf, UsdGeom, UsdPhysics

from .common import step_simulation


class TestRaycastPointCloudOgn(omni.kit.test.AsyncTestCase):
    """Verify invalid readings and adapter teardown do not expose stale sensor buffers."""

    async def setUp(self) -> None:
        """Create two shared sensors and an adapter in a self-contained scene."""
        await stage_utils.create_new_stage_async()
        self._stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self._stage, 1.0)
        UsdGeom.SetStageUpAxis(self._stage, UsdGeom.Tokens.z)
        SimulationManager.setup_simulation(dt=1.0 / 60.0)

        ground = UsdGeom.Cube.Define(self._stage, "/World/Ground")
        ground.GetSizeAttr().Set(1.0)
        ground.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.5))
        ground.AddScaleOp().Set(Gf.Vec3f(20.0, 20.0, 1.0))
        UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

        self._sensor_paths = ["/World/Sensors/First", "/World/Sensors/Second"]
        for ray_count, path in enumerate(self._sensor_paths, start=2):
            Raycast.create(
                path,
                min_range=0.1,
                max_range=10.0,
                ray_origins=[[0.0, 0.0, 0.0]] * ray_count,
                ray_directions=[[0.0, 0.0, -1.0]] * (ray_count - 1) + [[0.0, 0.0, 1.0]],
                translations=[[0.0, 0.0, 2.0]],
            )

        keys = og.Controller.Keys
        og.Controller.edit(
            {"graph_path": "/TestGraph", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("Tick", "omni.graph.action.OnPlaybackTick"),
                    ("Extract", "isaacsim.sensors.physics.IsaacExtractRaycastSensorPointCloud"),
                ],
                keys.SET_VALUES: [("Extract.inputs:raycastSensorPrim", [usdrt.Sdf.Path(self._sensor_paths[0])])],
                keys.CONNECT: [("Tick.outputs:tick", "Extract.inputs:execIn")],
            },
        )
        app_utils.play()
        await step_simulation(0.2)
        self.assertNotEqual(og.Controller.attribute("/TestGraph/Extract.outputs:dataPtr").get(), 0)

    async def tearDown(self) -> None:
        """Stop simulation and release physics resources."""
        app_utils.stop()
        SimulationManager.invalidate_physics()
        await omni.kit.app.get_app().next_update_async()

    async def test_stage_units_cached_until_stop(self) -> None:
        """Keep the run's scale until stop/play, then read stage metadata rather than the Carb default."""
        settings = carb.settings.get_settings()
        self.assertEqual(settings.get("/persistent/simulation/defaultMetersPerUnit"), 1.0)
        UsdGeom.SetStageMetersPerUnit(self._stage, 0.01)
        for restart, expected_z in ((False, -2.0), (True, -0.02)):
            with self.subTest(restart=restart):
                if restart:
                    app_utils.stop()
                    await omni.kit.app.get_app().next_update_async()
                    app_utils.play()
                await step_simulation(0.1)
                self.assertEqual(UsdGeom.GetStageMetersPerUnit(self._stage), 0.01)
                self.assertEqual(settings.get("/persistent/simulation/defaultMetersPerUnit"), 1.0)
                self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:bufferSize").get(), 24)
                pointer = og.Controller.attribute("/TestGraph/Extract.outputs:dataPtr").get()
                self.assertNotEqual(pointer, 0)
                points = np.ctypeslib.as_array((ctypes.c_float * 6).from_address(pointer)).reshape(2, 3)
                np.testing.assert_allclose(points, [[0.0, 0.0, expected_z], [0.0, 0.0, 0.0]], atol=1e-6)

    async def test_retarget_and_remove_preserve_shared_sensors(self) -> None:
        """A different consumer's live view remains valid when this adapter retargets or is removed."""
        interface = get_raycast_sensor_interface()
        first_view = interface.get_sensor_reading_view(self._sensor_paths[0])
        self.assertTrue(first_view.is_valid)
        first_time = first_view.time

        og.Controller.set(
            og.Controller.attribute("/TestGraph/Extract.inputs:raycastSensorPrim"),
            [usdrt.Sdf.Path(self._sensor_paths[1])],
        )
        await step_simulation(0.1)
        self.assertTrue(first_view.is_valid)
        self.assertGreater(first_view.time, first_time)
        self.assertNotEqual(og.Controller.attribute("/TestGraph/Extract.outputs:dataPtr").get(), 0)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:width").get(), 3)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:bufferSize").get(), 3 * 3 * 4)

        second_view = interface.get_sensor_reading_view(self._sensor_paths[1])
        self.assertTrue(second_view.is_valid)
        second_time = second_view.time
        stage_utils.delete_prim("/TestGraph")
        await step_simulation(0.1)
        self.assertTrue(first_view.is_valid)
        self.assertTrue(second_view.is_valid)
        self.assertGreater(second_view.time, second_time)

    async def test_disabled_sensor_clears_pointer_and_recovers(self) -> None:
        """Sensor configuration applied across stop/play clears and restores publishing outputs."""
        enabled = self._stage.GetPrimAtPath(self._sensor_paths[0]).GetAttribute("enabled")
        self.assertTrue(enabled.IsValid())
        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()
        enabled.Set(False)
        app_utils.play()
        await step_simulation(0.1)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:dataPtr").get(), 0)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:bufferSize").get(), 0)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:width").get(), 0)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:sensorTime").get(), 0.0)

        interface = get_raycast_sensor_interface()
        disabled_view = interface.get_sensor_reading_view(self._sensor_paths[0])
        self.assertEqual(disabled_view.ray_count, 2)
        depths_pointer = disabled_view.depths.__array_interface__["data"][0]
        await step_simulation(0.1)
        current_view = interface.get_sensor_reading_view(self._sensor_paths[0])
        self.assertEqual(current_view.depths.__array_interface__["data"][0], depths_pointer)

        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()
        enabled.Set(True)
        app_utils.play()
        await step_simulation(0.1)
        self.assertNotEqual(og.Controller.attribute("/TestGraph/Extract.outputs:dataPtr").get(), 0)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:bufferSize").get(), 2 * 3 * 4)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:width").get(), 2)
        self.assertFalse(og.Controller.attribute("/TestGraph/Extract.outputs:isDense").get())

    async def test_removed_sensor_clears_outputs_without_recreation(self) -> None:
        """Removing a shared backend clears publishing outputs without recreating the sensor."""
        interface = get_raycast_sensor_interface()
        view = interface.get_sensor_reading_view(self._sensor_paths[0])
        self.assertTrue(view.is_valid)
        interface.remove_sensor(self._sensor_paths[0])
        self.assertFalse(view.is_valid)

        await step_simulation(0.2)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:dataPtr").get(), 0)
        self.assertEqual(og.Controller.attribute("/TestGraph/Extract.outputs:bufferSize").get(), 0)
        self.assertFalse(interface.get_sensor_reading(self._sensor_paths[0]).is_valid)
