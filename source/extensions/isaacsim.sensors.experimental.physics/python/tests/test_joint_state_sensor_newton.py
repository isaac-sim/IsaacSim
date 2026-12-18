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

"""Verifies joint state sensor efforts on the Newton backend with and without the joint force solver output set."""

import asyncio
import copy
from typing import Any

import carb
import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.app
import omni.kit.test
import omni.timeline
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.sensors.experimental.physics.impl.joint_state_sensor import JointStateSensor
from isaacsim.storage.native import get_assets_root_path_async
from pxr import UsdPhysics

from .common import setup_test_simulation, step_simulation


class _NewtonJointStateEffortTestBase(omni.kit.test.AsyncTestCase):
    """Shared scene and Newton configuration handling for joint state effort tests.

    Subclasses choose the Newton ``link_incoming_joint_force`` solver output through ``joint_force_output`` (``True``
    computes it from the first step, ``False`` leaves it to the sensor's first query) and which Newton solver simulates
    the scene through ``newton_solver``. Tests skip on other physics engines because that output exists only on Newton.
    """

    joint_force_output: bool = True
    newton_solver: str = "mujoco"

    async def setUp(self) -> None:
        """Select the solver output, then cache the asset root and timeline."""
        self._timeline = omni.timeline.get_timeline_interface()
        self.joint_state_sensor = None
        self._configure_newton = None
        self._saved_newton_config = None

        if SimulationManager.get_active_physics_engine() != "newton":
            self.skipTest("The joint force solver output is a Newton backend option")

        # Imported here because the Newton extension is only loaded in the Newton test configuration.
        from isaacsim.physics.newton import NewtonConfig, configure_newton, get_newton_config

        self._configure_newton = configure_newton
        self._saved_newton_config = copy.deepcopy(get_newton_config()) or NewtonConfig()
        config = copy.deepcopy(self._saved_newton_config)
        config.solver_outputs.link_incoming_joint_force = self.joint_force_output
        configure_newton(config)

        self._assets_root_path = await get_assets_root_path_async()
        if self._assets_root_path is None:
            carb.log_error("Could not find Isaac Sim assets folder")

    async def tearDown(self) -> None:
        """Stop playback, release the sensor, and restore the previous Newton configuration."""
        if self._timeline.is_playing():
            self._timeline.stop()
        SimulationManager.invalidate_physics()
        if self.joint_state_sensor is not None:
            self.joint_state_sensor._stage_open_callback_fn()
            self.joint_state_sensor = None
        await omni.kit.app.get_app().next_update_async()
        while omni.usd.get_context().get_stage_loading_status()[2] > 0:
            await asyncio.sleep(1.0)
        await omni.kit.app.get_app().next_update_async()
        if self._configure_newton is not None and self._saved_newton_config is not None:
            self._configure_newton(self._saved_newton_config)

    async def create_simple_articulation(self, physics_rate: Any = 60) -> None:
        """Open the simple articulation asset and orient its revolute joint about Y.

        Args:
            physics_rate: Physics simulation rate in Hz.
        """
        await stage_utils.open_stage_async(
            self._assets_root_path + "/Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd"
        )
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()
        stage_utils.set_stage_units(meters_per_unit=1.0)
        setup_test_simulation(self, solver=self.newton_solver, dt=1.0 / physics_rate)

        prim = prim_utils.get_prim_at_path("/Articulation/Arm/RevoluteJoint")
        self.assertTrue(prim.IsValid())
        UsdPhysics.RevoluteJoint(prim).CreateAxisAttr("Y")

        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()

    async def play(self) -> None:
        """Start playback and, when the solver output is left to the first query, take that first reading.

        Newton enables the joint force output on the first query, and that query reads zero efforts. The sensor makes
        its first query on its first reading, so later readings report the solver's values.
        """
        self._timeline.play()
        if not self.joint_force_output:
            await omni.kit.app.get_app().next_update_async()
            self.joint_state_sensor.get_sensor_reading()


class TestJointStateSensorNewtonEfforts(_NewtonJointStateEffortTestBase):
    """Joint state sensor efforts with the Newton joint force solver output enabled."""

    joint_force_output = True

    async def test_efforts_are_nonzero_and_match_tensor_api(self) -> None:
        """Gravity loads the arm joint, so the sensor must report the same non-zero projected force as the tensor API."""
        await self.create_simple_articulation()

        self.joint_state_sensor = JointStateSensor("/Articulation")
        await self.play()
        await step_simulation(0.5)

        reading = self.joint_state_sensor.get_sensor_reading()
        self.assertTrue(reading.is_valid, "Expected valid reading after play")
        efforts = np.asarray(reading.efforts, dtype=np.float32)
        self.assertEqual(len(efforts), len(reading.dof_names))
        self.assertTrue(np.isfinite(efforts).all(), "Efforts must be finite")
        self.assertGreater(float(np.abs(efforts).max()), 1e-3, "Expected non-zero effort under gravity load")

        expected = Articulation("/Articulation").get_dof_projected_joint_forces().numpy()[0]
        np.testing.assert_allclose(efforts, expected, rtol=1e-3, atol=1e-2)

    async def test_efforts_follow_added_load(self) -> None:
        """Raising the arm mass by 2 kg changes the reported joint effort by about ``m * g * r`` = 9.8 N*m.

        Newton builds its model when playback starts, so the mass is changed while stopped and the simulation is
        replayed. Loading the arm through its mass keeps the check independent of contact behavior.
        """
        if self.newton_solver == "xpbd":
            self.skipTest(
                "XPBD joint forces do not track static load: the held revolute joint reads 1-4 N*m against 19.6 N*m"
            )
        await self.create_simple_articulation()

        self.joint_state_sensor = JointStateSensor("/Articulation")
        await self.play()
        await step_simulation(1.5)
        reading1 = self.joint_state_sensor.get_sensor_reading()
        self.assertTrue(reading1.is_valid)
        efforts1 = np.asarray(reading1.efforts, dtype=np.float32).copy()
        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()

        RigidPrim("/Articulation/Arm", masses=[3.0])
        await self.play()
        await step_simulation(1.5)

        reading2 = self.joint_state_sensor.get_sensor_reading()
        self.assertTrue(reading2.is_valid)
        efforts2 = np.asarray(reading2.efforts, dtype=np.float32)
        self.assertGreater(
            float(np.abs(efforts2 - efforts1).max()),
            5.0,
            f"Expected the added arm mass to change the joint effort: {efforts1} -> {efforts2}",
        )


class TestJointStateSensorNewtonEffortsXpbd(TestJointStateSensorNewtonEfforts):
    """Joint state sensor efforts with the joint force solver output enabled on the XPBD solver."""

    newton_solver = "xpbd"


class TestJointStateSensorNewtonEffortsKamino(TestJointStateSensorNewtonEfforts):
    """Joint state sensor efforts with the joint force solver output enabled on the Kamino solver."""

    newton_solver = "kamino"


class TestJointStateSensorNewtonEffortsDefault(TestJointStateSensorNewtonEfforts):
    """Joint state sensor efforts with the joint force solver output left at its default.

    The sensor's first reading enables the output and reports zero efforts; later readings report the solver's values
    without any Newton setting.
    """

    joint_force_output = False


class TestJointStateSensorNewtonEffortsDefaultXpbd(TestJointStateSensorNewtonEffortsDefault):
    """Joint state sensor efforts with the joint force solver output left at its default on the XPBD solver."""

    newton_solver = "xpbd"


class TestJointStateSensorNewtonEffortsDefaultKamino(TestJointStateSensorNewtonEffortsDefault):
    """Joint state sensor efforts with the joint force solver output left at its default on the Kamino solver."""

    newton_solver = "kamino"
