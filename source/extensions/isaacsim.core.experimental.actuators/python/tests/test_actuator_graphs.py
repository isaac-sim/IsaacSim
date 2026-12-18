# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Compare actuator efforts with and without graph replay on CPU and CUDA."""

from __future__ import annotations

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.app
import omni.kit.test
import warp as wp
from isaacsim.core.experimental.actuators import ActuatorConfig, ArticulationActuators
from newton.actuators import ActuatorControlPD, ActuatorControlPID, CommandInterfaceDelay
from pxr import UsdGeom, UsdPhysics


class DriveNonGraphable(ActuatorControlPID):
    """Run the same PID computation without graph capture."""

    def is_graphable(self) -> bool:
        """Select direct execution for the reference actuator."""
        return False


class TestActuatorGraphs(omni.kit.test.AsyncTestCase):
    """Compare graph replay with direct execution on real articulations."""

    async def setUp(self) -> None:
        """Create two identical single-joint articulations without external assets."""
        await stage_utils.create_new_stage_async()
        stage = stage_utils.get_current_stage(backend="usd")
        UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").CreateGravityMagnitudeAttr(0.0)
        for path in ("/World/Graphed", "/World/Direct"):
            root = UsdGeom.Xform.Define(stage, path)
            UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
            for name in ("base", "link"):
                body = UsdGeom.Cube.Define(stage, f"{path}/{name}")
                UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
                UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(1.0)
            fixed = UsdPhysics.FixedJoint.Define(stage, f"{path}/fixed")
            fixed.CreateBody1Rel().SetTargets([f"{path}/base"])
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"{path}/joint")
            joint.CreateBody0Rel().SetTargets([f"{path}/base"])
            joint.CreateBody1Rel().SetTargets([f"{path}/link"])
            joint.CreateAxisAttr("Y")
            UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")

    async def tearDown(self) -> None:
        """Stop physics before the next test creates its stage."""
        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()

    async def test_cpu_graph_matches_direct(self) -> None:
        """Graph and direct execution match on CPU, including after reset."""
        await self._check_graph_matches_direct("cpu")

    async def test_cuda_graph_matches_direct(self) -> None:
        """Graph and direct execution match on CUDA, including after reset."""
        if not wp.is_cuda_available():
            self.skipTest("CUDA is unavailable")
        await self._check_graph_matches_direct("cuda:0")

    async def test_graphable_actuator_creates_graph(self) -> None:
        """A graphable PD actuator creates a graph on its first step and reuses it."""
        wrappers = []
        devices = ["cpu", "cuda:0"] if wp.is_cuda_available() else ["cpu"]
        for device, path in zip(devices, ("/World/Graphed", "/World/Direct")):
            with wp.ScopedDevice(device):
                config = ActuatorConfig(controller=ActuatorControlPD(kp=wp.full(1, 10.0), kd=wp.full(1, 2.0)))
                wrapper = ArticulationActuators.from_actuators(
                    path, [(config, "joint")], device=device, auto_step_pre_physics=False
                )
            self.addCleanup(wrapper.close)
            wrappers.append(wrapper)

        app_utils.play()
        await omni.kit.app.get_app().next_update_async()
        for device, wrapper in zip(devices, wrappers):
            with self.subTest(device=device):
                self.assertTrue(wrapper.actuators[0].is_graphable())
                self.assertFalse(wrapper._actuator_graphs)
                wrapper.articulation.set_dof_position_targets(0.2)
                wrapper.step_actuators(0.01)

                # Stateless PD needs one graph, which must persist across steps.
                self.assertEqual(len(wrapper._actuator_graphs), 1)
                graph = next(iter(wrapper._actuator_graphs.values()))
                self.assertIsInstance(graph, wp.Graph)
                wrapper.step_actuators(0.01)
                self.assertEqual(len(wrapper._actuator_graphs), 1)
                self.assertIs(next(iter(wrapper._actuator_graphs.values())), graph)

    async def _check_graph_matches_direct(self, device: str) -> None:
        """Give both articulations the same inputs and compare efforts at every step."""
        wrappers = []
        for path, drive_type in (("/World/Graphed", ActuatorControlPID), ("/World/Direct", DriveNonGraphable)):
            with wp.ScopedDevice(device):
                config = ActuatorConfig(
                    controller=drive_type(
                        kp=wp.full(1, 10.0),
                        ki=wp.full(1, 3.0),
                        kd=wp.full(1, 2.0),
                        integral_max=wp.full(1, 100.0),
                    ),
                    delay=CommandInterfaceDelay(wp.array([3], dtype=wp.int32), max_delay=3),
                )
                wrapper = ArticulationActuators.from_actuators(
                    path, [(config, "joint")], device=device, auto_step_pre_physics=False
                )
            self.addCleanup(wrapper.close)
            wrappers.append(wrapper)

        graphed, direct = wrappers
        app_utils.play()
        await omni.kit.app.get_app().next_update_async()

        fresh_efforts = []
        for after_reset in (False, True):
            if after_reset:
                for wrapper in wrappers:
                    wrapper.reset()
                self.assertFalse(graphed._actuator_graphs)
            # Repeat the same inputs after reset and compare with the original fresh-state results.
            # Eight steps exceed the 3-step delay and replay both state-buffer orientations.
            for step in range(8):
                for wrapper in wrappers:
                    articulation = wrapper.articulation
                    articulation.set_dof_positions(0.1 * step)
                    articulation.set_dof_velocities(0.03 * step)
                    articulation.set_dof_position_targets(0.2 * (step + 1))
                    articulation.set_dof_velocity_targets(-0.02 * step)
                    wrapper.set_dof_feedforward_effort_targets(0.4 * step)
                    wrapper.step_actuators(0.01)
                with self.subTest(after_reset=after_reset, step=step):
                    np.testing.assert_allclose(
                        graphed.articulation.get_dof_efforts().numpy(),
                        direct.articulation.get_dof_efforts().numpy(),
                        rtol=1e-6,
                        atol=1e-6,
                    )

                if after_reset:
                    np.testing.assert_allclose(
                        graphed.articulation.get_dof_efforts().numpy(), fresh_efforts[step], rtol=1e-6, atol=1e-6
                    )
                else:
                    fresh_efforts.append(direct.articulation.get_dof_efforts().numpy().copy())

            # Ensure the comparison used graph capture only on the graph-enabled actuator.
            self.assertTrue(graphed._actuator_graphs)
            self.assertFalse(direct._actuator_graphs)
