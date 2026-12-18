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

"""Real ANYmal policy relocation and learned-actuator lifecycle coverage."""

from __future__ import annotations

import tempfile
from dataclasses import replace
from pathlib import Path

import numpy as np
import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import omni.usd
from isaacsim.core.experimental.objects import GroundPlane
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.core.rendering_manager import RenderingManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.policy.examples import RobotPolicyRunner, create_policy_graph, get_anymal_spec
from isaacsim.robot.policy.examples.graph.authoring import resolve_artifact_path
from isaacsim.robot.policy.examples.graph.state import PolicyState
from isaacsim.robot.policy.examples.ogn.OgnRunRobotPolicyDatabase import OgnRunRobotPolicyDatabase
from isaacsim.robot.policy.examples.spec import read_artifact_bytes
from pxr import UsdGeom, UsdPhysics


class TestPolicyRelocation(omni.kit.test.AsyncTestCase):
    """Run shipped ANYmal policies after moving their graph and three core artifact files.

    The robot USD and learned actuator network retain their published URLs. This checks
    relocation of the policy graph inputs, not offline packaging of all asset dependencies.
    """

    async def setUp(self) -> None:
        """Create an isolated scene and retain the simulation settings."""
        self._directory = tempfile.TemporaryDirectory()
        self.directory = Path(self._directory.name)
        self._device = SimulationManager.get_physics_sim_device()
        self._dt = SimulationManager.get_physics_dt() if omni.usd.get_context().get_stage() is not None else None
        self._render_dt = RenderingManager.get_dt()
        app_utils.stop()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        self.stage.SetStartTimeCode(0)
        self.stage.SetEndTimeCode(1000000)
        UsdPhysics.Scene.Define(self.stage, "/World/PhysicsScene")
        GroundPlane("/World/Ground")
        SimulationManager.set_physics_sim_device("cuda")

    async def tearDown(self) -> None:
        """Close the saved scene and restore simulation settings."""
        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()
        await omni.usd.get_context().new_stage_async()
        SimulationManager.set_physics_sim_device(self._device)
        if self._dt is not None:
            SimulationManager.set_physics_dt(self._dt)
        RenderingManager.set_dt(self._render_dt)
        self._directory.cleanup()

    async def test_anymal_saved_policy_relocation_and_reopen(self) -> None:
        """Relocated files drive ANYmal through its learned actuator on both configured engines."""
        engine = SimulationManager.get_active_physics_engine()
        spec = get_anymal_spec()
        artifact = spec.engines[engine]
        original = self.directory / "original"
        original.mkdir()
        filenames = {
            "model_path": "policy.pt",
            "env_config_path": "env.yaml",
            "descriptor_path": "IO_descriptors.yaml",
        }
        for field, filename in filenames.items():
            (original / filename).write_bytes(read_artifact_bytes(getattr(artifact, field)))
        local_artifact = replace(artifact, **{field: str(original / name) for field, name in filenames.items()})
        spawner = RobotPolicyRunner(replace(spec, engines={engine: local_artifact}), prim_path="/World/Robot")
        try:
            spawner.spawn()
            timing = spawner.env_config.timing
            SimulationManager.set_physics_dt(timing.physics_dt)
            RenderingManager.set_dt(timing.physics_dt * timing.render_interval)
            create_policy_graph("/World/Robot", local_artifact, command=(0.5, 0.0, 0.0))
        finally:
            spawner.close()
        node = self.stage.GetPrimAtPath("/World/Robot/ControllerGraph/Policy")
        inputs = {"modelPath": "policy.pt", "envConfigPath": "env.yaml", "descriptorPath": "IO_descriptors.yaml"}
        for name, filename in inputs.items():
            node.GetAttribute(f"inputs:{name}").Set(filename)
        saved = original / "scene.usda"
        self.assertTrue(self.stage.GetRootLayer().Export(str(saved)))
        await omni.usd.get_context().new_stage_async()
        relocated = self.directory / "relocated"
        original.rename(relocated)
        self.assertFalse(original.exists())

        for episode in range(2):
            with self.subTest(engine=engine, episode=episode):
                opened, error = await omni.usd.get_context().open_stage_async(str(relocated / "scene.usda"))
                self.assertTrue(opened, error)
                self.stage = omni.usd.get_context().get_stage()
                SimulationManager.set_physics_dt(timing.physics_dt)
                RenderingManager.set_dt(timing.physics_dt * timing.render_interval)
                node = self.stage.GetPrimAtPath("/World/Robot/ControllerGraph/Policy")
                for name, filename in inputs.items():
                    self.assertEqual(Path(resolve_artifact_path(node, name, filename)), relocated / filename)
                state = await self._run_forward()
                runner = state.runner
                self.assertIsNotNone(runner._actuators)
                models = runner.env_config.actuator_model_specs(runner.articulation.dof_names)
                self.assertTrue(any(model.class_name == "ActuatorNetLSTM" for model in models))
                self.assertEqual(Path(runner._artifact.model_path), relocated / "policy.pt")
                self.assertGreater(runner._tick, 100)
                print(f"ANYmal relocation passed: engine={engine}, reopen={episode}, ticks={runner._tick}")
                app_utils.stop()
                await omni.kit.app.get_app().next_update_async()
                self.assertIsNone(state.runner)
                self.assertIsNone(runner._actuators)
                if episode == 0:
                    # Exercise a new controller and actuator after Stop/Play on the same graph.
                    app_utils.play()
                    for _ in range(10):
                        await omni.kit.app.get_app().next_update_async()
                    self.assertFalse(state.failed)
                    self.assertIsNotNone(state.runner)
                    self.assertIsNot(state.runner, runner)
                    self.assertIsNotNone(state.runner._actuators)
                    app_utils.stop()
                    await omni.kit.app.get_app().next_update_async()
                await omni.usd.get_context().new_stage_async()

    async def _run_forward(self) -> PolicyState:
        """Require finite joint effort, forward motion, and an upright robot during inference.

        Returns:
            The policy state after two seconds of commanded locomotion.
        """
        node = og.Controller.node("/World/Robot/ControllerGraph/Policy")
        state = OgnRunRobotPolicyDatabase.get_internal_state(node, node.get_graph_instance_id())
        app_utils.play()
        peak_effort = 0.0
        for _ in range(100):
            await omni.kit.app.get_app().next_update_async()
            self.assertFalse(state.failed)
            if state.runner is not None:
                robot = state.runner.articulation
                positions = robot.get_world_poses()[0].numpy()
                efforts = robot.get_dof_efforts().numpy()
                self.assertTrue(np.isfinite(positions).all())
                self.assertTrue(np.isfinite(efforts).all())
                self.assertGreater(float(positions[0, 2]), 0.35)
                peak_effort = max(peak_effort, float(np.abs(efforts).max()))
        self.assertIsNotNone(state.runner)
        self.assertGreater(float(positions[0, 0]), 0.2)
        self.assertGreater(peak_effort, 0.1)
        print(f"ANYmal motion: x={positions[0, 0]:.3f}, z={positions[0, 2]:.3f}, peak_effort={peak_effort:.3f}")
        return state
