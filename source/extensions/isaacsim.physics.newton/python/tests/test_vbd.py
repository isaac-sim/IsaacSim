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

"""VBD USD configuration, stepping, contact reporting, and tensor integration."""

from __future__ import annotations

from copy import deepcopy
from unittest.mock import patch

import newton
import omni.kit.test
import omni.physics.tensors as tensors
import omni.usd
from isaacsim.core.simulation_manager import NewtonVbdScene, SimulationManager
from isaacsim.physics.newton import (
    NewtonConfig,
    NewtonStage,
    VBDSolverConfig,
    acquire_stage,
    configure_newton,
    get_newton_config,
    switch_newton_solver,
)
from pxr import Gf, UsdGeom, UsdPhysics


class TestVBD(omni.kit.test.AsyncTestCase):
    """Exercise the shipped Newton backend with small, locally authored USD scenes."""

    async def setUp(self) -> None:
        """Create a z-up stage and retain the caller's runtime configuration."""
        self.saved_config = deepcopy(get_newton_config())
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        self.scene = NewtonVbdScene("/World/PhysicsScene")
        self.scene.set_gravity((0, 0, -9.81))

    async def tearDown(self) -> None:
        """Release tensor bindings and restore configuration."""
        tensors.reset()
        acquire_stage().init()
        if self.saved_config is not None:
            configure_newton(self.saved_config)
        await omni.usd.get_context().close_stage_async()

    def _add_cube(self, height: float) -> None:
        """Add a freely moving cube with a defined mass and inertia.

        Args:
            height: Initial cube-center height in meters.
        """
        cube = UsdGeom.Cube.Define(self.stage, "/World/Cube")
        cube.GetSizeAttr().Set(0.2)
        cube.AddTranslateOp().Set(Gf.Vec3d(0, 0, height))
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)

    def _initialize(self, device: str = "cpu", substeps: int = 1, graph: bool = False) -> NewtonStage:
        """Initialize the active Newton backend without starting the app loop.

        Args:
            device: Warp device on which to construct the model.
            substeps: Number of solver substeps per physics step.
            graph: Whether to capture CUDA graphs for physics stepping.

        Returns:
            Initialized Newton stage for the selected test configuration.
        """
        configure_newton(NewtonConfig(solver_cfg=VBDSolverConfig(), num_substeps=substeps, use_cuda_graph=graph))
        stage = acquire_stage()
        stage.initialize_newton(device)
        self.assertTrue(stage.initialized)
        self.assertIsInstance(stage.solver, newton.solvers.SolverVBD)
        return stage

    async def test_vbd_scene_settings_and_solver_switching(self) -> None:
        """Import authored solver settings and reconcile conflicting scene APIs."""
        self._add_cube(2.0)
        self.scene.set_rigid_joint_linear_damping(2.0)
        stage = self._initialize()
        self.assertAlmostEqual(stage.solver.rigid_joint_linear_kd, 2.0)
        self.assertIsInstance(SimulationManager.get_physics_scene_object(self.scene.prim), NewtonVbdScene)
        solvers = {
            ("xpbd", "NewtonXpbdSceneAPI"),
            ("mujoco", "MjcSceneAPI"),
            ("vbd", "NewtonVbdSceneAPI"),
            ("kamino", "NewtonKaminoSceneAPI"),
        }
        for solver, _ in solvers:
            self.assertTrue(switch_newton_solver(solver, self.scene.prim))
            for solver_to_check, schema in solvers:
                if solver == solver_to_check:
                    self.assertTrue(self.scene.prim.HasAPI(schema))
                else:
                    self.assertFalse(self.scene.prim.HasAPI(schema))
        # The requested API can already be present alongside a conflicting API/token.
        self.assertTrue(switch_newton_solver("vbd", self.scene.prim))
        self.assertEqual(self.scene.prim.GetAttribute("newton:solver").Get(), "vbd")

    async def test_vbd_freefall_substeps_and_graph_replay(self) -> None:
        """Preserve tensor buffer pointers and physical elapsed time for odd/even substeps."""
        self._add_cube(20.0)
        dt = 1.0 / 60.0
        for device in ("cpu", "cuda:0"):
            for substeps in (1, 2, 3):
                for graph in ((False, True) if device == "cuda:0" else (False,)):
                    with self.subTest(device=device, substeps=substeps, graph=graph):
                        stage = self._initialize(device, substeps, graph)
                        pointer = stage.state_0.body_q.ptr
                        with (
                            patch.object(
                                stage.solver_adapter.collision_pipeline,
                                "collide",
                                wraps=stage.solver_adapter.collision_pipeline.collide,
                            ) as collide,
                            patch.object(stage, "simulate", wraps=stage.simulate) as simulate,
                        ):
                            for _ in range(5):
                                stage.step_sim(dt)
                                self.assertEqual(stage.state_0.body_q.ptr, pointer)
                        # One external detection per Python frame; captured frames replay the same single pass.
                        self.assertEqual(collide.call_count, simulate.call_count)
                        self.assertGreater(collide.call_count, 0)
                        self.assertAlmostEqual(stage.state_0.body_qd.numpy()[0, 2], -9.81 * 5 * dt, places=2)
                        stage.solver.reset(stage.state_0)
                        self.assertAlmostEqual(stage.state_0.body_q.numpy()[0, 2], 20.0, places=2)
