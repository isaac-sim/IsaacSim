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

"""MPM authoring, scene import, state lifecycle and Fabric integration tests."""

from __future__ import annotations

import copy
import unittest
from types import SimpleNamespace

import isaacsim.core.experimental.utils
import newton
import numpy as np
import omni.kit.app
import omni.kit.test
import omni.timeline
import omni.usd
import warp as wp
from isaacsim.physics.newton import (
    MPMSolverConfig,
    NewtonConfig,
    NewtonStage,
    acquire_stage,
    configure_newton,
    create_mpm_domain,
    get_newton_config,
    get_newton_solver,
    switch_newton_solver,
)
from isaacsim.physics.newton.impl.utils import create_solver_adapter
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


class TestMPM(omni.kit.test.AsyncTestCase):
    """Exercise authored data through the real Newton importer and GPU solver."""

    async def setUp(self) -> None:
        """Create an independent stage and retain the caller's simulation configuration."""
        super().setUp()
        isaacsim.core.experimental.utils.app.stop()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        self.saved_cfg = copy.deepcopy(get_newton_config())
        self.sim = None

    async def tearDown(self) -> None:
        """Release simulation state and close the test stage."""
        isaacsim.core.experimental.utils.app.stop()
        if self.sim is not None:
            self.sim.init()
            self.sim.timeline_event_sub = None
        await omni.kit.app.get_app().next_update_async()
        configure_newton(self.saved_cfg)
        await omni.usd.get_context().close_stage_async()
        super().tearDown()

    def _domain(self, path: str = "/MPM", **kwargs: object) -> Usd.Prim:
        return create_mpm_domain(path, size=(0.15, 0.15, 0.15), spacing=0.05, **kwargs)

    def _import(self) -> tuple[newton.ModelBuilder, dict]:
        adapter = create_solver_adapter(NewtonConfig(solver_cfg=MPMSolverConfig()))
        scene = self.stage.GetPrimAtPath("/MPM/PhysicsScene")
        imported = adapter.prepare_stage(self.stage, scene)
        builder = newton.ModelBuilder()
        adapter.register_custom_attributes(builder)
        result = builder.add_usd(imported, schema_resolvers=adapter.schema_resolvers())
        adapter.prepare_builder(builder)
        return builder, result

    def _initialize(self, substeps: int = 1) -> NewtonStage:
        if not wp.is_cuda_available():
            self.skipTest("MPM integration requires CUDA")
        self.sim = NewtonStage(
            NewtonConfig(solver_cfg=MPMSolverConfig(), num_substeps=substeps, use_cuda_graph=True, time_step_app=False),
            device="cuda:0",
        )
        self.sim._initialize_newton_impl()
        self.assertTrue(self.sim.initialized)
        self.sim.playing = True
        return self.sim

    async def test_authoring_import_and_roundtrip(self) -> None:
        """Verify authoring import and roundtrip."""
        self._domain(ground=False)
        self._domain("/Sphere", shape="sphere", material="jelly", ground=False)
        before = self.stage.GetRootLayer().ExportToString()
        builder, result = self._import()
        self.assertEqual(before, self.stage.GetRootLayer().ExportToString())
        self.assertEqual(result["particle_scene_path"], "/MPM/PhysicsScene")
        ranges = result["path_particle_map"]
        self.assertEqual(ranges["/MPM/Particles"][1] - ranges["/MPM/Particles"][0], 27)
        self.assertEqual(set(ranges), {"/MPM/Particles", "/Sphere/Particles"})
        self.assertEqual(sum(end - start for start, end in ranges.values()), builder.particle_count)
        np.testing.assert_allclose(builder.particle_mass, 1000.0 * 0.05**3, rtol=1e-5)
        self.assertTrue(self.stage.GetPrimAtPath("/MPM/Particles").HasAPI("OmniPhysicsDeformableBodyAPI"))
        self.assertNotIn("PhysicsDeformableBodyAPI", self.stage.GetPrimAtPath("/MPM/Particles").GetAppliedSchemas())
        restored = Usd.Stage.CreateInMemory()
        restored.GetRootLayer().ImportFromString(before)
        scene = restored.GetPrimAtPath("/MPM/PhysicsScene")
        scene.RemoveProperty("newton:solver")
        self.assertEqual(get_newton_solver(scene), "mpm")
        adapter = create_solver_adapter(NewtonConfig(solver_cfg=MPMSolverConfig()))
        imported = adapter.prepare_stage(restored, scene)
        second = newton.ModelBuilder()
        adapter.register_custom_attributes(second)
        second.add_usd(imported, schema_resolvers=adapter.schema_resolvers())
        np.testing.assert_allclose(second.particle_q, builder.particle_q)

    async def test_solver_switch_and_scene_wrapper(self) -> None:
        """Verify solver switch and scene wrapper."""
        from isaacsim.core.simulation_manager import NewtonMPMScene, SimulationManager

        scene = UsdPhysics.Scene.Define(self.stage, "/Scene").GetPrim()
        switch_newton_solver("mujoco", scene)
        wrapper = NewtonMPMScene(scene)
        wrapper.set_voxel_size(0.15)
        self.assertAlmostEqual(wrapper.get_voxel_size(), 0.15)
        self.assertFalse(scene.HasAPI("MjcSceneAPI"))
        scene.GetAttribute("newton:solver").Set("mujoco")
        self.assertEqual(get_newton_solver(scene), "mpm")
        switch_newton_solver("mpm", scene)
        self.assertEqual(scene.GetAttribute("newton:solver").Get(), "mpm")
        self.assertEqual(SimulationManager._ensure_physics_scene_prim("/Scene"), scene)
        self.assertFalse(scene.HasAPI("MjcSceneAPI"))
        with self.assertRaises(ValueError):
            wrapper.set_voxel_size(float("nan"))

    async def test_authoring_rejects_invalid_parameters_without_edits(self) -> None:
        """Verify authoring rejects invalid parameters without edits."""
        before = self.stage.GetRootLayer().ExportToString()
        for options in ({"spacing": 0.0}, {"spacing": 1e-9}, {"size": (1, -1, 1)}, {"material": "unknown"}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                create_mpm_domain("/Invalid", **options)
            self.assertEqual(before, self.stage.GetRootLayer().ExportToString())

    async def test_authoring_allows_an_undefined_placeholder_path(self) -> None:
        """Create over a path that only holds an undefined spec, as left behind by an undo."""
        UsdGeom.Xform.Define(self.stage, "/World")
        self.stage.SetDefaultPrim(self.stage.GetPrimAtPath("/World"))
        # Undoing a domain creation, or a `VariantSwitcher` resync, can leave an empty spec at
        # the domain path. Nothing is defined or authored there, so creation is safe.
        Sdf.CreatePrimInLayer(self.stage.GetSessionLayer(), Sdf.Path("/World/MPM"))
        placeholder = self.stage.GetPrimAtPath("/World/MPM")
        self.assertTrue(placeholder.IsValid())
        self.assertFalse(placeholder.IsDefined())

        self._domain("/World/MPM", ground=False)
        particles = self.stage.GetPrimAtPath("/World/MPM/Particles")
        self.assertTrue(particles.IsDefined())
        self.assertTrue(particles.HasAPI("OmniPhysicsDeformableBodyAPI"))
        self.assertEqual(
            particles.GetRelationship("omniphysics:simulationOwner").GetTargets(),
            [Sdf.Path("/World/MPM/PhysicsScene")],
        )

    async def test_authoring_rejects_defined_path(self) -> None:
        """Still reject a path where a defined prim already lives."""
        UsdGeom.Xform.Define(self.stage, "/World")
        existing = UsdGeom.Cube.Define(self.stage, "/World/Taken").GetPrim()

        with self.assertRaisesRegex(ValueError, "unused"):
            self._domain("/World/Taken", ground=False)
        self.assertTrue(existing.IsDefined())
        self.assertEqual(existing.GetChildren(), [])

    async def test_scene_settings_and_material_density(self) -> None:
        """Verify scene settings and material density."""
        self._domain(ground=False, material="snow")
        scene = self.stage.GetPrimAtPath("/MPM/PhysicsScene")
        scene.GetAttribute("newton:mpm:voxelSize").Set(0.075)
        scene.GetAttribute("newton:maxSolverIterations").Set(42)
        self.stage.GetPrimAtPath("/MPM/Material").GetAttribute("physics:density").Set(2000.0)
        adapter = create_solver_adapter(NewtonConfig(solver_cfg=MPMSolverConfig()))
        adapter.prepare_stage(self.stage, scene)
        self.assertAlmostEqual(adapter._mpm_config.voxel_size, 0.075)
        self.assertEqual(adapter._mpm_config.max_iterations, 42)
        builder, _ = self._import()
        np.testing.assert_allclose(builder.particle_mass, 2000 * 0.05**3, rtol=1e-5)
        scene.GetAttribute("newton:mpm:voxelSize").Set(-1.0)
        with self.assertRaises(ValueError):
            adapter.prepare_stage(self.stage, scene)

    async def test_rejects_multiple_scenes_and_rigid_bodies(self) -> None:
        """Verify rejects multiple scenes and rigid bodies."""
        self._domain(ground=False)
        UsdPhysics.Scene.Define(self.stage, "/OtherScene")
        with self.assertRaisesRegex(ValueError, "exactly one"):
            self._import()
        self.stage.RemovePrim("/OtherScene")
        cube = UsdGeom.Cube.Define(self.stage, "/Rigid")
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)
        with self.assertRaisesRegex(ValueError, "static colliders"):
            self._import()

    async def test_kit_mass_owner_and_disabled_body(self) -> None:
        """Verify kit mass owner and disabled body."""
        self._domain(ground=False)
        points = self.stage.GetPrimAtPath("/MPM/Particles")
        points.GetAttribute("omniphysics:mass").Set(2.0)
        builder, _ = self._import()
        self.assertAlmostEqual(sum(builder.particle_mass), 2.0, places=5)
        points.GetRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path("/MissingScene")])
        with self.assertRaises((ValueError, RuntimeError)):
            self._import()
        points.GetRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path("/MPM/PhysicsScene")])
        points.GetAttribute("omniphysics:deformableBodyEnabled").Set(False)
        with self.assertRaisesRegex(ValueError, "no enabled Points"):
            self._import()

    @unittest.skip("Newton does not officially support stage unit that is not meters")
    async def test_centimeter_stage(self) -> None:
        """Verify centimeter stage."""
        UsdGeom.SetStageMetersPerUnit(self.stage, 0.01)
        create_mpm_domain("/MPM", size=(15, 15, 15), spacing=5, center=(0, 0, 100), ground=False)
        builder, _ = self._import()
        np.testing.assert_allclose(builder.particle_mass, 1000 * 0.05**3, rtol=1e-5)
        self.assertAlmostEqual(float(np.asarray(builder.particle_q)[:, 2].mean()), 1.0, places=5)
        sim = self._initialize()
        sim.step_sim(1.0 / 120)
        sim.update_fabric_attrs()
        fabric = np.asarray(sim.stage.GetPrimAtPath("/MPM/Particles").GetAttribute("points").Get())
        np.testing.assert_allclose(fabric * 0.01, sim.state_0.particle_q.numpy(), atol=2e-6)

    async def test_cpu_device_rejected(self) -> None:
        """Verify cpu device rejected."""
        self._domain(ground=False)
        self.sim = NewtonStage(NewtonConfig(solver_cfg=MPMSolverConfig()), device="cpu")
        with self.assertRaisesRegex(ValueError, "requires a CUDA"):
            self.sim._initialize_newton_impl()

    async def test_gpu_motion_fabric_and_repeatable_reset(self) -> None:
        """Verify gpu motion fabric and repeatable reset."""
        self._domain(ground=False)
        other = self._domain("/Other", shape="sphere", material="jelly", ground=False)
        xform = UsdGeom.Xformable(other)
        xform.AddTranslateOp().Set(Gf.Vec3d(1, 0, 0))
        xform.AddRotateZOp().Set(30)
        xform.AddScaleOp().Set(Gf.Vec3f(2))
        before = self.stage.GetRootLayer().ExportToString()
        sim = self._initialize(substeps=3)
        initial = sim.state_0.particle_q.numpy().copy()
        for _ in range(4):
            sim.step_sim(1.0 / 120)
        final = sim.state_0.particle_q.numpy().copy()
        self.assertIsNone(sim.graph)
        self.assertTrue(np.isfinite(final).all())
        self.assertTrue(np.all(final[:, 2] < initial[:, 2]))
        sim.update_fabric_attrs()
        cache = UsdGeom.XformCache()
        for path, (start, end) in sim.parsing_results["path_particle_map"].items():
            fabric = np.asarray(sim.stage.GetPrimAtPath(path).GetAttribute("points").Get())
            matrix = np.asarray(cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(path)))
            world = fabric @ matrix[:3, :3] + matrix[3, :3]
            np.testing.assert_allclose(world, final[start:end], atol=2e-6)
            bounds = sim.stage.GetPrimAtPath(path).GetAttribute("extent").Get()
            extent = np.array([bounds.GetMin(), bounds.GetMax()])
            self.assertTrue(np.all(fabric.min(axis=0) >= extent[0]))
            self.assertTrue(np.all(fabric.max(axis=0) <= extent[1]))
        self.assertEqual(before, self.stage.GetRootLayer().ExportToString())
        fabric_stage = sim.stage
        sim.on_timeline_event(SimpleNamespace(type=int(omni.timeline.TimelineEventType.STOP)))
        for path in ("/MPM/Particles", "/Other/Particles"):
            np.testing.assert_array_equal(
                np.asarray(fabric_stage.GetPrimAtPath(path).GetAttribute("points").Get()),
                np.asarray(self.stage.GetPrimAtPath(path).GetAttribute("points").Get()),
            )
        sim._initialize_newton_impl()
        np.testing.assert_array_equal(initial, sim.state_0.particle_q.numpy())
        for _ in range(4):
            sim.step_sim(1.0 / 120)
        np.testing.assert_allclose(final, sim.state_0.particle_q.numpy(), atol=5e-6)

    async def test_gpu_static_collider(self) -> None:
        """Verify gpu static collider."""
        self._domain(center=(0, 0, 0.15))
        sim = self._initialize(substeps=2)
        for _ in range(60):
            sim.step_sim(1.0 / 120)
        positions = sim.state_0.particle_q.numpy()
        self.assertTrue(np.isfinite(positions).all())
        self.assertGreater(float(positions[:, 2].min()), -0.03)
        self.assertLess(float(positions[:, 2].mean()), 0.15)

    async def test_timeline_play_pause_stop(self) -> None:
        """Verify timeline play pause stop."""
        from isaacsim.core.simulation_manager import SimulationManager

        if not wp.is_cuda_available():
            self.skipTest("MPM integration requires CUDA")
        self._domain(ground=False)
        configure_newton(NewtonConfig(solver_cfg=MPMSolverConfig(), use_cuda_graph=True))
        isaacsim.core.experimental.utils.app.play()
        sim = acquire_stage()
        for _ in range(20):
            await omni.kit.app.get_app().next_update_async()
            if sim.initialized and sim.simulation_step_count > 2:
                break
        self.assertTrue(sim.initialized)
        self.assertEqual(sim.cfg.solver_cfg.solver_type, "mpm")
        self.assertIsNone(SimulationManager.get_physics_simulation_view())
        isaacsim.core.experimental.utils.app.pause()
        await omni.kit.app.get_app().next_update_async()
        paused = sim.state_0.particle_q.numpy().copy()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        np.testing.assert_array_equal(paused, sim.state_0.particle_q.numpy())
        isaacsim.core.experimental.utils.app.play()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertLess(float(sim.state_0.particle_q.numpy()[:, 2].mean()), float(paused[:, 2].mean()))
        isaacsim.core.experimental.utils.app.stop()
        await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(sim.model)
