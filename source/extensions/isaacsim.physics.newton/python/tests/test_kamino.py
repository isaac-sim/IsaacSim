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

"""Kamino USD configuration, stepping, contact reporting, and tensor integration."""

from __future__ import annotations

from copy import deepcopy
from unittest.mock import patch

import newton
import numpy as np
import omni.kit.test
import omni.physics.tensors as tensors
import omni.usd
import warp as wp
from isaacsim.core.simulation_manager import NewtonKaminoScene, SimulationManager
from isaacsim.physics.newton import (
    KaminoSolverConfig,
    NewtonConfig,
    NewtonSolverOutputConfig,
    NewtonStage,
    acquire_stage,
    configure_newton,
    get_newton_config,
    switch_newton_solver,
)
from pxr import Gf, UsdGeom, UsdPhysics

from .common import add_four_bar


class TestKamino(omni.kit.test.AsyncTestCase):
    """Exercise the shipped Newton backend with small, locally authored USD scenes."""

    async def setUp(self) -> None:
        """Create a z-up stage and retain the caller's runtime configuration."""
        self.saved_config = deepcopy(get_newton_config())
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        self.scene = NewtonKaminoScene("/World/PhysicsScene")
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

    def _initialize(
        self,
        device: str = "cpu",
        substeps: int = 1,
        graph: bool = False,
        config: newton.solvers.SolverKamino.Config | None = None,
    ) -> NewtonStage:
        """Initialize the active Newton backend without starting the app loop.

        Args:
            device: Warp device on which to construct the model.
            substeps: Number of solver substeps per physics step.
            graph: Whether to capture CUDA graphs for physics stepping.
            config: Explicit Kamino configuration, or None to import the USD solver settings.

        Returns:
            Initialized Newton stage with a Kamino solver.
        """
        solver_cfg = KaminoSolverConfig(config=config)
        configure_newton(NewtonConfig(solver_cfg=solver_cfg, num_substeps=substeps, use_cuda_graph=graph))
        stage = acquire_stage()
        stage.initialize_newton(device)
        self.assertTrue(stage.initialized)
        self.assertIsInstance(stage.solver, newton.solvers.SolverKamino)
        return stage

    async def test_scc_selection_and_solver_switching(self) -> None:
        """Select SCC explicitly regardless of schema ordering and remove derived APIs on switch."""
        self.scene.set_dynamics_solver("scc")
        self.assertEqual(self.scene.get_dynamics_solver(), "scc")
        self.assertTrue(self.scene.prim.HasAPI("NewtonKaminoSccSceneAPI"))
        self.assertEqual(NewtonKaminoScene(self.scene.prim).get_dynamics_solver(), "scc")
        for invalid in ("invalid", None):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.scene.set_dynamics_solver(invalid)
        self.assertEqual(self.scene.get_dynamics_solver(), "scc")
        for solver in ("xpbd", "mujoco", "vbd", "mpm"):
            self.scene.set_dynamics_solver("scc")
            self.assertTrue(switch_newton_solver(solver, self.scene.prim))
            self.assertFalse(self.scene.prim.HasAPI("NewtonKaminoSccSceneAPI"))
            self.assertFalse(self.scene.prim.HasAPI("NewtonKaminoSceneAPI"))
        self.scene = NewtonKaminoScene(self.scene.prim)
        self.scene.set_dynamics_solver("padmm")
        self.assertFalse(self.scene.prim.HasAPI("NewtonKaminoSccSceneAPI"))
        self.assertEqual(self.scene.get_dynamics_solver(), "padmm")

    async def test_scc_schema_settings_import(self) -> None:
        """Import every SCC schema setting, including nested APGD options and the outer budget."""
        self._add_cube(2.0)
        self.scene.set_dynamics_solver("scc")
        settings = {
            "warmstarting": "internal",
            "bilateral:numericalSolver": "lltbrcm",
            "unilateral:numericalSolver": "apgd",
            "unilateral:pgs:omega": 1.2,
            "unilateral:pgs:sweepsPerIteration": 3,
            "unilateral:apgd:maxIterations": 17,
            "unilateral:apgd:maxNonlinearCorrections": 2,
            "unilateral:apgd:tolerance": 2e-5,
            "tolerance": 3e-5,
        }
        for suffix, value in settings.items():
            attr = self.scene.prim.GetAttribute(f"newton:kamino:scc:{suffix}")
            self.assertTrue(attr)
            self.assertTrue(attr.Set(value))
        self.scene.set_max_solver_iterations(7)
        stage = self._initialize()
        config = stage.solver._config
        self.assertEqual(config.dynamics_solver, "scc")
        self.assertEqual(config.scc.max_alternating_iterations, 7)
        self.assertEqual(config.scc.warmstart_mode, "internal")
        self.assertEqual(config.scc.bilateral_solver_type, "LLTBRCM")
        self.assertEqual(config.scc.unilateral_solver, "apgd")
        self.assertEqual(config.scc.apgd.max_iterations, 17)
        self.assertEqual(config.scc.apgd.max_nonlinear_corrections, 2)
        self.assertAlmostEqual(config.scc.apgd.tolerance, 2e-5)
        self.assertAlmostEqual(config.scc.tolerance, 3e-5)

    async def test_scc_pgs_settings_import(self) -> None:
        """Read PGS options only when PGS is selected, leaving inactive APGD options at defaults."""
        self._add_cube(2.0)
        self.scene.set_dynamics_solver("scc")
        for suffix, value in {
            "unilateral:numericalSolver": "pgs",
            "unilateral:pgs:omega": 1.2,
            "unilateral:pgs:sweepsPerIteration": 3,
            "unilateral:apgd:maxIterations": 17,
        }.items():
            self.scene.prim.GetAttribute(f"newton:kamino:scc:{suffix}").Set(value)
        stage = self._initialize()
        self.assertAlmostEqual(stage.solver._config.scc.omega, 1.2)
        self.assertEqual(stage.solver._config.scc.inequality_sweeps_per_iteration, 3)
        self.assertEqual(stage.solver._config.scc.apgd.max_iterations, 64)

    async def test_scc_schema_default_selects_scc(self) -> None:
        """Honor SCC's derived-schema default without an authored dynamics token."""
        self._add_cube(2.0)
        self.scene.prim.RemoveAPI("NewtonKaminoSceneAPI")
        self.scene.prim.ApplyAPI("NewtonKaminoSccSceneAPI")
        self.assertFalse(self.scene.prim.GetAttribute("newton:kamino:dynamicsSolver").HasAuthoredValueOpinion())
        stage = self._initialize()
        self.assertEqual(stage.solver._config.dynamics_solver, "scc")
        self.assertEqual(stage.solver._config.scc.bilateral_solver_type, "LLTB")

    async def test_scc_derived_only_scene_switches_to_padmm(self) -> None:
        """Retain Kamino and its base when an SCC-only authored scene switches to PADMM."""
        self.scene.prim.RemoveAPI("NewtonKaminoSceneAPI")
        self.scene.prim.RemoveAPI("NewtonSceneAPI")
        self.scene.prim.ApplyAPI("NewtonKaminoSccSceneAPI")
        scene = NewtonKaminoScene(self.scene.prim)
        self.assertEqual(scene.get_dynamics_solver(), "scc")
        scene.set_dynamics_solver("padmm")
        self.assertTrue(scene.prim.HasAPI("NewtonKaminoSceneAPI"))
        self.assertTrue(scene.prim.HasAPI("NewtonSceneAPI"))
        self.assertFalse(scene.prim.HasAPI("NewtonKaminoSccSceneAPI"))
        self.assertEqual(scene.get_dynamics_solver(), "padmm")
        self._add_cube(2.0)
        self.assertEqual(self._initialize().solver._config.dynamics_solver, "padmm")

    async def test_scc_closed_loop_stepping(self) -> None:
        """Retain loop closure with both unilateral methods on CPU and captured CUDA steps."""
        add_four_bar(self.stage)
        self.scene.set_dynamics_solver("scc")
        for device in ("cpu", "cuda:0"):
            for method in ("pgs", "apgd"):
                with self.subTest(device=device, method=method):
                    self.scene.prim.GetAttribute("newton:kamino:scc:unilateral:numericalSolver").Set(method)
                    stage = self._initialize(device, substeps=2, graph=device != "cpu")
                    self.assertEqual(stage.solver._config.dynamics_solver, "scc")
                    self.assertEqual(stage.solver._config.scc.unilateral_solver, method)
                    model = stage.model
                    closing = np.flatnonzero(model.joint_articulation.numpy() < 0)
                    self.assertEqual(len(closing), 1)
                    joint = closing[0]
                    parent, child = model.joint_parent.numpy()[joint], model.joint_child.numpy()[joint]
                    parent_frame, child_frame = model.joint_X_p.numpy()[joint], model.joint_X_c.numpy()[joint]
                    for _ in range(30):
                        stage.step_sim(1.0 / 240.0)
                        poses = stage.state_0.body_q.numpy()
                        self.assertTrue(np.isfinite(poses).all())
                        self.assertTrue(np.isfinite(stage.state_0.body_qd.numpy()).all())
                        anchor0 = wp.transform_point(wp.transform(*poses[parent]), wp.vec3(*parent_frame[:3]))
                        anchor1 = wp.transform_point(wp.transform(*poses[child]), wp.vec3(*child_frame[:3]))
                        self.assertLess(np.linalg.norm(np.asarray(anchor0) - np.asarray(anchor1)), 1e-3)

    async def test_scene_settings_and_solver_switching(self) -> None:
        """Import authored solver settings and reconcile conflicting scene APIs."""
        self._add_cube(2.0)
        self.scene.set_padmm_tolerances(2e-5, 3e-5, 4e-5)
        self.scene.set_constraint_stabilization(0.1, 0.2, 0.3)
        self.scene.set_max_solver_iterations(23)
        self.scene.set_warmstarting("internal")
        stage = self._initialize()
        config = newton.solvers.SolverKamino.Config.from_model(stage.model)
        self.assertAlmostEqual(config.padmm.primal_tolerance, 2e-5)
        self.assertEqual(config.padmm.max_iterations, 23)
        np.testing.assert_allclose(self.scene.get_padmm_tolerances(), (2e-5, 3e-5, 4e-5))
        self.assertIsInstance(SimulationManager.get_physics_scene_object(self.scene.prim), NewtonKaminoScene)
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
        self.scene.prim.ApplyAPI("NewtonKaminoSceneAPI")
        self.assertTrue(switch_newton_solver("kamino", self.scene.prim))
        self.assertFalse(self.scene.prim.HasAPI("MjcSceneAPI"))
        self.assertEqual(self.scene.prim.GetAttribute("newton:solver").Get(), "kamino")

    async def test_freefall_substeps_and_graph_replay(self) -> None:
        """Preserve PADMM tensor pointers and physical elapsed time for odd/even substeps."""
        await self._check_freefall_substeps_and_graph_replay()

    async def test_scc_freefall_substeps_and_graph_replay(self) -> None:
        """Preserve SCC tensor pointers, freefall, reset and graph replay across substep counts."""
        self.scene.set_dynamics_solver("scc")
        await self._check_freefall_substeps_and_graph_replay()

    async def _check_freefall_substeps_and_graph_replay(self) -> None:
        """Check elapsed time and stable buffers for the selected dynamics method."""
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
                        self.assertAlmostEqual(stage.state_0.body_qd.numpy()[0, 2], -9.81 * 5 * dt, places=4)
                        stage.solver.reset(stage.state_0)
                        self.assertAlmostEqual(stage.state_0.body_q.numpy()[0, 2], 20.0, places=4)

    async def test_contact_forces_and_tensor_body_edits(self) -> None:
        """Report PADMM contacts and apply rigid-body tensor state/inertia changes."""
        await self._check_contact_forces_and_tensor_body_edits()

    async def test_scc_contact_forces_and_tensor_body_edits(self) -> None:
        """Report SCC contacts and apply rigid-body tensor state/inertia changes."""
        self.scene.set_dynamics_solver("scc")
        await self._check_contact_forces_and_tensor_body_edits()

    async def _check_contact_forces_and_tensor_body_edits(self) -> None:
        """Check contacts, mass edits and teleportation for the selected dynamics method."""
        self._add_cube(0.101)
        plane = UsdGeom.Mesh.Define(self.stage, "/World/Ground")
        plane.CreatePointsAttr([(-10, -10, 0), (10, -10, 0), (10, 10, 0), (-10, 10, 0)])
        plane.CreateFaceVertexCountsAttr([4])
        plane.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                tensors.reset()
                stage = self._initialize(device, substeps=3)
                sim = tensors.create_simulation_view("warp", backend="newton")
                bodies = sim.create_rigid_body_view("/World/Cube")
                contact_view = sim.create_rigid_contact_view("/World/Cube", filter_patterns=["/World/Ground"])
                self.assertEqual(bodies.count, 1)
                indices = wp.array([0], dtype=wp.int32, device=device)
                bodies.set_masses(wp.array([[2.0]], dtype=wp.float32, device=device), indices)
                self.assertAlmostEqual(stage.model.body_mass.numpy()[0], 2.0)
                for _ in range(30):
                    stage.simulate(dt=1.0 / 120.0)
                count = int(stage.solver_adapter.contacts.rigid_contact_count.numpy()[0])
                self.assertGreater(count, 0)
                self.assertGreater(np.linalg.norm(stage.solver_adapter.contact_f.numpy()[:count]), 1.0)
                # The contact sensor must reflect the changed mass in the solver, not just the model array.
                net_force = contact_view.get_net_contact_forces(dt=stage.sim_dt).numpy()
                self.assertAlmostEqual(net_force[0, 2], 2.0 * 9.81, delta=2.0)
                pose = wp.array([[0, 0, 2, 0, 0, 0, 1]], dtype=wp.float32, device=device)
                bodies.set_transforms(pose, indices)
                self.assertAlmostEqual(bodies.get_transforms().numpy()[0, 2], 2.0, places=4)
                stage.simulate(dt=1.0 / 120.0)
                self.assertLess(bodies.get_transforms().numpy()[0, 2], 2.0)

    async def test_explicit_config_replaces_usd_settings(self) -> None:
        """Keep an explicit Newton config independent from USD-derived settings."""
        self._add_cube(2.0)
        self.scene.set_max_solver_iterations(23)
        self.scene.set_dynamics_solver("scc")
        config = newton.solvers.SolverKamino.Config()
        config.padmm.max_iterations = 31
        configure_newton(NewtonConfig(solver_cfg=KaminoSolverConfig(config=config), use_cuda_graph=False))
        stage = acquire_stage()
        stage.initialize_newton("cpu")
        self.assertTrue(stage.initialized)
        self.assertEqual(config.padmm.max_iterations, 31)
        # Factory copies an explicit configuration so solver initialization cannot modify the caller's object.
        self.assertIsNot(stage.solver._config, config)
        self.assertEqual(stage.solver._config.padmm.max_iterations, 31)
        self.assertEqual(stage.solver._config.dynamics_solver, "padmm")

    async def test_internal_contacts_with_force_output(self) -> None:
        """Export changing internal contact geometry even force reporting is enabled."""
        self._add_cube(0.101)
        plane = UsdGeom.Mesh.Define(self.stage, "/World/Ground")
        plane.CreatePointsAttr([(-10, -10, 0), (10, -10, 0), (10, 10, 0), (-10, 10, 0)])
        plane.CreateFaceVertexCountsAttr([4])
        plane.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                config = newton.solvers.SolverKamino.Config(use_collision_detector=True)
                configure_newton(
                    NewtonConfig(
                        solver_cfg=KaminoSolverConfig(config=config),
                        solver_outputs=NewtonSolverOutputConfig(contact_forces=True),
                        num_substeps=3,
                        use_cuda_graph=False,
                    )
                )
                stage = acquire_stage()
                stage.initialize_newton(device)
                with patch.object(
                    stage.collision_pipeline, "collide", wraps=stage.collision_pipeline.collide
                ) as collide:
                    for _ in range(10):
                        stage.simulate(dt=1.0 / 120.0)
                    self.assertGreater(int(stage.contacts.rigid_contact_count.numpy()[0]), 0)
                    tensors.reset()
                    sim = tensors.create_simulation_view("warp", backend="newton")
                    bodies = sim.create_rigid_body_view("/World/Cube")
                    indices = wp.array([0], dtype=wp.int32, device=device)
                    pose = wp.array([[0, 0, 2, 0, 0, 0, 1]], dtype=wp.float32, device=device)
                    bodies.set_transforms(pose, indices)
                    stage.simulate(dt=1.0 / 120.0)
                    self.assertEqual(int(stage.contacts.rigid_contact_count.numpy()[0]), 0)
                collide.assert_not_called()

    async def test_closed_loop_joint_setters(self) -> None:
        """Import a four-bar loop and reconstruct passive joints after an actuated joint write."""
        await self._check_closed_loop_joint_setters()

    async def test_explicit_scc_config_closed_loop_joint_setters(self) -> None:
        """Reconstruct passive joints with a Python-only SCC configuration that keeps Kamino FK enabled."""
        await self._check_closed_loop_joint_setters(
            newton.solvers.SolverKamino.Config(dynamics_solver="scc", use_fk_solver=True)
        )

    async def _check_closed_loop_joint_setters(self, config: newton.solvers.SolverKamino.Config | None = None) -> None:
        """Check joint-state writes on a loop for USD settings or an explicit configuration.

        Args:
            config: Explicit Kamino configuration, or None to read the settings from the USD scene.
        """
        add_four_bar(self.stage)
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                tensors.reset()
                stage = self._initialize(device, config=config)
                if config is not None:
                    self.assertEqual(stage.solver._config.dynamics_solver, config.dynamics_solver)
                self.assertTrue((stage.model.joint_articulation.numpy() < 0).any())
                sim = tensors.create_simulation_view("warp", backend="newton")
                view = sim.create_articulation_view("/World/Fourbar")
                self.assertEqual(view.count, 1)
                values = view.get_dof_positions().numpy()
                values[0, view.shared_metatype.dof_indices["Joint0"]] = 0.1
                # Inertial edits refresh joint frames too; passive joint axes must remain valid.
                indices = wp.array([0], dtype=wp.int32, device=device)
                view.set_masses(wp.array(view.get_masses().numpy() * 1.1, dtype=wp.float32, device=device), indices)
                view.set_dof_positions(wp.array(values, dtype=wp.float32, device=device), indices)
                actuated_dof = view.shared_metatype.dof_indices["Joint0"]
                self.assertAlmostEqual(view.get_dof_positions().numpy()[0, actuated_dof], 0.1, delta=1e-3)
                joint = stage.model.joint_label.index("/World/Fourbar/Joint3")
                parent = int(stage.model.joint_parent.numpy()[joint])
                child = int(stage.model.joint_child.numpy()[joint])
                body_q = stage.state_0.body_q.numpy()
                parent_anchor = wp.transform_point(
                    wp.transform(wp.vec3(*body_q[parent, :3]), wp.quat(*body_q[parent, 3:])),
                    wp.vec3(*stage.model.joint_X_p.numpy()[joint, :3]),
                )
                child_anchor = wp.transform_point(
                    wp.transform(wp.vec3(*body_q[child, :3]), wp.quat(*body_q[child, 3:])),
                    wp.vec3(*stage.model.joint_X_c.numpy()[joint, :3]),
                )
                self.assertLess(wp.length(parent_anchor - child_anchor), 1e-3)
                velocities = view.get_dof_velocities().numpy()
                velocities[0, actuated_dof] = 0.2
                view.set_dof_velocities(
                    wp.array(velocities, dtype=wp.float32, device=device), wp.array([0], dtype=wp.int32, device=device)
                )
                self.assertAlmostEqual(view.get_dof_velocities().numpy()[0, actuated_dof], 0.2, delta=1e-3)
                self.assertGreater(np.linalg.norm(stage.state_0.body_qd.numpy()), 0.0)
                stage.simulate(dt=1.0 / 120.0)
                self.assertTrue(np.isfinite(stage.state_0.body_q.numpy()).all())

    async def test_closed_loop_preserves_independent_tree(self) -> None:
        """A loop cannot disable tree setters, dynamics or incoming joint-force outputs."""
        add_four_bar(self.stage)
        UsdPhysics.ArticulationRootAPI.Apply(UsdGeom.Xform.Define(self.stage, "/World/Tree").GetPrim())
        for name in ("Base", "Link"):
            body = UsdGeom.Cube.Define(self.stage, f"/World/Tree/{name}")
            body.GetSizeAttr().Set(0.1)
            body.AddTranslateOp().Set(Gf.Vec3d(10, 0, 5))
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
            mass.CreateMassAttr(1.0)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.1))
        fixed = UsdPhysics.FixedJoint.Define(self.stage, "/World/Tree/Fixed")
        fixed.CreateBody1Rel().SetTargets(["/World/Tree/Base"])
        fixed.CreateLocalPos0Attr(Gf.Vec3f(10, 0, 5))
        hinge = UsdPhysics.RevoluteJoint.Define(self.stage, "/World/Tree/Hinge")
        hinge.CreateBody0Rel().SetTargets(["/World/Tree/Base"])
        hinge.CreateBody1Rel().SetTargets(["/World/Tree/Link"])
        hinge.CreateAxisAttr("Z")
        for device in ("cpu", "cuda:0"):
            with self.subTest(device=device):
                tensors.reset()
                configure_newton(
                    NewtonConfig(
                        solver_cfg=KaminoSolverConfig(),
                        solver_outputs=NewtonSolverOutputConfig(link_incoming_joint_force=True),
                    )
                )
                stage = acquire_stage()
                stage.initialize_newton(device)
                self.assertTrue(stage.initialized)
                sim = tensors.create_simulation_view("warp", backend="newton")
                tree = sim.create_articulation_view("/World/Tree")
                loop = sim.create_articulation_view("/World/Fourbar")
                self.assertEqual((tree.count, tree.max_dofs, tree.max_links), (1, 1, 2))
                self.assertEqual(tree.shared_metatype.dof_names, ["Hinge"])
                self.assertEqual((loop.count, loop.max_dofs, loop.max_links), (1, 3, 4))
                self.assertEqual(sim.get_object_type("/World/Tree/Base"), tensors.ObjectType.ArticulationRootLink)
                self.assertEqual(sim.get_object_type("/World/Tree/Link"), tensors.ObjectType.ArticulationLink)
                self.assertEqual(sim.get_object_type("/World/Fourbar/Link0"), tensors.ObjectType.ArticulationRootLink)
                self.assertEqual(sim.get_object_type("/World/Fourbar/Link3"), tensors.ObjectType.ArticulationLink)
                indices = wp.array([0], dtype=wp.int32, device=device)
                initial_loop = loop.get_link_transforms().numpy().copy()
                tree.set_dof_positions(wp.array([[0.5]], dtype=wp.float32, device=device), indices)
                tree.set_dof_velocities(wp.array([[0.2]], dtype=wp.float32, device=device), indices)
                np.testing.assert_allclose(tree.get_dof_positions().numpy(), [[0.5]], atol=1e-5)
                np.testing.assert_allclose(tree.get_dof_velocities().numpy(), [[0.2]], atol=1e-5)
                np.testing.assert_allclose(loop.get_link_transforms().numpy(), initial_loop, atol=1e-5)
                self.assertGreater(np.linalg.norm(tree.get_jacobians().numpy()), 0.0)
                self.assertGreater(np.linalg.norm(tree.get_generalized_mass_matrices().numpy()), 0.0)
                self.assertTrue(np.isfinite(tree.get_gravity_compensation_forces().numpy()).all())
                self.assertTrue(np.isfinite(tree.get_coriolis_and_centrifugal_compensation_forces().numpy()).all())
                # Updating the loop must likewise leave the passive tree state intact.
                loop_values = loop.get_dof_positions().numpy()
                loop_values[0, loop.shared_metatype.dof_indices["Joint0"]] = 0.1
                loop.set_dof_positions(wp.array(loop_values, dtype=wp.float32, device=device), indices)
                np.testing.assert_allclose(tree.get_dof_positions().numpy(), [[0.5]], atol=1e-5)
                np.testing.assert_allclose(tree.get_dof_velocities().numpy(), [[0.2]], atol=1e-5)
                stage.simulate(dt=0.001)
                self.assertTrue(np.isfinite(tree.get_link_incoming_joint_force().numpy()).all())

    async def test_stop_writes_simulated_pose_and_restarts(self) -> None:
        """Write the final rigid pose and initialize the next simulation from it."""
        from isaacsim.physics.newton.impl import carb_config

        self._add_cube(5.0)
        cube = UsdGeom.Xformable(self.stage.GetPrimAtPath("/World/Cube"))
        cube.ClearXformOpOrder()
        cube.AddTransformOp().Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(0, 0, 5)))
        stage = self._initialize()
        for _ in range(10):
            stage.simulate(dt=0.01)
        expected = stage.state_0.body_q.numpy()[0, :3].copy()
        with patch.object(carb_config, "reset_on_stop", return_value=False):
            stage._write_usd_state_on_stop()
        actual = cube.ComputeLocalToWorldTransform(0).ExtractTranslation()
        np.testing.assert_allclose(actual, expected, atol=1e-5)
        stage.init()
        stage = self._initialize()
        np.testing.assert_allclose(stage.state_0.body_q.numpy()[0, :3], expected, atol=1e-5)
