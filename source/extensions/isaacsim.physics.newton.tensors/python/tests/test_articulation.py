# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Validate Newton articulation tensor views against omni.physics.tensors contracts.

The tests cover view counts and shared metatype metadata, DOF limits and drive
properties, full and indexed state writes, body mass/COM/inertia properties,
actuation forces, and simulation-view gravity for Newton-backed articulations.
"""

from __future__ import annotations

import copy
from typing import Any
from unittest.mock import patch

import numpy as np
import omni.kit.app
import omni.physics.tensors as tensors
import warp as wp
from pxr import Gf, Sdf, UsdGeom, UsdPhysics

from .test_helpers import NewtonTensorTestBase, run_on_device_configs, warp_utils

# ---------------------------------------------------------------------------
# TestArticulationViewCartpole
#   Ported from TestArticulationView (CartPole asset)
# ---------------------------------------------------------------------------


@run_on_device_configs()
class TestArticulationViewCartpole(NewtonTensorTestBase):
    """CartPole articulation view: counts, metatype, paths."""

    async def test_articulation_view_counts(self) -> None:
        """Verify cartpole articulation view counts, link count, DOF count, and homogeneity."""
        num_envs = self.setup_cartpole_grid()
        sim = await self.create_sim()

        cartpoles = sim.create_articulation_view("/envs/*/cartpole")
        self.check_articulation_view(cartpoles, num_envs, 3, 2)
        self.assertTrue(cartpoles.is_homogeneous)

    async def test_articulation_view_metatype(self) -> None:
        """Verify cartpole shared metatype maps expected link and DOF names to stable indices."""
        num_envs = self.setup_cartpole_grid()
        sim = await self.create_sim()

        cartpoles = sim.create_articulation_view("/envs/*/cartpole")
        mt = cartpoles.shared_metatype
        self.assertIsNotNone(mt)

        self.assertIn("rail", mt.link_indices)
        self.assertIn("cart", mt.link_indices)
        self.assertIn("pole", mt.link_indices)
        self.assertEqual(mt.link_indices["rail"], 0)
        self.assertEqual(mt.link_indices["cart"], 1)
        self.assertEqual(mt.link_indices["pole"], 2)

        self.assertIn("cartJoint", mt.dof_indices)
        self.assertIn("poleJoint", mt.dof_indices)
        self.assertEqual(mt.dof_indices["cartJoint"], 0)
        self.assertEqual(mt.dof_indices["poleJoint"], 1)

    async def test_articulation_view_paths(self) -> None:
        """Verify cartpole articulation view expands the wildcard pattern to every environment path."""
        num_envs = self.setup_cartpole_grid()
        sim = await self.create_sim()

        cartpoles = sim.create_articulation_view("/envs/*/cartpole")
        self.assertEqual(len(cartpoles.prim_paths), num_envs)

        for i in range(num_envs):
            self.assertIn(f"/envs/env{i}/cartpole", cartpoles.prim_paths)

    async def test_apply_force_at_position_adds_link_moment(self) -> None:
        """Apply the moment from an off-center world-frame force to articulation links."""
        num_envs = self.setup_cartpole_grid()
        sim = await self.create_sim()
        self.start_playing()

        cartpoles = sim.create_articulation_view("/envs/*/cartpole")
        all_indices = warp_utils.arange(cartpoles.count, device=self.DEVICE)
        pole_index = cartpoles.shared_metatype.link_indices["pole"]
        transforms = cartpoles.get_link_transforms().numpy().reshape(num_envs, cartpoles.max_links, 7)

        centers_of_mass = np.zeros((num_envs, cartpoles.max_links, 7), dtype=np.float32)
        centers_of_mass[:, :, 6] = 1.0
        cartpoles.set_coms(self.to_warp(centers_of_mass), all_indices)

        forces = np.zeros((num_envs, cartpoles.max_links, 3), dtype=np.float32)
        forces[:, pole_index, 2] = 50.0
        positions = transforms[:, :, :3].copy()
        positions[:, pole_index, 0] += 2.0

        from isaacsim.physics.newton.impl.extension import acquire_stage as acquire_newton_stage

        newton_stage = acquire_newton_stage()
        newton_stage.state_0.body_f.zero_()
        cartpoles.apply_forces_and_torques_at_position(
            self.to_warp(forces), None, self.to_warp(positions), all_indices, is_global=True
        )

        body_labels = [str(label) for label in newton_stage.model.body_label]
        body_forces = newton_stage.state_0.body_f.numpy().reshape(-1, 6)
        pole_wrenches = np.stack([body_forces[body_labels.index(f"{path}/pole")] for path in cartpoles.prim_paths])
        expected_forces = np.tile(np.array([0.0, 0.0, 50.0]), (cartpoles.count, 1))
        expected_torques = np.tile(np.array([0.0, -100.0, 0.0]), (cartpoles.count, 1))
        np.testing.assert_allclose(pole_wrenches[:, :3], expected_forces, atol=1e-5)
        np.testing.assert_allclose(pole_wrenches[:, 3:], expected_torques, atol=1e-5)


# ---------------------------------------------------------------------------
# TestArticulationViewHumanoid
#   Ported from TestHumanoidView (Humanoid asset)
# ---------------------------------------------------------------------------
@run_on_device_configs()
class TestArticulationViewHumanoid(NewtonTensorTestBase):
    """Humanoid articulation view: metatype names, DOF types, DOF limits."""

    async def test_humanoid_metatype_names(self) -> None:
        """Verify humanoid shared metatype preserves the expected link and DOF name ordering."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        self.check_articulation_view(humanoids, num_envs, 16, 21)

        mt = humanoids.shared_metatype
        self.assertIsNotNone(mt)

        expected_link_names = [
            "torso",
            "head",
            "left_upper_arm",
            "left_lower_arm",
            "left_hand",
            "lower_waist",
            "pelvis",
            "left_thigh",
            "left_shin",
            "left_foot",
            "right_thigh",
            "right_shin",
            "right_foot",
            "right_upper_arm",
            "right_lower_arm",
            "right_hand",
        ]
        expected_dof_names = [
            "left_upper_arm:0",
            "left_upper_arm:1",
            "left_elbow",
            "lower_waist:0",
            "lower_waist:1",
            "abdomen_x",
            "left_thigh:0",
            "left_thigh:1",
            "left_thigh:2",
            "left_knee",
            "left_foot:0",
            "left_foot:1",
            "right_thigh:0",
            "right_thigh:1",
            "right_thigh:2",
            "right_knee",
            "right_foot:0",
            "right_foot:1",
            "right_upper_arm:0",
            "right_upper_arm:1",
            "right_elbow",
        ]

        self.assertSequenceEqual(mt.link_names, expected_link_names)
        self.assertSequenceEqual(mt.dof_names, expected_dof_names)

    async def test_humanoid_dof_types(self) -> None:
        """Verify every humanoid DOF is reported as a rotational DOF."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        dof_types = humanoids.get_dof_types()
        dof_types_np = dof_types.numpy().reshape(humanoids.count, humanoids.max_dofs)[0]
        expected = np.repeat(np.uint8(tensors.DofType.Rotation), humanoids.max_dofs)
        self.assertTrue(np.array_equal(dof_types_np, expected))

    async def test_humanoid_dof_limits(self) -> None:
        """Verify humanoid DOF limits match the authored joint ranges after conversion from radians."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        mt = humanoids.shared_metatype
        dof_limits = humanoids.get_dof_limits()
        dof_limits_np = dof_limits.numpy().reshape(humanoids.count, humanoids.max_dofs, 2)[0]

        expected_dof_limits = {
            "lower_waist:0": (-45, 45),
            "lower_waist:1": (-75, 30),
            "abdomen_x": (-35, 35),
            "right_upper_arm:0": (-90, 70),
            "right_upper_arm:1": (-90, 70),
            "right_elbow": (-90, 50),
            "left_upper_arm:0": (-90, 70),
            "left_upper_arm:1": (-90, 70),
            "left_elbow": (-90, 50),
            "right_thigh:0": (-45, 15),
            "right_thigh:1": (-120, 45),
            "right_thigh:2": (-60, 35),
            "right_knee": (-160, 2),
            "right_foot:0": (-50, 50),
            "right_foot:1": (-50, 50),
            "left_thigh:0": (-45, 15),
            "left_thigh:1": (-120, 45),
            "left_thigh:2": (-60, 35),
            "left_knee": (-160, 2),
            "left_foot:0": (-50, 50),
            "left_foot:1": (-50, 50),
        }
        for dof_name, (exp_lo, exp_hi) in expected_dof_limits.items():
            self.assertIn(dof_name, mt.dof_indices)
            idx = mt.dof_indices[dof_name]
            lo = np.degrees(dof_limits_np[idx, 0])
            hi = np.degrees(dof_limits_np[idx, 1])
            self.assertAlmostEqual(lo, np.float32(exp_lo), places=4)
            self.assertAlmostEqual(hi, np.float32(exp_hi), places=4)


# ---------------------------------------------------------------------------
# TestArticulationDofProperties
#   Ported from TestArticulationDofProperties (Humanoid asset)
# ---------------------------------------------------------------------------


@run_on_device_configs()
class TestArticulationDofProperties(NewtonTensorTestBase):
    """DOF property get/set: limits, stiffness, damping, max forces, max velocities, armature."""

    async def test_dof_limits(self) -> None:
        """Verify DOF limits can be set for all humanoids and overwritten for an indexed subset."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        limits = np.zeros((humanoids.count, humanoids.max_dofs, 2))
        limits[:, :, 0] = -0.1
        limits[:, :, 1] = 0.1
        humanoids.set_dof_limits(self.to_warp(limits), all_indices)
        self.assertTrue(np.allclose(humanoids.get_dof_limits().numpy(), limits))

        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        limits[0, :, 0] = -0.2
        limits[0, :, 1] = 2.0
        idx = wp.from_numpy(np.array([0]), dtype=wp.int32, device=self.DEVICE)
        humanoids.set_dof_limits(self.to_warp(limits), idx)
        self.assertTrue(np.allclose(humanoids.get_dof_limits().numpy(), limits))

    async def test_dof_stiffness(self) -> None:
        """Verify DOF stiffness values round-trip for all humanoids and an indexed subset."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        stiffness = np.ones((humanoids.count, humanoids.max_dofs)) * 100
        humanoids.set_dof_stiffnesses(self.to_warp(stiffness), all_indices)
        self.assertTrue(np.allclose(humanoids.get_dof_stiffnesses().numpy(), stiffness))

        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        stiffness[0, :] = 50
        idx = wp.from_numpy(np.array([0]), dtype=wp.int32, device=self.DEVICE)
        humanoids.set_dof_stiffnesses(self.to_warp(stiffness), idx)
        self.assertTrue(np.allclose(humanoids.get_dof_stiffnesses().numpy(), stiffness))

    async def test_dof_damping(self) -> None:
        """Verify DOF damping values round-trip for all humanoids and an indexed subset."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        damping = np.ones((humanoids.count, humanoids.max_dofs)) * 100
        humanoids.set_dof_dampings(self.to_warp(damping), all_indices)
        self.assertTrue(np.allclose(humanoids.get_dof_dampings().numpy(), damping))

        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        damping[0, :] = 50
        idx = wp.from_numpy(np.array([0]), dtype=wp.int32, device=self.DEVICE)
        humanoids.set_dof_dampings(self.to_warp(damping), idx)
        self.assertTrue(np.allclose(humanoids.get_dof_dampings().numpy(), damping))

    async def test_dof_max_forces(self) -> None:
        """Verify maximum DOF force values round-trip for all humanoids and an indexed subset."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        max_force = np.ones((humanoids.count, humanoids.max_dofs)) * 1000
        humanoids.set_dof_max_forces(self.to_warp(max_force), all_indices)
        self.assertTrue(np.allclose(humanoids.get_dof_max_forces().numpy(), max_force))

        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        max_force[0, :] = 2000
        idx = wp.from_numpy(np.array([0]), dtype=wp.int32, device=self.DEVICE)
        humanoids.set_dof_max_forces(self.to_warp(max_force), idx)
        self.assertTrue(np.allclose(humanoids.get_dof_max_forces().numpy(), max_force))

    async def test_dof_max_velocities(self) -> None:
        """Verify maximum DOF velocity values preserve per-environment data and subset updates."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        max_vel = 1000 * np.arange(0, humanoids.count * humanoids.max_dofs).reshape(
            humanoids.count, humanoids.max_dofs
        ).astype(np.float32)
        humanoids.set_dof_max_velocities(self.to_warp(max_vel), all_indices)
        self.assertTrue(np.allclose(humanoids.get_dof_max_velocities().numpy(), max_vel))

        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        max_vel[0, :] = 2000
        idx = wp.from_numpy(np.array([0]), dtype=wp.int32, device=self.DEVICE)
        humanoids.set_dof_max_velocities(self.to_warp(max_vel), idx)
        self.assertTrue(np.allclose(humanoids.get_dof_max_velocities().numpy(), max_vel))

    async def test_dof_armature(self) -> None:
        """Verify DOF armature values round-trip for all humanoids and an indexed subset."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        armature = np.ones((humanoids.count, humanoids.max_dofs), dtype=np.float32)
        humanoids.set_dof_armatures(self.to_warp(armature), all_indices)
        self.assertTrue(np.allclose(humanoids.get_dof_armatures().numpy(), armature))

        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        armature[0, :] = 0
        idx = wp.from_numpy(np.array([0]), dtype=wp.int32, device=self.DEVICE)
        humanoids.set_dof_armatures(self.to_warp(armature), idx)
        self.assertTrue(np.allclose(humanoids.get_dof_armatures().numpy(), armature))

    async def test_dof_friction_properties(self) -> None:
        """Verify DOF friction values round-trip for all humanoids and an indexed subset."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        friction = np.ones((humanoids.count, humanoids.max_dofs, 3)) * 100
        humanoids.set_dof_friction_properties(self.to_warp(friction), all_indices)
        expected = np.zeros_like(friction)
        expected[:, :, 0] = friction[:, :, 0]
        expected[:, :, 1] = friction[:, :, 0]
        self.assertTrue(np.allclose(humanoids.get_dof_friction_properties().numpy(), expected))

        # Set every index
        friction[:, :, 0] = 50  # static
        friction[:, :, 1] = 50  # dynamic
        friction[:, :, 2] = 0  # viscous (not supported by newton)

        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        idx = wp.from_numpy(np.array([0]), dtype=wp.int32, device=self.DEVICE)
        humanoids.set_dof_friction_properties(self.to_warp(friction), idx)

        # Construct solution
        friction[:, :, 0] = 100  # static
        friction[:, :, 1] = 100  # dynamic
        friction[:, :, 2] = 0  # viscous (not supported by newton)

        friction[0, :, 0] = 50  # static
        friction[0, :, 1] = 50  # dynamic
        friction[0, :, 2] = 0  # viscous (not supported by newton)

        self.assertTrue(np.allclose(humanoids.get_dof_friction_properties().numpy(), friction))

    async def test_masked_dof_friction_properties(self) -> None:
        """Verify masked friction writes select rows and an empty mask performs no writes."""
        # Kamino will allocate more memory each time joint mode changed (as it need to reinitialize the solver)
        # Exit the test early if we are running out of vram
        if wp.get_device().free_memory / (1024 * 1024 * 1024) < 4.0:
            return

        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)
        base = np.full((num_envs, humanoids.max_dofs, 3), 100.0, dtype=np.float32)
        humanoids.set_dof_friction_properties(self.to_warp(base), all_indices)

        mask = np.zeros(humanoids.count, dtype=np.uint8)
        mask[::2] = 1
        submitted = np.full_like(base, -999.0)
        submitted[mask != 0, :, 0] = 50.0
        self.assertTrue(self.call_masked_setter(humanoids, "set_dof_friction_properties_masked", submitted, mask))

        expected = np.zeros_like(base)
        expected[:, :, :2] = 100.0
        expected[mask != 0, :, :2] = 50.0
        result = humanoids.get_dof_friction_properties().numpy().reshape(base.shape)
        np.testing.assert_allclose(result, expected)

        empty_mask = np.zeros(humanoids.count, dtype=np.uint8)
        poison = np.full_like(base, -999.0)
        self.assertTrue(self.call_masked_setter(humanoids, "set_dof_friction_properties_masked", poison, empty_mask))
        result = humanoids.get_dof_friction_properties().numpy().reshape(base.shape)
        np.testing.assert_allclose(result, expected)

    async def test_dof_friction_properties_gpu_to_cpu(self) -> None:
        """Verify all friction channels are copied from a CUDA simulation into a CPU tensor."""
        if self.SIM_DEVICE != "cuda:0" or self.DEVICE != "cpu":
            self.skipTest("This regression test targets the CUDA simulation to CPU tensor path")

        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, "/World/Robot")

        base = UsdGeom.Cube.Define(self.stage, "/World/Robot/base")
        UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
        UsdPhysics.MassAPI.Apply(base.GetPrim()).GetMassAttr().Set(1.0)
        UsdPhysics.ArticulationRootAPI.Apply(base.GetPrim())

        link = UsdGeom.Cube.Define(self.stage, "/World/Robot/link")
        UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
        UsdPhysics.MassAPI.Apply(link.GetPrim()).GetMassAttr().Set(1.0)
        UsdGeom.Xformable(link.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.5))

        joint = UsdPhysics.RevoluteJoint.Define(self.stage, "/World/Robot/joint")
        joint.GetBody0Rel().SetTargets([Sdf.Path("/World/Robot/base")])
        joint.GetBody1Rel().SetTargets([Sdf.Path("/World/Robot/link")])
        joint.CreateAxisAttr("Z")

        await omni.kit.app.get_app().next_update_async()
        from isaacsim.physics.newton.impl.extension import acquire_stage as acquire_newton_stage
        from omni.physics.tensors.api import SimulationView
        from omni.physics.tensors.frontend_warp import FrontendWarp

        newton_stage = acquire_newton_stage()
        self.assertIsNotNone(newton_stage)
        newton_stage.initialize_newton(self.SIM_DEVICE)
        backend_view = tensors.acquire_tensor_api().create_simulation_view(self._stage_id, "newton")
        self.assertIsNotNone(backend_view)
        self._sim = SimulationView(backend_view, FrontendWarp(-1), -1)
        sim = self._sim
        articulation = sim.create_articulation_view("/World/Robot/base")

        friction = np.zeros((articulation.count, articulation.max_dofs, 3), dtype=np.float32)
        friction[:, :, 0] = (
            np.arange(articulation.count * articulation.max_dofs, dtype=np.float32).reshape(
                articulation.count, articulation.max_dofs
            )
            + 1.0
        )
        indices = wp.array(np.arange(articulation.count, dtype=np.int32), dtype=wp.int32, device="cpu")
        articulation.set_dof_friction_properties(wp.array(friction, dtype=wp.float32, device="cpu"), indices)

        expected = np.zeros_like(friction)
        expected[:, :, 0] = friction[:, :, 0]
        expected[:, :, 1] = friction[:, :, 0]
        self.assertTrue(np.allclose(articulation.get_dof_friction_properties().numpy(), expected))


# ---------------------------------------------------------------------------
# TestArticulationGetSet
#   Ported from TestArticulationGetSet* family (Ant asset)
# ---------------------------------------------------------------------------


@run_on_device_configs()
class TestArticulationGetSet(NewtonTensorTestBase):
    """Get/set for DOF positions, velocities, targets, forces, and root state."""

    ATOL = 1e-5

    async def _setup_ant(self) -> Any:
        num_envs = self.setup_ant_grid()
        sim = await self.create_sim()
        ants = sim.create_articulation_view("/envs/*/ant/torso")
        self.check_articulation_view(ants, num_envs, 9, 8)
        self.assertTrue(ants.is_homogeneous)
        all_indices = warp_utils.arange(ants.count, device=self.DEVICE)
        return sim, ants, all_indices

    # -- DOF positions --

    async def test_get_set_dof_positions(self) -> None:
        """Verify ant DOF positions can be read, offset, written, and read back for every articulation."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        num_dof = ants.max_dofs
        positions = ants.get_dof_positions().numpy().reshape((ants.count, num_dof)).copy()

        submitted = positions + 0.5
        ants.set_dof_positions(self.to_warp(submitted), all_indices)
        result = ants.get_dof_positions().numpy().reshape((ants.count, num_dof))
        self.assertTrue(np.allclose(result, submitted, atol=self.ATOL))

    async def test_get_set_dof_positions_subset(self) -> None:
        """Verify indexed DOF position writes update only the selected ant articulations."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        num_dof = ants.max_dofs
        positions = ants.get_dof_positions().numpy().reshape((ants.count, num_dof)).copy()

        submitted = positions + 0.5
        n_subset = min(ants.count, 2)
        subset_indices = self.to_warp(all_indices.numpy()[:n_subset], wp.uint32)
        ants.set_dof_positions(self.to_warp(submitted), subset_indices)
        result = ants.get_dof_positions().numpy().reshape((ants.count, num_dof))
        self.assertTrue(np.allclose(result[:n_subset], submitted[:n_subset], atol=self.ATOL))
        self.assertTrue(np.allclose(result[n_subset:], positions[n_subset:], atol=self.ATOL))

    async def test_update_articulations_kinematic_refreshes_links(self) -> None:
        """Verify link transforms follow joint position writes without a simulation step."""
        import newton
        from isaacsim.physics.newton.impl.extension import acquire_stage as acquire_newton_stage
        from isaacsim.physics.newton.impl.tensors.backend import NewtonSimView

        sim, ants, all_indices = await self._setup_ant()
        newton_stage = acquire_newton_stage()
        initial = ants.get_dof_positions().numpy().reshape((ants.count, ants.max_dofs)).copy()

        previous = ants.get_link_transforms().numpy().copy()
        first = None
        for view, offset in ((sim, 0.1), (sim, 0.4), (NewtonSimView(newton_stage), 0.1)):
            ants.set_dof_positions(self.to_warp(initial + offset), all_indices)
            view.update_articulations_kinematic()
            actual = ants.get_link_transforms().numpy().copy()
            self.assertGreater(np.abs(actual - previous).max(), 0.01)

            # Forward kinematics on a separate state gives the poses for the same joint positions.
            state = newton_stage.state_0
            expected = newton_stage.model.state()
            newton.eval_fk(newton_stage.model, state.joint_q, state.joint_qd, expected)
            np.testing.assert_allclose(state.body_q.numpy(), expected.body_q.numpy(), atol=self.ATOL)
            if first is None:
                first = actual
            previous = actual

        # Returning to the first configuration through Python must reproduce the C++ result.
        np.testing.assert_allclose(previous, first, atol=self.ATOL)

    async def test_masked_dof_positions(self) -> None:
        """Verify partial masks select rows and an empty mask performs no writes."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        base = np.arange(1, ants.count + 1, dtype=np.float32)[:, None]
        base = np.broadcast_to(base, (ants.count, ants.max_dofs)).copy()
        ants.set_dof_positions(self.to_warp(base), all_indices)

        mask = np.zeros(ants.count, dtype=np.uint8)
        mask[::2] = 1
        submitted = np.full_like(base, -999.0)
        submitted[mask != 0] = 7.0
        self.assertTrue(self.call_masked_setter(ants, "set_dof_positions_masked", submitted, mask))

        expected = base.copy()
        expected[mask != 0] = submitted[mask != 0]
        result = ants.get_dof_positions().numpy().reshape(ants.count, ants.max_dofs)
        np.testing.assert_allclose(result, expected, atol=self.ATOL)

        empty_mask = np.zeros(ants.count, dtype=np.uint8)
        poison = np.full_like(base, -999.0)
        self.assertTrue(self.call_masked_setter(ants, "set_dof_positions_masked", poison, empty_mask))
        result = ants.get_dof_positions().numpy().reshape(ants.count, ants.max_dofs)
        np.testing.assert_allclose(result, expected, atol=self.ATOL)

    # -- DOF velocities --

    async def test_get_set_dof_velocities(self) -> None:
        """Verify ant DOF velocities can be read, offset, written, and read back."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        num_dof = ants.max_dofs
        velocities = ants.get_dof_velocities().numpy().reshape((ants.count, num_dof)).copy()

        submitted = velocities + 0.5
        ants.set_dof_velocities(self.to_warp(submitted), all_indices)
        result = ants.get_dof_velocities().numpy().reshape((ants.count, num_dof))
        self.assertTrue(np.allclose(result, submitted, atol=self.ATOL))

    # -- DOF position targets --

    async def test_get_set_dof_position_targets(self) -> None:
        """Verify ant DOF position targets round-trip through the tensor view."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        num_dof = ants.max_dofs

        submitted = np.arange(ants.count * num_dof, dtype=np.float32).reshape(ants.count, num_dof) + 0.25
        ants.set_dof_position_targets(self.to_warp(submitted), all_indices)

        # Newton 1.6 stores position targets in joint-coordinate layout. A floating
        # root consumes seven coordinates but six velocity DOFs, so validating only
        # the public set/get round trip could hide the same wrong map on both paths.
        from isaacsim.physics.newton.impl.extension import acquire_stage as acquire_newton_stage

        newton_stage = acquire_newton_stage()
        model = newton_stage.model
        articulation_starts = model.articulation_start.numpy()
        articulation_ends = model.articulation_end.numpy()
        target_starts = model.joint_target_q_start.numpy()
        dof_starts = model.joint_qd_start.numpy()
        articulation_labels = [str(label) for label in model.articulation_label]
        target_indices = []
        axis_indices = []
        for prim_path in ants.prim_paths:
            articulation_index = articulation_labels.index(str(prim_path))
            joint_start = int(articulation_starts[articulation_index])
            joint_end = int(articulation_ends[articulation_index])
            for joint_index in range(joint_start + 1, joint_end):
                dof_count = int(dof_starts[joint_index + 1] - dof_starts[joint_index])
                target_indices.extend(int(target_starts[joint_index]) + offset for offset in range(dof_count))
                axis_indices.extend(int(dof_starts[joint_index]) + offset for offset in range(dof_count))

        self.assertEqual(len(target_indices), ants.count * num_dof)
        self.assertNotEqual(target_indices, axis_indices)
        target_buffer = newton_stage.control.joint_target_q.numpy()
        np.testing.assert_allclose(target_buffer[target_indices], submitted.reshape(-1), atol=self.ATOL)

        result = ants.get_dof_position_targets().numpy().reshape((ants.count, num_dof))
        self.assertTrue(np.allclose(result, submitted, atol=self.ATOL))

    # -- DOF velocity targets --

    async def test_get_set_dof_velocity_targets(self) -> None:
        """Verify ant DOF velocity targets round-trip through the tensor view."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        num_dof = ants.max_dofs
        targets = ants.get_dof_velocity_targets().numpy().reshape((ants.count, num_dof)).copy()

        submitted = targets + 1.0
        ants.set_dof_velocity_targets(self.to_warp(submitted), all_indices)
        result = ants.get_dof_velocity_targets().numpy().reshape((ants.count, num_dof))
        self.assertTrue(np.allclose(result, submitted, atol=self.ATOL))

    # -- DOF actuation forces --

    async def test_get_set_dof_actuation_forces(self) -> None:
        """Verify ant DOF actuation forces round-trip through the tensor view."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        num_dof = ants.max_dofs
        forces = ants.get_dof_actuation_forces().numpy().reshape((ants.count, num_dof)).copy()

        submitted = forces + 10.0
        ants.set_dof_actuation_forces(self.to_warp(submitted), all_indices)
        result = ants.get_dof_actuation_forces().numpy().reshape((ants.count, num_dof))
        self.assertTrue(np.allclose(result, submitted, atol=self.ATOL))

    # -- Root transforms --

    async def test_get_set_root_transforms(self) -> None:
        """Verify root transform writes move every ant articulation by the submitted offset."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        roots = ants.get_root_transforms().numpy().reshape((ants.count, 7)).copy()
        delta = np.array([0, 0, 1.0, 0, 0, 0, 0], dtype=np.float32)

        submitted = roots + delta
        ants.set_root_transforms(self.to_warp(submitted), all_indices)
        result = ants.get_root_transforms().numpy().reshape((ants.count, 7))
        self.assertTrue(np.allclose(result[:, 2], roots[:, 2] + 1, atol=self.ATOL))

    async def test_get_set_root_transforms_subset(self) -> None:
        """Verify indexed root transform writes move only the selected ant articulations."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        roots = ants.get_root_transforms().numpy().reshape((ants.count, 7)).copy()
        delta = np.array([0, 0, 1.0, 0, 0, 0, 0], dtype=np.float32)

        submitted = roots + delta
        n_subset = min(ants.count, 2)
        subset_indices = self.to_warp(all_indices.numpy()[:n_subset], wp.uint32)
        ants.set_root_transforms(self.to_warp(submitted), subset_indices)
        result = ants.get_root_transforms().numpy().reshape((ants.count, 7))
        self.assertTrue(np.allclose(result[:n_subset, 2], roots[:n_subset, 2] + 1, atol=self.ATOL))
        self.assertTrue(np.allclose(result[n_subset:, :], roots[n_subset:, :], atol=self.ATOL))

    # -- Root velocities --

    async def test_get_set_root_velocities(self) -> None:
        """Verify root linear and angular velocities round-trip for every ant articulation."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        root_vels = ants.get_root_velocities().numpy().reshape((ants.count, 6)).copy()

        submitted = root_vels + 0.5
        ants.set_root_velocities(self.to_warp(submitted), all_indices)
        result = ants.get_root_velocities().numpy().reshape((ants.count, 6))
        self.assertTrue(np.allclose(result, submitted, atol=self.ATOL))

    async def test_get_set_root_velocities_subset(self) -> None:
        """Verify indexed root velocity writes update only the selected ant articulations."""
        sim, ants, all_indices = await self._setup_ant()
        self.step(1)

        root_vels = ants.get_root_velocities().numpy().reshape((ants.count, 6)).copy()

        submitted = root_vels + 1.0
        n_subset = min(ants.count, 2)
        subset_indices = self.to_warp(all_indices.numpy()[:n_subset], wp.uint32)
        ants.set_root_velocities(self.to_warp(submitted), subset_indices)
        result = ants.get_root_velocities().numpy().reshape((ants.count, 6))
        self.assertTrue(np.allclose(result[:n_subset], submitted[:n_subset], atol=self.ATOL))
        self.assertTrue(np.allclose(result[n_subset:], root_vels[n_subset:], atol=self.ATOL))


# ---------------------------------------------------------------------------
# TestArticulationBodyProperties
#   Ported from TestArticulationBodyProperties (Humanoid asset)
# ---------------------------------------------------------------------------


@run_on_device_configs()
class TestArticulationBodyProperties(NewtonTensorTestBase):
    """Body-level properties: mass, inverse mass, COM, inertia."""

    async def test_body_masses(self) -> None:
        """Verify humanoid link masses can be written and read back for every articulation."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        self.check_articulation_view(humanoids, num_envs, 16, 21)
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        masses = np.ones((humanoids.count, humanoids.max_links), dtype=np.float32) * 100.0
        humanoids.set_masses(self.to_warp(masses), all_indices)
        self.assertTrue(np.allclose(humanoids.get_masses().numpy(), masses))

    async def test_masked_body_masses(self) -> None:
        """Verify masked multi-link scatter skips every link of unselected articulations."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)
        base = np.arange(1, num_envs + 1, dtype=np.float32)[:, None]
        base = np.broadcast_to(base, (num_envs, humanoids.max_links)).copy()
        humanoids.set_masses(self.to_warp(base), all_indices)

        mask = np.zeros(humanoids.count, dtype=np.uint8)
        mask[::2] = 1
        submitted = np.full_like(base, 13.0)
        self.assertTrue(self.call_masked_setter(humanoids, "set_masses_masked", submitted, mask))

        expected = base.copy()
        expected[mask != 0] = submitted[mask != 0]
        result = humanoids.get_masses().numpy().reshape(num_envs, humanoids.max_links)
        np.testing.assert_allclose(result, expected)

    async def test_body_inv_masses_shape(self) -> None:
        """Verify inverse-mass tensors are shaped by humanoid count and maximum link count."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        inv_masses = humanoids.get_inv_masses().numpy()
        self.assertEqual(inv_masses.shape, (num_envs, humanoids.max_links))

    async def test_body_coms(self) -> None:
        """Verify humanoid center-of-mass transforms can be modified and read back."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        com = humanoids.get_coms().numpy().reshape(num_envs, humanoids.max_links, 7)
        com[:, :, 0] += 0.1
        humanoids.set_coms(self.to_warp(com), all_indices)
        self.assertTrue(np.allclose(humanoids.get_coms().numpy(), com))

    async def test_body_inertias(self) -> None:
        """Verify humanoid inertia matrices can be modified and read back."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        all_indices = warp_utils.arange(humanoids.count, device=self.DEVICE)

        inertias = humanoids.get_inertias().numpy().reshape(num_envs, humanoids.max_links, 9)
        inertias[:, :, [0, 4, 8]] += 0.1
        humanoids.set_inertias(self.to_warp(inertias), all_indices)
        self.assertTrue(np.allclose(humanoids.get_inertias().numpy(), inertias))

    async def test_body_inv_inertias_shape(self) -> None:
        """Verify inverse-inertia tensors are shaped by humanoid count, link count, and matrix entries."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()

        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        inv_inertias = humanoids.get_inv_inertias().numpy()
        self.assertEqual(inv_inertias.shape, (num_envs, humanoids.max_links, 9))


# ---------------------------------------------------------------------------
# TestDofEffortsMovement
#   Verifies that set_dof_actuation_forces actually causes joint movement.
# ---------------------------------------------------------------------------


@run_on_device_configs()
class TestDofEffortsMovement(NewtonTensorTestBase):
    """Verify that applied joint efforts produce motion after stepping."""

    async def _setup_cartpole_no_drives(self) -> Any:
        """Set up cartpoles with zero PD gains so only applied forces drive motion.

        Returns:
            Tuple of simulation view, cartpole articulation view, and all cartpole indices.
        """
        try:
            import newton

            print(f"[DIAG] newton version={getattr(newton, '__version__', '?')} path={newton.__file__}")
        except Exception as e:
            print(f"[DIAG] newton import failed: {e}")
        try:
            import mujoco_warp

            print(f"[DIAG] mujoco_warp version={getattr(mujoco_warp, '__version__', '?')} path={mujoco_warp.__file__}")
        except Exception as e:
            print(f"[DIAG] mujoco_warp import failed: {e}")

        num_envs = self.setup_cartpole_grid()
        sim = await self.create_sim()
        self.start_playing()
        self.step(1)

        cartpoles = sim.create_articulation_view("/envs/*/cartpole")
        all_indices = warp_utils.arange(cartpoles.count, device=self.DEVICE)

        zero_stiffness = np.zeros((cartpoles.count, cartpoles.max_dofs), dtype=np.float32)
        zero_damping = np.zeros((cartpoles.count, cartpoles.max_dofs), dtype=np.float32)
        cartpoles.set_dof_stiffnesses(self.to_warp(zero_stiffness), all_indices)
        cartpoles.set_dof_dampings(self.to_warp(zero_damping), all_indices)

        zero_vel = np.zeros((cartpoles.count, cartpoles.max_dofs), dtype=np.float32)
        cartpoles.set_dof_velocities(self.to_warp(zero_vel), all_indices)

        try:
            f_arr = cartpoles.get_dof_actuation_forces()
            print(
                f"[DIAG] joint_f buffer: device={f_arr.device} dtype={f_arr.dtype} "
                f"shape={f_arr.shape} ptr={hex(f_arr.ptr) if f_arr.ptr else 'None'}"
            )
        except Exception as e:
            print(f"[DIAG] joint_f buffer query failed: {e}")

        try:
            masses = cartpoles.get_masses().numpy().reshape(cartpoles.count, cartpoles.max_links)
            inertias = cartpoles.get_inertias().numpy().reshape(cartpoles.count, cartpoles.max_links, 9)
            print(f"[DIAG] masses[0]={masses[0]}")
            print(f"[DIAG] inertias[0] diag=[{inertias[0, :, 0]} {inertias[0, :, 4]} {inertias[0, :, 8]}]")
        except Exception as e:
            print(f"[DIAG] mass/inertia query failed: {e}")

        return sim, cartpoles, all_indices

    async def test_effort_causes_velocity_change(self) -> None:
        """Verify applied cartpole joint effort changes velocity when PD gains are disabled."""
        sim, cartpoles, all_indices = await self._setup_cartpole_no_drives()

        vel_before = cartpoles.get_dof_velocities().numpy().reshape(cartpoles.count, cartpoles.max_dofs).copy()

        torques = np.zeros((cartpoles.count, cartpoles.max_dofs), dtype=np.float32)
        torques[:, 0] = 50.0
        for _ in range(5):
            cartpoles.set_dof_actuation_forces(self.to_warp(torques), all_indices)
            self.step(1)

        vel_after = cartpoles.get_dof_velocities().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
        delta = np.abs(vel_after[:, 0] - vel_before[:, 0])
        for i in range(cartpoles.count):
            self.assertGreater(delta[i], 0.01, f"Env {i}: DOF 0 velocity should change after applying effort")

    async def test_effort_causes_position_change(self) -> None:
        """Verify sustained cartpole joint effort changes position when PD gains are disabled."""
        sim, cartpoles, all_indices = await self._setup_cartpole_no_drives()

        dt = self.get_sim_dt()
        print(f"[DIAG] SIM_DEVICE={self.SIM_DEVICE} DEVICE={self.DEVICE} sim_dt={dt}")

        stiff = cartpoles.get_dof_stiffnesses().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
        damp = cartpoles.get_dof_dampings().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
        max_f = cartpoles.get_dof_max_forces().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
        armature = cartpoles.get_dof_armatures().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
        print(
            f"[DIAG] stiffness[0]={stiff[0]} damping[0]={damp[0]} " f"max_force[0]={max_f[0]} armature[0]={armature[0]}"
        )

        pos_before = cartpoles.get_dof_positions().numpy().reshape(cartpoles.count, cartpoles.max_dofs).copy()
        print(f"[DIAG] pos_before:\n{pos_before}")

        torques = np.zeros((cartpoles.count, cartpoles.max_dofs), dtype=np.float32)
        torques[:, 1] = 20.0
        num_steps = max(10, int(0.1 / dt))
        print(f"[DIAG] num_steps={num_steps} torque[0]={torques[0]}")

        for s in range(num_steps):
            cartpoles.set_dof_actuation_forces(self.to_warp(torques), all_indices)
            if s < 2:
                applied_pre = cartpoles.get_dof_actuation_forces().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
                print(f"[DIAG] step {s} actuation_pre_step[0]={applied_pre[0]}")
            self.step(1)
            if s < 2:
                applied_post = cartpoles.get_dof_actuation_forces().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
                pos_now = cartpoles.get_dof_positions().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
                vel_now = cartpoles.get_dof_velocities().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
                print(
                    f"[DIAG] after step {s} actuation_post_step[0]={applied_post[0]} "
                    f"pos[0]={pos_now[0]} vel[0]={vel_now[0]}"
                )

        pos_after = cartpoles.get_dof_positions().numpy().reshape(cartpoles.count, cartpoles.max_dofs)
        delta = np.abs(pos_after[:, 1] - pos_before[:, 1])
        print(f"[DIAG] pos_after:\n{pos_after}")
        print(f"[DIAG] delta (DOF 1): {delta}")

        for i in range(cartpoles.count):
            self.assertGreater(delta[i], 0.001, f"Env {i}: DOF 1 position should change after applying effort")

    async def test_zero_effort_no_extra_motion(self) -> None:
        """Verify zero commanded effort does not introduce unbounded extra joint motion."""
        sim, cartpoles, all_indices = await self._setup_cartpole_no_drives()

        zero_vel = np.zeros((cartpoles.count, cartpoles.max_dofs), dtype=np.float32)
        cartpoles.set_dof_velocities(self.to_warp(zero_vel), all_indices)

        pos_before = cartpoles.get_dof_positions().numpy().reshape(cartpoles.count, cartpoles.max_dofs).copy()
        self.step(5)
        pos_after = cartpoles.get_dof_positions().numpy().reshape(cartpoles.count, cartpoles.max_dofs)

        for dof in range(cartpoles.max_dofs):
            gravity_delta = np.abs(pos_after[:, dof] - pos_before[:, dof])
            non_effort_dofs_max = gravity_delta.max()
            self.assertLess(
                non_effort_dofs_max,
                5.0,
                f"DOF {dof}: position change should be bounded (gravity only, no applied effort)",
            )


# ---------------------------------------------------------------------------
# TestSimulationView
# ---------------------------------------------------------------------------


@run_on_device_configs()
class TestJacobianAndMassMatrices(NewtonTensorTestBase):
    """Test Jacobian Shape and Value."""

    # Free Articulation
    async def test_humanoid_jacobian_and_mass_matrices(self) -> None:
        """Verify Jacobian and mass-matrix shapes for a floating-base humanoid."""
        num_envs = self.setup_humanoid_grid()
        sim = await self.create_sim()
        humanoids = sim.create_articulation_view("/envs/*/humanoid/torso")
        self.assertEqual(humanoids.jacobian_shape, (96, 27))
        jacobian = humanoids.get_jacobians()
        self.assertEqual(jacobian.shape, (4, 16, 6, 27))
        self.assertTrue(np.isfinite(jacobian.numpy()).all())
        self.assertEqual(humanoids.generalized_mass_matrix_shape, (27, 27))
        mass_matrices = humanoids.get_generalized_mass_matrices()
        self.assertEqual(mass_matrices.shape, (4, 27, 27))
        self.assertTrue(np.isfinite(mass_matrices.numpy()).all())

    # Root-fixed Articulation
    async def test_franka_jacobian_and_mass_matrices(self) -> None:
        """Verify Jacobian and mass-matrix shapes for a fixed-base Franka."""
        num_envs = self.setup_franka_grid()
        sim = await self.create_sim()
        frankas = sim.create_articulation_view("/envs/*/franka/root_joint")
        self.assertEqual(frankas.jacobian_shape, (42, 6))
        jacobian = frankas.get_jacobians()
        self.assertEqual(jacobian.shape, (4, 7, 6, 6))
        self.assertTrue(np.isfinite(jacobian.numpy()).all())
        self.assertEqual(frankas.generalized_mass_matrix_shape, (6, 6))
        mass_matrices = frankas.get_generalized_mass_matrices()
        self.assertEqual(mass_matrices.shape, (4, 6, 6))
        self.assertTrue(np.isfinite(mass_matrices.numpy()).all())


class _JointForceTestBase(NewtonTensorTestBase):
    """Configure joint-force output through the currently loaded Newton extension."""

    JOINT_FORCE_OUTPUT: bool = True

    async def setUp(self) -> None:
        """Configure the active extension after creating the test stage."""
        await super().setUp()
        from isaacsim.physics import newton

        self._saved_newton_config = copy.deepcopy(newton.get_newton_config()) or newton.NewtonConfig()
        config = copy.deepcopy(self._saved_newton_config)
        config.solver_outputs.link_incoming_joint_force = self.JOINT_FORCE_OUTPUT
        newton.configure_newton(config)

    async def tearDown(self) -> None:
        """Restore the Newton solver-output configuration."""
        await super().tearDown()
        from isaacsim.physics import newton

        newton.configure_newton(self._saved_newton_config)


@run_on_device_configs(
    # vbd does not support force reporting
    # xpbd reports force, but it is way off what the correct value should be
    solvers=("mujoco", "kamino"),
)
class TestJointForceOutput(_JointForceTestBase):
    """Test optional incoming joint wrench and projected DOF force reporting."""

    async def test_joint_force_frame_conversion_and_projection(self) -> None:
        """Transform Newton wrenches and project them onto the joint motion direction."""
        articulation_path = "/World/robot"
        articulation = UsdGeom.Xform.Define(self.stage, articulation_path)
        UsdPhysics.ArticulationRootAPI.Apply(articulation.GetPrim())

        root_path = f"{articulation_path}/root"
        root = UsdGeom.Cube.Define(self.stage, root_path)
        UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(1.0)
        root_joint = UsdPhysics.FixedJoint.Define(self.stage, f"{root_path}/root_joint")
        root_joint.CreateBody1Rel().SetTargets([root_path])

        child_path = f"{articulation_path}/child"
        child = UsdGeom.Cube.Define(self.stage, child_path)
        child.AddTranslateOp().Set(Gf.Vec3f(1.0, 0.5, -0.25))
        child.AddOrientOp().Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0.2, 1.0, -0.3), 31.0).GetQuat()))
        UsdPhysics.RigidBodyAPI.Apply(child.GetPrim())
        child_mass = UsdPhysics.MassAPI.Apply(child.GetPrim())
        child_mass.CreateMassAttr(2.0)
        child_mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(0.15, -0.1, 0.2))

        child_joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{child_path}/joint")
        child_joint.CreateBody0Rel().SetTargets([root_path])
        child_joint.CreateBody1Rel().SetTargets([child_path])
        child_joint.CreateAxisAttr().Set("Y")
        child_joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0.5, 0.0, 0.0))
        child_joint.CreateLocalPos1Attr().Set(Gf.Vec3f(-0.2, 0.1, 0.05))
        joint_orientation = Gf.Quatf(Gf.Rotation(Gf.Vec3d(1.0, 0.4, 0.2), -27.0).GetQuat())
        child_joint.CreateLocalRot0Attr().Set(joint_orientation)
        child_joint.CreateLocalRot1Attr().Set(joint_orientation)

        sim = await self.create_sim()
        robot = sim.create_articulation_view(articulation_path)

        from isaacsim.physics.newton.impl.extension import acquire_stage as acquire_newton_stage

        newton_stage = acquire_newton_stage()
        self.assertIsNotNone(newton_stage.solver_adapter.body_parent_f)

        body_labels = [str(label) for label in newton_stage.model.body_label]
        joint_children = newton_stage.model.joint_child.numpy()
        body_transforms = newton_stage.state_0.body_q.numpy()
        body_centers_of_mass = newton_stage.model.body_com.numpy()
        joint_child_transforms = newton_stage.model.joint_X_c.numpy()
        parent_forces = np.zeros((len(body_labels), 6), dtype=np.float32)
        force_world = np.array([2.0, -3.0, 5.0], dtype=np.float32)
        torque_at_center_of_mass_world = np.array([7.0, 11.0, -13.0], dtype=np.float32)

        def multiply_quaternion(a: np.ndarray, b: np.ndarray) -> np.ndarray:
            """Multiply xyzw quaternions."""
            return np.array(
                [
                    a[3] * b[0] + b[3] * a[0] + a[1] * b[2] - a[2] * b[1],
                    a[3] * b[1] + b[3] * a[1] + a[2] * b[0] - a[0] * b[2],
                    a[3] * b[2] + b[3] * a[2] + a[0] * b[1] - a[1] * b[0],
                    a[3] * b[3] - np.dot(a[:3], b[:3]),
                ],
                dtype=np.float32,
            )

        def rotate_vector(rotation: np.ndarray, vector: np.ndarray) -> np.ndarray:
            """Rotate a vector by an xyzw quaternion."""
            imaginary = rotation[:3]
            twice_cross = 2.0 * np.cross(imaginary, vector)
            return vector + rotation[3] * twice_cross + np.cross(imaginary, twice_cross)

        child_slot = robot.shared_metatype.link_indices["child"]
        expected = np.zeros((1, robot.max_links, 6), dtype=np.float32)
        body_index = body_labels.index(child_path)
        joint_index = int(np.flatnonzero(joint_children == body_index)[0])
        parent_forces[body_index, :3] = force_world
        parent_forces[body_index, 3:] = torque_at_center_of_mass_world

        body_transform = body_transforms[body_index]
        joint_child_transform = joint_child_transforms[joint_index]
        center_of_mass_world = body_transform[:3] + rotate_vector(body_transform[3:], body_centers_of_mass[body_index])
        joint_position_world = body_transform[:3] + rotate_vector(body_transform[3:], joint_child_transform[:3])
        torque_at_joint_world = torque_at_center_of_mass_world + np.cross(
            center_of_mass_world - joint_position_world, force_world
        )
        joint_orientation_world = multiply_quaternion(body_transform[3:], joint_child_transform[3:])
        joint_orientation_world_inverse = joint_orientation_world * np.array([-1.0, -1.0, -1.0, 1.0])
        expected[0, child_slot, :3] = rotate_vector(joint_orientation_world_inverse, force_world)
        expected[0, child_slot, 3:] = rotate_vector(joint_orientation_world_inverse, torque_at_joint_world)

        newton_stage.solver_adapter.observables.body_parent_f.assign(parent_forces)
        actual = robot.get_link_incoming_joint_force().numpy().reshape(1, robot.max_links, 6)
        np.testing.assert_allclose(actual, expected, rtol=1e-5, atol=1e-5)
        projected = robot.get_dof_projected_joint_forces().numpy().reshape(1, robot.max_dofs)
        np.testing.assert_allclose(projected[0, 0], expected[0, child_slot, 4], rtol=1e-5, atol=1e-5)

        newton_stage.solver_adapter.observables.body_parent_f.zero_()
        self.start_playing()
        self.step(1)
        solver_output = robot.get_link_incoming_joint_force().numpy().reshape(1, robot.max_links, 6)
        self.assertGreater(np.linalg.norm(solver_output[0, child_slot]), 1e-3)

    async def test_static_chain_incoming_joint_wrenches(self) -> None:
        """Parent reactions support subtree weight and transport moments across link centers."""
        path = "/World/chain"
        _define_static_chain(self.stage, path)
        sim = await self.create_sim()
        chain = sim.create_articulation_view(path)
        self.start_playing()
        self.step(3)
        _assert_static_chain_wrenches(chain)


@run_on_device_configs(solvers=("mujoco", "kamino"))
class TestJointForceOnFirstUse(_JointForceTestBase):
    """Test that joint force queries work without enabling the solver output in the configuration."""

    JOINT_FORCE_OUTPUT: bool = False

    async def test_first_query_enables_joint_forces(self) -> None:
        """The first query reads zeros, and the next steps report the solver's joint wrenches."""
        path = "/World/chain"
        _define_static_chain(self.stage, path)
        sim = await self.create_sim()
        chain = sim.create_articulation_view(path)

        from isaacsim.physics.newton import acquire_stage

        newton_stage = acquire_stage()
        self.assertIsNone(newton_stage.solver_adapter.body_parent_f)

        first = chain.get_link_incoming_joint_force().numpy()
        np.testing.assert_array_equal(first, 0.0)
        self.assertIsNotNone(newton_stage.solver_adapter.body_parent_f)

        self.start_playing()
        self.step(3)
        _assert_static_chain_wrenches(chain)
        projected = chain.get_dof_projected_joint_forces().numpy()
        self.assertTrue(np.isfinite(projected).all())

    async def test_first_query_after_steps_enables_joint_forces(self) -> None:
        """A first query made while the simulation runs, after the step graph was captured, enables the output."""
        path = "/World/chain"
        _define_static_chain(self.stage, path)
        sim = await self.create_sim()
        chain = sim.create_articulation_view(path)
        self.start_playing()
        self.step(3)

        chain.get_link_incoming_joint_force()
        self.step(3)
        _assert_static_chain_wrenches(chain)

    async def test_views_created_before_first_use_report_joint_forces(self) -> None:
        """A view created before another view enabled the output still reads it."""
        path = "/World/chain"
        _define_static_chain(self.stage, path)
        sim = await self.create_sim()
        early_view = sim.create_articulation_view(path)
        enabling_view = sim.create_articulation_view(path)

        enabling_view.get_link_incoming_joint_force()
        self.start_playing()
        self.step(3)
        _assert_static_chain_wrenches(early_view)

    async def test_restart_without_reset_keeps_joint_forces(self) -> None:
        """Reinitializing from the retained state keeps an output that was enabled on first use."""
        if self.SOLVER == "kamino":
            self.skipTest("Kamino cannot reinitialize from a retained state: its solver history is not carried over")
        path = "/World/chain"
        _define_static_chain(self.stage, path)
        sim = await self.create_sim()
        chain = sim.create_articulation_view(path)
        chain.get_link_incoming_joint_force()
        self.start_playing()
        self.step(3)

        from isaacsim.physics.newton import acquire_stage
        from isaacsim.physics.newton.impl import carb_config

        newton_stage = acquire_stage()
        newton_stage.on_change(path)
        with patch.object(carb_config, "reset_on_stop", return_value=False):
            newton_stage.initialize_newton(self.SIM_DEVICE)
        self.assertTrue(newton_stage.initialized)
        self.assertIsNotNone(newton_stage.solver_adapter.body_parent_f)

        restarted = sim.create_articulation_view(path)
        self.step(3)
        _assert_static_chain_wrenches(restarted)


def _define_static_chain(stage: Any, path: str) -> None:
    """Author a fixed base with two revolute links along +X, each with unit mass.

    Args:
        stage: USD stage to author.
        path: Articulation root path.
    """
    root = UsdGeom.Xform.Define(stage, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    for index, name in enumerate(("base", "link1", "link2")):
        body_path = f"{path}/{name}"
        body = UsdGeom.Cube.Define(stage, body_path)
        body.AddTranslateOp().Set(Gf.Vec3f(float(index), 0.0, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
        mass.CreateMassAttr(1.0)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.1))
        if index:
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"{body_path}/joint")
            joint.CreateAxisAttr("Z")
        else:
            joint = UsdPhysics.FixedJoint.Define(stage, f"{body_path}/joint")
        joint.CreateBody1Rel().SetTargets([body_path])
        if index:
            parent_name = "base" if index == 1 else "link1"
            joint.CreateBody0Rel().SetTargets([f"{path}/{parent_name}"])
            joint.CreateLocalPos0Attr(Gf.Vec3f(1.0, 0.0, 0.0))


def _assert_static_chain_wrenches(chain: tensors.ArticulationView) -> None:
    """Assert the incoming joint wrenches that hold the chain from :func:`_define_static_chain` against gravity.

    Args:
        chain: Articulation view of the chain.
    """
    result = chain.get_link_incoming_joint_force().numpy().reshape(1, chain.max_links, 6)
    # The fixed articulation root has no incoming articulation joint in the tensor API.
    for name, weight, moment in (("base", 0.0, 0.0), ("link1", 2.0, -1.0), ("link2", 1.0, 0.0)):
        slot = chain.shared_metatype.link_indices[name]
        np.testing.assert_allclose(result[0, slot], [0.0, 0.0, weight * 9.81, 0.0, moment * 9.81, 0.0], atol=0.05)


# ---------------------------------------------------------------------------
# TestSimulationView
# ---------------------------------------------------------------------------


@run_on_device_configs()
class TestSimulationView(NewtonTensorTestBase):
    """Simulation-level tests: creation and gravity."""

    async def test_create_simulation_view(self) -> None:
        """Verify a Newton tensor simulation view can be created for the test stage."""
        sim = await self.create_sim()
        self.assertIsNotNone(sim)

    async def test_set_get_gravity(self) -> None:
        """Verify simulation gravity can be set and queried through the tensor view."""
        sim = await self.create_sim()
        new_gravity = Gf.Vec3f(0, 0, -10.0)
        sim.set_gravity(new_gravity)
        gravity = sim.get_gravity()
        self.assertIsNotNone(gravity)


@run_on_device_configs()
class TestGainUpdates(NewtonTensorTestBase):
    """Exercise runtime control-mode changes on CPU and both CUDA tensor frontends."""

    async def test_gains_activate_passive_dofs(self) -> None:
        """SDK gains enable PD, effort, and velocity control without actuating neighboring robots."""
        UsdPhysics.Scene.Get(self.stage, "/physicsScene").CreateGravityMagnitudeAttr(0.0)
        for index in range(3):
            path = f"/World/robot_{index}"
            robot = UsdGeom.Xform.Define(self.stage, path)
            UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())
            base = UsdGeom.Cube.Define(self.stage, f"{path}/base")
            base.AddTranslateOp().Set(Gf.Vec3f(index * 3.0, 0.0, 0.0))
            UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
            base_mass = UsdPhysics.MassAPI.Apply(base.GetPrim())
            base_mass.CreateMassAttr(1.0)
            base_mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.1))
            fixed = UsdPhysics.FixedJoint.Define(self.stage, f"{path}/fixed")
            fixed.CreateBody1Rel().SetTargets([base.GetPath()])
            fixed.CreateLocalPos0Attr(Gf.Vec3f(index * 3.0, 0.0, 0.0))
            body = UsdGeom.Cube.Define(self.stage, f"{path}/body")
            body.AddTranslateOp().Set(Gf.Vec3f(index * 3.0, 0.0, 0.0))
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
            mass.CreateMassAttr(1.0)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.1))
            joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{path}/hinge")
            joint.CreateAxisAttr("Z")
            joint.CreateBody0Rel().SetTargets([base.GetPath()])
            joint.CreateBody1Rel().SetTargets([body.GetPath()])

        sim = await self.create_sim()
        robots = sim.create_articulation_view("/World/robot_*")
        self.assertEqual((robots.count, robots.max_dofs), (3, 1))
        selected = self.to_warp(np.array([1], dtype=np.int32), wp.int32)
        self.start_playing()
        stiffness = np.full((3, 1), 40.0, dtype=np.float32)
        damping = np.full((3, 1), 5.0, dtype=np.float32)
        # Constraint-layout rebuilds must retain inputs queued for another robot.
        from isaacsim.physics.newton import acquire_stage

        stage = acquire_stage()
        bodies = sim.create_rigid_body_view("/World/robot_*/body")
        forces = np.zeros((3, 3), dtype=np.float32)
        forces[0, 0] = 7.0
        bodies.apply_forces(self.to_warp(forces), self.to_warp(np.array([0]), wp.int32), is_global=True)
        queued_forces = stage.state_0.body_f.numpy().copy()
        robots.set_dof_stiffnesses(self.to_warp(stiffness), selected)
        robots.set_dof_dampings(self.to_warp(damping), selected)
        np.testing.assert_array_equal(stage.state_0.body_f.numpy(), queued_forces)
        targets = np.full((3, 1), 0.3, dtype=np.float32)
        robots.set_dof_position_targets(self.to_warp(targets), selected)
        self.step(100, dt=1.0 / 120.0)
        positions = robots.get_dof_positions().numpy()
        self.assertAlmostEqual(float(positions[1, 0]), 0.3, delta=0.02)
        np.testing.assert_allclose(positions[[0, 2]], 0.0, atol=1e-4)

        zero = self.to_warp(np.zeros((3, 1), dtype=np.float32))
        robots.set_dof_stiffnesses(zero, selected)
        robots.set_dof_dampings(zero, selected)
        robots.set_dof_velocities(zero, selected)
        robots.set_dof_actuation_forces(self.to_warp(np.ones((3, 1), dtype=np.float32)), selected)
        self.step(10, dt=1.0 / 120.0)
        self.assertGreater(float(robots.get_dof_velocities().numpy()[1, 0]), 0.05)

        robots.set_dof_actuation_forces(zero, selected)
        robots.set_dof_dampings(self.to_warp(damping), selected)
        robots.set_dof_velocity_targets(self.to_warp(np.full((3, 1), -0.5, dtype=np.float32)), selected)
        self.step(100, dt=1.0 / 120.0)
        self.assertLess(float(robots.get_dof_velocities().numpy()[1, 0]), -0.4)
        np.testing.assert_allclose(robots.get_dof_positions().numpy()[[0, 2]], 0.0, atol=1e-4)

    async def test_property_notification_failure_is_reported(self) -> None:
        """A failed solver update cannot be reported as a successful tensor setter."""
        from unittest.mock import patch

        from isaacsim.physics.newton import acquire_stage

        self.setup_cartpole_grid(num_envs=1)
        sim = await self.create_sim()
        robots = sim.create_articulation_view("/envs/*/cartpole")
        values = self.to_warp(np.zeros((robots.count, robots.max_dofs), dtype=np.float32))
        indices = warp_utils.arange(robots.count, device=self.DEVICE)
        with patch.object(
            acquire_stage().solver_adapter,
            "notify_joint_dof_properties_changed",
            side_effect=RuntimeError("injected property update failure"),
        ):
            with self.assertRaisesRegex(Exception, "Failed to set DOF stiffnesses"):
                robots.set_dof_stiffnesses(values, indices)
