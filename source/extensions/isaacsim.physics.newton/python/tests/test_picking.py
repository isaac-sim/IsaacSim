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

"""Verify viewport mouse picking (Shift + drag) on the Newton backend."""

import copy
from types import SimpleNamespace
from unittest.mock import Mock, patch

import carb
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.physics.newton
import newton
import numpy as np
import omni.kit.app
import omni.kit.test
import omni.timeline
import omni.usd
import warp as wp
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.physics.newton.impl.picking import NewtonPicking
from pxr import Gf, UsdGeom, UsdPhysics

_CUBE_PATH = "/World/Cube"
_CUBE_POSITION = (0.0, 0.0, 1.0)
_CUBE_SIZE = 0.2
_OVERLAY_PATH = "/World/VisualOverlay"


class TestNewtonPickingAdapter(omni.kit.test.AsyncTestCase):
    """Exercise the picking adapter against the bundled Newton implementation."""

    def _make_model(self, device: str) -> newton.Model:
        """Build a free box with zero gravity on the requested device.

        Args:
            device: Warp device on which to finalize the model.

        Returns:
            Model containing one free rigid box.
        """
        builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
        body = builder.add_link(xform=wp.transform(_CUBE_POSITION, wp.quat_identity()))
        builder.add_shape_box(body, hx=0.1, hy=0.1, hz=0.1)
        builder.add_articulation([builder.add_joint_free(body)])
        return builder.finalize(device=device)

    def test_pick_feedback_and_force_use_public_api(self) -> None:
        """Read pick points, apply a displaced spring, and release without private buffers."""
        with wp.ScopedDevice("cpu"):
            model = self._make_model("cpu")
            state = model.state()
            newton.eval_fk(model, state.joint_q, state.joint_qd, state)
            picker = NewtonPicking(model)
            self.assertIsNone(picker.get_points())
            picker.pick(state, wp.vec3(0.0, -5.0, 1.0), wp.vec3(0.0, 1.0, 0.0))
            target, grabbed = picker.get_points()
            np.testing.assert_allclose(target, grabbed, atol=1.0e-6)
            picker.update(wp.vec3(0.5, -5.0, 1.0), wp.vec3(0.0, 1.0, 0.0))
            state.clear_forces()
            picker.apply_forces(state)
            target, grabbed = picker.get_points()
            self.assertGreater(target[0], grabbed[0])
            self.assertGreater(float(np.linalg.norm(state.body_f.numpy())), 0.0)
            picker.release()
            state.clear_forces()
            picker.apply_forces(state)
            self.assertIsNone(picker.get_points())
            np.testing.assert_array_equal(state.body_f.numpy(), 0.0)

    def test_graph_captured_before_pick_observes_press_and_release(self) -> None:
        """Replay live picking buffers without recapturing on press or release."""
        if not wp.is_cuda_available():
            self.skipTest("CUDA graph capture requires a CUDA device")
        with wp.ScopedDevice("cuda:0"):
            model = self._make_model("cuda:0")
            state = model.state()
            newton.eval_fk(model, state.joint_q, state.joint_qd, state)
            picker = NewtonPicking(model)
            picker.apply_forces(state)
            with wp.ScopedCapture(force_module_load=False) as capture:
                state.clear_forces()
                picker.apply_forces(state)
            wp.capture_launch(capture.graph)
            np.testing.assert_array_equal(state.body_f.numpy(), 0.0)
            picker.pick(state, wp.vec3(0.0, -5.0, 1.0), wp.vec3(0.0, 1.0, 0.0))
            picker.update(wp.vec3(0.5, -5.0, 1.0), wp.vec3(0.0, 1.0, 0.0))
            wp.capture_launch(capture.graph)
            self.assertGreater(float(np.linalg.norm(state.body_f.numpy())), 0.0)
            picker.release()
            wp.capture_launch(capture.graph)
            np.testing.assert_array_equal(state.body_f.numpy(), 0.0)


class TestNewtonPicking(omni.kit.test.AsyncTestCase):
    """Tests for Newton mouse picking driven by raycast press, drag, and release requests."""

    async def setUp(self) -> None:
        """Create a single free-floating cube and start simulating it with Newton."""
        self._saved_cfg = copy.deepcopy(isaacsim.physics.newton.get_newton_config())
        await stage_utils.create_new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)

        # Zero gravity isolates the picking force from free fall.
        scene = UsdPhysics.Scene.Define(stage, "/PhysicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
        scene.CreateGravityMagnitudeAttr(0.0)

        cube = UsdGeom.Cube.Define(stage, _CUBE_PATH)
        cube.GetSizeAttr().Set(_CUBE_SIZE)
        cube.AddTranslateOp().Set(Gf.Vec3d(*_CUBE_POSITION))
        prim = cube.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(1.0)

        # Visual-only box (no collision) between the test rays' origin and the cube, like a debug overlay.
        overlay = UsdGeom.Cube.Define(stage, _OVERLAY_PATH)
        overlay.GetSizeAttr().Set(0.5)
        overlay.AddTranslateOp().Set(Gf.Vec3d(_CUBE_POSITION[0], -1.0, _CUBE_POSITION[2]))

        self.assertTrue(SimulationManager.switch_physics_engine("newton"), "Failed to switch to Newton")
        await omni.kit.app.get_app().next_update_async()

        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.play()
        await self._step(5)

        self.newton_stage = isaacsim.physics.newton.acquire_stage()
        self.interaction = isaacsim.physics.newton.acquire_interaction()
        self.assertIsNotNone(self.interaction)
        self.assertIsNone(self.interaction._picker, "Simulation alone must not allocate picking resources")
        self.body_index = list(self.newton_stage.model.body_label).index(_CUBE_PATH)

    async def tearDown(self) -> None:
        """Release any active pick and close the stage."""
        self.interaction.handle_raycast(None, None, False)
        self.timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        await omni.usd.get_context().close_stage_async()
        if self._saved_cfg is not None:
            isaacsim.physics.newton.configure_newton(self._saved_cfg)

    async def _step(self, num_frames: int) -> None:
        """Advance the app by a number of frames.

        Args:
            num_frames: Number of app updates to run.
        """
        for _ in range(num_frames):
            await omni.kit.app.get_app().next_update_async()

    def _cube_position(self) -> tuple[float, float, float]:
        """Read the simulated cube position from the Newton state.

        Returns:
            Cube world position in meters.
        """
        body_q = self.newton_stage.state_0.body_q.numpy()[self.body_index]
        return float(body_q[0]), float(body_q[1]), float(body_q[2])

    async def test_drag_moves_picked_body(self) -> None:
        """A press on the cube grabs it, dragging pulls it along, and releasing lets go."""
        x, _, z = _CUBE_POSITION
        direction = carb.Float3(0.0, 1.0, 0.0)

        self.interaction.handle_raycast(carb.Float3(x, -5.0, z), direction, True)
        self.assertTrue(self.interaction.get_pick_points() is not None, "Ray through the cube should pick it")

        # Slide the cursor ray 1 m along +X; the cube must follow.
        self.interaction.handle_raycast(carb.Float3(x + 1.0, -5.0, z), direction, True)
        await self._step(60)
        moved_x = self._cube_position()[0]
        self.assertGreater(moved_x, x + 0.3, f"Picked cube should be dragged toward +X, got x={moved_x}")

        self.interaction.handle_raycast(None, None, False)
        self.assertFalse(self.interaction.get_pick_points() is not None, "Releasing input should drop the pick")

    async def test_pick_points_follow_grab(self) -> None:
        """Pick points report the grabbed surface point and the cursor target for viewport feedback."""
        x, _, z = _CUBE_POSITION
        direction = carb.Float3(0.0, 1.0, 0.0)
        self.assertIsNone(self.interaction.get_pick_points(), "No pick should report no points")

        self.interaction.handle_raycast(carb.Float3(x, -5.0, z), direction, True)
        target, grabbed = self.interaction.get_pick_points()
        front_face = (x, -0.5 * _CUBE_SIZE, z)
        for actual in (target, grabbed):
            for axis in range(3):
                self.assertAlmostEqual(actual[axis], front_face[axis], delta=1.0e-3)

        self.interaction.handle_raycast(carb.Float3(x + 1.0, -5.0, z), direction, True)
        await self._step(30)
        target, grabbed = self.interaction.get_pick_points()
        self.assertGreater(target[0], x + 0.9, "Target should follow the cursor ray")
        self.assertGreater(grabbed[0], x + 0.5, "Grabbed point should move with the body toward the target")

        self.interaction.handle_raycast(None, None, False)
        self.assertIsNone(self.interaction.get_pick_points(), "Release should clear the points")

    async def test_visual_only_shape_does_not_block_pick(self) -> None:
        """A non-colliding shape in front of the cube is ignored, matching PhysX picking."""
        self.assertIn(_OVERLAY_PATH, list(self.newton_stage.model.shape_label), "Overlay should load as a shape")
        x, _, z = _CUBE_POSITION

        self.interaction.handle_raycast(carb.Float3(x, -5.0, z), carb.Float3(0.0, 1.0, 0.0), True)
        self.assertTrue(self.interaction.get_pick_points() is not None, "Ray through the overlay should reach the cube")
        self.assertEqual(self.interaction._picker._picking.pick_body, self.body_index)

    async def test_press_on_empty_space_does_not_pick(self) -> None:
        """A press that misses must not grab a body the cursor is later dragged across."""
        x, _, z = _CUBE_POSITION
        direction = carb.Float3(0.0, 1.0, 0.0)

        self.interaction.handle_raycast(carb.Float3(x, -5.0, z + 2.0), direction, True)
        self.assertFalse(self.interaction.get_pick_points() is not None, "Ray above the cube should not pick it")

        self.interaction.handle_raycast(carb.Float3(x, -5.0, z), direction, True)
        self.assertFalse(self.interaction.get_pick_points() is not None, "Dragging over the cube should not pick it")

        await self._step(30)
        start_x, _, start_z = self._cube_position()
        self.assertAlmostEqual(start_x, x, delta=1.0e-3)
        self.assertAlmostEqual(start_z, z, delta=1.0e-3)

    async def test_pause_cancels_pick_without_viewport(self) -> None:
        """A backend API pick cannot resume pulling after a timeline pause."""
        origin = carb.Float3(0.0, -5.0, 1.0)
        direction = carb.Float3(0.0, 1.0, 0.0)
        self.assertTrue(self.interaction.handle_raycast(origin, direction, True))
        self.assertIsNotNone(self.interaction.get_pick_points())
        self.timeline.pause()
        await self._step(1)
        self.assertFalse(self.interaction.has_input)
        self.assertIsNone(self.interaction.get_pick_points())
        self.assertFalse(self.interaction.handle_raycast(origin, direction, True))
        self.timeline.play()
        await self._step(2)
        self.assertIsNone(self.interaction.get_pick_points())

    async def test_late_pick_recaptures_graph_and_release_stops_force(self) -> None:
        """First use adds picking to an already captured graph for odd and even substeps."""
        if not self.newton_stage.device.is_cuda:
            self.skipTest("CUDA graph capture requires a CUDA device")
        stage = self.newton_stage
        self.timeline.pause()
        await self._step(1)
        stage.playing = True
        stage.cfg.use_cuda_graph = True
        for substeps in (1, 2, 3):
            with self.subTest(substeps=substeps):
                self.interaction.reset()
                stage.cfg.num_substeps = substeps
                for _ in range(3):
                    stage.step_sim(1.0 / 60.0)
                self.assertIsNotNone(stage.graph)
                x, y, z = self._cube_position()
                origin = carb.Float3(x, y - 5.0, z)
                direction = carb.Float3(0.0, 1.0, 0.0)
                self.assertTrue(self.interaction.handle_raycast(origin, direction, True))
                self.assertIsNotNone(self.interaction.get_pick_points())
                self.assertIsNone(stage.graph, "First pick must invalidate the graph captured without forces")
                self.interaction.handle_raycast(carb.Float3(x + 0.5, y - 5.0, z), direction, True)
                pinned_state = stage.state_0
                for _ in range(30):
                    stage.step_sim(1.0 / 60.0)
                self.assertGreater(self._cube_position()[0], x + 0.2)
                self.assertIs(stage.state_0, pinned_state)
                graph = stage.graph
                self.interaction.cancel()
                stage.state_0.body_qd.zero_()
                stage.state_0.joint_qd.zero_()
                position = self._cube_position()
                for _ in range(5):
                    stage.step_sim(1.0 / 60.0)
                self.assertIs(stage.graph, graph, "Release must keep captured picking buffers alive")
                for actual, expected in zip(self._cube_position(), position):
                    self.assertAlmostEqual(actual, expected, delta=1.0e-3)

    async def test_model_reinitialization_discards_pick_and_graph(self) -> None:
        """Changing configuration invalidates a pick even if the provider is retained."""
        self.interaction.handle_raycast(carb.Float3(0.0, -5.0, 1.0), carb.Float3(0.0, 1.0, 0.0), True)
        self.assertIsNotNone(self.interaction.get_pick_points())
        isaacsim.physics.newton.configure_newton(copy.deepcopy(self.newton_stage.cfg))
        self.assertFalse(self.interaction.has_input)
        self.assertIsNone(self.interaction._picker)
        self.assertIsNone(self.newton_stage.graph)
        await self._step(3)
        self.assertIs(self.interaction, isaacsim.physics.newton.acquire_interaction())
        self.assertIsNone(self.interaction.get_pick_points())


class TestNewtonInteraction(omni.kit.test.AsyncTestCase):
    """Verify lazy allocation, units, and lifecycle without a viewport or solver."""

    def setUp(self) -> None:
        """Create a runtime stub and a controllable picking adapter."""
        self.stage = SimpleNamespace(
            initialized=True, playing=True, model=object(), state_0=object(), scene_scale=100.0, graph=object()
        )
        self.interaction = isaacsim.physics.newton.NewtonInteraction(self.stage)
        self.factory_patch = patch("isaacsim.physics.newton.impl.picking.NewtonPicking")
        self.factory = self.factory_patch.start()
        self.picker = self.factory.return_value
        self.picker.get_points.return_value = ((1.0, 2.0, 3.0), (4.0, 5.0, 6.0))
        self.origin = carb.Float3(100.0, 200.0, 300.0)
        self.direction = carb.Float3(0.0, 0.0, 2.0)

    def tearDown(self) -> None:
        """Restore the real picking adapter."""
        self.factory_patch.stop()

    def test_lazy_allocation_and_unit_conversion(self) -> None:
        """Idle stepping allocates nothing; first input normalizes and converts the ray."""
        self.interaction.apply_forces(self.stage.state_0)
        self.interaction.cancel()
        self.factory.assert_not_called()
        self.assertTrue(self.interaction.handle_raycast(self.origin, self.direction, True))
        self.factory.assert_called_once_with(self.stage.model)
        self.assertIsNone(self.stage.graph)
        state, origin, direction = self.picker.pick.call_args.args
        self.assertIs(state, self.stage.state_0)
        self.assertEqual(tuple(origin), (1.0, 2.0, 3.0))
        self.assertEqual(tuple(direction), (0.0, 0.0, 1.0))
        self.assertEqual(self.interaction.get_pick_points(), ((100.0, 200.0, 300.0), (400.0, 500.0, 600.0)))

    def test_release_preserves_graph_and_reuses_buffers(self) -> None:
        """Release changes picker buffers while subsequent presses reuse captured storage."""
        self.interaction.handle_raycast(self.origin, self.direction, True)
        graph = self.stage.graph = object()
        self.interaction.handle_raycast(None, None, False)
        self.assertFalse(self.interaction.has_input)
        self.picker.release.assert_called_once()
        self.assertIs(self.stage.graph, graph)
        next_state = object()
        self.interaction.apply_forces(next_state)
        self.picker.apply_forces.assert_called_once_with(next_state)
        self.interaction.handle_raycast(self.origin, self.direction, True)
        self.factory.assert_called_once()
        self.assertIs(self.stage.graph, graph)

    def test_reset_discards_model_bound_resources(self) -> None:
        """Reinitialization cancels input, drops capture, and binds the next model on demand."""
        self.interaction.handle_raycast(self.origin, self.direction, True)
        self.stage.graph = object()
        self.interaction.reset()
        self.assertIsNone(self.stage.graph)
        self.assertFalse(self.interaction.has_input)
        self.assertIsNone(self.interaction.get_pick_points())
        self.stage.model = object()
        self.stage.state_0 = object()
        self.interaction.handle_raycast(self.origin, self.direction, True)
        self.assertEqual(self.factory.call_count, 2)
        self.factory.assert_called_with(self.stage.model)
        self.assertIs(self.picker.pick.call_args.args[0], self.stage.state_0)

    def test_invalid_rays_do_not_allocate_or_start_input(self) -> None:
        """Malformed legacy vectors and non-finite or zero rays are rejected at the boundary."""
        for origin, direction in (
            (1.0, 2.0),
            (None, None),
            (self.origin, carb.Float3(0.0, 0.0, 0.0)),
            (carb.Float3(float("nan"), 0.0, 0.0), self.direction),
        ):
            self.assertFalse(self.interaction.handle_raycast(origin, direction, True))
            self.assertFalse(self.interaction.has_input)
        self.factory.assert_not_called()

    def test_backend_pause_and_stop_cancel_without_ui(self) -> None:
        """Stage-update callbacks release a registry-driven pick even without UI state."""
        from isaacsim.physics.newton.impl.stage_update_functions import NewtonStageUpdateFunctions

        self.stage.interaction = self.interaction
        callbacks = NewtonStageUpdateFunctions(self.stage)
        self.interaction.handle_raycast(self.origin, self.direction, True)
        self.assertTrue(callbacks.on_pause())
        self.assertFalse(self.interaction.has_input)
        self.picker.release.assert_called_once()
        callbacks.on_resume(0.0)
        self.interaction.handle_raycast(self.origin, self.direction, True)
        with patch("isaacsim.physics.newton.impl.stage_update_functions.carb_config.reset_on_stop", return_value=False):
            self.assertTrue(callbacks.on_reset())
        self.assertFalse(self.interaction.has_input)
        self.assertEqual(self.picker.release.call_count, 2)

    def test_registry_and_stage_update_share_interaction_provider(self) -> None:
        """Both physics callback slots dispatch to the same provider exposed to tools."""
        from isaacsim.physics.newton.impl.register_simulation import NewtonSimulationRegistry

        self.stage.interaction = self.interaction
        simulation = SimpleNamespace(
            simulation_fns=SimpleNamespace(), stage_update_fns=SimpleNamespace(), interaction_fns=SimpleNamespace()
        )
        physics = Mock()
        physics.register_simulation.return_value = 42
        with (
            patch("omni.physics.core.Simulation", return_value=simulation),
            patch("omni.physics.core.get_physics_interface", return_value=physics),
            patch("omni.physics.core.k_invalid_simulation_id", 0),
        ):
            registry = NewtonSimulationRegistry()
            self.assertEqual(registry.register_newton(self.stage), 42)
        self.assertEqual(simulation.interaction_fns.handle_raycast, self.interaction.handle_raycast)
        self.assertEqual(simulation.stage_update_fns.handle_raycast, self.interaction.handle_raycast)
