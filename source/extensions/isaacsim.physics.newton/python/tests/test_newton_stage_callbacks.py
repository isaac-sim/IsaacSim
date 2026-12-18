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

"""Verify pre-solver callback ordering, contact edits, and CUDA graph replay."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock, patch

import carb
import mujoco
import newton
import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.physics.newton import MuJoCoSolverConfig, NewtonConfig, NewtonStage
from isaacsim.physics.newton.impl.interface import NewtonPhysicsInterface
from isaacsim.physics.newton.impl.utils import create_solver_adapter


@wp.kernel
def _edit_contact_materials(
    count: wp.array(dtype=wp.int32),
    stiffness: wp.array(dtype=wp.float32),
    damping: wp.array(dtype=wp.float32),
    parameters: wp.array(dtype=wp.float32),
    calls: wp.array(dtype=wp.int32),
) -> None:
    i = wp.tid()
    if i == 0:
        calls[0] += 1
    if i < count[0]:
        stiffness[i] = parameters[0]
        damping[i] = parameters[1]


class TestNewtonStageCallbacks(omni.kit.test.AsyncTestCase):
    """Exercise callbacks with mocked ordering and real MuJoCo Warp contacts."""

    async def setUp(self) -> None:
        """Save the graph setting modified by stage construction."""
        self._graph_setting = carb.settings.get_settings().get(
            "/exts/isaacsim.physics.newton/capture_graph_physics_step"
        )
        self._stages = []

    async def tearDown(self) -> None:
        """Release timeline subscriptions and restore the graph setting."""
        for stage in self._stages:
            stage.timeline_event_sub = None
        carb.settings.get_settings().set(
            "/exts/isaacsim.physics.newton/capture_graph_physics_step", self._graph_setting
        )

    def _make_stage(self, substeps: int = 1, graph: bool = False, device: str = "cpu") -> NewtonStage:
        """Construct a stage whose solver inputs can be supplied by each test.

        Args:
            substeps: Number of solver substeps per physics step.
            graph: Whether to capture the physics step.
            device: Warp device for the stage.

        Returns:
            Initialized stage with mocked solver inputs.
        """
        stage = NewtonStage(NewtonConfig(num_substeps=substeps, use_cuda_graph=graph), device=device)
        self._stages.append(stage)
        stage.initialized = True
        stage.playing = True
        stage.model = SimpleNamespace(joint_q=None, joint_qd=None)
        stage.state_0, stage.state_1 = Mock(), Mock()
        stage.control = object()
        stage.solver_adapter = Mock()
        stage.solver_adapter.contacts = object()
        stage.solver_adapter.collision_pipeline = Mock()
        stage.solver_adapter.prepare_contacts.side_effect = lambda state: (
            stage.solver_adapter.collision_pipeline.collide(state, stage.solver_adapter.contacts)
            or stage.solver_adapter.contacts
        )
        stage.solver_adapter.collision_pipeline.collide.return_value = None
        stage.solver = Mock()
        stage.interaction = Mock()
        return stage

    async def test_callbacks_run_between_collision_and_each_solver_substep(self) -> None:
        """Pass current state and substep dt in priority order, preserving registration order for ties."""
        for substeps in (1, 2, 3):
            stage = self._make_stage(substeps)
            interface = NewtonPhysicsInterface(stage)
            first, second = stage.state_0, stage.state_1
            events = Mock()
            events.attach_mock(stage.solver_adapter.collision_pipeline.collide, "collide")
            events.attach_mock(stage.interaction.apply_forces, "forces")
            events.attach_mock(stage.solver.step, "solve")
            callback = Mock()
            later_callback = Mock()
            priority_callback = Mock()
            events.attach_mock(callback, "callback")
            events.attach_mock(later_callback, "later_callback")
            events.attach_mock(priority_callback, "priority_callback")
            interface.subscribe_pre_solver_events(callback)
            interface.subscribe_pre_solver_events(later_callback)
            interface.subscribe_pre_solver_events(priority_callback, order=-1)
            post_step = Mock()
            events.attach_mock(post_step, "post_step")
            interface.subscribe_physics_step_events(post_step)
            stage.step_sim(0.06)
            self.assertEqual(
                [call[0] for call in events.mock_calls],
                ["collide"]
                + ["forces", "priority_callback", "callback", "later_callback", "solve"] * substeps
                + ["post_step"],
            )
            for i, call in enumerate(callback.call_args_list):
                self.assertEqual(
                    call.args[:4],
                    (stage.model, first if i % 2 == 0 else second, stage.control, stage.solver_adapter.contacts),
                )
                self.assertAlmostEqual(call.args[4], 0.06 / substeps)
            self.assertIs(stage.state_0, first)
            post_step.assert_called_once_with(0.06)

    async def test_callback_receives_solver_contact_policy(self) -> None:
        """Pass None when the adapter selects solver-owned internal contacts."""
        stage = self._make_stage()
        interface = NewtonPhysicsInterface(stage)
        stage.solver_adapter.prepare_contacts.side_effect = None
        stage.solver_adapter.prepare_contacts.return_value = None
        callback = Mock()
        interface.subscribe_pre_solver_events(callback)
        stage.step_sim(0.01)
        self.assertIsNone(callback.call_args.args[3])
        self.assertIsNone(stage.solver.step.call_args.args[3])

    async def test_callback_registration_lifecycle(self) -> None:
        """Invalidate cached work and keep registrations through model reset."""
        stage = self._make_stage()
        interface = NewtonPhysicsInterface(stage)
        stage.graph = object()
        stage._kernels_compiled = True
        callback = Mock()
        callback_id = interface.subscribe_pre_solver_events(callback)
        self.assertIsNone(stage.graph)
        self.assertFalse(stage._kernels_compiled)
        stage.init()
        stage.callbacks.notify_pre_solver(None, None, 0.01)
        callback.assert_called_once_with(stage.model, None, stage.control, None, 0.01)
        stage.graph = object()
        interface.unsubscribe_pre_solver_events(callback_id)
        self.assertIsNone(stage.graph)
        interface.unsubscribe_pre_solver_events(callback_id)
        with self.assertRaises(TypeError):
            interface.subscribe_pre_solver_events(None)

    async def test_failed_capture_is_not_replayed(self) -> None:
        """Propagate callback failures without caching an incomplete graph."""
        stage = self._make_stage()
        interface = NewtonPhysicsInterface(stage)
        stage.cfg.use_cuda_graph = True
        stage.device = SimpleNamespace(is_cuda=True)
        callback_id = interface.subscribe_pre_solver_events(Mock(side_effect=ValueError("Callback failed")))
        stage._kernels_compiled = True
        with (
            patch("isaacsim.physics.newton.impl.newton_stage.wp.capture_begin"),
            patch("isaacsim.physics.newton.impl.newton_stage.wp.capture_end") as capture_end,
            patch("isaacsim.physics.newton.impl.newton_stage.wp.capture_launch") as capture_launch,
        ):
            with self.assertRaisesRegex(ValueError, "Callback failed"):
                stage.step_sim(0.01)
            capture_end.assert_called_once()
            capture_launch.assert_not_called()
            self.assertIsNone(stage.graph)
        interface.unsubscribe_pre_solver_events(callback_id)
        stage.cfg.use_cuda_graph = False
        stage.step_sim(0.01)
        stage.solver.step.assert_called_once()

    async def test_callback_failure_preserves_state_buffer_and_retries_warmup(self) -> None:
        """Keep tensor-view pointers valid when a callback aborts the second substep."""
        stage = self._make_stage(substeps=3)
        interface = NewtonPhysicsInterface(stage)
        stage.cfg.use_cuda_graph = True
        stage.device = SimpleNamespace(is_cuda=True)
        pinned_state = stage.state_0
        callback_id = interface.subscribe_pre_solver_events(Mock(side_effect=[None, ValueError("Callback failed")]))
        with self.assertRaisesRegex(ValueError, "Callback failed"):
            stage.step_sim(0.01)
        self.assertIs(stage.state_0, pinned_state)
        self.assertFalse(stage._kernels_compiled)
        self.assertIsNone(stage.graph)
        interface.unsubscribe_pre_solver_events(callback_id)
        stage.step_sim(0.01)
        self.assertTrue(stage._kernels_compiled)
        self.assertIs(stage.state_0, pinned_state)

    def _make_contact_stage(self, substeps: int, graph: bool, cone: str) -> NewtonStage:
        """Build a sphere penetrating a plane with external MuJoCo Warp contacts.

        Args:
            substeps: Number of solver substeps per physics step.
            graph: Whether to capture the physics step.
            cone: Contact friction cone representation.

        Returns:
            Initialized stage backed by MuJoCo Warp on CUDA.
        """
        stage = self._make_stage(substeps, graph, "cuda:0")
        stage.cfg.solver_cfg = MuJoCoSolverConfig(nconmax=16, njmax=32, use_mujoco_contacts=False, cone=cone)
        stage.solver_adapter = create_solver_adapter(stage.cfg)
        builder = newton.ModelBuilder()
        stage.solver_adapter.register_custom_attributes(builder)
        body = builder.add_link(xform=wp.transform((0.0, 0.0, 0.49), wp.quat_identity()))
        builder.add_shape_sphere(body, radius=0.5)
        builder.add_articulation([builder.add_joint_free(body)])
        builder.add_ground_plane()
        stage.model = builder.finalize("cuda:0")
        stage.solver_adapter.bind_model(stage.model)
        stage.solver_adapter.collision_pipeline = newton.CollisionPipeline(stage.model, rigid_contact_max=16)
        stage.solver_adapter.contacts = newton.Contacts(16, 0, device="cuda:0", per_contact_shape_properties=True)
        stage.state_0 = stage.model.state()
        stage.state_1 = stage.model.state()
        stage.control = stage.model.control()
        stage.solver = super(type(stage.solver_adapter), stage.solver_adapter).initialize_solver()
        return stage

    async def test_contact_materials_reach_solver_with_substeps_and_graph_replay(self) -> None:
        """Consume edited stiffness/damping and replay kernels, including late registration/removal."""
        if not wp.is_cuda_available():
            self.skipTest("CUDA graph capture requires a CUDA device")
        for cone in ("pyramidal", "elliptic"):
            for substeps in (1, 2, 3):
                for graph in (False, True):
                    with self.subTest(substeps=substeps, graph=graph, cone=cone), wp.ScopedDevice("cuda:0"):
                        stage = self._make_contact_stage(substeps, graph, cone)
                        interface = NewtonPhysicsInterface(stage)
                        parameters = wp.array([1000.0, 20.0], dtype=wp.float32)
                        calls = wp.zeros(1, dtype=wp.int32)
                        python_calls = []

                        def callback(
                            model: newton.Model,
                            state: newton.State,
                            control: newton.Control,
                            contacts: newton.Contacts,
                            dt: float,
                        ) -> None:
                            python_calls.append(state)
                            wp.launch(
                                _edit_contact_materials,
                                dim=contacts.rigid_contact_max,
                                inputs=[
                                    contacts.rigid_contact_count,
                                    contacts.rigid_contact_stiffness,
                                    contacts.rigid_contact_damping,
                                    parameters,
                                    calls,
                                ],
                            )

                        # Capture first without the callback, then register it on the live stage.
                        for _ in range(3):
                            stage.step_sim(1.0e-4)
                        callback_id = interface.subscribe_pre_solver_events(callback)
                        self.assertIsNone(stage.graph)
                        pinned_state = stage.state_0
                        for frame in range(4):
                            # Change device inputs even during replay; Python is not called on replay.
                            stiffness, damping = 1000.0 + 100.0 * frame, 20.0 + frame
                            parameters.assign(np.array([stiffness, damping], dtype=np.float32))
                            stage.step_sim(1.0e-4)
                            self.assertIs(stage.state_0, pinned_state)
                            self.assertEqual(int(calls.numpy()[0]), (frame + 1) * substeps)
                            self.assertGreater(int(stage.solver_adapter.contacts.rigid_contact_count.numpy()[0]), 0)
                            self.assertGreater(int(stage.solver.mjw_data.nacon.numpy()[0]), 0)
                            contact = stage.solver.mjw_data.contact
                            impedance = float(contact.solimp.numpy()[0, 1])
                            mj_model = stage.solver.mj_model
                            bodies = mj_model.geom_bodyid[contact.geom.numpy()[0]]
                            inverse_weight = float(mj_model.body_invweight0[bodies, 0].sum())
                            gain_factor = inverse_weight * (1.0 - impedance)
                            dimension = int(contact.dim.numpy()[0])
                            if mj_model.opt.cone == mujoco.mjtCone.mjCONE_PYRAMIDAL and dimension > 1:
                                friction_squared = float(contact.friction.numpy()[0, 0]) ** 2
                                gain_factor *= (
                                    friction_squared
                                    * (1.0 + friction_squared)
                                    / (float(mj_model.opt.impratio) * (dimension - 1))
                                )
                            # Convert force-based Newton gains to MuJoCo's mass-normalized gains.
                            time_constant = 2.0 / (damping * gain_factor)
                            damping_ratio = np.sqrt(1.0 / (time_constant**2 * stiffness * gain_factor))
                            np.testing.assert_allclose(
                                contact.solref.numpy()[0], [time_constant, damping_ratio], rtol=1.0e-5
                            )
                        self.assertEqual(len(python_calls), (2 if graph else 4) * substeps)
                        interface.unsubscribe_pre_solver_events(callback_id)
                        self.assertIsNone(stage.graph)
                        for _ in range(2):
                            stage.step_sim(1.0e-4)
                        self.assertEqual(int(calls.numpy()[0]), 4 * substeps)
