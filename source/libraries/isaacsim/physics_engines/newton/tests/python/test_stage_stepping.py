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

"""Exercise frame timing, graph replay, force lifetime and collision configuration."""

from __future__ import annotations

import gc
import sys
import threading
from collections.abc import Callable
from unittest.mock import patch

import newton
import numpy as np
import pytest
import warp as wp
from isaacsim.physics_engines.newton import CollisionConfig, NewtonConfig, NewtonStage
from isaacsim.physics_engines.newton.impl.newton_config import NewtonSolverOutputConfig
from isaacsim.physics_engines.newton.impl.solver_adapter import create_solver_adapter
from isaacsim.physics_engines.newton.impl.solver_config import (
    FeatherstoneSolverConfig,
    MuJoCoSolverConfig,
    SolverConfig,
    XPBDSolverConfig,
)


def make_stage(
    device: str,
    substeps: int,
    graph: bool,
    solver_config: SolverConfig | None = None,
    *,
    with_spring: bool = False,
    solver_outputs: NewtonSolverOutputConfig | None = None,
    overlapping_shapes: bool = False,
) -> NewtonStage:
    """Build a free body with real solver state and optional spring particles.

    Args:
        device: Warp simulation device.
        substeps: Solver steps per physics callback.
        graph: Whether CUDA graph execution is enabled.
        solver_config: Solver settings, or None to select XPBD.
        with_spring: Whether to add a stretched spring with one movable particle.
        solver_outputs: Optional solver outputs to allocate, or None for the configuration default.
        overlapping_shapes: Whether to add a second box that overlaps the first.

    Returns:
        Initialized stage with no USD import dependency.
    """
    config_kwargs = {}
    if solver_outputs is not None:
        config_kwargs["solver_outputs"] = solver_outputs

    stage = NewtonStage(
        NewtonConfig(
            num_substeps=substeps,
            use_cuda_graph=graph,
            solver=solver_config or XPBDSolverConfig(),
            **config_kwargs,
        )
    )

    with wp.ScopedDevice(device):
        builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
        stage._solver_adapter = create_solver_adapter(stage.config.solver, newton.solvers)
        stage._solver_adapter.prepare_import(builder)
        inertia = wp.mat33(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
        body = builder.add_body(mass=1.0, inertia=inertia)
        builder.add_shape_box(body, hx=0.1, hy=0.1, hz=0.1, cfg=newton.ModelBuilder.ShapeConfig(density=0.0))
        if overlapping_shapes:
            other = builder.add_body(
                xform=wp.transform((0.05, 0.0, 0.0), wp.quat_identity()),
                mass=1.0,
                inertia=inertia,
            )
            builder.add_shape_box(other, hx=0.1, hy=0.1, hz=0.1, cfg=newton.ModelBuilder.ShapeConfig(density=0.0))
        if with_spring:
            builder.add_particle((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), mass=0.0, radius=0.01)
            builder.add_particle((2.0, 0.0, 1.0), (0.0, 0.0, 0.0), mass=1.0, radius=0.01)
            builder.add_spring(0, 1, ke=100.0, kd=0.0, control=0.0)
            builder.spring_rest_length[0] = 1.0
        stage._solver_adapter.prepare_builder(builder)
        stage._model = builder.finalize()
        stage._collision_pipeline = stage._build_collision_pipeline()
        stage._solver = stage._solver_adapter.initialize_solver(stage._model, stage._collision_pipeline)
        required = stage._solver_adapter.required_contact_capacity()
        if required > stage._collision_pipeline.rigid_contact_max:
            stage._collision_pipeline = stage._build_collision_pipeline(rigid_contact_max=required)
        stage._contacts = stage._collision_pipeline.contacts()
        stage._state_0 = stage._model.state()
        stage._state_1 = stage._model.state()
        stage._control = stage._model.control()
        stage._solver_is_maximal = stage._solver_adapter.is_maximal
        stage._solver_observables = stage._solver_adapter.allocate_observables(
            stage.config.solver_outputs, stage._contacts
        )
        stage._initialized = True
    return stage


@pytest.mark.parametrize("substeps", [1, 2, 3, 4])
@pytest.mark.parametrize("device,graph", [("cpu", False), ("cpu", True), ("cuda:0", False), ("cuda:0", True)])
def test_substeps_preserve_time_buffers_and_forces(device: str, graph: bool, substeps: int) -> None:
    """Advance full frame time and consume forces once while retaining tensor buffers.

    Args:
        device: Warp simulation device.
        graph: Whether CUDA graph execution is enabled.
        substeps: Solver steps per physics callback.
    """
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    stage = make_stage(device, substeps, graph)
    current, scratch = stage.state_0, stage.state_1
    calls = []
    stage.subscribe_step_event(True, 0, lambda dt, ctx: calls.append("pre"))
    stage.subscribe_step_event(False, 0, lambda dt, ctx: calls.append("post"))
    for frame in range(4):
        current.body_f.assign(np.array([[1, 0, 0, 0, 0, 0]], dtype=np.float32))
        stage.simulate_asynchronously(0.01, frame * 0.01)
        assert not stage.last_step_failed
        assert stage.state_0 is current and stage.state_1 is scratch
    np.testing.assert_allclose(current.body_qd.numpy()[0, 0], 0.04, atol=3e-5)
    assert calls == ["pre", "post"] * 4
    assert stage.step_count == 4
    if graph:
        assert stage._graph is not None
    assert not current.body_f.numpy().any() and not scratch.body_f.numpy().any()
    # A tensor velocity write must be observed by a replayed graph.
    current.body_qd.assign(np.array([[1, 0, 0, 0, 0, 0]], dtype=np.float32))
    before = current.body_q.numpy()[0, 0]
    stage.simulate_asynchronously(0.01, 0.04)
    np.testing.assert_allclose(current.body_q.numpy()[0, 0] - before, 0.01, atol=3e-5)


def test_subscription_churn_during_steps_keeps_every_dispatch() -> None:
    """Step and notify every subscriber while another thread subscribes and unsubscribes."""
    stage = make_stage("cpu", 1, False)
    # Enough subscribers that each dispatch spans many thread switches.
    counts = [0] * 2048

    def make_callback(index: int) -> Callable[[float, object], None]:
        """Make a step subscriber that counts its calls in one slot."""

        def callback(dt: float, ctx: object) -> None:
            """Count one call."""
            counts[index] += 1

        return callback

    for index in range(len(counts)):
        stage.subscribe_step_event(index % 2 == 0, index, make_callback(index))

    stop = threading.Event()
    churn_errors: list[BaseException] = []

    def churn() -> None:
        """Add and remove batches of subscribers until stopped, so the count differs from the start of a dispatch."""
        try:
            while not stop.is_set():
                added = [stage.subscribe_step_event(True, 0, lambda dt, ctx: None) for _ in range(8)]
                for subscription_id in added:
                    stage.unsubscribe_step_event(subscription_id)
        except BaseException as exc:
            churn_errors.append(exc)

    frames = 200
    previous_interval = sys.getswitchinterval()
    # Switch threads every few bytecodes so the churn lands inside each dispatch.
    sys.setswitchinterval(1e-6)
    worker = threading.Thread(target=churn, daemon=True)
    try:
        worker.start()
        for frame in range(frames):
            stage.simulate_asynchronously(0.01, frame * 0.01)
    finally:
        stop.set()
        worker.join(timeout=10.0)
        sys.setswitchinterval(previous_interval)
    assert not worker.is_alive()
    assert not churn_errors
    assert counts == [frames] * len(counts)
    assert stage.step_count == frames


def test_subscriber_may_change_subscriptions_during_dispatch() -> None:
    """Let a step subscriber unsubscribe itself and subscribe another, which first runs on the next step.

    Newton allows this beyond the physics manager's contract, which forbids it from inside a step callback.
    """
    stage = make_stage("cpu", 1, False)
    # Compile the solver before the timed steps, so the bound measures dispatch only.
    stage.simulate_asynchronously(0.01, 0.0)
    calls: list[str] = []
    first_id = 0

    def replace_self(dt: float, ctx: object) -> None:
        """Unsubscribe this subscriber and subscribe another."""
        calls.append("first")
        stage.unsubscribe_step_event(first_id)
        stage.subscribe_step_event(True, 0, lambda dt, ctx: calls.append("second"))

    first_id = stage.subscribe_step_event(True, 0, replace_self)
    # A subscriber that re-enters subscription must not block the step thread.
    worker = threading.Thread(
        target=lambda: [stage.simulate_asynchronously(0.01, frame * 0.01) for frame in range(1, 3)], daemon=True
    )
    worker.start()
    worker.join(timeout=30.0)
    assert not worker.is_alive()
    assert calls == ["first", "second"]


def test_subscription_handle_collected_during_dispatch_does_not_deadlock() -> None:
    """Let a garbage collection during a step run a finalizer that unsubscribes, without blocking the step thread."""
    stage = make_stage("cpu", 1, False)
    # Compile the solver before the timed step, so the bound measures dispatch only.
    stage.simulate_asynchronously(0.01, 0.0)
    lock_held_in_finalizer: list[bool] = []

    class Handle:
        """Hold one step subscription in a reference cycle and unsubscribe when destroyed, as manager handles do.

        Args:
            subscription_id: Step subscription to remove when the handle is destroyed.
        """

        def __init__(self, subscription_id: int) -> None:
            self.subscription_id = subscription_id
            # Only the cyclic collector frees a handle in a reference cycle.
            self.cycle = self

        def __del__(self) -> None:
            """Record whether the subscriber lock is held, then unsubscribe."""
            lock = stage._subscriber_lock
            # A reentrant lock reports its owner; a plain lock (a mutation of the fix) reports any holder.
            is_owned = getattr(lock, "_is_owned", None)
            lock_held_in_finalizer.append(is_owned() if is_owned is not None else lock.locked())
            stage.unsubscribe_step_event(self.subscription_id)

    class CollectingSubscribers(dict):
        """Collect garbage when a step reads the subscribers, as an automatic collection at that point would."""

        def values(self):  # type: ignore[override]
            """Collect garbage, then return the subscribers.

            Returns:
                View of the subscriber entries.
            """
            gc.collect()
            return super().values()

    gc_was_enabled = gc.isenabled()
    # Keep an automatic collection from freeing the handle before the step reads the subscribers.
    gc.disable()
    try:
        stage._step_subscribers = CollectingSubscribers(stage._step_subscribers)
        Handle(stage.subscribe_step_event(True, 0, lambda dt, ctx: None))
        worker = threading.Thread(target=stage.simulate_asynchronously, args=(0.01, 0.01), daemon=True)
        worker.start()
        worker.join(timeout=30.0)
    finally:
        if gc_was_enabled:
            gc.enable()
    assert not worker.is_alive(), "the step thread blocked on its own subscriber lock"
    assert lock_held_in_finalizer == [True], "the handle was not collected while the step held the subscriber lock"


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_graph_recapture_and_disable(device: str) -> None:
    """Honor live timestep/substep changes and discard graphs when disabled or released."""
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    stage = make_stage(device, 2, True)
    for _ in range(3):
        stage.simulate_asynchronously(0.01, 0)
    first = stage._graph
    assert first is not None
    stage.config.num_substeps = 3
    stage.state_0.body_qd.assign(np.array([[1, 0, 0, 0, 0, 0]], dtype=np.float32))
    before = stage.state_0.body_q.numpy()[0, 0]
    for _ in range(3):
        stage.simulate_asynchronously(0.02, 0)
    np.testing.assert_allclose(stage.state_0.body_q.numpy()[0, 0] - before, 0.06, atol=3e-5)
    assert stage._graph is not None and stage._graph is not first
    stage.config.use_cuda_graph = False
    stage.simulate_asynchronously(0.01, 0)
    assert stage._graph is None
    stage.release_physics_objects()
    assert stage._solver_adapter is None and stage._graph is None


@pytest.mark.parametrize("substeps", [0, -1, 1.5, True])
def test_invalid_substeps_do_not_advance(substeps: int | float) -> None:
    """Reject invalid runtime substep counts without reporting simulated progress.

    Args:
        substeps: Invalid solver step count to reject.
    """
    stage = make_stage("cpu", 1, False)
    stage.config.num_substeps = substeps
    stage.simulate_asynchronously(0.01, 0)
    assert stage.last_step_failed and stage.step_count == 0


@pytest.mark.parametrize("config", [FeatherstoneSolverConfig(), MuJoCoSolverConfig(use_mujoco_cpu=True)])
def test_other_solver_adapters(config: SolverConfig) -> None:
    """Preserve CPU solver construction and stepping through the adapter lifecycle.

    Args:
        config: Solver settings for the CPU simulation.
    """
    stage = make_stage("cpu", 2, True, config)
    stage.simulate_asynchronously(0.01, 0)
    assert not stage.last_step_failed and stage.step_count == 1
    assert stage._graph is None


def test_collision_configuration_and_hydro_opt_out() -> None:
    """Forward collision controls and restore authored hydro flags even on construction failure."""
    # Allocate observables without contact_f. Requesting contact_f would freeze the model contact capacity at the
    # pipeline size chosen inside make_stage, and Newton then would reject the rebuild of the collision pipeline
    # at a different rigid_contact_max.
    solver_outputs = NewtonSolverOutputConfig(contact_forces=False)
    stage = make_stage("cpu", 1, False, None, solver_outputs=solver_outputs)
    stage.config.collision = CollisionConfig(broad_phase="sap", rigid_contact_max=128)
    pipeline = stage._build_collision_pipeline()
    assert pipeline.rigid_contact_max == 128
    flags = stage.model.shape_flags
    flags.assign(flags.numpy() | int(newton.ShapeFlags.HYDROELASTIC))
    stage.config.collision.hydroelastic.enabled = False

    def construct(model: newton.Model, **kwargs: object) -> None:
        """Check collision options before simulating a construction failure.

        Args:
            model: Model supplied to the collision pipeline.
            **kwargs: Collision pipeline constructor options.
        """
        assert not (model.shape_flags.numpy() & int(newton.ShapeFlags.HYDROELASTIC)).any()
        assert kwargs["broad_phase"] == "sap"
        assert kwargs["rigid_contact_max"] == 256
        assert kwargs["sdf_hydroelastic_config"] is None
        raise RuntimeError("construction failed")

    with (
        patch.object(newton, "CollisionPipeline", side_effect=construct),
        pytest.raises(RuntimeError, match="construction failed"),
    ):
        stage._build_collision_pipeline(rigid_contact_max=256)
    assert stage.model.shape_flags is flags
    assert (flags.numpy() & int(newton.ShapeFlags.HYDROELASTIC)).any()
    stage.config.collision.hydroelastic.enabled = True
    stage.config.collision.hydroelastic.buffer_mult_contact = 3
    with patch.object(newton, "CollisionPipeline") as construct:
        stage._build_collision_pipeline()
    assert construct.call_args.kwargs["sdf_hydroelastic_config"].buffer_mult_contact == 3


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
@pytest.mark.parametrize("config", [XPBDSolverConfig(), MuJoCoSolverConfig(), FeatherstoneSolverConfig()])
@pytest.mark.parametrize("substeps", [2, 3])
def test_solver_graph_matches_uncaptured(device: str, config: SolverConfig, substeps: int) -> None:
    """Match contacting bodies with and without capture for even and odd substeps.

    Args:
        device: Warp simulation device.
        config: Solver settings shared by both runs.
        substeps: Solver steps per physics callback.
    """
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    captured = make_stage(device, substeps, True, config, overlapping_shapes=True)
    reference = make_stage(device, substeps, False, config, overlapping_shapes=True)
    for frame in range(5):
        for stage in (captured, reference):
            forces = np.zeros_like(stage.state_0.body_f.numpy())
            forces[0, 0] = 1.0
            stage.state_0.body_f.assign(forces)
            stage.simulate_asynchronously(0.01, frame * 0.01)
            assert not stage.last_step_failed
        for name in ("body_q", "body_qd"):
            actual = getattr(captured.state_0, name).numpy()
            expected = getattr(reference.state_0, name).numpy()
            if device == "cpu":
                np.testing.assert_array_equal(actual, expected)
            else:
                np.testing.assert_allclose(actual, expected, atol=1e-5)
    assert captured._graph is not None


def test_cpu_graph_reset_and_invalidation_match_uncaptured() -> None:
    """Observe in-place solver resets and explicit recapture without losing a step."""
    captured = make_stage("cpu", 1, True, MuJoCoSolverConfig(), overlapping_shapes=True)
    reference = make_stage("cpu", 1, False, MuJoCoSolverConfig(), overlapping_shapes=True)
    for frame in range(16):
        if frame in (5, 10):
            for stage in (captured, reference):
                stage._solver.reset(stage.state_0)
            if frame == 10:
                captured.invalidate_graph()
        for stage in (captured, reference):
            stage.simulate_asynchronously(0.01, frame * 0.01)
            assert not stage.last_step_failed
        for name in ("joint_q", "joint_qd", "body_q", "body_qd"):
            np.testing.assert_array_equal(
                getattr(captured.state_0, name).numpy(), getattr(reference.state_0, name).numpy()
            )
    assert captured._graph is not None


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_mujoco_periodic_state_sync_with_graphs_enabled(device: str) -> None:
    """Honor periodic velocity writes when graphs are requested."""
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    stage = make_stage(device, 1, True, MuJoCoSolverConfig(update_data_interval=2))
    for frame in range(2):
        stage.simulate_asynchronously(0.01, frame * 0.01)
        assert not stage.last_step_failed

    # Synchronize on steps 2 and 4, while step 3 retains the solver's velocity.
    for frame, (written_velocity, expected_velocity) in enumerate(((1.0, 1.0), (3.0, 1.0), (3.0, 3.0)), start=2):
        velocities = stage.state_0.joint_qd.numpy()
        velocities[0] = written_velocity
        stage.state_0.joint_qd.assign(velocities)
        newton.eval_fk(stage.model, stage.state_0.joint_q, stage.state_0.joint_qd, stage.state_0)
        stage.simulate_asynchronously(0.01, frame * 0.01)
        assert not stage.last_step_failed
        np.testing.assert_allclose(stage.state_0.body_qd.numpy()[0, 0], expected_velocity, atol=1e-5)


@pytest.mark.parametrize("device,graph,substeps", [("cpu", False, 2), ("cuda:0", True, 3)])
def test_featherstone_substeps_preserve_external_particle_forces(device: str, graph: bool, substeps: int) -> None:
    """Recompute spring forces while holding each frame's external particle force.

    Args:
        device: Warp simulation device.
        graph: Whether to exercise capture and replay.
        substeps: Solver steps per physics callback.
    """
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    stage = make_stage(device, substeps, graph, FeatherstoneSolverConfig(), with_spring=True)
    position, velocity = 2.0, 0.0
    substep_dt = 0.01
    for frame, external_force in enumerate((10.0, 0.0, -5.0, 20.0)):
        stage.state_0.particle_f.assign(np.array([[0.0, 0.0, 0.0], [external_force, 0.0, 0.0]], dtype=np.float32))
        stage.simulate_asynchronously(substep_dt * substeps, frame * substep_dt * substeps)
        assert not stage.last_step_failed
        # Semi-implicit Euler for a unit mass and a spring with k=100 N/m and rest length 1 m.
        for _ in range(substeps):
            velocity += (external_force - 100.0 * (position - 1.0)) * substep_dt
            position += velocity * substep_dt
        np.testing.assert_allclose(stage.state_0.particle_q.numpy()[1, 0], position, atol=2e-5)
        np.testing.assert_allclose(stage.state_0.particle_qd.numpy()[1, 0], velocity, atol=2e-5)
        assert not stage.state_0.particle_f.numpy().any()
        assert not stage.state_1.particle_f.numpy().any()
    if graph:
        assert stage._graph is not None


@pytest.mark.parametrize("use_mujoco_cpu,use_mujoco_contacts", [(False, True), (True, True), (True, False)])
def test_mujoco_contact_geometry_without_contact_forces(use_mujoco_cpu: bool, use_mujoco_contacts: bool) -> None:
    """Keep MuJoCo contact geometry when contact-force output is disabled.

    Args:
        use_mujoco_cpu: Whether to use native MuJoCo instead of MuJoCo Warp.
        use_mujoco_contacts: Requested contact source, ignored by native MuJoCo.
    """
    if not use_mujoco_cpu and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    stage = make_stage(
        "cpu" if use_mujoco_cpu else "cuda:0",
        1,
        not use_mujoco_cpu,
        MuJoCoSolverConfig(use_mujoco_cpu=use_mujoco_cpu, use_mujoco_contacts=use_mujoco_contacts),
        solver_outputs=NewtonSolverOutputConfig(contact_forces=False),
        overlapping_shapes=True,
    )

    # contact forces are not requested.
    assert stage.solver_observables is not None
    assert not stage.solver_observables.is_requested(newton.solvers.SolverBase.ObservableKind.CONTACT_F)

    for frame in range(3):
        stage.simulate_asynchronously(0.01, frame * 0.01)
        assert not stage.last_step_failed

        # One buffer-wide rigid-contact counter, stored as a length-1 array.
        rigid_contact_count = stage.contacts.rigid_contact_count.numpy()
        assert rigid_contact_count.shape == (1,)
        assert int(rigid_contact_count[0]) > 0


def test_mujoco_reserves_sparse_capacity_for_runtime_friction() -> None:
    """Enable initially absent friction without replacing Newton's sparse Jacobian storage."""
    with wp.ScopedDevice("cpu"):
        adapter = create_solver_adapter(MuJoCoSolverConfig(), newton.solvers)
        builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
        adapter.prepare_import(builder)
        builder.custom_attributes["mujoco:jacobian"].default = 1  # Sparse Jacobian.
        body = builder.add_link()
        builder.add_shape_box(body, hx=0.1, hy=0.1, hz=0.1)
        builder.add_articulation([builder.add_joint_prismatic(-1, body, friction=0.0)])
        adapter.prepare_builder(builder)
        model = builder.finalize()
        pipeline = newton.CollisionPipeline(model)
        solver = adapter.initialize_solver(model, pipeline)
        jacobian = solver.mjw_data.efc.J
        assert jacobian.shape[1] == 1
        assert solver.mjw_data.njmax_nnz >= solver.mj_model.nv

        model.joint_friction.fill_(1.0)
        solver.notify_model_changed(newton.ModelFlags.JOINT_DOF_PROPERTIES)
        current, following = model.state(), model.state()
        current.joint_qd.fill_(1.0)
        newton.eval_fk(model, current.joint_q, current.joint_qd, current)
        solver.step(current, following, model.control(), pipeline.contacts(), 0.01)
        assert 0.0 <= following.joint_qd.numpy()[0] < 1.0
        assert solver.mjw_data.efc.J is jacobian
