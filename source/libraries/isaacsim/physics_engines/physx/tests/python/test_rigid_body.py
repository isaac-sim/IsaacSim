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

"""Validate rigid-body tensors and force application with OvPhysX."""

from __future__ import annotations

import gc
import os
import sys

import isaacsim.physics.manager as manager
import numpy as np
import pytest
import warp as wp

_TENSORS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TENSORS_DIR not in sys.path:
    sys.path.append(_TENSORS_DIR)

from _legacy_runner import (  # noqa: E402
    cpu_device,
    gpu_device,
    gpu_only,
    run_scenario,
)
from _scenario import DeviceParams  # noqa: E402
from common.rigid_body import (  # noqa: E402
    ReproInertiaSetGetConsistencyCommon,
    RigidBodiesGetSetAppliedForcesCommon,
    RigidBodiesGetSetTransformsCommon,
    RigidBodiesGetSetVelocitiesCommon,
    RigidBodyAccelerationsCommon,
    RigidBodyDisableGravityCommon,
    RigidBodyEnableDisablePhysicsCommon,
    RigidBodyForceAtPosCommon,
    RigidBodyForceCommon,
    RigidBodyPropertiesCommon,
    RigidBodyShapePropertiesCommon,
    RigidBodyTransformsCommon,
    RigidBodyVelocitiesCommon,
    RigidBodyViewCommon,
    RigidBodyZeroIndexSetCommon,
)


class TestRigidBodyView:
    """Validate rigid-body count and resolved prim-path metadata."""

    def test_rigid_body_view_ovphysx_cc(self) -> None:
        """Check rigid-body discovery with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyViewCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_ovphysx_gg(self) -> None:
        """Check rigid-body discovery with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyViewCommon, "physx", gpu_device())


class TestRigidBodyEnableDisablePhysics:
    # Legacy testRigidBody.py registers this scenario CPU-only (no gc/gg).
    # The GPU variants were added during the umbrella port and are the
    # only ones that exercise the disabled-body GPU readback path; mirror
    # the legacy suite by running cc only.
    """Verify indexed simulation disabling controls which rigid bodies fall."""

    def test_rigid_body_enable_disable_physics_ovphysx_cc(self) -> None:
        """Check disable-state motion with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyEnableDisablePhysicsCommon, "physx", cpu_device())


class TestRigidBodyDisableGravity:
    """Verify native gravity-disable flags control rigid-body motion."""

    def test_rigid_body_disable_gravity_ovphysx_cc(self) -> None:
        """Check gravity-disable behavior with CPU simulation and tensors."""
        run_scenario(self, RigidBodyDisableGravityCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_disable_gravity_ovphysx_gg(self) -> None:
        """Check gravity-disable behavior with GPU simulation and tensors."""
        run_scenario(self, RigidBodyDisableGravityCommon, "physx", gpu_device())


class TestRigidBodyProperties:
    """Round-trip mass, center-of-mass, and inertia properties."""

    def test_rigid_body_properties_ovphysx_cc(self) -> None:
        """Round-trip rigid-body properties with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyPropertiesCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_properties_ovphysx_gg(self) -> None:
        """Round-trip rigid-body properties with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyPropertiesCommon, "physx", gpu_device())


class TestRigidBodyShapeProperties:
    """Round-trip material, contact-offset, and rest-offset shape data."""

    def test_rigid_body_shape_properties_ovphysx_cc(self) -> None:
        """Round-trip shape properties with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyShapePropertiesCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_shape_properties_ovphysx_gg(self) -> None:
        """Round-trip shape properties with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyShapePropertiesCommon, "physx", gpu_device())


class TestReproInertiaSetGetConsistency:
    """Verify that writing a retrieved inertia tensor preserves its value."""

    def test_repro_inertia_set_get_ovphysx_cc(self) -> None:
        """Round-trip authored inertia with CPU simulation and CPU tensors."""
        run_scenario(self, ReproInertiaSetGetConsistencyCommon, "physx", cpu_device())

    @gpu_only
    def test_repro_inertia_set_get_ovphysx_gg(self) -> None:
        """Round-trip authored inertia with GPU simulation and GPU tensors."""
        run_scenario(self, ReproInertiaSetGetConsistencyCommon, "physx", gpu_device())


class TestRigidBodyTransforms:
    """Verify indexed transform writes persist in a gravity-free scene."""

    def test_rigid_body_transforms_ovphysx_cc(self) -> None:
        """Check transform persistence with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyTransformsCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_transforms_ovphysx_gc(self) -> None:
        """Check transform persistence with GPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyTransformsCommon, "physx", DeviceParams(True, False))

    @gpu_only
    def test_rigid_body_transforms_ovphysx_gg(self) -> None:
        """Check transform persistence with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyTransformsCommon, "physx", gpu_device())


class TestRigidBodyVelocities:
    """Verify indexed velocity writes persist in a gravity-free scene."""

    def test_rigid_body_velocities_ovphysx_cc(self) -> None:
        """Check velocity persistence with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyVelocitiesCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_velocities_ovphysx_gc(self) -> None:
        """Check velocity persistence with GPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyVelocitiesCommon, "physx", DeviceParams(True, False))

    @gpu_only
    def test_rigid_body_velocities_ovphysx_gg(self) -> None:
        """Check velocity persistence with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyVelocitiesCommon, "physx", gpu_device())


class TestRigidBodyAccelerations:
    """Compare reported acceleration with gravity and finite-difference velocity."""

    def test_rigid_body_accelerations_ovphysx_cc(self) -> None:
        """Check rigid-body acceleration with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyAccelerationsCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_accelerations_ovphysx_gc(self) -> None:
        """Check rigid-body acceleration with GPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyAccelerationsCommon, "physx", DeviceParams(True, False))

    @gpu_only
    def test_rigid_body_accelerations_ovphysx_gg(self) -> None:
        """Check rigid-body acceleration with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyAccelerationsCommon, "physx", gpu_device())


class TestRigidBodyForce:
    """Validate the launch trajectory from a world-frame force."""

    def test_rigid_body_force_ovphysx_cc(self) -> None:
        """Check world-frame force motion with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyForceCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_force_ovphysx_gg(self) -> None:
        """Check world-frame force motion with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyForceCommon, "physx", gpu_device())


class TestRigidBodyZeroIndexSet:
    """Validate that an empty indexed rigid-body write is a no-op."""

    def test_zero_index_set_ovphysx_cc(self) -> None:
        """Verify empty indexed writes with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyZeroIndexSetCommon, "physx", cpu_device())

    @gpu_only
    def test_zero_index_set_ovphysx_gg(self) -> None:
        """Verify empty indexed writes with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyZeroIndexSetCommon, "physx", gpu_device())


class TestRigidBodyForceAtPos:
    """Compare world-space force-at-position behavior across two view types.

    Equivalent forces and application points must produce matching root motion
    through both view types.
    """

    def test_rigid_body_force_at_pos_ovphysx_cc(self) -> None:
        """Compare world-space view paths with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodyForceAtPosCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_force_at_pos_ovphysx_gg(self) -> None:
        """Compare world-space view paths with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodyForceAtPosCommon, "physx", gpu_device())


class TestRigidBodiesGetSetTransforms:
    """Round-trip transforms across free bodies and articulation links."""

    def test_rigid_bodies_get_set_transforms_ovphysx_cc(self) -> None:
        """Verify multi-body transform reads and writes with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodiesGetSetTransformsCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_bodies_get_set_transforms_ovphysx_gg(self) -> None:
        """Verify multi-body transform reads and writes with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodiesGetSetTransformsCommon, "physx", gpu_device())


class TestRigidBodiesGetSetVelocities:
    """Round-trip velocities across free bodies and articulation links."""

    def test_rigid_bodies_get_set_velocities_ovphysx_cc(self) -> None:
        """Verify multi-body velocity reads and writes with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodiesGetSetVelocitiesCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_bodies_get_set_velocities_ovphysx_gg(self) -> None:
        """Verify multi-body velocity reads and writes with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodiesGetSetVelocitiesCommon, "physx", gpu_device())


class TestRigidBodiesGetSetAppliedForces:
    """Verify an upward force-at-position write lifts every selected body.

    Every selected free body and articulation link must move upward after
    receiving the same indexed force.
    """

    def test_rigid_bodies_get_set_applied_forces_ovphysx_cc(self) -> None:
        """Check multi-body upward motion with CPU simulation and CPU tensors."""
        run_scenario(self, RigidBodiesGetSetAppliedForcesCommon, "physx", cpu_device())

    @gpu_only
    def test_rigid_bodies_get_set_applied_forces_ovphysx_gg(self) -> None:
        """Check multi-body upward motion with GPU simulation and GPU tensors."""
        run_scenario(self, RigidBodiesGetSetAppliedForcesCommon, "physx", gpu_device())


def _as_numpy(value: object) -> np.ndarray:
    """Copy a tensor-like value into a NumPy array."""
    source = value.numpy() if hasattr(value, "numpy") else value
    return np.array(source, copy=True)


class _SessionReadLifetime(RigidBodyViewCommon):
    """Read twice, then keep both results after the view is dropped."""

    def on_start(self, sim: object) -> None:
        """Read transforms twice, drop the view, and check the retained arrays."""
        balls = sim.create_rigid_body_view("/envs/*/ball")
        self.check_rigid_body_view(balls, self.num_envs)
        first = balls.get_data("transforms")
        second = balls.get_data("transforms")
        retained = _as_numpy(first)
        assert retained.shape == _as_numpy(second).shape
        assert np.array_equal(retained, _as_numpy(second))
        del balls
        gc.collect()
        assert np.array_equal(_as_numpy(first), retained)
        assert np.array_equal(_as_numpy(second), retained)
        self.finish()


class TestSessionReadLifetime:
    """Verify a repeated read returns the same values and its array outlives the view."""

    def test_session_read_lifetime_ovphysx_cc(self) -> None:
        """Read rigid-body transforms twice with CPU simulation and CPU tensors."""
        run_scenario(self, _SessionReadLifetime, "physx", cpu_device())

    @gpu_only
    def test_session_read_lifetime_ovphysx_gg(self) -> None:
        """Read rigid-body transforms twice with GPU simulation and GPU tensors."""
        run_scenario(self, _SessionReadLifetime, "physx", gpu_device())


class _VelocityAfterStep(RigidBodyViewCommon):
    """Read velocities after a step that follows a pose read, which keeps a velocity snapshot."""

    def on_start(self, sim: object) -> None:
        """Create a view of the falling balls."""
        self.balls = sim.create_rigid_body_view("/envs/*/ball")
        self.steps = 0

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Keep a velocity snapshot at step 3, then check the first velocity read after step 4."""
        self.steps += 1
        if self.steps == 3:
            before = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2]
            self.before = before.copy()
            # A pose read keeps the velocities of this step for the next velocity read.
            self.balls.get_data("transforms")
        elif self.steps == 4:
            first = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2]
            again = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2]
            # The balls fall, so a step changes their vertical velocity.
            assert not np.allclose(first, self.before), "the first read after a step returned pre-step velocities"
            np.testing.assert_allclose(first, again)
            self.finish()


class TestVelocityAfterStep:
    """Verify a simulation step invalidates velocities kept by an earlier pose read."""

    def test_velocity_after_step_ovphysx_cc(self) -> None:
        """Read velocities after a step with CPU simulation and CPU tensors."""
        run_scenario(self, _VelocityAfterStep, "physx", cpu_device())

    @gpu_only
    def test_velocity_after_step_ovphysx_gg(self) -> None:
        """Read velocities after a step with GPU simulation and GPU tensors."""
        run_scenario(self, _VelocityAfterStep, "physx", gpu_device())


class _PoseReadBeforeStep(RigidBodyViewCommon):
    """Read poses in a pre-step callback, so the snapshot is taken after the step began."""

    def on_start(self, sim: object) -> None:
        """Create a view of the falling balls and subscribe the pre-step pose read."""
        self.balls = sim.create_rigid_body_view("/envs/*/ball")
        self.steps = 0
        self.armed = False
        # The engine swallows a subscriber's exception, so count the reads that completed.
        self.pose_reads = 0

        def read_poses(elapsed: float, context: object) -> None:
            if self.armed:
                self.balls.get_data("transforms")
                self.pose_reads += 1

        self.subscription = manager.subscribe_physics_on_step_events(pre_step=True, order=0, on_update=read_poses)

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Arm the pre-step read at step 3, then check the first velocity read after step 4."""
        self.steps += 1
        if self.steps == 3:
            self.before = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2].copy()
            self.armed = True
        elif self.steps == 4:
            self.armed = False
            try:
                first = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2]
                again = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2]
            finally:
                self.subscription.unsubscribe()
            assert self.pose_reads == 1, "the pre-step pose read did not run"
            assert not np.allclose(first, self.before), "the first read after a step returned pre-step velocities"
            np.testing.assert_allclose(first, again)
            self.finish()


class TestPoseReadBeforeStep:
    """Verify a pose read in a pre-step callback does not leave pre-step velocities for later reads."""

    def test_pose_read_before_step_ovphysx_cc(self) -> None:
        """Read poses before a step with CPU simulation and CPU tensors."""
        run_scenario(self, _PoseReadBeforeStep, "physx", cpu_device())

    @gpu_only
    def test_pose_read_before_step_ovphysx_gg(self) -> None:
        """Read poses before a step with GPU simulation and GPU tensors."""
        run_scenario(self, _PoseReadBeforeStep, "physx", gpu_device())


class _VelocityAfterSleep(RigidBodyViewCommon):
    """Put the balls to sleep between a pose read and a velocity read."""

    def on_start(self, sim: object) -> None:
        """Create a view of the falling balls."""
        self.balls = sim.create_rigid_body_view("/envs/*/ball")
        self.steps = 0

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Read poses at step 3, sleep every ball, and check the velocities read next."""
        self.steps += 1
        if self.steps == 3:
            self.balls.get_data("transforms")
            self.balls.set_data("put-to-sleep", wp.zeros((0,), dtype=wp.int32, device="cpu"))
            first = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2]
            # A sleeping body has no velocity.
            np.testing.assert_allclose(first, 0.0)
            self.finish()


class TestVelocityAfterSleep:
    """Verify a sleep write invalidates velocities kept by an earlier pose read."""

    def test_velocity_after_sleep_ovphysx_cc(self) -> None:
        """Sleep the balls between reads with CPU simulation and CPU tensors."""
        run_scenario(self, _VelocityAfterSleep, "physx", cpu_device())


class _PoseReadDuringManualStep(RigidBodyViewCommon):
    """Step manually with a pre-step pose read, then read velocities before the runner steps again."""

    def on_start(self, sim: object) -> None:
        """Create a view of the falling balls and subscribe the pre-step pose read."""
        self.balls = sim.create_rigid_body_view("/envs/*/ball")
        self.steps = 0
        self.armed = False
        # The engine swallows a subscriber's exception, so count the reads that completed.
        self.pose_reads = 0

        def read_poses(elapsed: float, context: object) -> None:
            if self.armed:
                self.balls.get_data("transforms")
                self.pose_reads += 1

        self.subscription = manager.subscribe_physics_on_step_events(pre_step=True, order=0, on_update=read_poses)

    def step(self, dt: float) -> np.ndarray:
        """Run one step, reading velocities where the step allows it.

        Args:
            dt: Step size in seconds.

        Returns:
            Vertical velocities read first after the step started.

        """
        raise NotImplementedError

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """At step 3, step once more by hand and check the first velocity read after it."""
        self.steps += 1
        if self.steps != 3:
            return
        try:
            before = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2].copy()
            self.armed = True
            first = self.step(dt)
            self.armed = False
            again = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2]
        finally:
            self.subscription.unsubscribe()
        assert self.pose_reads == 1, "the pre-step pose read did not run"
        assert not np.allclose(first, before), "the first read after a step returned pre-step velocities"
        np.testing.assert_allclose(first, again)
        self.finish()


class _PoseReadDuringSynchronousStep(_PoseReadDuringManualStep):
    """Read velocities after a synchronous step."""

    def step(self, dt: float) -> np.ndarray:
        """Step synchronously, then read velocities."""
        manager.simulate(dt, 0.0)
        return _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2].copy()


class _PoseReadDuringAsynchronousStep(_PoseReadDuringManualStep):
    """Read velocities while an asynchronous step is still in flight."""

    def step(self, dt: float) -> np.ndarray:
        """Start an asynchronous step, read velocities before fetching it, then fetch."""
        manager.simulate_asynchronously(dt, 0.0)
        # Reads queue behind the step, so this read already sees post-step state.
        first = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)[:, 2].copy()
        manager.fetch_results()
        return first


class TestPoseReadDuringManualStep:
    """Verify a pre-step pose read leaves no stale velocities on either step path."""

    def test_pose_read_during_synchronous_step_ovphysx_cc(self) -> None:
        """Step synchronously with CPU simulation and CPU tensors."""
        run_scenario(self, _PoseReadDuringSynchronousStep, "physx", cpu_device())

    @gpu_only
    def test_pose_read_during_synchronous_step_ovphysx_gg(self) -> None:
        """Step synchronously with GPU simulation and GPU tensors."""
        run_scenario(self, _PoseReadDuringSynchronousStep, "physx", gpu_device())

    def test_pose_read_during_asynchronous_step_ovphysx_cc(self) -> None:
        """Read during an asynchronous step with CPU simulation and CPU tensors."""
        run_scenario(self, _PoseReadDuringAsynchronousStep, "physx", cpu_device())

    @gpu_only
    def test_pose_read_during_asynchronous_step_ovphysx_gg(self) -> None:
        """Read during an asynchronous step with GPU simulation and GPU tensors."""
        run_scenario(self, _PoseReadDuringAsynchronousStep, "physx", gpu_device())


class _SleepUnderDirectGpu(RigidBodyViewCommon):
    """Wake and sleep the balls in a DirectGPU scene, which disables sleeping."""

    def on_start(self, sim: object) -> None:
        """Create a view of the falling balls."""
        self.balls = sim.create_rigid_body_view("/envs/*/ball")

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Check that a wake succeeds and a sleep is refused."""
        every_ball = wp.zeros((0,), dtype=wp.int32, device="cpu")
        self.balls.set_data("wake-up", every_ball)
        with pytest.raises(RuntimeError, match="DirectGPU disables sleeping"):
            self.balls.set_data("put-to-sleep", every_ball)
        self.finish()


class TestSleepUnderDirectGpu:
    """Verify DirectGPU accepts a wake, since every body is awake, and refuses a sleep."""

    @gpu_only
    def test_sleep_under_direct_gpu_ovphysx_gg(self) -> None:
        """Wake and sleep the balls with GPU simulation and GPU tensors."""
        run_scenario(self, _SleepUnderDirectGpu, "physx", gpu_device())


class _PairedVelocityRows(RigidBodyViewCommon):
    """Give every ball its own velocity, so a velocity row paired with the wrong pose row shows."""

    def on_start(self, sim: object) -> None:
        """Create a view of the balls."""
        self.balls = sim.create_rigid_body_view("/envs/*/ball")

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Write distinct velocities, read poses, and check the velocities kept with them row by row."""
        expected = np.zeros((self.num_envs, 6), dtype=np.float32)
        expected[:, 0] = np.arange(1, self.num_envs + 1, dtype=np.float32)
        expected[:, 5] = -expected[:, 0]
        self.balls.set_data("velocities", self.to_warp(expected))
        self.balls.get_data("transforms")
        paired = _as_numpy(self.balls.get_data("velocities")).reshape(-1, 6)
        np.testing.assert_allclose(paired, expected, atol=1e-5)
        self.finish()


class TestPairedVelocityRows:
    """Verify the velocities a pose read keeps stay in their own rows."""

    def test_paired_velocity_rows_ovphysx_cc(self) -> None:
        """Read paired velocities with CPU simulation and CPU tensors."""
        run_scenario(self, _PairedVelocityRows, "physx", cpu_device())

    @gpu_only
    def test_paired_velocity_rows_ovphysx_gg(self) -> None:
        """Read paired velocities with GPU simulation and GPU tensors."""
        run_scenario(self, _PairedVelocityRows, "physx", gpu_device())


class _MixedPairedVelocityRows(RigidBodiesGetSetAppliedForcesCommon):
    """Pair poses and velocities on a view of free bodies and articulation links, which take separate queries."""

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Compare the velocities kept with a pose read against a fresh read, then lift the bodies."""
        if stepno == 5:
            self.rb_view.get_data("transforms")
            paired = _as_numpy(self.rb_view.get_data("velocities")).reshape(-1, 6)
            fresh = _as_numpy(self.rb_view.get_data("velocities")).reshape(-1, 6)
            # The balls and the links move differently, so a paired read that put a ball's velocity on a link's
            # row, or the reverse, would differ from the fresh read.
            assert np.ptp(fresh[:, 2]) > 1e-3, "the bodies should move at different speeds"
            np.testing.assert_allclose(paired, fresh, atol=1e-5)
        super().on_physics_step(sim, stepno, dt)


class TestMixedPairedVelocityRows:
    """Verify paired velocities stay in their rows on a view mixing free bodies and articulation links."""

    def test_mixed_paired_velocity_rows_ovphysx_cc(self) -> None:
        """Pair velocities on a mixed view with CPU simulation and CPU tensors."""
        run_scenario(self, _MixedPairedVelocityRows, "physx", cpu_device())

    @gpu_only
    def test_mixed_paired_velocity_rows_ovphysx_gg(self) -> None:
        """Pair velocities on a mixed view with GPU simulation and GPU tensors."""
        run_scenario(self, _MixedPairedVelocityRows, "physx", gpu_device())
