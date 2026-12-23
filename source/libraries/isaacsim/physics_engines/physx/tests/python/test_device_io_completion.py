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

"""Validate that an OvPhysX view finishes the device work of a read or write before the call returns.

The engine's tensor calls take no CUDA stream, so a caller cannot order its own work after work that a call
left queued. On DirectGPU the joint and root paths copy on the device between the caller's buffer and storage
that the SDK lends for the call only, so the copies must be over when the call returns that storage. The paths
wait on the CUDA default stream. That wait also covers the streams that Warp creates, so a call that returns
while such a stream is still busy has not waited. The test depends on that breadth: a wait for the copies alone
would also return while the stream is busy.
"""

from __future__ import annotations

import time
from collections.abc import Callable

import _physics_setup  # noqa: F401
import warp as wp
from _legacy_runner import gpu_device, gpu_only, run_scenario
from common.heterogeneous import HeterogeneousSceneArticulationsCommon
from cuda_delay import delay_cuda_stream
from isaacsim.physics.manager import PhysicsManager

_PATTERN = "/envs/*/franka"
# The fields that a DirectGPU view reads into CUDA buffers. The joint fields are also written from one.
_JOINT_FIELDS = ("dof-positions", "dof-velocities", "dof-position-targets")
_ROOT_FIELDS = ("root-transforms", "root-velocities")
_CALLS = [f"read {field}" for field in (*_JOINT_FIELDS, *_ROOT_FIELDS)] + [f"write {field}" for field in _JOINT_FIELDS]
# A call that does not wait for the device returns within a few milliseconds.
_HEAD_START_SECONDS = 0.02
_OBSERVED: dict[str, bool] = {}


def _delays_that_outlast_a_call(stream: wp.Stream, scratch: wp.array) -> int:
    """Find busy work that is still running after the head start of a call.

    A call that returned early would go unnoticed if the stream became idle first, so the premise is checked
    here instead of assumed.

    Args:
        stream: Stream to keep busy.
        scratch: One-element int32 array on the stream's device.

    Returns:
        Number of delays for :func:`cuda_delay.delay_cuda_stream`.

    Raises:
        AssertionError: Even the longest work ends within the head start.

    """
    for count in (1, 4, 16, 64):
        delay_cuda_stream(scratch, stream, count)
        time.sleep(_HEAD_START_SECONDS)
        running = not stream.is_complete
        wp.synchronize_stream(stream)
        if running:
            return count
    raise AssertionError("No device work outlasts a view call, so this test cannot detect a call that returns early.")


class _CallsOnBusyDevice(HeterogeneousSceneArticulationsCommon):
    """Read and write the DirectGPU fields of a view while another stream of the device is busy."""

    def on_start(self, sim: object) -> None:
        """Create the engine's own view, whose calls the Python frontend expects to finish their work.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        self.view = PhysicsManager.get_instance().create_entity(
            simulation_name="physx", entity_type="articulation", paths=[_PATTERN]
        )

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Record for each call whether the busy stream had finished when the call returned.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
        if stepno != 1:
            return
        device = wp.get_device(self.wp_device)
        calls: dict[str, Callable[[], object]] = {}
        for field in (*_JOINT_FIELDS, *_ROOT_FIELDS):
            out = wp.zeros(self.view.get_data(field).shape, dtype=wp.float32, device=device)
            calls[f"read {field}"] = lambda field=field, out=out: self.view.get_data(field, out=out)
        for field in _JOINT_FIELDS:
            # Writing back what the view holds leaves the simulation as it is.
            values = wp.clone(self.view.get_data(field))
            calls[f"write {field}"] = lambda field=field, values=values: self.view.set_data(field, values)
        for call in calls.values():
            # A first call does one-time setup, such as building the joint mapping, and can wait for the device
            # while it does, which would hide a missing wait.
            call()

        busy = wp.Stream(device)
        scratch = wp.zeros(1, dtype=wp.int32, device=device)
        delay_cuda_stream(scratch, busy)
        wp.synchronize_device(device)
        count = _delays_that_outlast_a_call(busy, scratch)
        for name, call in calls.items():
            wp.synchronize_device(device)
            delay_cuda_stream(scratch, busy, count)
            call()
            _OBSERVED[name] = busy.is_complete
            wp.synchronize_stream(busy)
        self.finish()


class TestDeviceIoCompletion:
    """Check that DirectGPU reads and writes return only after their device work is over."""

    @gpu_only
    def test_device_reads_and_writes_wait_for_the_device_ovphysx_gg(self) -> None:
        """Return from a joint or root read, and from a joint write, only once the device is idle."""
        _OBSERVED.clear()
        run_scenario(self, _CallsOnBusyDevice, "physx", gpu_device())
        assert list(_OBSERVED) == _CALLS
        # Without the wait, a call that follows an early return can block for another reason, so the list
        # may leave out some of the calls that lost it.
        returned_early = [name for name, finished in _OBSERVED.items() if not finished]
        assert not returned_early, f"returned while the device was still busy: {returned_early}"
