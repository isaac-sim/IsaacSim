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

"""PhysicsFrametimeRecorder phase boundaries: buffered steps before a phase are excluded."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock, patch

import omni.kit.test
import omni.physics.core
from isaacsim.benchmark.services.datarecorders.physics_frametime import PhysicsFrametimeRecorder


def batch(*values: float, zone: str = "PhysX Update") -> list[SimpleNamespace]:
    """Build one profiler batch.

    Args:
        *values: Step durations in milliseconds.
        zone: Profiler zone name of every entry.

    Returns:
        Profile statistics as delivered to the recorder callback.
    """
    return [SimpleNamespace(zone_name=zone, ms=value) for value in values]


class TestPhysicsFrametime(omni.kit.test.AsyncTestCase):
    """Exercise the recorder with a fake physics profiler subscription."""

    def setUp(self) -> None:
        """Route the physics benchmarks interface to a mock for each test."""
        self.interface = Mock()
        interface_patch = patch.object(
            omni.physics.core, "get_physics_benchmarks_interface", return_value=self.interface
        )
        interface_patch.start()
        self.addCleanup(interface_patch.stop)
        self.recorder = PhysicsFrametimeRecorder(SimpleNamespace(phase="benchmark"))

    def emit(self, stats: list[SimpleNamespace]) -> None:
        """Deliver one profiler batch to the current subscription.

        Args:
            stats: Profile statistics to deliver.
        """
        self.interface.subscribe_profile_stats_events.call_args.args[0](stats)

    def test_backlog_and_first_measured_update_are_excluded(self) -> None:
        """Steps buffered before the phase arrive with the first measured step and are dropped together."""
        self.recorder.start_collecting()
        self.emit(batch(*([50.0] * 39), 1.0))
        for value in range(2, 11):
            self.emit(batch(float(value)))
        self.recorder.stop_collecting()
        self.assertEqual(self.recorder.samples, [float(value) for value in range(2, 11)])
        data = self.recorder.get_data()
        means = {item.name: item.value for item in data.measurements}
        self.assertAlmostEqual(means["Mean Physics Frametime"], 6.0)

    def test_without_backlog_drops_only_the_first_update(self) -> None:
        """Without buffered steps, only the first measured update is excluded."""
        self.recorder.start_collecting()
        self.emit(batch(zone="Other Zone"))
        for value in (1.0, 2.0, 3.0):
            self.emit(batch(value))
        self.recorder.stop_collecting()
        self.recorder.stop_collecting()
        self.assertEqual(self.recorder.samples, [2.0, 3.0])

    def test_no_collection_outside_a_phase(self) -> None:
        """Batches delivered after the phase stops are ignored."""
        self.recorder.start_collecting()
        callback = self.interface.subscribe_profile_stats_events.call_args.args[0]
        self.recorder.stop_collecting()
        callback(batch(1.0))
        callback(batch(2.0))
        self.assertEqual(self.recorder.samples, [])
