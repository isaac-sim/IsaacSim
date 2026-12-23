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

"""A PhysX run paused during startup settles only once the open initialization ends; an engine read then succeeds."""

from __future__ import annotations

import threading
from collections.abc import Generator, Iterator
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401
import pytest
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import (
    PythonParticipant,
    RationalRate,
    SimulationState,
    make_simulation,
)
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""

_TIMEOUT_NS = 30_000_000_000


class _SlowStart(PythonParticipant):
    """A Python participant whose initialization signals that it began, then waits until released."""

    def __init__(self) -> None:
        def task(_data: Any) -> Generator[None, None, None]:
            while True:
                yield

        super().__init__(task, rate=RationalRate(60))
        self.began = threading.Event()
        self.release = threading.Event()
        self.initialized = threading.Event()

    def initialize(self, view: Any) -> None:
        """Signal, wait until released, then initialize.

        Args:
            view: Activation-scoped simulation view supplied by the runtime.
        """
        self.began.set()
        self.release.wait(timeout=30)
        super().initialize(view)
        self.initialized.set()


@pytest.fixture
def context() -> Iterator[LocalContext]:
    """Simulate the scene's stage through a local context that owns it.

    Yields:
        The context, in its simulation phase.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    yield context
    context.close()


def test_an_engine_read_succeeds_once_a_pause_during_startup_settles(context: LocalContext) -> None:
    """A pause waits for a slow participant's initialization; a velocity read reaches the engine before and after."""
    participant = _SlowStart()
    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.attach_participant("slow", participant, position=2)
        try:
            simulation.play()
            assert participant.began.wait(timeout=30)
            simulation.pause()
            # The initialization is open, so the run is still running; physics attached before it, so an engine read
            # comes from the engine, as during a run.
            assert simulation.state == SimulationState.RUNNING
            assert simulation.wait_until_paused(timeout_ns=200_000_000) is False
            assert context.read("/Cube", "physics:velocity").numpy().shape == (1, 3)

            participant.release.set()
            assert simulation.wait_until_paused(timeout_ns=_TIMEOUT_NS)
            assert participant.initialized.is_set()
            velocity = context.read("/Cube", "physics:velocity").numpy()
            assert velocity.shape == (1, 3)
            assert simulation.state == SimulationState.PAUSED
        finally:
            participant.release.set()
            simulation.stop()
