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

"""Simulate a cube falling onto a ground plane."""

from __future__ import annotations

from collections.abc import Generator
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation

RATE = RationalRate(60)

_SIMULATION_STEPS = 120


def _author_stage(context: LocalContext) -> None:
    """Author the scene with Client.

    Args:
        context: Local context in its authoring phase.
    """
    Stage(context).define_prim("/World")

    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])

    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, "/World/Cube")
    RigidBody.apply(context, "/World/Cube")


def _run(context: LocalContext) -> Generator[None, None, tuple[float, float]]:
    """Read the cube height before and after the scheduled physics steps.

    Each ``yield`` hands control to the next physics activation.

    Args:
        context: Local context in its simulation phase.

    Returns:
        Cube heights before and after the simulation.
    """
    # Physics runs first at each time, so time zero reads the initial state it published.
    cube = RigidBody(context, "/World/Cube")
    initial_height = float(cube.get_world_poses()[0].numpy()[0, 2])
    for _ in range(_SIMULATION_STEPS):
        yield
    final_height = float(cube.get_world_poses()[0].numpy()[0, 2])
    return initial_height, final_height


def main() -> tuple[float, float]:
    """Author and simulate a falling cube.

    Returns:
        Cube heights before and after the simulation.
    """
    physics_config = PhysicsConfig()
    physics_config.rate = RATE

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_stage(context)
        # Move the authored stage to OVStage, which the physics participant simulates.
        context.finalize()
        simulation = make_simulation(context.stage_id)
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(lambda _: _run(context), rate=RATE)
        simulation.attach_participant("physics", make_physics(physics_config), position=1)
        simulation.attach_participant("control", control, position=2)

        clock = FrameClock(RATE)
        while not control.done:
            simulation.step(clock.next_interval_ns())

    initial_height, final_height = control.result
    print(f"Cube height: {initial_height:.3f} -> {final_height:.3f}.")
    return initial_height, final_height


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
