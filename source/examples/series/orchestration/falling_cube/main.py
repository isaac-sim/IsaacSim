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

"""Orchestrate a falling cube: a PhysicsParticipant steps it while an application participant monitors it."""

from __future__ import annotations

import argparse
import gc
from collections.abc import Iterator
from contextlib import ExitStack

from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

_CUBE = "/World/Cube"
_DURATION_NS = 2_000_000_000
_MONITOR_RATE_HZ = 30
_REPORT_INTERVAL_NS = 500_000_000


def _author_stage(context: LocalContext) -> None:
    """Author the scene with Client.

    Args:
        context: Local context in its authoring phase.
    """
    Stage(context).define_prim("/World")

    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, _CUBE, sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])

    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, _CUBE)
    RigidBody.apply(context, _CUBE)


def _monitor(
    context: LocalContext,
    view: ISimulationView,
    heights: list[tuple[int, float]],
) -> Iterator[None]:
    """Read the cube height in each of the monitor's activations.

    The monitor runs before physics at each time, so it reads the state of the previous physics step.

    Args:
        context: Local context in its simulation phase.
        view: Activation-scoped view providing the current simulation time.
        heights: Receives the activation time in nanoseconds and the cube height of each activation.

    Yields:
        Control after each height reading, until the next activation.
    """
    # The generator starts on its first activation, once physics has attached the engine.
    cube = RigidBody(context, _CUBE)
    while True:
        positions, _ = cube.get_world_poses()
        heights.append((view.current_time, float(positions.numpy()[0, 2])))
        yield


def main(engine: str = "physx", device: str = "cpu") -> tuple[list[tuple[int, float]], float]:
    """Run the falling cube as an orchestrated simulation.

    Args:
        engine: Physics backend, either ``physx`` or ``newton``.
        device: Warp device for Newton, such as ``cpu`` or ``cuda:0``.

    Returns:
        The cube heights the monitor read, with their simulation times in nanoseconds, and the height published to the
        stage at the end of the run.

    Raises:
        ValueError: The engine is neither ``physx`` nor ``newton``.
        RuntimeError: The physics engine is unavailable or Newton did not step a model.
    """
    physics_config = PhysicsConfig()
    physics_config.engine = engine
    physics_config.rate = RationalRate(60)
    if engine == "physx":
        import isaacsim.physics_engines.physx  # noqa: F401  Importing registers OvPhysX.
    elif engine == "newton":
        from isaacsim.physics.registration import get_active_simulation_id
        from isaacsim.physics_engines.newton import NewtonConfig, get_registry

        physics_config.engine_config = NewtonConfig(device=device)
    else:
        raise ValueError(f"Unknown physics engine: {engine}")

    heights: list[tuple[int, float]] = []
    with ExitStack() as cleanup:
        if engine == "newton":
            # Newton view callbacks can retain each other. Collect those cycles after the participants close,
            # while the Python bindings are still available to release their native references.
            cleanup.callback(gc.collect)
        physics = make_physics(physics_config)
        cleanup.callback(physics.close)
        # Another engine may already be loaded in this process, so select the one client queries use.
        if not PhysicsManager.get_instance().switch_physics_engine(engine):
            raise RuntimeError(f"The {engine} physics engine is unavailable.")
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_stage(context)
        # Move the authored stage to OVStage, which the physics participant simulates.
        context.finalize()
        # Newton compiles its solver kernels during the first physics step, which can take minutes when the
        # kernel cache is cold. Only Newton needs longer limits; OvPhysX keeps the defaults.
        timeouts = (
            {"startup_timeout_ns": 420_000_000_000, "activation_timeout_ns": 420_000_000_000}
            if engine == "newton"
            else {}
        )
        simulation = make_simulation(context.stage_id, **timeouts)
        cleanup.enter_context(simulation)
        simulation.create()
        # Lower positions run first at the same time: the monitor reads before physics steps.
        monitor = PythonParticipant(
            lambda view: _monitor(context, view, heights),
            rate=RationalRate(_MONITOR_RATE_HZ),
        )
        simulation.attach_participant("monitor", monitor, position=1)
        simulation.attach_participant("physics", physics, position=2)

        try:
            simulation.step(_DURATION_NS)
            if engine == "newton":
                registry = get_registry(get_active_simulation_id("newton"))
                if registry is None or registry.stage.model is None or not registry.stage.step_count:
                    raise RuntimeError("Newton did not step a model.")
                print(f"Newton model device: {registry.stage.model.device}")
                del registry
        finally:
            # Stop participants before reading the final state and closing the simulation.
            simulation.stop()
        # OVStage derives each body's world matrix from the pose physics publishes; translation is the last row.
        published = context.read(_CUBE, "omni:fabric:worldMatrix").numpy().reshape(4, 4)
        final_height = float(published[3, 2])

    for time_ns, height in heights:
        if time_ns % _REPORT_INTERVAL_NS == 0:
            print(f"t = {time_ns / 1e9:.2f} s: cube height {height:.3f}")
    print(f"Published cube height after {_DURATION_NS / 1e9:.1f} s: {final_height:.3f}.")
    return heights, final_height


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=("physx", "newton"), default="physx")
    parser.add_argument("--device", default="cpu", help="Warp device for Newton, such as cpu or cuda:0.")
    args = parser.parse_args()
    try:
        if args.engine == "newton":
            import warp as wp

            # Resolve the device before native participants retain a failed simulation.
            try:
                wp.get_device(args.device)
            except (ValueError, RuntimeError) as error:
                parser.error(f"--device: {error}")
        main(engine=args.engine, device=args.device)
    except KeyboardInterrupt:
        pass
