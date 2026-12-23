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

"""Edit the server's cube and control its physics run from another process, without a stage."""

from __future__ import annotations

import argparse
import time

import numpy as np
from isaacsim.client.prims.shapes import Cube
from isaacsim.common.interfaces import IContext, SimulationState
from isaacsim.context.remote import make_remote_context
from isaacsim.simulation import Simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from scene import SIMULATION_ID

# Longest wall time the controller waits for a run to pause.
PAUSE_TIMEOUT_S = 30.0


def report(simulation: Simulation, cube: Cube, label: str) -> None:
    """Print the run's time and the cube's height, the same whether the run is local or remote.

    Args:
        simulation: The run's simulation.
        cube: The cube, accessed through the run's context.
        label: What the controller just did.
    """
    positions, _ = cube.get_world_poses()
    # Full precision, so that comparing two runs' reports compares the values the runs computed.
    height = float(positions.numpy()[0, 2])
    print(f"REPORT {label}: {simulation.current_time} ns, cube height={height!r} m", flush=True)


def check_time(simulation: Simulation, target: int) -> None:
    """Check that a bounded run reached its target: it can also return at an earlier pause or stop.

    Args:
        simulation: The run's simulation.
        target: The time the run was asked to reach, in nanoseconds.

    Raises:
        RuntimeError: The run is at another time.
    """
    if simulation.current_time != target:
        raise RuntimeError(f"The run is at {simulation.current_time} ns, not at its target {target} ns")


def wait_until_paused(simulation: Simulation) -> None:
    """Wait until the run pauses: after `pause()`, or once a `run_until()` reached its time.

    Args:
        simulation: The run's simulation.

    Raises:
        RuntimeError: The run ended or failed instead of pausing.
        TimeoutError: The run did not pause in time.
    """
    deadline = time.monotonic() + PAUSE_TIMEOUT_S
    while (state := simulation.state) != SimulationState.PAUSED:
        if state != SimulationState.RUNNING:
            raise RuntimeError(f"The run is {state.name} instead of pausing")
        if time.monotonic() > deadline:
            raise TimeoutError("The run did not pause in time")
        time.sleep(0.01)


def drive(context: IContext, simulation: Simulation) -> None:
    """Edit the cube and drive the run; local.py runs this same code in one process, over the host's own context.

    Args:
        context: The run's context: a stage-free remote context here, the host's local context in local.py.
        simulation: The run's simulation, created.

    Raises:
        RuntimeError: An edit is missing after stepping, or the run is not at the time it was asked to reach.
        TimeoutError: The run did not pause in time.
    """
    cube = Cube(context, "/Cube")

    # Read each edit back only after the step that follows it: that holds in every state. Before the run's first start,
    # a write, local or remote, authors the stage and reads back at once; while paused it is input to the next step.
    cube.set_visibilities(np.array([[False]]))
    simulation.step(100_000_000)
    check_time(simulation, 100_000_000)
    if cube.get_visibilities().numpy()[0, 0]:
        raise RuntimeError("The cube is still visible after stepping")
    report(simulation, cube, "step 100 ms")

    color = np.array([0.8, 0.2, 0.1], dtype=np.float32)
    cube.set_visibilities(np.array([[True]]))
    cube.set_display_colors(color)
    simulation.step_to(250_000_000)
    check_time(simulation, 250_000_000)
    if not cube.get_visibilities().numpy()[0, 0]:
        raise RuntimeError("The cube is still hidden after stepping")
    if not np.array_equal(cube.get_attribute_values("primvars:displayColor").numpy(), color.reshape(1, 1, 3)):
        raise RuntimeError("The cube's color did not change after stepping")
    print("Data edits verified.", flush=True)
    report(simulation, cube, "step_to 250 ms")

    # `run_until` runs to a time without waiting for it; the run pauses once it gets there.
    simulation.run_until(350_000_000)
    wait_until_paused(simulation)
    check_time(simulation, 350_000_000)
    report(simulation, cube, "run_until 350 ms")

    # `play` runs until stopped, as fast as the run can; `pause` holds it at the earliest time it can stop at,
    # which depends on how far it got, so this time differs from run to run.
    simulation.play()
    time.sleep(0.05)
    simulation.pause()
    wait_until_paused(simulation)
    print(f"Paused after play at {simulation.current_time} ns.", flush=True)

    # `stop` ends the run for good, and `wait` returns once it has ended.
    simulation.stop()
    simulation.wait()


def main() -> None:
    """Join the server's simulation without a stage, then edit the cube and drive the run.

    Raises:
        StatusError: Joining or a run call failed, for example because the server is unreachable.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the physics server.")
    arguments = parser.parse_args()

    connection = GrpcConnection.create(GrpcConnectionConfig(arguments.address))
    # The remote context gives Cube access to the server's scene, and its simulation sends run control to the server.
    context = make_remote_context(connection, SIMULATION_ID, stage_free=True)
    simulation = context.simulation
    simulation.create()
    try:
        drive(context, simulation)
    finally:
        # Closing the remote context closes the joined simulation; it does not stop the server's run.
        context.close()
    print("Controller finished.", flush=True)


if __name__ == "__main__":
    main()
