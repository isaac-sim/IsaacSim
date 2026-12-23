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

"""Simulate one joint state sensor on an articulation with ovsensors, run as a simulation participant.

The sensor is an ``IsaacJointStateSensor`` prim authored through the client API as a child of the articulation that it
reads. The simulation runs a physics participant, a sensor participant, and a small control participant, in that order,
and ``main()`` prints the latest sample every quarter second.

``--engine`` selects the physics engine, ``physx`` (the default) or ``newton``. The sensor is the same for both.
"""

from __future__ import annotations

import argparse
import gc
import posixpath
from collections.abc import Generator
from contextlib import ExitStack

# Import Isaac Sim's native libraries first. They need Isaac Sim's OpenUSD build loaded before any other, including
# `pxr` and the physics engines.
import isaacsim.usd.ovstage  # noqa: F401
import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysicsScene
from isaacsim.client.prims.sensors.physics import JointStateSensor
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.sensors.outputs import OutputSelection, read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, JointState, make_physics_provider
from isaacsim.simulation import (
    IParticipant,
    PythonParticipant,
    RationalRate,
    SimulationView,
    make_simulation,
)
from isaacsim.storage.native import get_asset_root_path

ENGINES = ("physx", "newton")
DEFAULT_ENGINE = "physx"

# SimpleArticulation has one revolute and one prismatic DOF on a meter-and-kilogram stage. Its default prim is the
# articulation, which the example references at the same path.
ROBOT_USD = posixpath.join(get_asset_root_path(), "Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd")
ROBOT_PATH = "/Articulation"

# The sensor is a child of the articulation it reads.
SENSOR_PATH = f"{ROBOT_PATH}/JointState"
OUTPUTS = (JointStateSensor.POSITIONS, JointStateSensor.VELOCITIES, JointStateSensor.EFFORTS)

# Physics and the sensor run at 60 Hz, so each sample reports the physics step before it. The sensor participant sits
# right after physics (positions 1 and 2) so that it reads the engine's latest state.
RATE_HZ = 60
REPORT_INTERVAL_NS = 250_000_000
REPORTS = 8

# Move every DOF at this rate, in radians per second or meters per second. The prismatic joint stops at its limit of one
# meter after two seconds.
DOF_RATE = 0.5

# Newton compiles its Warp kernels on the first step, which can take minutes when the cache is cold. The orchestrator
# waits this long for a participant to start and to activate.
TIMEOUT_NS = 420_000_000_000


def _create_physics(engine: str) -> IParticipant:
    """Set up ``engine`` as the active physics engine and return the participant that steps it.

    Args:
        engine: The physics engine, ``"physx"`` or ``"newton"``.

    Returns:
        The physics participant.

    Raises:
        RuntimeError: If the engine is unavailable.
    """
    config = PhysicsConfig()
    config.engine = engine
    config.rate = RationalRate(RATE_HZ, 1)
    if engine == "physx":
        import isaacsim.physics_engines.physx  # noqa: F401  Importing registers OvPhysX.
    else:
        from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig, NewtonSolverOutputConfig

        # The MuJoCo-Warp solver simulates the articulation in reduced coordinates, with joint drives. The sensor's
        # Efforts are the projected joint forces, which Newton computes only when asked to.
        config.engine_config = NewtonConfig(
            device="cpu",
            solver=MuJoCoSolverConfig(),
            solver_outputs=NewtonSolverOutputConfig(link_incoming_joint_force=True),
        )
    physics = make_physics(config)
    if not PhysicsManager.get_instance().switch_physics_engine(engine):
        physics.close()
        raise RuntimeError(f"The {engine} physics engine is unavailable.")
    return physics


def _author_scene(stage: LocalContext) -> list[str]:
    """Reference the robot, add a physics scene and a joint state sensor, and return the sensor's RenderProduct path.

    Args:
        stage: The local context, before it is finalized.

    Returns:
        The RenderProduct path of the sensor, in a list of one.
    """
    Stage(stage).add_reference(ROBOT_USD, ROBOT_PATH)
    PhysicsScene.define(stage, "/PhysicsScene")

    # Creates the sensor prim, a RenderProduct on it, and a RenderVar for each of Positions, Velocities and Efforts.
    sensor = JointStateSensor.define(stage, SENSOR_PATH, frame_rate=RationalRate(RATE_HZ))
    return sensor.get_render_products().paths


def _drive(stage: LocalContext, names: list[str], view: SimulationView) -> Generator[None, None, None]:
    """Spin and slide the robot: ramp the position target of every DOF with the simulation time.

    The robot's drives are position drives, which both engines apply. The sample holds one value for each DOF and not
    their names, so this also reads the names from the articulation.

    Args:
        stage: The local context, in its simulation phase.
        names: Receives the DOF names, in the order of the sensor's values.
        view: Activation view providing the current simulation time.

    Yields:
        Control to the next activation.
    """
    robot = Articulation(stage, ROBOT_PATH)
    names.extend(robot.dof_names)
    count = len(names)
    while True:
        # Each target is the position that a DOF moving at DOF_RATE reaches now.
        target = DOF_RATE * view.current_time / 1e9
        robot.set_dof_position_targets(wp.array([[target] * count], dtype=wp.float32, device="cpu"))
        yield


def _print_sample(context: LocalContext, product: str, names: list[str]) -> bool:
    """Print the latest sample of the sensor, one line for each DOF.

    Args:
        context: The local context over the simulation's stage, read while the simulation is paused.
        product: The sensor's RenderProduct path.
        names: The DOF names, in the order of the sensor's values.

    Returns:
        True if the sample was valid.
    """
    # One read takes the three RenderVars' frames while nothing runs between steps, so they belong to the same step.
    frames = read_output_frames(
        context,
        [OutputSelection(f"{product}/{source}") for source in OUTPUTS],
    ).frames
    if not all(frame.valid for frame in frames):
        print("t=  n/a    invalid  the sensor has no valid sample")
        return False
    time = frames[0].end_time
    positions, velocities, efforts = (frame.field().numpy().reshape(-1) for frame in frames)
    for index, position in enumerate(positions):
        name = names[index] if index < len(names) else f"dof {index}"
        print(
            f"t={time / 1e9:5.3f} s  {name:<14}  position {position: .4f}"
            f"  velocity {velocities[index]: .4f}  effort {efforts[index]: .4f}"
        )
    return True


def main(engine: str = DEFAULT_ENGINE) -> None:
    """Run the example on ``engine``: simulate the articulation and print the samples of its joint state sensor.

    Args:
        engine: The physics engine, ``"physx"`` or ``"newton"``.

    Raises:
        RuntimeError: If the engine is unavailable.

    Example:

    .. code-block:: python

        main("physx")
    """
    with ExitStack() as cleanup:
        if engine == "newton":
            # Collect Newton view callback cycles after the participants close, while native bindings are available.
            cleanup.callback(gc.collect)
        physics = _create_physics(engine)
        cleanup.callback(physics.close)
        # Author the scene and the sensor on a local context, which writes through OpenUSD. `finalize()` then
        # moves it to OVStage, which the simulation borrows until it is released.
        stage = make_local_context()
        stage.create()
        cleanup.callback(stage.close)
        products = _author_scene(stage)
        stage.finalize()

        names: list[str] = []
        valid_samples = 0
        simulation = None
        try:
            simulation = make_simulation(
                stage.stage_id, startup_timeout_ns=TIMEOUT_NS, activation_timeout_ns=TIMEOUT_NS
            )
            with simulation:
                simulation.create()

                # Attach the participants, physics first. Each runs on its own thread, paced by the
                # orchestrator. The sensor participant serves the joint state sensor, and reads the articulation
                # through `stage`. The control participant runs last, so it only moves the drive targets.
                sensors = make_participant(
                    context=stage,
                    rate=RationalRate(RATE_HZ, 1),
                    name="isaacsim.example.joint_state",
                    # The participant serves the enabled RenderProducts whose provider token names its provider.
                    providers={PROVIDER_TOKEN: make_physics_provider(models=[JointState()])},
                )
                control = PythonParticipant(lambda view: _drive(stage, names, view), rate=RationalRate(RATE_HZ, 1))
                simulation.attach_participant("physics", physics, position=1)
                simulation.attach_participant("ovsensors", sensors, position=2)
                simulation.attach_participant("control", control, position=3)

                # Advance simulation time and read the sensor. Each `step()` blocks until the interval has
                # passed; the read then sees the latest value every participant wrote.
                try:
                    for _ in range(REPORTS):
                        simulation.step(REPORT_INTERVAL_NS)
                        valid_samples += _print_sample(stage, products[0], names)
                finally:
                    simulation.stop()
        finally:
            # Release the simulation, which borrows `stage`, before `stage` closes, also when the run failed.
            simulation = None

    print(f"Read {valid_samples} valid joint state samples of {len(names)} DOFs.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE, help="physics engine (default: physx)")
    arguments = parser.parse_args()
    try:
        main(arguments.engine)
    except KeyboardInterrupt:
        raise SystemExit(130) from None
